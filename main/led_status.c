/*
 * RGB LED 燈號（見 led_status.h）
 *
 * 做法：
 *   - LEDC 低速模式、計時器 0、12 bits、5 kHz，時脈用 XTAL（CPU 降頻時 PWM 頻率不會變）
 *   - 一個背景 task 負責換燈號與閃爍的計時；led_status_set 只記下要換的燈號、通知 task，馬上返回
 *   - 藍色呼吸：LEDC 硬體漸變（有 gamma 曲線就用，亮暗變化看起來比較平均），一次漸亮或漸暗做完由中斷通知 task
 *     接著做下一段，task 平常都在等通知，不佔 CPU
 *   - 有燈亮著時拿住「不能自動淺眠」的電源鎖：淺眠時 LEDC 會停，燈會卡住或熄掉。全暗時放掉
 */
#include "led_status.h"

#include <stdint.h>

#include "esp_attr.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/ledc.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_pm.h"
#include "soc/soc_caps.h"

/* ========================================================================== */
/*  可調參數                                                                    */
/* ========================================================================== */
// 黃色 = 紅 + 綠。偏橘就降紅、偏綠就升紅（升紅到 100% 還偏綠就降綠）。
// 可以用校正工具指令「LED YELLOW <紅%> <綠%>」現場試比例（不存 flash），試好再改這裡
#define LED_YELLOW_R_PCT        100     // 黃燈的紅色亮度（%）（2026-12-09 實機挑的：R100 G20）
#define LED_YELLOW_G_PCT        20      // 黃燈的綠色亮度（%）（綠色 LED 比紅色亮很多，綠要壓低）
#define LED_YELLOW_B_PCT        0       // 黃燈的藍色亮度（%）

#define LED_GREEN_PCT           100     // 綠燈恆亮的亮度（%）
#define LED_RED_PCT             100     // 紅燈閃爍的亮度（%）
#define LED_BLUE_MAX_PCT        100     // 藍色呼吸最亮時的亮度（%）

#define LED_BREATH_PERIOD_MS    3000    // 藍色呼吸一個循環（漸亮 + 漸暗）
#define LED_RED_ON_MS           500     // 紅燈閃爍：亮
#define LED_RED_OFF_MS          500     //           暗（亮 + 暗 = 1 秒閃 1 次）
#define LED_RED_TIMES           5       //           閃幾次（5 次 = 5 秒）後自動熄滅
#define LED_YELLOW_ON_MS        300     // 黃燈閃爍：亮
#define LED_YELLOW_OFF_MS       300     //           暗
#define LED_YELLOW_TIMES        2       //           閃幾下後熄滅

/* ========================================================================== */
/*  硬體                                                                        */
/* ========================================================================== */
#define LED_PIN_R               GPIO_NUM_19     // D8
#define LED_PIN_G               GPIO_NUM_20     // D9
#define LED_PIN_B               GPIO_NUM_18     // D10

#define LED_MODE                LEDC_LOW_SPEED_MODE
#define LED_TIMER               LEDC_TIMER_0
#define LED_RES                 LEDC_TIMER_12_BIT
#define LED_DUTY_FULL           (1u << 12)      // duty = 2^解析度 → 一直是高電位（100%）
#define LED_FREQ_HZ             5000
#define LED_CH_R                LEDC_CHANNEL_0
#define LED_CH_G                LEDC_CHANNEL_1
#define LED_CH_B                LEDC_CHANNEL_2

#define LED_TASK_STACK          3072
#define LED_TASK_PRIO           3

#define NOTIFY_CMD              (1u << 0)       // led_status_set 換燈號
#define NOTIFY_FADE             (1u << 1)       // 硬體漸變做完一段

static const char *TAG = "LED";

static TaskHandle_t s_task;
static volatile led_pattern_t s_req = LED_OFF;  // 要換成的燈號（led_status_set 寫、task 讀）
static volatile led_pattern_t s_cur = LED_OFF;  // 目前的燈號（task 寫）
static bool s_ledc_on;                          // 三支腳目前接在 LEDC 上（led_status_prepare_sleep 後是 false）
static bool s_breath_up;                        // 呼吸：目前這段是漸亮
static int s_step;                              // 閃爍：第幾個階段（偶數 = 亮、奇數 = 暗）
static TickType_t s_next_tick;                  // 閃爍：下一個階段的時間
#if CONFIG_PM_ENABLE
static esp_pm_lock_handle_t s_pm_lock;
static bool s_pm_locked;
#endif

#if SOC_LEDC_GAMMA_CURVE_FADE_SUPPORTED
#define LED_GAMMA_RANGES        SOC_LEDC_GAMMA_CURVE_FADE_RANGE_MAX
static ledc_fade_param_config_t s_fade_up[LED_GAMMA_RANGES], s_fade_down[LED_GAMMA_RANGES];
static uint32_t s_fade_up_n, s_fade_down_n;     // 0 = 算不出來，改用一般線性漸變
#endif

static const char *const k_names[LED_PATTERN_COUNT] = {
    [LED_OFF] = "全暗",
    [LED_BREATH_BLUE] = "藍色呼吸燈",
    [LED_GREEN] = "綠燈恆亮",
    [LED_BLINK_RED] = "紅燈閃爍（每秒 1 次，5 秒後熄滅）",
    [LED_BLINK_YELLOW] = "黃燈閃 2 下",
};

const char *led_status_name(led_pattern_t pattern)
{
    return (unsigned)pattern < LED_PATTERN_COUNT ? k_names[pattern] : "?";
}

led_pattern_t led_status_get(void)
{
    return s_cur;
}

/* ========================================================================== */
/*  LEDC                                                                        */
/* ========================================================================== */
static uint32_t pct_to_duty(int pct)
{
    if (pct <= 0) return 0;
    if (pct >= 100) return LED_DUTY_FULL;
    return LED_DUTY_FULL * (uint32_t)pct / 100u;
}

static uint32_t blue_max_duty(void)
{
    return pct_to_duty(LED_BLUE_MAX_PCT);
}

// 硬體漸變做完一段（中斷裡）：通知 task 接著做下一段。
// 一定要 IRAM_ATTR：LEDC 的漸變中斷固定放 IRAM（ESP_INTR_FLAG_IRAM），寫 flash（藍牙更新韌體、存 NVS）時
// flash 快取關掉，中斷照樣會進來；這個 callback 放在 flash 就會 Cache error 當機
// （0.9.3 實測：充電中藍色呼吸燈亮著時藍牙更新，每次在 16% 左右 PANIC）
static IRAM_ATTR bool on_fade_end(const ledc_cb_param_t *param, void *user_arg)
{
    (void)user_arg;
    BaseType_t woken = pdFALSE;
    if (param->event == LEDC_FADE_END_EVT && s_task) {
        xTaskNotifyFromISR(s_task, NOTIFY_FADE, eSetBits, &woken);
    }
    return woken == pdTRUE;
}

static esp_err_t channels_attach(void)
{
    static const struct { int pin; ledc_channel_t ch; } k[] = {
        { LED_PIN_R, LED_CH_R }, { LED_PIN_G, LED_CH_G }, { LED_PIN_B, LED_CH_B },
    };
    for (size_t i = 0; i < sizeof(k) / sizeof(k[0]); i++) {
        gpio_hold_dis(k[i].pin);   // led_status_prepare_sleep 可能鎖住了腳位
        ledc_channel_config_t c = {
            .gpio_num = k[i].pin,
            .speed_mode = LED_MODE,
            .channel = k[i].ch,
            .timer_sel = LED_TIMER,
            .duty = 0,
            .hpoint = 0,
            .sleep_mode = LEDC_SLEEP_MODE_NO_ALIVE_NO_PD,   // 亮著時拿電源鎖、不會淺眠；睡眠前會先 prepare_sleep
        };
        esp_err_t err = ledc_channel_config(&c);
        if (err != ESP_OK) {
            return err;
        }
    }
    ledc_cbs_t cbs = { .fade_cb = on_fade_end };
    esp_err_t err = ledc_cb_register(LED_MODE, LED_CH_B, &cbs, NULL);
    if (err == ESP_OK) {
        s_ledc_on = true;
    }
    return err;
}

static void pm_hold(bool on)
{
#if CONFIG_PM_ENABLE
    if (s_pm_lock && on != s_pm_locked) {
        if (on) {
            esp_pm_lock_acquire(s_pm_lock);
        } else {
            esp_pm_lock_release(s_pm_lock);
        }
        s_pm_locked = on;
    }
#else
    (void)on;
#endif
}

static void set_rgb(uint32_t r, uint32_t g, uint32_t b)
{
    ledc_fade_stop(LED_MODE, LED_CH_B);   // 呼吸中途換燈號：先停掉漸變
    ledc_set_duty_and_update(LED_MODE, LED_CH_R, r, 0);
    ledc_set_duty_and_update(LED_MODE, LED_CH_G, g, 0);
    ledc_set_duty_and_update(LED_MODE, LED_CH_B, b, 0);
}

#if SOC_LEDC_GAMMA_CURVE_FADE_SUPPORTED
// 人眼對亮度是非線性的：duty 用平方，亮暗變化看起來比較平均
static uint32_t gamma_sq(uint32_t duty)
{
    return (uint32_t)((uint64_t)duty * duty / LED_DUTY_FULL);
}
#endif

// 呼吸：開始下一段漸亮／漸暗（從目前的端點開始）
static void breath_next(void)
{
    uint32_t half_ms = LED_BREATH_PERIOD_MS / 2;
    uint32_t target = s_breath_up ? blue_max_duty() : 0;
#if SOC_LEDC_GAMMA_CURVE_FADE_SUPPORTED
    const ledc_fade_param_config_t *list = s_breath_up ? s_fade_up : s_fade_down;
    uint32_t n = s_breath_up ? s_fade_up_n : s_fade_down_n;
    if (n > 0) {
        uint32_t start = s_breath_up ? 0 : gamma_sq(blue_max_duty());   // 起點要用 gamma 之後的 duty
        if (ledc_set_multi_fade_and_start(LED_MODE, LED_CH_B, start, list, n, LEDC_FADE_NO_WAIT) == ESP_OK) {
            return;
        }
    }
#endif
    ledc_set_fade_time_and_start(LED_MODE, LED_CH_B, target, half_ms, LEDC_FADE_NO_WAIT);
}

/* ========================================================================== */
/*  背景 task                                                                    */
/* ========================================================================== */
static volatile int s_yellow_r = LED_YELLOW_R_PCT;   // 黃色的紅、綠比例（led_status_set_yellow 可以暫時改）
static volatile int s_yellow_g = LED_YELLOW_G_PCT;

void led_status_set_yellow(int r_pct, int g_pct)
{
    s_yellow_r = r_pct < 0 ? 0 : r_pct > 100 ? 100 : r_pct;
    s_yellow_g = g_pct < 0 ? 0 : g_pct > 100 ? 100 : g_pct;
    ESP_LOGI(TAG, "黃色比例暫時改成 R%d%% G%d%%（重開機恢復 R%d%% G%d%%）", s_yellow_r, s_yellow_g,
             LED_YELLOW_R_PCT, LED_YELLOW_G_PCT);
}

static void blink_color(led_pattern_t p, uint32_t *r, uint32_t *g, uint32_t *b)
{
    if (p == LED_BLINK_RED) {
        *r = pct_to_duty(LED_RED_PCT);
        *g = 0;
        *b = 0;
    } else {
        *r = pct_to_duty(s_yellow_r);
        *g = pct_to_duty(s_yellow_g);
        *b = pct_to_duty(LED_YELLOW_B_PCT);
    }
}

// 換成新燈號，做第一個階段
static void start_pattern(led_pattern_t p)
{
    s_cur = p;
    s_step = 0;
    ESP_LOGI(TAG, "燈號：%s", led_status_name(p));
    if (p == LED_OFF) {
        if (s_ledc_on) {
            set_rgb(0, 0, 0);
        }
        pm_hold(false);
        return;
    }
    if (!s_ledc_on && channels_attach() != ESP_OK) {
        ESP_LOGW(TAG, "LEDC 接回失敗，燈號不會亮");
        s_cur = LED_OFF;
        return;
    }
    pm_hold(true);
    switch (p) {
    case LED_BREATH_BLUE:
        set_rgb(0, 0, 0);
        s_breath_up = true;
        breath_next();
        break;
    case LED_GREEN:
        set_rgb(0, pct_to_duty(LED_GREEN_PCT), 0);
        break;
    case LED_BLINK_RED:
    case LED_BLINK_YELLOW: {
        uint32_t r, g, b;
        blink_color(p, &r, &g, &b);
        set_rgb(r, g, b);
        s_next_tick = xTaskGetTickCount() + pdMS_TO_TICKS(p == LED_BLINK_RED ? LED_RED_ON_MS : LED_YELLOW_ON_MS);
        break;
    }
    default:
        break;
    }
}

// 閃爍：時間到，換下一個階段；閃完自動熄滅
static void blink_step(void)
{
    led_pattern_t p = s_cur;
    bool red = (p == LED_BLINK_RED);
    int times = red ? LED_RED_TIMES : LED_YELLOW_TIMES;
    s_step++;
    if (s_step >= times * 2) {
        ESP_LOGI(TAG, "%s結束，自動熄滅", red ? "紅燈閃爍" : "黃燈閃爍");
        start_pattern(LED_OFF);
        return;
    }
    if (s_step % 2 == 0) {
        uint32_t r, g, b;
        blink_color(p, &r, &g, &b);
        set_rgb(r, g, b);
        s_next_tick += pdMS_TO_TICKS(red ? LED_RED_ON_MS : LED_YELLOW_ON_MS);
    } else {
        set_rgb(0, 0, 0);
        s_next_tick += pdMS_TO_TICKS(red ? LED_RED_OFF_MS : LED_YELLOW_OFF_MS);
    }
}

static bool is_blink(led_pattern_t p)
{
    return p == LED_BLINK_RED || p == LED_BLINK_YELLOW;
}

static void led_task(void *arg)
{
    (void)arg;
    for (;;) {
        TickType_t wait = portMAX_DELAY;
        if (is_blink(s_cur)) {
            TickType_t now = xTaskGetTickCount();
            wait = (int32_t)(s_next_tick - now) > 0 ? s_next_tick - now : 0;
        }
        uint32_t bits = 0;
        if (xTaskNotifyWait(0, UINT32_MAX, &bits, wait) == pdFALSE) {
            if (is_blink(s_cur)) {
                blink_step();
            }
            continue;
        }
        if (bits & NOTIFY_CMD) {
            start_pattern(s_req);   // 新燈號優先；同時到的漸變通知是舊的，不管它
            continue;
        }
        if ((bits & NOTIFY_FADE) && s_cur == LED_BREATH_BLUE && s_ledc_on) {
            s_breath_up = !s_breath_up;
            breath_next();
        }
    }
}

/* ========================================================================== */
/*  對外                                                                        */
/* ========================================================================== */
esp_err_t led_status_init(void)
{
    if (s_task) {
        return ESP_OK;
    }
    ledc_timer_config_t t = {
        .speed_mode = LED_MODE,
        .duty_resolution = LED_RES,
        .timer_num = LED_TIMER,
        .freq_hz = LED_FREQ_HZ,
        .clk_cfg = LEDC_USE_XTAL_CLK,
    };
    esp_err_t err = ledc_timer_config(&t);
    if (err == ESP_OK) {
        err = ledc_fade_func_install(0);
    }
    if (err == ESP_OK) {
        err = channels_attach();
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "LEDC 設定失敗：%s", esp_err_to_name(err));
        return err;
    }
#if SOC_LEDC_GAMMA_CURVE_FADE_SUPPORTED
    // 呼吸的漸亮／漸暗參數先算好（gamma 曲線，用 8 段線性漸變近似）
    uint32_t half_ms = LED_BREATH_PERIOD_MS / 2;
    if (ledc_fill_multi_fade_param_list(LED_MODE, LED_CH_B, 0, blue_max_duty(), 8, half_ms, gamma_sq,
                                        LED_GAMMA_RANGES, s_fade_up, &s_fade_up_n) != ESP_OK ||
        ledc_fill_multi_fade_param_list(LED_MODE, LED_CH_B, blue_max_duty(), 0, 8, half_ms, gamma_sq,
                                        LED_GAMMA_RANGES, s_fade_down, &s_fade_down_n) != ESP_OK) {
        s_fade_up_n = s_fade_down_n = 0;   // 改用一般線性漸變
    }
#endif
#if CONFIG_PM_ENABLE
    if (esp_pm_lock_create(ESP_PM_NO_LIGHT_SLEEP, 0, "led", &s_pm_lock) != ESP_OK) {
        s_pm_lock = NULL;
    }
#endif
    if (xTaskCreate(led_task, "led", LED_TASK_STACK, NULL, LED_TASK_PRIO, &s_task) != pdPASS) {
        s_task = NULL;
        ESP_LOGE(TAG, "LED task 建立失敗");
        return ESP_ERR_NO_MEM;
    }
    ESP_LOGI(TAG, "RGB LED 就緒：R=D8(GPIO%d) G=D9(GPIO%d) B=D10(GPIO%d)，黃色比例 R%d%% G%d%% B%d%%",
             LED_PIN_R, LED_PIN_G, LED_PIN_B, LED_YELLOW_R_PCT, LED_YELLOW_G_PCT, LED_YELLOW_B_PCT);
    return ESP_OK;
}

void led_status_set(led_pattern_t pattern)
{
    if (!s_task || (unsigned)pattern >= LED_PATTERN_COUNT) {
        return;
    }
    s_req = pattern;
    xTaskNotify(s_task, NOTIFY_CMD, eSetBits);
}

void led_status_prepare_sleep(void)
{
    if (!s_task) {
        return;
    }
    // 先讓 task 停掉燈號（不會再有閃爍或漸變），再把腳位從 LEDC 拿回來
    s_req = LED_OFF;
    xTaskNotify(s_task, NOTIFY_CMD, eSetBits);
    for (int i = 0; i < 20 && s_cur != LED_OFF; i++) {
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    if (s_ledc_on) {
        ledc_fade_stop(LED_MODE, LED_CH_B);
        ledc_stop(LED_MODE, LED_CH_R, 0);
        ledc_stop(LED_MODE, LED_CH_G, 0);
        ledc_stop(LED_MODE, LED_CH_B, 0);
        s_ledc_on = false;
    }
    static const gpio_num_t k_pins[] = { LED_PIN_R, LED_PIN_G, LED_PIN_B };
    for (size_t i = 0; i < sizeof(k_pins) / sizeof(k_pins[0]); i++) {
        gpio_reset_pin(k_pins[i]);   // 斷開 LEDC 訊號，回到一般 GPIO
        gpio_set_direction(k_pins[i], GPIO_MODE_OUTPUT);
        gpio_set_pull_mode(k_pins[i], GPIO_FLOATING);   // 關掉內部上拉／下拉
        gpio_set_level(k_pins[i], 0);
        gpio_hold_en(k_pins[i]);     // 睡眠時維持低電位（下次 led_status_set 接回 LEDC 前會解開）
    }
    pm_hold(false);
    ESP_LOGI(TAG, "準備睡眠：LED 關閉，腳位輸出低電位、無上下拉");
}
