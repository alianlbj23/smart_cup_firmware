/*
 * smart_cup_firmware — 接線測試、水位與姿態量測、BLE 推送
 *
 * 硬體：Seeed Studio XIAO ESP32-C6
 *       + MPR121 電容感測模組（HW-017，I2C 0x5A）
 *       + MPU-9250 / MPU-6500 IMU（I2C 0x68）
 *       + 702030 鋰電池（BAT+ → 200kΩ → D0 → 200kΩ → GND 分壓）
 *
 * 開機後全自動執行，不需要從 monitor 輸入任何東西：
 *   第一部分：每個項目自動測一次，最後印出總結表（通過／失敗，失敗時列出該檢查的線）
 *   第二部分：每 100 ms 讀一次感測器，算水位、姿態，偵測喝水／加水事件，透過 BLE 推送給 App
 *             （ble_gatt_svr.c），序列埠每 0.5 秒印一行
 *   靜止 30 秒進入休眠（淺眠，BLE 連線不斷）；深度睡眠是選項（DEEP_SLEEP_ENABLE，預設關閉）
 *
 * 水位、姿態、喝水／加水事件的計算在 cup_state.c（水位校正值 LEVEL_E0_EMPTY / LEVEL_E0_FULL 也在那裡）；
 * 事件存 flash、補傳給 App 在 drink_log.c。
 * 依 ESP-IDF v6.1 的 API 撰寫（新版 I2C 驅動 driver/i2c_master.h、esp_adc oneshot + 校正、NimBLE）。
 */

#include <stdio.h>
#include <stdarg.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>
#include <inttypes.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_attr.h"
#include "esp_timer.h"
#include "driver/i2c_master.h"
#include "driver/gpio.h"
#include "esp_rom_sys.h"   // esp_rom_delay_us
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_sleep.h"
#include "esp_pm.h"
#include "driver/usb_serial_jtag.h"
#include "nvs_flash.h"

#include "cup_state.h"
#include "ble_gatt_svr.h"
#include "drink_log.h"
#include "tool_cmd.h"
#include "led_status.h"
#include "boot_log.h"
#include "ble_ota.h"

/* ========================================================================== */
/*  腳位（XIAO ESP32-C6 的 Dx 標示 → GPIO 編號）                                */
/* ========================================================================== */
#define PIN_I2C_SDA         GPIO_NUM_22     // D4：I2C SDA（MPR121 與 IMU 共用）
#define PIN_I2C_SCL         GPIO_NUM_23     // D5：I2C SCL（共用）
#define PIN_IMU_INT         GPIO_NUM_1      // D1：IMU INT（高電位有效、推挽輸出）
#define PIN_MPR_IRQ         GPIO_NUM_2      // D2：MPR121 IRQ（低電位有效、開汲極 → 需上拉）
#define BAT_ADC_UNIT        ADC_UNIT_1      // D0 = GPIO0 = ADC1 通道 0
#define BAT_ADC_CHAN        ADC_CHANNEL_0
#define BAT_ADC_ATTEN       ADC_ATTEN_DB_12 // 衰減 12 dB（最大量程）；電池 4.2 V 時 D0 約 2.1 V，在量程內

/* ========================================================================== */
/*  測試參數                                                                    */
/* ========================================================================== */
#define I2C_FREQ_HZ             100000  // 接線測試用 100 kHz，對杜邦線、長線比較寬容
#define I2C_TIMEOUT_MS          100     // 一般讀寫逾時
#define I2C_PROBE_TIMEOUT_MS    50      // 掃描時每個位址的逾時
#define I2C_SCAN_FIRST          0x08
#define I2C_SCAN_LAST           0x77

#define MPR121_TOUCH_TH         12      // 觸碰門檻
#define MPR121_RELEASE_TH       6       // 放開門檻

#define ACC_TOTAL_MIN_G         0.85f   // 靜止時加速度合計的合理範圍
#define ACC_TOTAL_MAX_G         1.15f
#define IMU_INT_MIN             50      // 1 秒內 INT 上升緣次數的合理範圍（設定 100 Hz）
#define IMU_INT_MAX             200
#define BAT_SAMPLES             32      // 電池電壓取樣次數（取平均）
#define BAT_MIN_MV              2800
#define BAT_MAX_MV              4400

// 即時量測的節奏：每 100 ms 讀一次感測器，其他動作是它的倍數
#define SENSE_PERIOD_MS         100
#define ATTITUDE_EVERY          2       // 每 200 ms 送一次 ATTITUDE、WATER_LIVE（5 次/秒；WATER_LIVE 只在直立時送）
#define PRINT_EVERY             5       // 每 500 ms 序列埠印一行
#define WATER_EVERY             10      // 每 1 秒送一次 WATER、POSE（姿態改變時會立刻送 POSE）
// 0x09 DETECT（0.9.10，喝水偵測的進度）：階段改變馬上送（和上一筆至少隔 DETECT_MIN_GAP_MS，來回跳時不洗版），
// 拿起中／確認中／暫停中每 DETECT_EVERY_MS 送一次；放著（idle）只在改變時送。休眠中只在改變時送。
// App 1.1.9 以前每收到一筆不認得的封包就寫一次 1-byte ACK、寫一行 log，所以平均不超過每秒 1 筆
#define DETECT_EVERY_MS         1000
#define DETECT_MIN_GAP_MS       300
#define LED_DEMO                0       // 1 = 開機時跑一次 RGB LED 燈號測試（測試期間不套用下面的亮燈規則）；0 = 關掉
// 亮燈規則（0.9.1 起，見 led_policy）
#define LED_TZ_OFFSET_S         (8 * 3600)  // 時區：台灣 UTC+8（App 對時給的是 UTC）
#define LED_LOW_BATT_PCT        10      // 電量 ≤ 這個 % 而且沒在充電 → 拿起杯子時閃紅燈 5 秒
#define LED_FULL_MV             4150    // 充電中而且電池（平均）≥ 這個 → 充飽，綠燈恆亮
#define LED_FULL_EXIT_MV        4100    // 充飽之後判斷變成「未知」（電壓平平的），電池還 ≥ 這個就維持綠燈
#define LED_REMIND_EVERY_MS     (3u * 60u * 1000u)  // 喝水落後：每這麼久閃黃燈 2 下
#define FAST_TIME               0       // 1 = 測試用：喝水檢查點的時間 1 分鐘 = 1 小時（從第一次對時起加速）
#define BATTERY_EVERY           100     // 每 10 秒量一次電池
#define LIVE_HEADER_EVERY       20      // 每 20 行重印一次欄位標題

// 休眠（淺眠）：杯子靜止一段時間就進入「休眠」，BLE 連線保持不斷，拿起杯子（IMU wake-on-motion → D1）馬上恢復。
// 休眠中 CPU 大部分時間在自動淺眠（esp_pm），連線間隔拉長到 0.5～1 秒；水位照樣定期量（加水時杯子不一定會動）
#ifndef DOZE_IDLE_MS
#define DOZE_IDLE_MS            30000   // 靜止 30 秒就休眠（從最後一次移動或 App 連上算起，取較晚的）
#endif
#define OTA_CONFIRM_MS          15000   // 藍牙更新的新韌體開機後正常運作多久才確認成功（見 ble_ota.c）
#define DOZE_POLL_MS            250     // 休眠中每 250 ms 看一次 D1（IMU 的 INT 是閂鎖的，不會漏掉）
#define DOZE_KEEPALIVE_MS       10000   // 休眠中每 10 秒送一次 STATE，讓 App 知道還在休眠
#define DOZE_WATER_CHECK_MS     5000    // 休眠中每 5 秒量一次水位
#define DOZE_WATER_FORCE_MS     30000   // 水位沒變也每 30 秒送一次
#define DOZE_WATER_DELTA_PCT    1.0f    // 水位變化 ≥ 1% 就立刻送
#define DOZE_BATTERY_MS         30000   // 休眠中每 30 秒量一次電池（0.9.0 起從 60 秒縮短：休眠中插上充電線，最慢約 1 分鐘判斷出充電中）

// 深度睡眠（預設關閉）：打開後，休眠中「沒有 App 連線」超過 DEEP_SLEEP_AFTER_MS 就進深度睡眠，
// 比淺眠省很多電，但 BLE 會關掉（App 要等水杯醒來再自動連回）
#ifndef DEEP_SLEEP_ENABLE
#define DEEP_SLEEP_ENABLE       0
#endif
#define DEEP_SLEEP_AFTER_MS     (30 * 60 * 1000)
#ifndef SLEEP_TIMER_WAKE_S
#define SLEEP_TIMER_WAKE_S      1800    // 深度睡眠後每 30 分鐘自己醒來量一次水位、廣播一下
#endif
#ifndef SLEEP_ON_USB
#define SLEEP_ON_USB            0       // 1 = 接著電腦 USB 也會進深度睡眠（只在測試時用）
#endif
#define WOM_THRESHOLD           12      // wake-on-motion 門檻，單位 4 mg → 48 mg
#define WOM_LP_ODR              5       // 低功耗加速度取樣率代碼：5 = 7.81 Hz

#define RAD_TO_DEG              57.2957795f

/* ========================================================================== */
/*  MPR121 暫存器                                                               */
/* ========================================================================== */
#define MPR121_ADDR             0x5A    // ADD 腳接 GND → 0x5A（接 3V3=0x5B、SDA=0x5C、SCL=0x5D）

#define MPR121_REG_TOUCH_STATUS 0x00    // 0x00～0x01：觸碰狀態。0x00 bit0=電極0、bit1=電極1…
                                        //   0x01 bit7 = OVCF（REXT 腳過電流旗標）
                                        //   讀取觸碰狀態時，IRQ 腳會被釋放（回到高電位）
#define MPR121_REG_FILT_DATA    0x04    // 0x04～0x1D：各電極「濾波後資料」，每個電極 2 bytes，
                                        //   低位元組在前，只有低 10 位元有效（0～1023）
                                        //   電極0 = 0x04/0x05，電極1 = 0x06/0x07
#define MPR121_REG_MHDR         0x2B    // 基準線濾波（上升方向）：最大半差值 Max Half Delta Rising
#define MPR121_REG_NHDR         0x2C    //   雜訊半差值 Noise Half Delta Rising
#define MPR121_REG_NCLR         0x2D    //   雜訊計數上限 Noise Count Limit Rising
#define MPR121_REG_FDLR         0x2E    //   濾波延遲 Filter Delay Limit Rising
#define MPR121_REG_MHDF         0x2F    // 基準線濾波（下降方向）：Max Half Delta Falling
#define MPR121_REG_NHDF         0x30    //   Noise Half Delta Falling
#define MPR121_REG_NCLF         0x31    //   Noise Count Limit Falling
#define MPR121_REG_FDLF         0x32    //   Filter Delay Limit Falling
#define MPR121_REG_NHDT         0x33    // 基準線濾波（觸碰中）：Noise Half Delta Touched
#define MPR121_REG_NCLT         0x34    //   Noise Count Limit Touched
#define MPR121_REG_FDLT         0x35    //   Filter Delay Limit Touched
#define MPR121_REG_TOUCH_TH(n)   (0x41 + 2 * (n))   // 電極 n 的觸碰門檻（基準線 - 量測值 > 門檻 → 觸碰）
#define MPR121_REG_RELEASE_TH(n) (0x42 + 2 * (n))   // 電極 n 的放開門檻（差值 < 門檻 → 放開）
#define MPR121_REG_CONFIG2      0x5D    // AFE 設定 2：CDT 充電時間 / SFI 第二級濾波 / ESI 取樣間隔
                                        //   重置後預設 0x24（0.5 µs、4 次、16 ms），用來確認晶片身分
#define MPR121_REG_ECR          0x5E    // 電極設定暫存器（Electrode Configuration Register）
                                        //   0x00 = 停止模式（多數設定只能在停止模式下修改）
                                        //   bit7:6 CL = 基準線追蹤模式、bit3:0 = 啟用電極數量
#define MPR121_REG_SOFTRESET    0x80    // 寫入 0x63 = 軟體重置
#define MPR121_REG_CDC0         0x5F    // 電極0 自己的充電電流（µA，0 = 用 0x5C 的全域值 16 µA）
#define MPR121_REG_CDT01        0x6C    // 電極0、1 自己的充電時間：bit2:0 = 電極0、bit6:4 = 電極1（0 = 用 0x5D 的全域值）

#define MPR121_CONFIG2_RESET    0x24    // 重置後 0x5D 的預設值
#define MPR121_CONFIG2_RUN      0x44    // 實際使用的 0x5D：CDT=010（充電 1 µs）、SFI=00（4 次）、ESI=100（16 ms）
                                        //   充電時間從 0.5 µs 加倍 → 讀值與水位變化量約放大一倍，解析度較好
#define MPR121_ECR_STOP         0x00
#define MPR121_ECR_RUN_E0_E1    0x82    // CL=10（以第一次量測值的高 5 位元當基準線初值並開始追蹤）
                                        // ELEPROX=00（不用近接偵測）、ELE_EN=0010（啟用電極 0、1）

/* ========================================================================== */
/*  MPU-9250 / MPU-6500 暫存器                                                  */
/* ========================================================================== */
#define MPU_ADDR                0x68    // AD0 接 GND → 0x68（接 3V3 會變 0x69）

#define MPU_REG_SMPLRT_DIV      0x19    // 取樣率除頻：取樣率 = 1 kHz / (1 + SMPLRT_DIV)
#define MPU_REG_CONFIG          0x1A    // bit2:0 DLPF_CFG：陀螺儀數位低通濾波（1～6 時內部取樣為 1 kHz）
#define MPU_REG_GYRO_CONFIG     0x1B    // bit4:3 GYRO_FS_SEL：00 = ±250 度/秒；bit1:0 FCHOICE_B=00 使用 DLPF
#define MPU_REG_ACCEL_CONFIG    0x1C    // bit4:3 ACCEL_FS_SEL：00 = ±2g（16384 LSB/g）
#define MPU_REG_ACCEL_CONFIG2   0x1D    // bit3 ACCEL_FCHOICE_B、bit2:0 A_DLPF_CFG：加速度低通濾波
#define MPU_REG_INT_PIN_CFG     0x37    // INT 腳設定：bit7 ACTL（0=高電位有效）、bit6 OPEN（0=推挽）
                                        //   bit5 LATCH_INT_EN（0=每次發 50 µs 脈衝）
#define MPU_REG_LP_ACCEL_ODR    0x1E    // 低功耗加速度取樣率（wake-on-motion 用）
#define MPU_REG_WOM_THR         0x1F    // wake-on-motion 門檻，單位 4 mg
#define MPU_REG_INT_STATUS      0x3A    // 中斷狀態，讀取會清除（閂鎖模式下 INT 腳回到低電位）
#define MPU_REG_MOT_DETECT_CTRL 0x69    // bit7 ACCEL_INTEL_EN、bit6 ACCEL_INTEL_MODE（1 = 和前一筆比較）
#define MPU_REG_INT_ENABLE      0x38    // 中斷致能：bit0 RAW_RDY_EN = 資料就緒中斷
#define MPU_REG_ACCEL_XOUT_H    0x3B    // 0x3B～0x40：加速度 X/Y/Z，各 16 位元有號數，高位元組在前
#define MPU_REG_PWR_MGMT_1      0x6B    // 電源管理 1：bit7 H_RESET（重置）、bit6 SLEEP、bit2:0 CLKSEL
#define MPU_REG_PWR_MGMT_2      0x6C    // 電源管理 2：各軸停用位元，0x00 = 加速度、陀螺儀全部啟用
#define MPU_REG_WHO_AM_I        0x75    // 晶片 ID：0x71 = MPU-9250、0x70 = MPU-6500

#define MPU_WHOAMI_9250         0x71
#define MPU_WHOAMI_6500         0x70
#define MPU_ACC_LSB_PER_G       16384.0f    // ±2g 量程時 1 g = 16384
#define MPU_GYRO_LSB_PER_DPS    131.0f      // ±250 度/秒量程時 1 度/秒 = 131

/* ========================================================================== */
/*  測試結果與總結表                                                            */
/* ========================================================================== */
typedef enum {
    ST_FAIL,    // 失敗（放第一個 = 預設值；萬一某項漏測，不會被誤判成通過）
    ST_PASS,    // 通過
    ST_MANUAL,  // 需手動確認
} status_t;

typedef struct {
    const char *name;        // 總結表上的項目名稱
    const char *short_name;  // 即時顯示中精簡總結用的短名
    status_t st;
    char detail[320];        // 量測結果說明
    char hint[1024];         // 失敗時該檢查哪些線（多行，以 \n 分隔）
} test_item_t;

enum {
    IT_SCAN,
    IT_MPR,
    IT_IMU_ID,
    IT_IMU_ACC,
    IT_IMU_INT,
    IT_BAT,
    IT_MPR_IRQ,
    IT_COUNT
};

static test_item_t s_items[IT_COUNT] = {
    [IT_SCAN]    = { .name = "1. I2C 掃描",            .short_name = "I2C" },
    [IT_MPR]     = { .name = "2. MPR121 重置與設定",   .short_name = "MPR121" },
    [IT_IMU_ID]  = { .name = "3. IMU 識別與設定",      .short_name = "IMU" },
    [IT_IMU_ACC] = { .name = "4. IMU 靜止加速度",      .short_name = "加速度" },
    [IT_IMU_INT] = { .name = "5. IMU INT 中斷 (D1)",   .short_name = "INT(D1)" },
    [IT_BAT]     = { .name = "6. 電池電壓 (D0)",       .short_name = "電池" },
    [IT_MPR_IRQ] = { .name = "7. MPR121 IRQ (D2)",     .short_name = "IRQ(D2)" },
};

/* ========================================================================== */
/*  全域狀態                                                                    */
/* ========================================================================== */
static i2c_master_bus_handle_t s_bus;
static i2c_master_dev_handle_t s_mpr_dev;   // 掃描有找到才會建立
static i2c_master_dev_handle_t s_imu_dev;
static bool s_found[0x80];                  // I2C 掃描結果
static bool s_mpr_ready;                    // MPR121 初始化成功 → 即時顯示才讀它
static bool s_imu_ready;                    // IMU 初始化成功 → 即時顯示才讀它

static adc_oneshot_unit_handle_t s_adc;
static adc_cali_handle_t s_adc_cali;
static const char *s_adc_cali_name = "未校正";

static volatile uint32_t s_imu_int_count;   // D1 上升緣計數（IMU 資料就緒）
static volatile uint32_t s_mpr_irq_count;   // D2 下降緣計數（MPR121 IRQ）

// 休眠相關（RTC 記憶體，深度睡眠時保留；冷開機清成 0）
static RTC_DATA_ATTR uint32_t s_sleep_count;   // 進入深度睡眠的次數
static bool s_woke_from_sleep;                 // 這次開機是不是從深度睡眠醒來

/* ========================================================================== */
/*  小工具：結果字串、中文對齊                                                  */
/* ========================================================================== */
static void item_set(test_item_t *it, status_t st, const char *fmt, ...)
{
    it->st = st;
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(it->detail, sizeof(it->detail), fmt, ap);
    va_end(ap);
}

// 在提示欄追加一行（失敗時要檢查的線）
static void hint_add(test_item_t *it, const char *fmt, ...)
{
    size_t used = strlen(it->hint);
    if (used + 2 >= sizeof(it->hint)) {
        return;
    }
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(it->hint + used, sizeof(it->hint) - used - 1, fmt, ap);
    va_end(ap);
    used = strlen(it->hint);
    it->hint[used] = '\n';
    it->hint[used + 1] = '\0';
}

// 判斷 Unicode 字元在終端機上是否佔 2 格（中日韓文字、全形標點）
static bool is_wide_char(uint32_t cp)
{
    return (cp >= 0x1100 && cp <= 0x115F) || (cp >= 0x2E80 && cp <= 0xA4CF) ||
           (cp >= 0xAC00 && cp <= 0xD7A3) || (cp >= 0xF900 && cp <= 0xFAFF) ||
           (cp >= 0xFE30 && cp <= 0xFE4F) || (cp >= 0xFF00 && cp <= 0xFF60) ||
           (cp >= 0xFFE0 && cp <= 0xFFE6);
}

// 計算 UTF-8 字串的顯示寬度（printf 的 %-10s 是算 byte，中文會對不齊）
static int display_width(const char *s)
{
    const unsigned char *p = (const unsigned char *)s;
    int w = 0;
    while (*p) {
        uint32_t cp = *p;
        int len = 1;
        if (*p >= 0xF0)      { cp = *p & 0x07; len = 4; }
        else if (*p >= 0xE0) { cp = *p & 0x0F; len = 3; }
        else if (*p >= 0xC0) { cp = *p & 0x1F; len = 2; }
        for (int i = 1; i < len; i++) {
            if ((p[i] & 0xC0) != 0x80) {   // 不完整的 UTF-8 序列（含字串結尾）
                len = i;
                break;
            }
            cp = (cp << 6) | (p[i] & 0x3F);
        }
        w += is_wide_char(cp) ? 2 : 1;
        p += len;
    }
    return w;
}

// 依顯示寬度補空白印出一欄
static void print_col(const char *s, int width, bool right_align)
{
    int pad = width - display_width(s);
    if (pad < 0) {
        pad = 0;
    }
    if (right_align) {
        printf("%*s%s", pad, "", s);
    } else {
        printf("%s%*s", s, pad, "");
    }
}

static void print_rule(char c)
{
    for (int i = 0; i < 88; i++) {
        putchar(c);
    }
    putchar('\n');
}

static const char *status_tag(status_t st)
{
    switch (st) {
    case ST_PASS: return "[通過]";
    case ST_FAIL: return "[失敗]";
    default:      return "[手動]";
    }
}

static const char *status_word(status_t st)
{
    switch (st) {
    case ST_PASS: return "通過";
    case ST_FAIL: return "失敗";
    default:      return "手動";
    }
}

/* ========================================================================== */
/*  I2C 讀寫                                                                    */
/* ========================================================================== */
static esp_err_t reg_write(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t val)
{
    if (dev == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    uint8_t buf[2] = { reg, val };
    return i2c_master_transmit(dev, buf, sizeof(buf), I2C_TIMEOUT_MS);
}

// 先寫暫存器位址，再以 repeated start 連續讀 len 個 byte（兩顆晶片都支援位址自動遞增）
static esp_err_t reg_read(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t *data, size_t len)
{
    if (dev == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    return i2c_master_transmit_receive(dev, &reg, 1, data, len, I2C_TIMEOUT_MS);
}

static esp_err_t add_i2c_device(uint16_t addr, i2c_master_dev_handle_t *out)
{
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr,
        .scl_speed_hz = I2C_FREQ_HZ,
    };
    return i2c_master_bus_add_device(s_bus, &dev_cfg, out);
}

/* ========================================================================== */
/*  GPIO 中斷計數                                                               */
/* ========================================================================== */
// 共用 ISR：arg 指向要累加的計數器
static void IRAM_ATTR gpio_count_isr(void *arg)
{
    volatile uint32_t *counter = (volatile uint32_t *)arg;
    (*counter)++;
}

/* ========================================================================== */
/*  測試 1：I2C 掃描                                                            */
/* ========================================================================== */
static const char *addr_label(uint8_t addr)
{
    switch (addr) {
    case MPR121_ADDR: return "(MPR121)";
    case MPU_ADDR:    return "(IMU)";
    case 0x5B: case 0x5C: case 0x5D: return "(MPR121?位址不對)";
    case 0x69:        return "(IMU?位址不對)";
    case 0x0C:        return "(AK8963 磁力計)";
    default:          return "(未知)";
    }
}

// I2C 線電位（0.9.8 起）：建立匯流排前，分別開內部下拉、內部上拉讀 SDA、SCL，找哪一條斷了。
// 兩個模組板上都有上拉電阻（接模組的 VCC）：
//   開下拉還是高 → 模組有電、這條線從 XIAO 到模組是通的
//   開上拉還是低 → 有東西把線拉住：短路到 GND，或模組沒電（晶片的保護二極體把線拉到 0 V）
static int s_line_pd[2], s_line_pu[2];   // [0] SDA、[1] SCL
static const char *const k_line_name[2] = { "SDA(D4)", "SCL(D5)" };

static void i2c_line_probe(void)
{
    const gpio_num_t pins[2] = { PIN_I2C_SDA, PIN_I2C_SCL };
    for (int i = 0; i < 2; i++) {
        gpio_config_t c = {
            .pin_bit_mask = 1ULL << pins[i],
            .mode = GPIO_MODE_INPUT,
            .pull_up_en = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_ENABLE,
            .intr_type = GPIO_INTR_DISABLE,
        };
        gpio_config(&c);
        esp_rom_delay_us(2000);
        s_line_pd[i] = gpio_get_level(pins[i]);
        c.pull_up_en = GPIO_PULLUP_ENABLE;
        c.pull_down_en = GPIO_PULLDOWN_DISABLE;
        gpio_config(&c);
        esp_rom_delay_us(2000);
        s_line_pu[i] = gpio_get_level(pins[i]);
        gpio_reset_pin(pins[i]);
    }
}

// I2C 卡住的解法（0.9.8 起）：ESP32 在讀感測器讀到一半時重開機（燒錄、按 Reset、USB 重設），感測器還在等
// 下一個時脈，會一直把 SDA 拉低；感測器一直有電，重開機也解不開。SDA 低、SCL 高時自己送時脈（最多 16 個），
// 等感測器放開 SDA，再送 STOP。回傳送了幾個時脈（0 = 不用解；-1 = 解不開，SDA 真的碰到 GND）
static int i2c_bus_recover(void)
{
    if (s_line_pu[0] || !s_line_pu[1]) {
        return 0;
    }
    gpio_config_t sda = {
        .pin_bit_mask = 1ULL << PIN_I2C_SDA,
        .mode = GPIO_MODE_INPUT_OUTPUT_OD,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config_t scl = sda;
    scl.pin_bit_mask = 1ULL << PIN_I2C_SCL;
    gpio_set_level(PIN_I2C_SDA, 1);
    gpio_set_level(PIN_I2C_SCL, 1);
    gpio_config(&sda);
    gpio_config(&scl);
    int clocks = 0;
    while (clocks < 16 && !gpio_get_level(PIN_I2C_SDA)) {
        gpio_set_level(PIN_I2C_SCL, 0);
        esp_rom_delay_us(10);
        gpio_set_level(PIN_I2C_SCL, 1);
        esp_rom_delay_us(10);
        clocks++;
    }
    bool freed = gpio_get_level(PIN_I2C_SDA);
    if (freed) {   // STOP：SCL 高時 SDA 由低變高
        gpio_set_level(PIN_I2C_SCL, 0);
        esp_rom_delay_us(10);
        gpio_set_level(PIN_I2C_SDA, 0);
        esp_rom_delay_us(10);
        gpio_set_level(PIN_I2C_SCL, 1);
        esp_rom_delay_us(10);
        gpio_set_level(PIN_I2C_SDA, 1);
        esp_rom_delay_us(10);
    }
    gpio_reset_pin(PIN_I2C_SDA);
    gpio_reset_pin(PIN_I2C_SCL);
    return freed ? clocks : -1;
}

// 依線電位猜哪裡斷了（I2C 掃描失敗時加在提示裡）
static void i2c_line_hints(test_item_t *it)
{
    hint_add(it, "  I2C 線電位：SDA 開下拉 %s、開上拉 %s；SCL 開下拉 %s、開上拉 %s（正常 = 四個都是高）",
             s_line_pd[0] ? "高" : "低", s_line_pu[0] ? "高" : "低", s_line_pd[1] ? "高" : "低",
             s_line_pu[1] ? "高" : "低");
    bool held[2] = { !s_line_pu[0], !s_line_pu[1] };
    bool open[2] = { s_line_pu[0] && !s_line_pd[0], s_line_pu[1] && !s_line_pd[1] };
    if (held[0] && held[1]) {
        hint_add(it, "  → SDA、SCL 都被拉在低電位：最可能是模組的 3V3（VCC）斷了（沒電的晶片會把線拉低），"
                     "其次是兩條線都碰到 GND");
    } else if (held[0] || held[1]) {
        int i = held[0] ? 0 : 1;
        hint_add(it, "  → %s 被拉在低電位：這條線碰到 GND（短路、焊錫橋接），或某個模組沒電", k_line_name[i]);
    }
    if (open[0] && open[1]) {
        hint_add(it, "  → SDA、SCL 都看不到模組的上拉電阻：最可能是模組的 3V3（VCC）斷了，"
                     "或 SDA、SCL 兩條都從 XIAO 斷開");
    } else if (open[0] || open[1]) {
        int i = open[0] ? 0 : 1;
        hint_add(it, "  → %s 看不到模組的上拉電阻（另一條正常）：%s 這條線從 XIAO 到模組斷了", k_line_name[i],
                 k_line_name[i]);
    }
    if (!held[0] && !held[1] && !open[0] && !open[1]) {
        hint_add(it, "  → 線電位正常（3V3、SDA、SCL 應該都有接通）：檢查模組的 GND");
    }
}

static void test_i2c_scan(void)
{
    test_item_t *it = &s_items[IT_SCAN];
    i2c_line_probe();
    int pd0[2] = { s_line_pd[0], s_line_pd[1] }, pu0[2] = { s_line_pu[0], s_line_pu[1] };
    int rec = i2c_bus_recover();
    if (rec != 0) {
        i2c_line_probe();   // 解完再量一次
        printf("[I2C] 開機時 SDA 被拉在低電位（SDA 下拉%s／上拉%s、SCL 下拉%s／上拉%s）",
               pd0[0] ? "高" : "低", pu0[0] ? "高" : "低", pd0[1] ? "高" : "低", pu0[1] ? "高" : "低");
        if (rec > 0) {
            printf("：送 %d 個時脈後感測器放開了 → 是 I2C 卡住（重開機時剛好在讀感測器），已自動解開，不是線斷\n", rec);
        } else {
            printf("：送 16 個時脈還是低 → 不是卡住，SDA 碰到 GND（短路、焊錫橋接、潮濕）\n");
        }
    }

    // 建立 I2C 主機匯流排（新版驅動）
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = -1,                         // 自動挑選 I2C 控制器
        .sda_io_num = PIN_I2C_SDA,
        .scl_io_num = PIN_I2C_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,                 // 濾掉 7 個時脈以內的毛刺
        .flags.enable_internal_pullup = true,   // 開內部上拉；模組板上通常也有 10k 上拉
    };
    esp_err_t err = i2c_new_master_bus(&bus_cfg, &s_bus);
    if (err != ESP_OK) {
        s_bus = NULL;
        item_set(it, ST_FAIL, "I2C 驅動初始化失敗（%s）", esp_err_to_name(err));
        hint_add(it, "→ 這是軟體／腳位設定問題，確認 GPIO22、GPIO23 沒有被其他程式占用");
        return;
    }

    // 掃描時關掉 i2c.master 的 log，避免沒裝置的位址印出一堆 NACK／逾時訊息
    esp_log_level_t old_level = esp_log_level_get("i2c.master");
    esp_log_level_set("i2c.master", ESP_LOG_NONE);

    int found_cnt = 0;
    int timeout_cnt = 0;
    for (int addr = I2C_SCAN_FIRST; addr <= I2C_SCAN_LAST; addr++) {
        err = i2c_master_probe(s_bus, (uint16_t)addr, I2C_PROBE_TIMEOUT_MS);
        if (err == ESP_OK) {
            s_found[addr] = true;
            found_cnt++;
        } else if (err == ESP_ERR_TIMEOUT) {
            timeout_cnt++;       // 逾時通常代表 SDA/SCL 被拉住或沒有上拉
        }
    }

    esp_log_level_set("i2c.master", old_level);  // 掃完恢復原本的 log 等級

    // 組出「找到的位址」清單（最多列 8 個）
    char list[256] = "";
    int listed = 0;
    for (int addr = I2C_SCAN_FIRST; addr <= I2C_SCAN_LAST; addr++) {
        if (!s_found[addr]) {
            continue;
        }
        if (listed < 8) {
            size_t used = strlen(list);
            snprintf(list + used, sizeof(list) - used, "%s0x%02X%s",
                     listed ? " " : "", addr, addr_label((uint8_t)addr));
        }
        listed++;
    }
    if (listed > 8) {
        size_t used = strlen(list);
        snprintf(list + used, sizeof(list) - used, " …共 %d 個", listed);
    }

    bool mpr = s_found[MPR121_ADDR];
    bool imu = s_found[MPU_ADDR];

    if (found_cnt == 0) {
        item_set(it, ST_FAIL, "沒有找到任何裝置%s", timeout_cnt ? "（而且有逾時）" : "");
    } else {
        item_set(it, (mpr && imu) ? ST_PASS : ST_FAIL, "找到：%s", list);
    }
    if (timeout_cnt > 0) {
        size_t used = strlen(it->detail);
        snprintf(it->detail + used, sizeof(it->detail) - used, "，逾時 %d 次", timeout_cnt);
    }

    // ---- 失敗提示 ----
    if (found_cnt == 0) {
        hint_add(it, "→ 匯流排上完全沒有回應，請檢查：");
        hint_add(it, "  · XIAO D4(GPIO22) ↔ 兩個模組的 SDA");
        hint_add(it, "  · XIAO D5(GPIO23) ↔ 兩個模組的 SCL（SDA、SCL 有沒有接反）");
        hint_add(it, "  · XIAO 3V3 ↔ 兩個模組的 VCC，XIAO GND ↔ 兩個模組的 GND");
        i2c_line_hints(it);
    }
    if (timeout_cnt > 0) {
        hint_add(it, "%s有 %d 次逾時：SDA 或 SCL 可能短路到 GND，或兩條線互相短路",
                 found_cnt == 0 ? "  · " : "→ ", timeout_cnt);
    }
    if (found_cnt > 8) {
        hint_add(it, "→ 幾乎每個位址都有回應：SDA 可能被拉到 GND（短路），檢查 SDA 線");
    }
    if (found_cnt > 0 && !mpr) {
        hint_add(it, "→ MPR121 (0x5A) 沒找到：檢查 MPR121 的 VCC、GND、SDA、SCL 四條線");
        if (s_found[0x5B]) hint_add(it, "  · 0x5B 有裝置：MPR121 的 ADD 腳接到 3V3 了，應該接 GND");
        if (s_found[0x5C]) hint_add(it, "  · 0x5C 有裝置：MPR121 的 ADD 腳接到 SDA 了，應該接 GND");
        if (s_found[0x5D]) hint_add(it, "  · 0x5D 有裝置：MPR121 的 ADD 腳接到 SCL 了，應該接 GND");
    }
    if (found_cnt > 0 && !imu) {
        hint_add(it, "→ IMU (0x68) 沒找到：檢查 IMU 的 VCC、GND、SDA、SCL 四條線");
        hint_add(it, "  · NCS 要接 3V3（NCS 接地或空接，晶片可能進入 SPI 模式）");
        if (s_found[0x69]) hint_add(it, "  · 0x69 有裝置：IMU 的 AD0 腳沒接 GND（現在是高電位）");
    }

    // 只替有找到的裝置建立 handle；沒找到的後續測試直接標失敗，不去碰它
    if (mpr && add_i2c_device(MPR121_ADDR, &s_mpr_dev) != ESP_OK) {
        s_mpr_dev = NULL;
    }
    if (imu && add_i2c_device(MPU_ADDR, &s_imu_dev) != ESP_OK) {
        s_imu_dev = NULL;
    }
}

/* ========================================================================== */
/*  測試 2：MPR121 重置與設定                                                   */
/* ========================================================================== */
typedef struct {
    uint8_t reg;
    uint8_t val;
} reg_val_t;

// 停止模式下寫入的設定（寫完會逐一讀回比對）
static const reg_val_t k_mpr121_cfg[] = {
    // 電極 0、1 的觸碰／放開門檻
    { MPR121_REG_TOUCH_TH(0),   MPR121_TOUCH_TH },
    { MPR121_REG_RELEASE_TH(0), MPR121_RELEASE_TH },
    { MPR121_REG_TOUCH_TH(1),   MPR121_TOUCH_TH },
    { MPR121_REG_RELEASE_TH(1), MPR121_RELEASE_TH },
    // 基準線追蹤濾波器（NXP 應用筆記的常用值）：重置後這些都是 0，
    // 設定後基準線才會慢慢跟上環境變化（溫度、濕度造成的漂移）
    { MPR121_REG_MHDR, 0x01 }, { MPR121_REG_NHDR, 0x01 },
    { MPR121_REG_NCLR, 0x0E }, { MPR121_REG_FDLR, 0x00 },
    { MPR121_REG_MHDF, 0x01 }, { MPR121_REG_NHDF, 0x05 },
    { MPR121_REG_NCLF, 0x01 }, { MPR121_REG_FDLF, 0x00 },
    { MPR121_REG_NHDT, 0x00 }, { MPR121_REG_NCLT, 0x00 },
    { MPR121_REG_FDLT, 0x00 },
    // 充電時間 0.5 µs → 1 µs（取樣間隔維持 16 ms）。0x5C（全域充電電流 16 µA）維持重置預設值
    { MPR121_REG_CONFIG2, MPR121_CONFIG2_RUN },
    // 電極0 自己用 26 µA（0.9.5）：讀值放大約 1.5 倍、空杯到滿杯差距更大，水位變化更細。
    // 不要超過約 28：空杯讀值要留在 800 以下（MPR121 充電電壓要比 VDD 低 0.7 V 才是直線），
    // 玻璃杯放的位置不同，空杯讀值會再高 10% 左右。電極1（杯底 RL）維持 16 µA
    { MPR121_REG_CDC0, CUP_LEVEL_E0_CDC_UA },
};

static bool mpr121_read_filtered(uint16_t *e0, uint16_t *e1)
{
    uint8_t d[4];
    if (reg_read(s_mpr_dev, MPR121_REG_FILT_DATA, d, sizeof(d)) != ESP_OK) {
        return false;
    }
    *e0 = (uint16_t)(((d[1] & 0x03) << 8) | d[0]);   // 10 位元：高位元組只取低 2 bit
    *e1 = (uint16_t)(((d[3] & 0x03) << 8) | d[2]);
    return true;
}

// 讀觸碰狀態（0x00、0x01），讀取同時會清除 MPR121 的 IRQ
static bool mpr121_read_touch(uint8_t st[2])
{
    return reg_read(s_mpr_dev, MPR121_REG_TOUCH_STATUS, st, 2) == ESP_OK;
}

static void test_mpr121(void)
{
    test_item_t *it = &s_items[IT_MPR];
    const char *wire_hint = "→ 檢查 MPR121 的 SDA ↔ D4、SCL ↔ D5 是否接觸不良，VCC ↔ 3V3、GND ↔ GND 是否穩固";

    if (s_mpr_dev == NULL) {
        item_set(it, ST_FAIL, "I2C 掃描沒找到 MPR121，無法測試");
        hint_add(it, "→ 先依第 1 項的提示修好 MPR121 的接線（VCC、GND、SDA、SCL、ADD→GND）");
        return;
    }

    // (1) 軟體重置：0x80 寫 0x63，所有暫存器回到預設值
    if (reg_write(s_mpr_dev, MPR121_REG_SOFTRESET, 0x63) != ESP_OK) {
        item_set(it, ST_FAIL, "軟體重置寫入失敗");
        hint_add(it, "%s", wire_hint);
        return;
    }
    vTaskDelay(pdMS_TO_TICKS(10));

    // (2) 重置後 0x5D 應為 0x24，用來確認真的是 MPR121 且重置成功
    uint8_t cfg2 = 0;
    if (reg_read(s_mpr_dev, MPR121_REG_CONFIG2, &cfg2, 1) != ESP_OK) {
        item_set(it, ST_FAIL, "重置後讀取 0x5D 失敗");
        hint_add(it, "%s", wire_hint);
        return;
    }
    if (cfg2 != MPR121_CONFIG2_RESET) {
        item_set(it, ST_FAIL, "重置後 0x5D = 0x%02X（應為 0x24）", cfg2);
        hint_add(it, "→ 0x5A 上的裝置可能不是 MPR121，或 SDA/SCL 訊號不良（線太長、接觸不良）");
        hint_add(it, "%s", wire_hint);
        return;
    }

    // (3) 改設定前先進入停止模式：ECR(0x5E) = 0
    esp_err_t err = reg_write(s_mpr_dev, MPR121_REG_ECR, MPR121_ECR_STOP);

    // (4) 寫入門檻與濾波設定
    for (size_t i = 0; i < sizeof(k_mpr121_cfg) / sizeof(k_mpr121_cfg[0]) && err == ESP_OK; i++) {
        err = reg_write(s_mpr_dev, k_mpr121_cfg[i].reg, k_mpr121_cfg[i].val);
    }

    // (5) 啟用電極 0、1：ECR = 0x82，開始量測
    if (err == ESP_OK) {
        err = reg_write(s_mpr_dev, MPR121_REG_ECR, MPR121_ECR_RUN_E0_E1);
    }
    if (err != ESP_OK) {
        item_set(it, ST_FAIL, "0x5D=0x24 正確，但寫入設定時失敗（%s）", esp_err_to_name(err));
        hint_add(it, "%s", wire_hint);
        return;
    }

    // (6) 讀回比對，確認每個暫存器都真的寫進去了
    for (size_t i = 0; i < sizeof(k_mpr121_cfg) / sizeof(k_mpr121_cfg[0]); i++) {
        uint8_t v = 0;
        if (reg_read(s_mpr_dev, k_mpr121_cfg[i].reg, &v, 1) != ESP_OK || v != k_mpr121_cfg[i].val) {
            item_set(it, ST_FAIL, "暫存器 0x%02X 讀回 0x%02X，寫入的是 0x%02X",
                     k_mpr121_cfg[i].reg, v, k_mpr121_cfg[i].val);
            hint_add(it, "%s", wire_hint);
            return;
        }
    }
    uint8_t ecr = 0;
    if (reg_read(s_mpr_dev, MPR121_REG_ECR, &ecr, 1) != ESP_OK || ecr != MPR121_ECR_RUN_E0_E1) {
        item_set(it, ST_FAIL, "ECR(0x5E) 讀回 0x%02X（應為 0x82）", ecr);
        hint_add(it, "%s", wire_hint);
        return;
    }

    // (7) 等幾個取樣週期（16 ms/次），讀一次電極值並清掉開機時可能掛著的 IRQ
    vTaskDelay(pdMS_TO_TICKS(200));
    uint16_t e0 = 0, e1 = 0;
    uint8_t st[2];
    bool ok = mpr121_read_filtered(&e0, &e1);
    ok = mpr121_read_touch(st) && ok;
    if (!ok) {
        item_set(it, ST_FAIL, "設定完成，但讀取電極資料失敗");
        hint_add(it, "%s", wire_hint);
        return;
    }

    s_mpr_ready = true;
    item_set(it, ST_PASS, "0x5D=0x24→0x%02X（充電 1 µs），門檻 %d/%d，ECR=0x82；電極0=%u 電極1=%u",
             MPR121_CONFIG2_RUN, MPR121_TOUCH_TH, MPR121_RELEASE_TH, e0, e1);
}

/* ========================================================================== */
/*  測試 3、4：IMU 識別、設定、靜止加速度                                       */
/* ========================================================================== */
// 初始化設定（重置、喚醒之後寫入，寫完讀回比對）
static const reg_val_t k_imu_cfg[] = {
    { MPU_REG_PWR_MGMT_2,   0x00 }, // 加速度、陀螺儀各軸全部啟用
    { MPU_REG_CONFIG,       0x03 }, // DLPF_CFG=3：陀螺儀頻寬 41 Hz，內部取樣 1 kHz
    { MPU_REG_SMPLRT_DIV,   9    }, // 取樣率 = 1000 / (1 + 9) = 100 Hz
    { MPU_REG_GYRO_CONFIG,  0x00 }, // ±250 度/秒，FCHOICE_B=00（使用 DLPF）
    { MPU_REG_ACCEL_CONFIG, 0x00 }, // ±2g
    { MPU_REG_INT_PIN_CFG,  0x00 }, // INT：高電位有效、推挽、50 µs 脈衝（不閂鎖）
    { MPU_REG_INT_ENABLE,   0x00 }, // 先關閉中斷，INT 測試時才打開
};

static bool imu_read_accel(float *ax, float *ay, float *az)
{
    uint8_t d[6];
    if (reg_read(s_imu_dev, MPU_REG_ACCEL_XOUT_H, d, sizeof(d)) != ESP_OK) {
        return false;
    }
    int16_t x = (int16_t)((d[0] << 8) | d[1]);   // 高位元組在前
    int16_t y = (int16_t)((d[2] << 8) | d[3]);
    int16_t z = (int16_t)((d[4] << 8) | d[5]);
    *ax = x / MPU_ACC_LSB_PER_G;
    *ay = y / MPU_ACC_LSB_PER_G;
    *az = z / MPU_ACC_LSB_PER_G;
    return true;
}

// 傾斜角：加速度向量和 Z 軸的夾角（平放 ≈ 0 度、立起來 ≈ 90 度、倒過來 ≈ 180 度）
static float tilt_deg(float ax, float ay, float az)
{
    float total = sqrtf(ax * ax + ay * ay + az * az);
    if (total < 0.01f) {
        return 0.0f;
    }
    float c = az / total;
    if (c > 1.0f) c = 1.0f;
    if (c < -1.0f) c = -1.0f;
    return acosf(c) * RAD_TO_DEG;
}

static void test_imu_id(void)
{
    test_item_t *it = &s_items[IT_IMU_ID];
    const char *wire_hint = "→ 檢查 IMU 的 SDA ↔ D4、SCL ↔ D5 是否接觸不良，VCC ↔ 3V3、GND ↔ GND 是否穩固";

    if (s_imu_dev == NULL) {
        item_set(it, ST_FAIL, "I2C 掃描沒找到 IMU，無法測試");
        hint_add(it, "→ 先依第 1 項的提示修好 IMU 的接線（VCC、GND、SDA、SCL、AD0→GND、NCS→3V3）");
        return;
    }

    // (1) 讀 WHO_AM_I（0x75）判斷晶片型號
    uint8_t who = 0;
    if (reg_read(s_imu_dev, MPU_REG_WHO_AM_I, &who, 1) != ESP_OK) {
        item_set(it, ST_FAIL, "讀取 WHO_AM_I 失敗");
        hint_add(it, "%s", wire_hint);
        return;
    }
    if (who == 0x00 || who == 0xFF) {
        item_set(it, ST_FAIL, "WHO_AM_I = 0x%02X（異常值）", who);
        hint_add(it, "→ 讀到全 0 或全 1 通常是晶片沒正常供電或 SDA 接觸不良");
        hint_add(it, "%s", wire_hint);
        return;
    }
    const char *chip = (who == MPU_WHOAMI_9250) ? "MPU-9250" :
                       (who == MPU_WHOAMI_6500) ? "MPU-6500" : "相容晶片";

    // (2) 重置：PWR_MGMT_1 寫 0x80（H_RESET），所有暫存器回到預設，晶片進入睡眠
    //     部分相容晶片在重置的瞬間不回 ACK，所以這一步的錯誤先忽略，後面喚醒時再確認
    (void)reg_write(s_imu_dev, MPU_REG_PWR_MGMT_1, 0x80);
    vTaskDelay(pdMS_TO_TICKS(100));

    // (3) 喚醒：PWR_MGMT_1 = 0x01（清除 SLEEP，時脈自動選 PLL）
    esp_err_t err = reg_write(s_imu_dev, MPU_REG_PWR_MGMT_1, 0x01);
    vTaskDelay(pdMS_TO_TICKS(50));

    // (4) 量程、低通濾波、取樣率、INT 腳設定
    for (size_t i = 0; i < sizeof(k_imu_cfg) / sizeof(k_imu_cfg[0]) && err == ESP_OK; i++) {
        err = reg_write(s_imu_dev, k_imu_cfg[i].reg, k_imu_cfg[i].val);
    }
    // 加速度低通濾波：A_DLPF_CFG=3（頻寬約 45 Hz）。MPU-6050 等舊相容晶片沒有這個暫存器，不讀回比對
    if (err == ESP_OK) {
        err = reg_write(s_imu_dev, MPU_REG_ACCEL_CONFIG2, 0x03);
    }
    if (err != ESP_OK) {
        item_set(it, ST_FAIL, "WHO_AM_I=0x%02X（%s），但寫入設定失敗（%s）",
                 who, chip, esp_err_to_name(err));
        hint_add(it, "%s", wire_hint);
        return;
    }

    // (5) 讀回比對
    uint8_t pwr1 = 0;
    if (reg_read(s_imu_dev, MPU_REG_PWR_MGMT_1, &pwr1, 1) != ESP_OK || pwr1 != 0x01) {
        item_set(it, ST_FAIL, "PWR_MGMT_1 讀回 0x%02X（應為 0x01），晶片沒有喚醒", pwr1);
        hint_add(it, "→ 檢查 IMU 的 VCC 供電是否穩定（3.3V），GND 是否接好");
        return;
    }
    for (size_t i = 0; i < sizeof(k_imu_cfg) / sizeof(k_imu_cfg[0]); i++) {
        uint8_t v = 0;
        if (reg_read(s_imu_dev, k_imu_cfg[i].reg, &v, 1) != ESP_OK || v != k_imu_cfg[i].val) {
            item_set(it, ST_FAIL, "暫存器 0x%02X 讀回 0x%02X，寫入的是 0x%02X",
                     k_imu_cfg[i].reg, v, k_imu_cfg[i].val);
            hint_add(it, "%s", wire_hint);
            return;
        }
    }

    s_imu_ready = true;
    item_set(it, ST_PASS, "WHO_AM_I=0x%02X → %s；±2g、±250 度/秒、100 Hz", who, chip);
}

static void test_imu_accel(void)
{
    test_item_t *it = &s_items[IT_IMU_ACC];

    if (!s_imu_ready) {
        item_set(it, ST_FAIL, "IMU 未就緒，無法測試");
        hint_add(it, "→ 先修好第 3 項");
        return;
    }

    // 等低通濾波穩定後，取 10 筆平均，減少雜訊
    vTaskDelay(pdMS_TO_TICKS(100));
    float sx = 0, sy = 0, sz = 0;
    const int n = 10;
    for (int i = 0; i < n; i++) {
        float ax, ay, az;
        if (!imu_read_accel(&ax, &ay, &az)) {
            item_set(it, ST_FAIL, "讀取加速度失敗");
            hint_add(it, "→ 檢查 IMU 的 SDA ↔ D4、SCL ↔ D5 是否接觸不良");
            return;
        }
        sx += ax; sy += ay; sz += az;
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    sx /= n; sy /= n; sz /= n;
    float total = sqrtf(sx * sx + sy * sy + sz * sz);
    bool pass = total >= ACC_TOTAL_MIN_G && total <= ACC_TOTAL_MAX_G;

    item_set(it, pass ? ST_PASS : ST_FAIL,
             "合計 %.3f g（X=%+.2f Y=%+.2f Z=%+.2f），傾斜 %.1f 度",
             total, sx, sy, sz, tilt_deg(sx, sy, sz));

    if (!pass) {
        if (total < 0.1f) {
            hint_add(it, "→ 加速度幾乎是 0：感測器可能還在睡眠或損壞，檢查 IMU 的 VCC（3.3V）與 GND");
        } else {
            hint_add(it, "→ 應在 %.2f～%.2f g：測試時板子要放著不動", ACC_TOTAL_MIN_G, ACC_TOTAL_MAX_G);
            hint_add(it, "→ 板子確實靜止仍超出範圍：檢查 IMU 的 VCC/GND 供電是否穩定，也可能是相容晶片靈敏度不同");
        }
    }
}

/* ========================================================================== */
/*  測試 5：IMU INT（D1）資料就緒中斷                                           */
/* ========================================================================== */
static void test_imu_int(void)
{
    test_item_t *it = &s_items[IT_IMU_INT];

    if (!s_imu_ready) {
        item_set(it, ST_FAIL, "IMU 未就緒，無法測試");
        hint_add(it, "→ 先修好第 3 項");
        return;
    }

    // D1 設成輸入、偵測上升緣。開內部下拉：線沒接時固定在低電位，不會浮接亂跳造成誤判
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << PIN_IMU_INT,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
        .intr_type = GPIO_INTR_POSEDGE,
    };
    esp_err_t err = gpio_config(&io);
    if (err == ESP_OK) {
        err = gpio_isr_handler_add(PIN_IMU_INT, gpio_count_isr, (void *)&s_imu_int_count);
    }
    if (err != ESP_OK) {
        item_set(it, ST_FAIL, "D1 GPIO 中斷設定失敗（%s）", esp_err_to_name(err));
        return;
    }

    // 開啟 IMU 的資料就緒中斷：INT_PIN_CFG=0x00（高電位有效、推挽、50 µs 脈衝），INT_ENABLE=0x01
    err = reg_write(s_imu_dev, MPU_REG_INT_PIN_CFG, 0x00);
    if (err == ESP_OK) {
        err = reg_write(s_imu_dev, MPU_REG_INT_ENABLE, 0x01);
    }

    uint32_t count = 0;
    if (err == ESP_OK) {
        s_imu_int_count = 0;
        vTaskDelay(pdMS_TO_TICKS(1000));   // 數 1 秒
        count = s_imu_int_count;
    }

    // 測完關掉：IMU 端關中斷、ESP32 端移除 ISR
    (void)reg_write(s_imu_dev, MPU_REG_INT_ENABLE, 0x00);
    gpio_intr_disable(PIN_IMU_INT);
    gpio_isr_handler_remove(PIN_IMU_INT);

    if (err != ESP_OK) {
        item_set(it, ST_FAIL, "寫入 IMU 中斷設定失敗（%s）", esp_err_to_name(err));
        hint_add(it, "→ 檢查 IMU 的 SDA ↔ D4、SCL ↔ D5 是否接觸不良");
        return;
    }

    bool pass = count >= IMU_INT_MIN && count <= IMU_INT_MAX;
    item_set(it, pass ? ST_PASS : ST_FAIL, "1 秒收到 %" PRIu32 " 次上升緣（設定 100 Hz，%d～%d 算通過）",
             count, IMU_INT_MIN, IMU_INT_MAX);

    if (count < IMU_INT_MIN) {
        // 診斷（0.9.1）：分辨是 IMU 沒產生資料、INT 腳沒出訊號，還是 D1 收不到
        static const uint8_t k_regs[] = { MPU_REG_PWR_MGMT_1, MPU_REG_PWR_MGMT_2, MPU_REG_SMPLRT_DIV, MPU_REG_CONFIG,
                                          MPU_REG_INT_PIN_CFG, MPU_REG_INT_ENABLE, MPU_REG_LP_ACCEL_ODR,
                                          MPU_REG_MOT_DETECT_CTRL };
        char regs[96];
        size_t rl = 0;
        for (size_t i = 0; i < sizeof(k_regs) && rl < sizeof(regs); i++) {
            uint8_t v = 0xEE;
            (void)reg_read(s_imu_dev, k_regs[i], &v, 1);
            rl += (size_t)snprintf(regs + rl, sizeof(regs) - rl, " %02X=%02X", k_regs[i], v);
        }
        hint_add(it, "  診斷 暫存器:%s", regs);
        // 開資料就緒中斷 200 ms：用 I2C 讀 INT_STATUS 看 IMU 有沒有產生資料，同時看 D1 的電位
        (void)reg_write(s_imu_dev, MPU_REG_INT_PIN_CFG, 0x20);   // 閂鎖：INT 拉高直到讀 INT_STATUS，比較好量
        (void)reg_write(s_imu_dev, MPU_REG_INT_ENABLE, 0x01);
        int rdy = 0, d1_high = 0, d1_high_before = 0;
        for (int i = 0; i < 50; i++) {
            vTaskDelay(pdMS_TO_TICKS(4));
            d1_high_before += gpio_get_level(PIN_IMU_INT);
            uint8_t st = 0;
            if (reg_read(s_imu_dev, MPU_REG_INT_STATUS, &st, 1) == ESP_OK && (st & 0x01)) {
                rdy++;
            }
            d1_high += gpio_get_level(PIN_IMU_INT);
        }
        (void)reg_write(s_imu_dev, MPU_REG_INT_ENABLE, 0x00);
        (void)reg_write(s_imu_dev, MPU_REG_INT_PIN_CFG, 0x00);
        hint_add(it, "  診斷 200 ms：IMU 資料就緒 %d 次、讀狀態前 D1 高 %d/50、讀狀態後 D1 高 %d/50",
                 rdy, d1_high_before, d1_high);
    }
    if (count == 0) {
        hint_add(it, "→ 完全沒收到脈衝：檢查 IMU 的 INT ↔ XIAO D1(GPIO1) 這條線");
        hint_add(it, "  · 有沒有接、有沒有插到隔壁的 D0 或 D2");
    } else if (count < IMU_INT_MIN) {
        hint_add(it, "→ 脈衝太少：IMU 的 INT ↔ XIAO D1(GPIO1) 可能接觸不良（時有時無）");
    } else if (count > IMU_INT_MAX) {
        hint_add(it, "→ 脈衝太多：D1 可能受到干擾，或 INT 線碰到其他訊號線（例如 SDA/SCL）");
        hint_add(it, "  · 檢查 IMU 的 INT ↔ XIAO D1(GPIO1) 這條線");
    }
}

/* ========================================================================== */
/*  測試 6：電池電壓（D0 / ADC1 通道 0）                                        */
/* ========================================================================== */
static esp_err_t battery_init(void)
{
    adc_oneshot_unit_init_cfg_t unit_cfg = {
        .unit_id = BAT_ADC_UNIT,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    esp_err_t err = adc_oneshot_new_unit(&unit_cfg, &s_adc);
    if (err != ESP_OK) {
        s_adc = NULL;
        return err;
    }

    adc_oneshot_chan_cfg_t chan_cfg = {
        .atten = BAT_ADC_ATTEN,
        .bitwidth = ADC_BITWIDTH_DEFAULT,   // C6 為 12 位元
    };
    err = adc_oneshot_config_channel(s_adc, BAT_ADC_CHAN, &chan_cfg);
    if (err != ESP_OK) {
        adc_oneshot_del_unit(s_adc);
        s_adc = NULL;
        return err;
    }

    // ADC 校正：用 eFuse 裡出廠量測的參數把原始值換成 mV。ESP32-C6 支援 curve fitting
#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    adc_cali_curve_fitting_config_t cali_cfg = {
        .unit_id = BAT_ADC_UNIT,
        .chan = BAT_ADC_CHAN,
        .atten = BAT_ADC_ATTEN,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    if (adc_cali_create_scheme_curve_fitting(&cali_cfg, &s_adc_cali) == ESP_OK) {
        s_adc_cali_name = "curve fitting 校正";
    } else {
        s_adc_cali = NULL;
    }
#endif
#if ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
    if (s_adc_cali == NULL) {
        adc_cali_line_fitting_config_t cali_cfg = {
            .unit_id = BAT_ADC_UNIT,
            .atten = BAT_ADC_ATTEN,
            .bitwidth = ADC_BITWIDTH_DEFAULT,
        };
        if (adc_cali_create_scheme_line_fitting(&cali_cfg, &s_adc_cali) == ESP_OK) {
            s_adc_cali_name = "line fitting 校正";
        } else {
            s_adc_cali = NULL;
        }
    }
#endif
    return ESP_OK;
}

// 讀 32 次（每次換成 mV）取平均，回傳 D0 腳電壓與換算後的電池電壓
static bool battery_read(int *pin_mv, int *bat_mv)
{
    if (s_adc == NULL) {
        return false;
    }
    int32_t sum = 0;
    for (int i = 0; i < BAT_SAMPLES; i++) {
        int raw = 0, mv = 0;
        if (adc_oneshot_read(s_adc, BAT_ADC_CHAN, &raw) != ESP_OK) {
            return false;
        }
        if (s_adc_cali != NULL) {
            if (adc_cali_raw_to_voltage(s_adc_cali, raw, &mv) != ESP_OK) {
                return false;
            }
        } else {
            mv = raw * 3300 / 4095;   // 沒有校正資料時的粗略估算
        }
        sum += mv;
    }
    *pin_mv = (int)(sum / BAT_SAMPLES);
    *bat_mv = *pin_mv * 2;   // 200k : 200k 分壓，D0 看到的是電池電壓的一半
    return true;
}

static void test_battery(void)
{
    test_item_t *it = &s_items[IT_BAT];

    esp_err_t err = battery_init();
    if (err != ESP_OK) {
        item_set(it, ST_FAIL, "ADC 初始化失敗（%s）", esp_err_to_name(err));
        hint_add(it, "→ 這是軟體設定問題，與接線無關");
        return;
    }

    int pin_mv = 0, bat_mv = 0;
    if (!battery_read(&pin_mv, &bat_mv)) {
        item_set(it, ST_FAIL, "ADC 讀取失敗");
        hint_add(it, "→ 這是軟體設定問題，與接線無關");
        return;
    }

    bool pass = bat_mv >= BAT_MIN_MV && bat_mv <= BAT_MAX_MV;
    item_set(it, pass ? ST_PASS : ST_FAIL, "%.2f V（D0 = %d mV × 2，%s）",
             bat_mv / 1000.0f, pin_mv, s_adc_cali_name);

    if (bat_mv < 500) {
        hint_add(it, "→ 幾乎量不到電壓，請檢查：");
        hint_add(it, "  · BAT+ → 200kΩ 這顆電阻有沒有接到 BAT+");
        hint_add(it, "  · D0(GPIO0) 有沒有接到兩顆 200kΩ 的中間點");
        hint_add(it, "  · 電池有沒有焊到 XIAO 背面的 BAT+ / BAT- 焊點、正負極有沒有接反");
    } else if (bat_mv < BAT_MIN_MV) {
        hint_add(it, "→ 電壓偏低（應 2.8～4.4 V）：");
        hint_add(it, "  · 電池可能沒電，插 USB 充一陣子再測");
        hint_add(it, "  · 分壓電阻值可能用錯（上面那顆比 200kΩ 大，或下面那顆比 200kΩ 小）");
    } else if (bat_mv > BAT_MAX_MV) {
        hint_add(it, "→ 電壓偏高（應 2.8～4.4 V）：");
        hint_add(it, "  · D0 → 200kΩ → GND 這顆電阻可能沒接到 GND（D0 被 BAT+ 直接拉高）");
        hint_add(it, "  · 分壓電阻值可能用錯（下面那顆比 200kΩ 大）");
    }
}

/* ========================================================================== */
/*  項目 7：MPR121 IRQ（D2）—— 開機無法自動測，設定好計數給即時顯示用            */
/* ========================================================================== */
static void setup_mpr_irq(void)
{
    test_item_t *it = &s_items[IT_MPR_IRQ];

    // D2 設成輸入、偵測下降緣。MPR121 的 IRQ 是開汲極、低電位有效，所以要開內部上拉
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << PIN_MPR_IRQ,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_NEGEDGE,
    };
    esp_err_t err = gpio_config(&io);
    if (err == ESP_OK) {
        err = gpio_isr_handler_add(PIN_MPR_IRQ, gpio_count_isr, (void *)&s_mpr_irq_count);
    }

    item_set(it, ST_MANUAL, "看下面即時數值，用手碰電極腳");

    if (err != ESP_OK) {
        hint_add(it, "→ D2 GPIO 中斷設定失敗（%s），IRQ 次數不會增加", esp_err_to_name(err));
        return;
    }
    if (!s_mpr_ready) {
        hint_add(it, "→ MPR121 未就緒（見第 2 項），即時顯示的電極欄位會是 --");
        return;
    }

    // 再讀一次觸碰狀態把 IRQ 清掉，然後看 D2 的待機電位：正常應為高電位
    uint8_t st[2];
    (void)mpr121_read_touch(st);
    vTaskDelay(pdMS_TO_TICKS(5));
    int level = gpio_get_level(PIN_MPR_IRQ);
    size_t used = strlen(it->detail);
    snprintf(it->detail + used, sizeof(it->detail) - used, "（D2 待機電位：%s）",
             level ? "高，正常" : "低，異常");

    if (!level) {
        hint_add(it, "→ D2 待機時是低電位：IRQ ↔ D2 可能短路到 GND，或 D2 接到別的腳");
    }
    hint_add(it, "→ 判斷方式：碰電極時「觸碰」欄有變但「IRQ數」不動 → 檢查 MPR121 IRQ ↔ XIAO D2(GPIO2)");
}

/* ========================================================================== */
/*  總結表                                                                      */
/* ========================================================================== */
#define NAME_COL_WIDTH  22

static void print_summary(void)
{
    int n_pass = 0, n_fail = 0, n_manual = 0;

    printf("\n");
    print_rule('=');
    printf("  硬體接線測試　總結\n");
    print_rule('=');
    printf("  ");
    print_col("項目", NAME_COL_WIDTH, false);
    printf("  結果    說明\n");
    print_rule('-');

    for (int i = 0; i < IT_COUNT; i++) {
        const test_item_t *it = &s_items[i];
        printf("  ");
        print_col(it->name, NAME_COL_WIDTH, false);
        printf("  %s  %s\n", status_tag(it->st), it->detail);

        // 失敗或手動項目：逐行印出該檢查的線
        if (it->st != ST_PASS && it->hint[0] != '\0') {
            const char *p = it->hint;
            while (*p) {
                const char *nl = strchr(p, '\n');
                int len = nl ? (int)(nl - p) : (int)strlen(p);
                printf("        %.*s\n", len, p);
                p += len + (nl ? 1 : 0);
            }
        }

        if (it->st == ST_PASS)      n_pass++;
        else if (it->st == ST_FAIL) n_fail++;
        else                        n_manual++;
    }

    print_rule('-');
    printf("  通過 %d 項、失敗 %d 項、需手動確認 %d 項\n", n_pass, n_fail, n_manual);
    print_rule('=');
}

// 一行版的總結，跟著即時顯示的標題一起重印（萬一開機時的總結表沒看到）
static void print_compact_summary(void)
{
    printf("開機測試：");
    for (int i = 0; i < IT_COUNT; i++) {
        printf("%s %s%s", s_items[i].short_name, status_word(s_items[i].st),
               (i < IT_COUNT - 1) ? "｜" : "\n");
    }
}

/* ========================================================================== */
/*  第二部分：即時量測、BLE 推送、序列埠顯示                                    */
/* ========================================================================== */
// 讀加速度與陀螺儀（0x3B～0x48 一次讀 14 bytes：加速度 XYZ、溫度、陀螺儀 XYZ）
static bool imu_read_all(float acc[3], float gyro[3])
{
    uint8_t d[14];
    if (reg_read(s_imu_dev, MPU_REG_ACCEL_XOUT_H, d, sizeof(d)) != ESP_OK) {
        return false;
    }
    for (int i = 0; i < 3; i++) {
        acc[i] = (int16_t)((d[2 * i] << 8) | d[2 * i + 1]) / MPU_ACC_LSB_PER_G;
        gyro[i] = (int16_t)((d[8 + 2 * i] << 8) | d[8 + 2 * i + 1]) / MPU_GYRO_LSB_PER_DPS;
    }
    return true;
}

// ---- 姿態零點存 flash（0.9.4 起，NVS "motion"/"zero"）：自動學到或 ZERO 指令設的才存 ----
static bool zero_nvs_load(void)
{
    nvs_handle_t h;
    cup_zero_t z;
    size_t len = sizeof(z);
    bool ok = false;
    if (nvs_open("motion", NVS_READONLY, &h) == ESP_OK) {
        ok = nvs_get_blob(h, "zero", &z, &len) == ESP_OK && len == sizeof(z) && z.learn_n > 0;
        nvs_close(h);
    }
    if (ok) {
        cup_motion_load_zero(&z);
        printf("  姿態零點：用 flash 存的（pitch %.1f°、roll %.1f°，學過 %u 次）\n", z.pitch0, z.roll0,
               (unsigned)z.learn_n);
    }
    return ok;
}

static void zero_nvs_save(void)
{
    cup_zero_t z;
    cup_motion_get_zero(&z);
    nvs_handle_t h;
    if (nvs_open("motion", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_blob(h, "zero", &z, sizeof(z));
        nvs_commit(h);
        nvs_close(h);
    }
}

// 進休眠時：用這次靜止的平均重力方向學零點（杯子靜靜放著幾乎一定是直立的），學到就存 flash
static void zero_learn_on_rest(void)
{
    cup_zero_t before, after;
    cup_motion_get_zero(&before);
    float dev = 0.0f;
    int n = cup_motion_still_samples();
    cup_zero_learn_t r = cup_motion_learn_zero(&dev);
    if (r != CUP_ZERO_LEARNED) {
        printf("[姿態] 這次不學零點：%s（靜止 %d 筆、差 %.1f°）\n", cup_zero_learn_name(r), n, dev);
        return;
    }
    cup_motion_get_zero(&after);
    zero_nvs_save();
    printf("[姿態] 學零點（第 %u 次）：這次放著和零點差 %.1f° → 零點 pitch %.1f°→%.1f°、roll %.1f°→%.1f°（已存 flash）\n",
           (unsigned)after.learn_n, dev, before.pitch0, after.pitch0, before.roll0, after.roll0);
}

// ZERO 指令（校正工具）：主迴圈每一輪看一次，杯子靜止 ≥ 1 秒就把現在的姿態當零點；3 秒內一直在動就失敗
static void zero_cmd_poll(uint32_t now_ms)
{
    static uint32_t req_at;
    static bool busy;
    if (!tool_cmd_zero_requested()) {
        busy = false;
        return;
    }
    if (!busy) {
        busy = true;
        req_at = now_ms;
    }
    if (cup_motion_force_zero()) {
        zero_nvs_save();
        cup_zero_t z;
        cup_motion_get_zero(&z);
        printf("[姿態] ZERO 指令：現在的姿態當零點（pitch %.1f°、roll %.1f°，已存 flash）\n", z.pitch0, z.roll0);
        tool_cmd_zero_done(true);
        busy = false;
    } else if (now_ms - req_at > 3000) {
        tool_cmd_zero_done(false);
        busy = false;
    }
}

// AFE 指令（tool_cmd.c）：暫時改電極0 的充電電流／時間。MPR121 要在停止模式才能改，改完重新開始量測
static void afe_cmd_poll(void)
{
    uint8_t cdc, cdt;
    if (!s_mpr_ready || !tool_cmd_afe_requested(&cdc, &cdt)) {
        return;
    }
    uint8_t cdt01 = 0;
    esp_err_t err = reg_read(s_mpr_dev, MPR121_REG_CDT01, &cdt01, 1);
    if (err == ESP_OK) err = reg_write(s_mpr_dev, MPR121_REG_ECR, MPR121_ECR_STOP);
    if (err == ESP_OK) err = reg_write(s_mpr_dev, MPR121_REG_CDC0, cdc);
    if (err == ESP_OK) err = reg_write(s_mpr_dev, MPR121_REG_CDT01, (uint8_t)((cdt01 & 0xF8) | (cdt & 0x07)));
    esp_err_t err2 = reg_write(s_mpr_dev, MPR121_REG_ECR, MPR121_ECR_RUN_E0_E1);   // 失敗也要恢復量測
    vTaskDelay(pdMS_TO_TICKS(50));   // 等幾個取樣週期，舊設定的讀值先過去
    printf("[電極] AFE 指令：電極0 充電電流 %u µA、充電時間代碼 %u（0 = 全域）%s\n", cdc, cdt,
           err == ESP_OK && err2 == ESP_OK ? "" : "，寫入失敗");
    cup_event_reset();   // 讀值的比例整個變了：舊的基準不能比（0.9.10）
    tool_cmd_afe_done(err == ESP_OK && err2 == ESP_OK);
}

// 開機時把「直立靜止」記成姿態零點：取 20 筆平均，傾斜超過 10° 或在晃動就不採用。
// 0.9.4 起這只是暫時的（flash 沒有學過的零點時才用），之後第一次放著學到的會整個取代
static void motion_zero(void)
{
    if (!s_imu_ready) {
        return;
    }
    float acc_sum[3] = { 0 }, gyro_sum[3] = { 0 };
    int n = 0;
    for (int i = 0; i < 20; i++) {
        float acc[3], gyro[3];
        if (imu_read_all(acc, gyro)) {
            for (int k = 0; k < 3; k++) {
                acc_sum[k] += acc[k];
                gyro_sum[k] += gyro[k];
            }
            n++;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    if (n == 0) {
        printf("  姿態零點：讀 IMU 失敗，零點維持 0\n");
        return;
    }
    bool ok = cup_motion_set_zero(acc_sum[0] / n, acc_sum[1] / n, acc_sum[2] / n,
                                  gyro_sum[0] / n, gyro_sum[1] / n, gyro_sum[2] / n);
    printf("  姿態零點：%s\n", ok ? "已用開機時的姿態當直立零點"
                                    : "開機時杯子不是直立靜止，零點維持 0（傾斜角可能有幾度偏差）");
}

/* -------------------------------------------------------------------------- */
/*  休眠                                                                        */
/* -------------------------------------------------------------------------- */
// IMU 切到低功耗 wake-on-motion：只開加速度、低取樣率，晃動超過門檻就把 INT 拉高並閂鎖
// （依 MPU-6500 / MPU-9250 datasheet 的 Wake-on-Motion 設定步驟）
static esp_err_t imu_enter_wom(void)
{
    static const reg_val_t k_wom[] = {
        { MPU_REG_PWR_MGMT_1,      0x01 },  // 喚醒、時脈自動選擇
        { MPU_REG_PWR_MGMT_2,      0x07 },  // 關掉陀螺儀三軸，只留加速度
        { MPU_REG_ACCEL_CONFIG2,   0x01 },  // ACCEL_FCHOICE_B=0、A_DLPF_CFG=1（184 Hz）
        { MPU_REG_INT_PIN_CFG,     0x20 },  // 高電位有效、推挽、LATCH_INT_EN=1（INT 拉高後保持，直到讀 INT_STATUS）
        { MPU_REG_INT_ENABLE,      0x40 },  // 只開 WOM 中斷
        { MPU_REG_MOT_DETECT_CTRL, 0xC0 },  // ACCEL_INTEL_EN=1、ACCEL_INTEL_MODE=1
        { MPU_REG_WOM_THR,         WOM_THRESHOLD },
        { MPU_REG_LP_ACCEL_ODR,    WOM_LP_ODR },
        { MPU_REG_PWR_MGMT_1,      0x21 },  // CYCLE=1：週期性醒來取樣，其餘時間睡
    };
    for (size_t i = 0; i < sizeof(k_wom) / sizeof(k_wom[0]); i++) {
        esp_err_t err = reg_write(s_imu_dev, k_wom[i].reg, k_wom[i].val);
        if (err != ESP_OK) {
            return err;
        }
    }
    return ESP_OK;
}

// 啟用 wake-on-motion 並等它穩定。剛切換時，頭幾筆低功耗取樣會和初始參考值比較而觸發中斷
// （實測：沒處理的話一睡下去 0.4 秒就被叫醒），所以：
//   1. 先等 300 ms，讓 IMU 取完至少兩筆樣本（7.81 Hz → 每筆約 128 ms）
//   2. 讀 INT_STATUS 清掉閂鎖，再等超過一個取樣週期，確認 D1 維持低電位；
//      又被拉高就再清一次，最多 10 次
// 回傳 false = IMU 設定失敗（不能靠晃動喚醒）
static bool imu_wom_arm(void)
{
    if (imu_enter_wom() != ESP_OK) {
        return false;
    }
    vTaskDelay(pdMS_TO_TICKS(300));
    for (int i = 0; i < 10; i++) {
        uint8_t int_status = 0;
        (void)reg_read(s_imu_dev, MPU_REG_INT_STATUS, &int_status, 1);
        vTaskDelay(pdMS_TO_TICKS(150));
        if (gpio_get_level(PIN_IMU_INT) == 0) {
            return true;
        }
    }
    printf("[休眠] D1 一直是高電位（杯子還在晃？）\n");
    return true;
}

#if DEEP_SLEEP_ENABLE
// 電腦的 USB 連著（收得到 SOF 封包）時不進深度睡眠：開發、校正時序列埠才不會斷。
// 接行動電源或充電器不算連著，照樣會睡。
static bool usb_host_connected(void)
{
#if SLEEP_ON_USB
    return false;
#else
    return usb_serial_jtag_is_connected();
#endif
}

// 進入深度睡眠（IMU 已在 wake-on-motion）。醒來後會從 app_main 重新開始（RTC_DATA_ATTR 的變數會保留）
static void enter_deep_sleep(void)
{
    printf("\n[休眠] 休眠中沒有 App 連線超過 %d 分鐘，進入深度睡眠（拿起杯子或 %d 分鐘後喚醒）\n",
           DEEP_SLEEP_AFTER_MS / 60000, SLEEP_TIMER_WAKE_S / 60);
    ble_cup_shutdown();
    led_status_prepare_sleep();
    // MPR121 進入停止模式（約 3 µA）；醒來後開機流程會重新設定
    if (s_mpr_ready) {
        (void)reg_write(s_mpr_dev, MPR121_REG_ECR, MPR121_ECR_STOP);
    }
    esp_sleep_enable_ext1_wakeup_io(1ULL << PIN_IMU_INT, ESP_EXT1_WAKEUP_ANY_HIGH);
    esp_sleep_enable_timer_wakeup((uint64_t)SLEEP_TIMER_WAKE_S * 1000000ULL);
    s_sleep_count++;
    fflush(stdout);
    vTaskDelay(pdMS_TO_TICKS(20));
    esp_deep_sleep_start();
}
#endif

static uint32_t uptime_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

/* -------------------------------------------------------------------------- */
/*  電池與充電狀態（0.9.0 起）                                                  */
/* -------------------------------------------------------------------------- */
// 充電判斷的電壓紀錄放 RTC 記憶體：深度睡眠醒來接著用（時間用 RTC 計時器，睡著時也在走）
static RTC_DATA_ATTR cup_charge_t s_charge;
static RTC_DATA_ATTR cup_batt_pct_t s_batt_pct;   // 給 App 的電量 %（平滑過、插拔不會跳）
static cup_charge_state_t s_charge_last = CUP_CHARGE_UNKNOWN;
static bool s_usb_host_last;
static uint8_t s_batt_pct_last = 0xFF;   // 最近一次給 App 的電量 %（亮燈規則用）
static bool s_dozing;   // 休眠中：耗電小，沒插線時電壓會比活動中高一點（充電判斷、電池紀錄要分開看）

// ---- 插電偵測（0.9.3 起，要改硬體）：VBUS ── 10kΩ ──┬── D3 ── 20kΩ（兩顆 10kΩ 串聯）── GND ----
// XIAO 的 VBUS（USB 5V）沒接到 ESP32，加這組分壓後 D3 插電時約 3 V（高）、只用電池時 0 V（低）。
// 沒焊這組電阻的杯子 D3 被內部下拉一直是低，分不出「沒插電」和「沒焊線」→ 看過一次高電位才認定有焊線，
// 存 flash（NVS "chg"/"vbus"），之後插電狀態就直接看 D3；沒看過就照舊用電壓變化推測。
#define VBUS_SENSE_GPIO     GPIO_NUM_21     // D3
static bool s_vbus_wired;      // 這顆杯子有焊插電偵測線（看過 D3 高電位）
static bool s_vbus_last;       // 上次讀到的 D3

static void vbus_sense_init(void)
{
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << VBUS_SENSE_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,   // 沒焊線時不要浮動；有焊線時和 20kΩ 並聯，插電仍約 2.9 V
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io);
    nvs_handle_t h;
    uint8_t v = 0;
    if (nvs_open("chg", NVS_READONLY, &h) == ESP_OK) {
        nvs_get_u8(h, "vbus", &v);
        nvs_close(h);
    }
    s_vbus_wired = (v == 1);
    s_vbus_last = gpio_get_level(VBUS_SENSE_GPIO);
    printf("[電池] 插電偵測（D3）：%s，現在 %s\n", s_vbus_wired ? "有焊線" : "還沒看過插電訊號（用電壓推測）",
           s_vbus_last ? "有插電" : "沒插電");
}

static bool vbus_read(void)
{
    bool v = gpio_get_level(VBUS_SENSE_GPIO);
    if (v && !s_vbus_wired) {
        s_vbus_wired = true;
        nvs_handle_t h;
        if (nvs_open("chg", NVS_READWRITE, &h) == ESP_OK) {
            nvs_set_u8(h, "vbus", 1);
            nvs_commit(h);
            nvs_close(h);
        }
        printf("[電池] D3 讀到插電訊號：這顆杯子有焊插電偵測線，之後插電狀態直接看 D3（已存 flash）\n");
    }
    s_vbus_last = v;
    return v;
}

// 量一次電池、更新充電判斷，電量或充電狀態有變就馬上 Notify Device Status。回傳電池電壓（讀不到 -1）。
// XIAO ESP32-C6 的充電晶片（SGM40567）狀態腳只接到紅色 LED，ESP32 讀不到。
// 有焊 D3 插電偵測線 → 直接看 D3；沒有 → 用「USB 接著電腦」和電壓變化推測
static int battery_update(void)
{
    int pin_mv, bat_mv;
    bool ok = battery_read(&pin_mv, &bat_mv);
    bool usb_host = usb_serial_jtag_is_connected();
    s_usb_host_last = usb_host;
    bool vbus = vbus_read();
    boot_log_record(ok ? bat_mv : -1, vbus, usb_host);   // 開機後第一次：記重開機原因（只做一次）
    boot_log_note(ok ? bat_mv : -1, vbus, usb_host);     // 目前狀態放 RTC 記憶體，下次重開機看得到
    uint32_t now_ms = drink_log_clock_ms();
    cup_charge_state_t chg = cup_charge_update(&s_charge, ok ? bat_mv : 0, usb_host || vbus, s_dozing, now_ms);
    cup_water_set_plug(usb_host || vbus, usb_host);   // 插著線時水位扣掉插線偏移（0.9.8）
    if (s_vbus_wired) {
        chg = (vbus || usb_host) ? CUP_CHARGE_YES : CUP_CHARGE_NO;   // 插著（就算充飽）= 充電中；拔掉馬上 = 沒在充電
    }
    tool_cmd_log_battery(now_ms, ok ? bat_mv : -1, usb_host, s_dozing, (uint8_t)chg);
    if (chg != s_charge_last) {
        static const char *const k_words[] = { "未知", "沒在充電", "充電中" };
        printf("[電池] 充電狀態：%s → %s（%d mV%s）\n", k_words[s_charge_last], k_words[chg], ok ? bat_mv : -1,
               usb_host ? "，USB 接著電腦" : "");
        s_charge_last = chg;
    }
    s_batt_pct_last = cup_batt_pct_update(&s_batt_pct, ok ? bat_mv : 0, chg, now_ms);
    ble_cup_set_status(s_batt_pct_last, cup_charge_flags(chg));
    tool_cmd_set_battery(ok ? bat_mv : -1, (uint8_t)chg);
    return ok ? bat_mv : -1;
}

// USB 接上或拔掉電腦、D3 插電訊號變了：馬上重量一次（不等 10 秒／30 秒的週期），充電狀態才不會慢半拍
static void battery_check_usb(void)
{
    if (usb_serial_jtag_is_connected() != s_usb_host_last || gpio_get_level(VBUS_SENSE_GPIO) != s_vbus_last) {
        battery_update();
    }
}

/* -------------------------------------------------------------------------- */
/*  喝水進度與亮燈規則（0.9.1 起）                                                */
/* -------------------------------------------------------------------------- */
static RTC_DATA_ATTR cup_hydro_t s_hydro = { -1, 0 };   // 今天（07:00 起）累積喝了多少
#if LED_DEMO
static volatile bool s_led_demo_running;
#endif

// 喝水進度用的「現在時間」：App 對時過才有。FAST_TIME = 1 時從第一次對時起 1 分鐘當 1 小時
static bool hydro_now(uint32_t *unix_s)
{
    uint32_t real;
    if (!drink_log_unix_now(&real)) {
        return false;
    }
#if FAST_TIME
    static uint32_t s_base;
    if (s_base == 0) {
        s_base = real;
    }
    *unix_s = s_base + (real - s_base) * 60u;
#else
    *unix_s = real;
#endif
    return true;
}

// 今天累積的喝水量存 flash（重開機後同一天接著算）
#define HYDRO_NVS_NS    "cupgoal"
static uint32_t s_hydro_pending_ml;   // 還沒對時（不知道是哪一天）時喝的，對時後算進今天

static void hydro_save(void)
{
    nvs_handle_t h;
    if (nvs_open(HYDRO_NVS_NS, NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_i32(h, "day", s_hydro.day_id);
        nvs_set_u32(h, "ml", s_hydro.drunk_ml);
        nvs_commit(h);
        nvs_close(h);
    }
}

static void hydro_load(void)
{
    cup_hydro_init(&s_hydro);
    nvs_handle_t h;
    if (nvs_open(HYDRO_NVS_NS, NVS_READONLY, &h) == ESP_OK) {
        int32_t day = -1;
        uint32_t ml = 0;
        if (nvs_get_i32(h, "day", &day) == ESP_OK && nvs_get_u32(h, "ml", &ml) == ESP_OK) {
            s_hydro.day_id = day;   // 對時後如果已經不是同一天，cup_hydro_* 會自動歸零
            s_hydro.drunk_ml = ml;
        }
        nvs_close(h);
    }
}

// 新的喝水／加水事件：存 flash、送 App，喝水的量算進今天的累積
static void on_cup_event(const cup_event_t *ev)
{
    drink_log_add(ev);   // 先存 flash，有連線就立刻送 0x07
    uint16_t goal, cup;
    ble_cup_goal(&goal, &cup);
    if (ev->kind != CUP_EVT_DRINK || cup == 0) {
        return;
    }
    float pct = ev->before_pct - ev->after_pct;
    uint32_t ml = pct > 0 ? (uint32_t)(pct * (float)cup / 100.0f + 0.5f) : 0;
    uint32_t now;
    if (!hydro_now(&now)) {
        s_hydro_pending_ml += ml;
        ESP_LOGI("HYDRO", "喝了 %" PRIu32 " ml（還沒對時，對時後算進今天）", ml);
        return;
    }
    cup_hydro_add_ml(&s_hydro, now, LED_TZ_OFFSET_S, ml);
    hydro_save();
    ESP_LOGI("HYDRO", "喝了 %" PRIu32 " ml，今天累積 %" PRIu32 " ml（目標 %u ml）", ml, s_hydro.drunk_ml, (unsigned)goal);
}

typedef enum { LEDW_OFF, LEDW_CHARGING, LEDW_FULL, LEDW_REMIND } led_want_t;
static const char *const k_led_want_words[] = { "全暗", "藍色呼吸燈", "綠燈恆亮", "黃燈每 3 分鐘閃 2 下" };
static led_want_t s_led_want = LEDW_OFF;
static uint32_t s_led_last_ms;
static bool s_led_parked;   // 已經 led_status_prepare_sleep（腳位低電位、LEDC 關掉）
static bool s_full_latched; // 充電中看到 ≥ LED_FULL_MV：之後判斷變成「未知」（充飽還插著）也維持綠燈

// 主迴圈每一輪呼叫（活動中 100 ms、休眠中 250 ms）。優先順序（上面的蓋過下面的）：
//   1. 充電中 → 藍色呼吸燈；充飽（充電中而且電池 ≥ LED_FULL_MV）→ 綠燈恆亮。休眠中也亮
//   2. 電量 ≤ LED_LOW_BATT_PCT → 拿起杯子時閃紅燈 5 秒（led_on_pickup；閃的時候不會被 3. 蓋掉）
//   3. 喝水落後（11:00、15:00 檢查點沒達標，19:00 以前）→ 每 3 分鐘黃燈閃 2 下，休眠中也閃，喝到達標就停
//   4. 其他、休眠中 → 全暗（休眠中把腳位收起來，避免漏電）
static void led_policy(bool dozing)
{
#if LED_DEMO
    if (s_led_demo_running) {
        return;
    }
#endif
    uint32_t now_ms = uptime_ms();
    uint32_t unix_now = 0;
    bool time_known = hydro_now(&unix_now);
    uint16_t goal, cup;
    ble_cup_goal(&goal, &cup);

    // 還沒對時時喝的量：對時後算進今天
    if (time_known && s_hydro_pending_ml) {
        cup_hydro_add_ml(&s_hydro, unix_now, LED_TZ_OFFSET_S, s_hydro_pending_ml);
        s_hydro_pending_ml = 0;
        hydro_save();
    }

    int avg_mv = cup_batt_avg_mv(&s_batt_pct);
    bool charging = (s_charge_last == CUP_CHARGE_YES);
    if (charging && avg_mv >= LED_FULL_MV) {
        s_full_latched = true;
    } else if (s_charge_last == CUP_CHARGE_NO || avg_mv < LED_FULL_EXIT_MV) {
        s_full_latched = false;   // 看到拔掉（電壓掉）或電壓不夠高：不算充飽
    }

    led_want_t want = LEDW_OFF;
    char why[96];
    int deficit = 0;
    if (s_full_latched && (charging || s_charge_last == CUP_CHARGE_UNKNOWN)) {
        want = LEDW_FULL;
        snprintf(why, sizeof(why), "充飽（電池 %d mV，%s）", avg_mv, charging ? "充電中" : "充電後電壓平平的");
    } else if (charging) {
        want = LEDW_CHARGING;
        snprintf(why, sizeof(why), "充電中（電池 %d mV）", avg_mv);
    } else if (!time_known) {
        snprintf(why, sizeof(why), "沒在充電；還沒對時，不判斷喝水進度");
    } else if (goal == 0) {
        // cup ≠ 0 = App 寫了目標 0（清除）：黃燈正在閃的話，下面 want 變了會馬上關掉
        snprintf(why, sizeof(why), cup ? "沒在充電；喝水目標已清除" : "沒在充電；App 還沒設定喝水目標");
    } else if (cup_hydro_behind(&s_hydro, unix_now, LED_TZ_OFFSET_S, goal, &deficit)) {
        want = LEDW_REMIND;
        snprintf(why, sizeof(why), "喝水落後：要 %" PRIu32 " ml、已喝 %" PRIu32 " ml，差 %d ml",
                 cup_hydro_required(unix_now, LED_TZ_OFFSET_S, goal), s_hydro.drunk_ml, deficit);
    } else {
        snprintf(why, sizeof(why), "%s（已喝 %" PRIu32 " ml，目前要求 %" PRIu32 " ml）",
                 cup_hydro_in_day(unix_now, LED_TZ_OFFSET_S) ? "喝水進度達標" : "19:00～07:00 不提醒",
                 s_hydro.drunk_ml, cup_hydro_required(unix_now, LED_TZ_OFFSET_S, goal));
    }

    if (want != s_led_want) {
        ESP_LOGI("LED_RULE", "%s → %s", why, k_led_want_words[want]);
        s_led_want = want;
        s_led_last_ms = now_ms - LED_REMIND_EVERY_MS;   // 喝水落後：馬上閃第一輪
        s_led_parked = false;
        if (led_status_get() != LED_BLINK_RED) {        // 低電量紅燈正在閃：讓它閃完（優先序 2 > 3、4）
            led_status_set(want == LEDW_CHARGING ? LED_BREATH_BLUE : want == LEDW_FULL ? LED_GREEN : LED_OFF);
        }
    }
    if ((want == LEDW_CHARGING || want == LEDW_FULL) && led_status_get() == LED_OFF) {
        led_status_set(want == LEDW_CHARGING ? LED_BREATH_BLUE : LED_GREEN);   // 紅燈閃完：接回充電燈
        s_led_parked = false;
    }
    if (want == LEDW_REMIND && now_ms - s_led_last_ms >= LED_REMIND_EVERY_MS && led_status_get() != LED_BLINK_RED) {
        s_led_last_ms = now_ms;
        s_led_parked = false;
        ESP_LOGI("LED_RULE", "喝水落後（差 %d ml）→ 黃燈閃 2 下", deficit);
        led_status_set(LED_BLINK_YELLOW);
    }
    if (dozing && !s_led_parked && want != LEDW_CHARGING && want != LEDW_FULL && led_status_get() == LED_OFF) {
        led_status_prepare_sleep();   // 休眠中沒在亮：腳位收起來（黃燈閃完也會收）
        s_led_parked = true;
    }
}

// 拿起杯子（從休眠醒來）時呼叫：電量 ≤ LED_LOW_BATT_PCT 而且沒在充電 → 紅燈每秒閃 1 次、閃 5 秒
static void led_on_pickup(void)
{
    if (s_charge_last == CUP_CHARGE_YES || s_batt_pct_last == 0xFF || s_batt_pct_last > LED_LOW_BATT_PCT) {
        return;
    }
    ESP_LOGI("LED_RULE", "拿起杯子、電量 %u%%（≤ %d%%）→ 紅燈閃 5 秒", (unsigned)s_batt_pct_last, LED_LOW_BATT_PCT);
    s_led_parked = false;
    led_status_set(LED_BLINK_RED);
}

// 0x09 DETECT（0.9.10）：偵測進度。force = App 剛訂閱（補送）；dozing = 休眠中（只在階段、參考水位、saw_drinking
// 改變時送；目前水位、倒數秒數不算，不然水位每 5 秒跳 0.5% 就要送一筆）
static bool s_detect_sent;
static uint32_t s_detect_value, s_detect_at;

static void detect_poll(bool dozing, bool force)
{
    cup_detect_t d;
    cup_event_detect(drink_log_clock_ms(), &d);
    uint32_t v = cup_detect_encode(&d);
    uint32_t now = uptime_ms();
    uint8_t last_phase = (uint8_t)(s_detect_value & 0x7u);
    bool changed = !s_detect_sent || (uint8_t)d.phase != last_phase;
    bool active = d.phase >= CUP_DETECT_LIFTED && d.phase <= CUP_DETECT_PAUSED;
    const uint32_t doze_mask = ~((0x3Fu << 20) | (0xFFu << 12));   // 不看倒數秒數、目前水位
    bool due;
    if (force) {
        due = true;
    } else if (dozing) {
        due = !s_detect_sent || (v & doze_mask) != (s_detect_value & doze_mask);
    } else if (changed) {
        due = !s_detect_sent || now - s_detect_at >= DETECT_MIN_GAP_MS;
    } else {
        due = active && now - s_detect_at >= DETECT_EVERY_MS;
    }
    if (!due) {
        return;
    }
    ble_cup_send_detect(v);   // 沒有 App 訂閱就不送（訂閱後會補送）
    s_detect_sent = true;
    s_detect_value = v;
    s_detect_at = now;
}

// 休眠中量水位：連讀 10 筆（每筆隔 20 ms），夠穩定才用平均更新水位（cup_water_add_burst）。杯子不是直立時不更新水位。
// 直立時休眠中的讀值視為「穩定」，套用直立不動的規則（cup_state.c）：水位上升、倒完了 → 加水事件（杯子放著不動時
// 有人倒水進去；還沒確認就被拿起來，醒來後的過程從倒水前的水位結算）；下降 ≥ 門檻而且連續好幾筆 → 喝水事件（用吸管喝），
// 存 flash、有連線就送
static void doze_measure_water(bool upright)
{
    if (!s_mpr_ready) {
        return;
    }
    uint16_t v[10];
    int got = 0;   // 這一輪成功讀到幾筆
    for (int i = 0; i < 10; i++) {
        uint16_t e0, e1;
        if (mpr121_read_filtered(&e0, &e1)) {
            v[got++] = e0;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    float pct;
    // 10 筆都讀到、而且穩定才算一筆新的量測：讀取失敗或不穩定時 cup_water_get 拿到的是之前的舊值，
    // 不能讓同一個舊值被當成「連續好幾筆都偏低」
    if (cup_water_add_burst(v, got, upright && got == 10) && cup_water_get(&pct)) {
        cup_event_t ev;
        // 時鐘要和 live_loop 的 cup_event_update 一樣（RTC 計時器），事件的開始時間才對得上
        if (cup_event_doze_water(pct, drink_log_clock_ms(), &ev)) {
            on_cup_event(&ev);
        }
    }
}

// 休眠：IMU 改成 wake-on-motion，BLE 改用省電參數但不斷線，CPU 大部分時間自動淺眠。
// 每 250 ms 看一次 D1，杯子被拿起或晃動就返回（回到一般的即時量測）
static void doze_loop(uint32_t idle_ms, const cup_motion_t *last)
{
    uint32_t start = uptime_ms();
    bool upright = (last->pose == CUP_POSE_UPRIGHT);
    printf("\n[休眠] 已靜止 %" PRIu32 " 秒，進入休眠（藍牙保持連線，拿起杯子就會喚醒）\n", idle_ms / 1000);

    if (!imu_wom_arm()) {
        printf("[休眠] IMU wake-on-motion 設定失敗，不休眠\n");
        return;
    }
    ble_cup_set_low_power(true);
    ble_cup_send_state(CUP_STATE_DOZING, 0);
    s_dozing = true;

    uint32_t sub_count = ble_cup_subscribe_count();
    uint32_t resend_at = 0;   // 0 = 沒有待補送
    uint32_t last_keepalive = start, last_water_check = start, last_water_sent = start, last_battery = start;
    float sent_pct = -100.0f;
    (void)cup_water_get(&sent_pct);

    // 杯子被拿起（D1）或電腦的校正工具送指令（要即時量測）就醒來
    while (gpio_get_level(PIN_IMU_INT) == 0 && !tool_cmd_active() && !ble_ota_active()) {
        vTaskDelay(pdMS_TO_TICKS(DOZE_POLL_MS));
        uint32_t now = uptime_ms();
        uint32_t secs = (now - start) / 1000;

        // 休眠中也要處理事件的 ACK 與補傳（App 可能在休眠中連上）
        drink_log_poll(true);
        led_policy(true);
        ble_cup_check_idle();   // 沒人用的連線卡著時斷開，水杯才找得到

        // App 剛連上／訂閱：1.5 秒後補送「休眠中」、最新水位和休眠前最後的姿態，
        // App 一連上就有完整畫面（休眠中平常不送姿態）
        if (ble_cup_subscribe_count() != sub_count) {
            sub_count = ble_cup_subscribe_count();
            resend_at = now + SUBSCRIBE_RESEND_MS;
        }
        if (resend_at != 0 && (int32_t)(now - resend_at) >= 0) {
            resend_at = 0;
            ble_cup_send_state(CUP_STATE_DOZING, secs);
            float pct;
            if (cup_water_get(&pct)) {
                ble_cup_send_water(pct);
            }
            ble_cup_send_pose(last->tilt_deg, (uint8_t)last->pose, false);
            ble_cup_send_attitude(last->pitch_deg, last->roll_deg);
            detect_poll(true, true);
            last_keepalive = now;
        }
        if (now - last_keepalive >= DOZE_KEEPALIVE_MS) {
            ble_cup_send_state(CUP_STATE_DOZING, secs);
            last_keepalive = now;
        }
        if (now - last_water_check >= DOZE_WATER_CHECK_MS) {
            last_water_check = now;
            doze_measure_water(upright);
            float pct;
            if (cup_water_get(&pct) &&
                (fabsf(pct - sent_pct) >= DOZE_WATER_DELTA_PCT || now - last_water_sent >= DOZE_WATER_FORCE_MS)) {
                ble_cup_send_water(pct);
                sent_pct = pct;
                last_water_sent = now;
                printf("[休眠] 已休眠 %" PRIu32 " 秒 · 水位 %.0f%% · BLE %s\n", secs, pct,
                       ble_cup_state() == BLE_CUP_SUBSCRIBED ? "連線中" : "廣播中");
            }
        }
        if (now - last_battery >= DOZE_BATTERY_MS) {
            last_battery = now;
            battery_update();
        } else {
            battery_check_usb();
        }
        detect_poll(true, false);   // 休眠中只在改變時送（加水／喝水確認中、插拔線）
#if DEEP_SLEEP_ENABLE
        if (ble_cup_state() == BLE_CUP_ADVERTISING && !usb_host_connected() && now - start >= DEEP_SLEEP_AFTER_MS) {
            enter_deep_sleep();   // 不會返回
        }
#endif
    }

    // 喚醒：IMU 重置回一般模式（同時清掉 WOM 的閂鎖），BLE 恢復快速參數
    s_dozing = false;
    uint32_t dozed_s = (uptime_ms() - start) / 1000;
    test_imu_id();
    cup_motion_mark_moving(uptime_ms());
    cup_event_wake(drink_log_clock_ms());   // 喚醒 = 杯子被動到，視為離開穩定
    ble_cup_set_low_power(false);
    ble_cup_send_state(CUP_STATE_ACTIVE, 0);
    printf("[休眠] %s，喚醒（休眠了 %" PRIu32 " 秒）\n",
           ble_ota_active() ? "開始藍牙更新韌體" : tool_cmd_active() ? "校正工具送來指令" : "偵測到移動", dozed_s);
    if (!ble_ota_active() && !tool_cmd_active()) {
        led_on_pickup();
    }
}

// 欄寬（以終端機顯示寬度計算，中文字算 2 格）
#define W_TIME   8
#define W_E      6
#define W_LEVEL  7
#define W_TOUCH  7
#define W_IRQ    6
#define W_ANG    7
#define W_POSE   7
#define W_MOVE   5
#define W_BAT    7
#define W_BLE    7
#define W_SLEEP  6
#define W_LIVE   6

static void print_live_header(void)
{
    printf("\n");
    print_compact_summary();
    float base;
    char f_base[16] = "--";
    if (cup_event_baseline(&base)) {
        snprintf(f_base, sizeof(f_base), "%.1f%%", base);
    }
    printf("BLE 名稱：%s　｜　水位只在直立靜止時更新，「水位%%」後面的 * 代表沿用上一次的值；「即時%%」= 送給 App 的即時水位（直立就更新，只給畫面用）\n",
           ble_cup_name()[0] ? ble_cup_name() : "（BLE 未啟動）");
    printf("喝水偵測：基準水位 %s%s　｜　未確認的事件 %" PRIu32 " 筆（App 回 ACK 後才從 flash 刪除）\n",
           f_base, cup_event_paused() ? "（暫停偵測：校正工具在用／插拔線後等讀值穩定）"
                   : cup_event_in_episode() ? "（杯子拿起中）" : "", drink_log_pending());
    print_col("時間(s)", W_TIME, true);
    print_col("電極0", W_E, true);
    print_col("電極1", W_E, true);
    print_col("水位%", W_LEVEL, true);
    print_col("觸碰", W_TOUCH, true);
    print_col("IRQ數", W_IRQ, true);
    printf(" |");
    print_col("俯仰°", W_ANG, true);
    print_col("翻滾°", W_ANG, true);
    print_col("傾斜°", W_ANG, true);
    print_col("姿態", W_POSE, true);
    print_col("移動", W_MOVE, true);
    printf(" |");
    print_col("電池V", W_BAT, true);
    print_col("BLE", W_BLE, true);
    print_col("休眠", W_SLEEP, true);
    printf(" |");
    print_col("即時%", W_LIVE, true);
    printf("\n");
    for (int i = 0; i < W_TIME + 2 * W_E + W_LEVEL + W_TOUCH + W_IRQ + 2 + 3 * W_ANG + W_POSE + W_MOVE + 2 + W_BAT + W_BLE + W_SLEEP + 2 + W_LIVE; i++) {
        putchar('-');
    }
    putchar('\n');
}

static const char *ble_state_word(ble_cup_state_t st)
{
    switch (st) {
    case BLE_CUP_ADVERTISING: return "廣播中";
    case BLE_CUP_CONNECTED:   return "已連線";
    case BLE_CUP_SUBSCRIBED:  return "傳送中";
    default:                  return "關閉";
    }
}

static void live_loop(void)
{
    printf("\n>>> 進入即時量測（每 %d ms 讀一次感測器，序列埠每 %d ms 印一行）\n",
           SENSE_PERIOD_MS, SENSE_PERIOD_MS * PRINT_EVERY);

    // 即時顯示時讀取失敗會直接印「--」，不需要驅動再印錯誤訊息把表格打亂
    esp_log_level_set("i2c.master", ESP_LOG_NONE);

    s_mpr_irq_count = 0;   // IRQ 次數從即時顯示開始累計
    TickType_t last_wake = xTaskGetTickCount();
    uint32_t tick = 0, row = 0;
    cup_motion_t motion = { .pose = CUP_POSE_UNKNOWN };
    bool have_motion = false;
    cup_pose_t last_sent_pose = CUP_POSE_UNKNOWN;
    bool was_connected = false;
    uint32_t connected_at_ms = 0;
    uint32_t active_since_ms = uptime_ms();               // 這次「活動中」從什麼時候開始（STATE 的秒數）
    uint32_t sub_count = ble_cup_subscribe_count();
    uint32_t state_resend_at = 0;                         // 0 = 沒有待補送
    bool have_e = false;
    uint16_t e0 = 0, e1 = 0;
    int bat_mv = -1;
    bool ota_checked = false;                             // 藍牙更新的新韌體確認過了沒

    while (true) {
        uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);

        // 藍牙更新的新韌體：BLE 啟動、開機 15 秒都沒出事就確認成功（確認前當機會自動退回舊版）
        if (!ota_checked && now_ms >= OTA_CONFIRM_MS && ble_cup_state() != BLE_CUP_OFF) {
            ota_checked = true;
            ble_ota_mark_valid_if_pending();
        }

        // ---- 讀感測器 ----
        if (s_imu_ready) {
            float acc[3], gyro[3];
            if (imu_read_all(acc, gyro)) {
                cup_motion_update(acc[0], acc[1], acc[2], gyro[0], gyro[1], gyro[2], now_ms, &motion);
                have_motion = true;
                zero_cmd_poll(now_ms);
            }
        }
        afe_cmd_poll();
        if (s_mpr_ready) {
            have_e = mpr121_read_filtered(&e0, &e1);
            if (have_e) {
                // 即時水位（0.9.9）：直立就收（移動中也收）。要在 cup_water_add_sample 之前，插拔後丟掉的讀值兩邊才一樣
                cup_water_live_add_sample(e0, !have_motion || motion.pose == CUP_POSE_UPRIGHT);
                // 沒有 IMU 時無法判斷姿態，就當作一直是直立靜止
                cup_water_add_sample(e0, have_motion ? motion.water_ok : true);
            }
        }
        // 給電腦校正工具的即時資料（工具寫入的新校正值也在這裡套用）
        tool_cmd_feed(&(tool_sample_t){
            .have_e = have_e, .e0 = e0, .e1 = e1,
            .have_motion = have_motion, .pose = motion.pose, .moving = motion.moving,
        });

        // ---- 喝水／加水事件（沒有 IMU 時看不出拿起放下，不偵測）----
        // 校正工具在用（60 秒內送過指令，BATLOG 不算）：暫停偵測；開始、結束都清掉基準（0.9.10）
        cup_event_set_paused(tool_cmd_active());
        if (have_motion) {
            float wpct = 0.0f;
            // have_e：這一輪電極有讀到。讀取失敗時水位是舊值，不拿去偵測（直立不動的規則要「連續好幾筆」都是新量到的）
            bool fresh = have_e && cup_water_get(&wpct) && !cup_water_holding();
            cup_event_t ev;
            if (cup_event_update(motion.pose, motion.moving, fresh, wpct, drink_log_clock_ms(), &ev)) {
                on_cup_event(&ev);
            }
        }
        drink_log_poll(false);
        led_policy(false);
        ble_cup_check_idle();
        if (tick % BATTERY_EVERY == 0) {
            bat_mv = battery_update();
        } else {
            battery_check_usb();
        }

        // ---- BLE 推送 ----
        if (have_motion && tick % ATTITUDE_EVERY == 0) {
            ble_cup_send_attitude(motion.pitch_deg, motion.roll_deg);
        }
        bool pose_changed = have_motion && motion.pose != last_sent_pose;
        if (have_motion && (pose_changed || tick % WATER_EVERY == 0)) {
            ble_cup_send_pose(motion.tilt_deg, (uint8_t)motion.pose, motion.moving);
            last_sent_pose = motion.pose;
        }
        if (tick % WATER_EVERY == 0) {
            float pct;
            if (cup_water_get(&pct)) {
                ble_cup_send_water(pct);
            }
        }
        // 即時水位（0.9.9，只給 App 顯示）：這一輪電極有讀到、而且直立（移動中也送；沒有 IMU 當成直立）。
        // 剛直立還沒收滿 3 筆、插拔後讀值還在跳時 cup_water_live_get 回傳 false，不送
        if (tick % ATTITUDE_EVERY == 0 && have_e && (!have_motion || motion.pose == CUP_POSE_UPRIGHT)) {
            float live;
            if (cup_water_live_get(&live)) {
                ble_cup_send_water_live(live);
            }
        }

        // App 剛連上／訂閱：1.5 秒後告訴它「活動中」
        if (ble_cup_subscribe_count() != sub_count) {
            sub_count = ble_cup_subscribe_count();
            state_resend_at = now_ms + SUBSCRIBE_RESEND_MS;
        }
        if (state_resend_at != 0 && (int32_t)(now_ms - state_resend_at) >= 0) {
            state_resend_at = 0;
            ble_cup_send_state(CUP_STATE_ACTIVE, (now_ms - active_since_ms) / 1000);
            if (have_motion) {
                detect_poll(false, true);
            }
        }
        // 偵測進度（0.9.10，0x09）：沒有 IMU 時不偵測，也不送
        if (have_motion) {
            detect_poll(false, false);
        }

        // ---- 休眠判斷 ----
        ble_cup_state_t bst = ble_cup_state();
        bool connected = (bst == BLE_CUP_CONNECTED || bst == BLE_CUP_SUBSCRIBED);
        if (connected && !was_connected) {
            connected_at_ms = now_ms;   // App 剛連上：從現在重新算閒置時間，讓 App 先看到 30 秒即時資料
        }
        was_connected = connected;
        // 閒置時間 = 從「最後一次移動」或「App 連上」（取較晚的）到現在
        uint32_t idle_ms = motion.still_ms;
        if (connected && now_ms - connected_at_ms < idle_ms) {
            idle_ms = now_ms - connected_at_ms;
        }
        int32_t sleep_left_ms = -1;
        if (have_motion) {   // 沒有 IMU（休眠後叫不醒）時不休眠
            // 校正工具連著、藍牙更新韌體中都不休眠
            if (idle_ms >= DOZE_IDLE_MS && !tool_cmd_active() && !ble_ota_active()) {
                zero_learn_on_rest();          // 靜靜放著 30 秒：學姿態零點
                doze_loop(idle_ms, &motion);   // 杯子被拿起才返回
                cup_water_live_reset();        // 即時水位的暫存是休眠前的讀值，重新收
                // 回到即時量測：重新開始計時，馬上補送一次姿態與水位
                tick = 0;
                last_sent_pose = CUP_POSE_UNKNOWN;
                active_since_ms = uptime_ms();
                connected_at_ms = active_since_ms;
                sub_count = ble_cup_subscribe_count();
                state_resend_at = 0;
                last_wake = xTaskGetTickCount();
                continue;
            }
            sleep_left_ms = (int32_t)(DOZE_IDLE_MS - idle_ms);
        }

        // ---- 序列埠顯示（校正工具連著時不印，避免和工具的 @ 回覆混在一起）----
        if (tick % PRINT_EVERY == 0 && !tool_cmd_active()) {
            if (row % LIVE_HEADER_EVERY == 0) {
                print_live_header();
            }
            char f_time[16], f_e0[8] = "--", f_e1[8] = "--", f_level[12] = "--", f_touch[16] = "--", f_irq[12] = "--";
            char f_p[12] = "--", f_r[12] = "--", f_t[12] = "--", f_pose[16] = "--", f_move[12] = "--";
            char f_bat[12] = "--", f_sleep[12] = "--", f_live[12] = "--";
            if (sleep_left_ms >= 0) {
                snprintf(f_sleep, sizeof(f_sleep), "%" PRId32 "s", (sleep_left_ms + 999) / 1000);
            }

            snprintf(f_time, sizeof(f_time), "%.1f", now_ms / 1000.0);
            if (s_mpr_ready) {
                if (have_e) {
                    snprintf(f_e0, sizeof(f_e0), "%u", e0);
                    snprintf(f_e1, sizeof(f_e1), "%u", e1);
                }
                uint8_t st[2];
                if (mpr121_read_touch(st)) {   // 讀觸碰狀態同時清除 MPR121 的 IRQ
                    bool t0 = st[0] & 0x01;
                    bool t1 = st[0] & 0x02;
                    snprintf(f_touch, sizeof(f_touch), "%s",
                             (st[1] & 0x80) ? "過電流" : (t0 && t1) ? "E0+E1" : t0 ? "E0" : t1 ? "E1" : "無");
                }
                snprintf(f_irq, sizeof(f_irq), "%" PRIu32, s_mpr_irq_count);
            }
            float pct;
            if (cup_water_get(&pct)) {
                snprintf(f_level, sizeof(f_level), "%.0f%s", pct, cup_water_holding() ? "*" : "");
            }
            float live;
            if (have_e && (!have_motion || motion.pose == CUP_POSE_UPRIGHT) && cup_water_live_get(&live)) {
                snprintf(f_live, sizeof(f_live), "%.0f", live);
            }
            if (have_motion) {
                snprintf(f_p, sizeof(f_p), "%+.1f", motion.pitch_deg);
                snprintf(f_r, sizeof(f_r), "%+.1f", motion.roll_deg);
                snprintf(f_t, sizeof(f_t), "%.1f", motion.tilt_deg);
                snprintf(f_pose, sizeof(f_pose), "%s", cup_pose_label(motion.pose));
                snprintf(f_move, sizeof(f_move), "%s", motion.moving ? "是" : "否");
            }
            if (bat_mv >= 0) {
                snprintf(f_bat, sizeof(f_bat), "%.2f", bat_mv / 1000.0f);
            }

            print_col(f_time, W_TIME, true);
            print_col(f_e0, W_E, true);
            print_col(f_e1, W_E, true);
            print_col(f_level, W_LEVEL, true);
            print_col(f_touch, W_TOUCH, true);
            print_col(f_irq, W_IRQ, true);
            printf(" |");
            print_col(f_p, W_ANG, true);
            print_col(f_r, W_ANG, true);
            print_col(f_t, W_ANG, true);
            print_col(f_pose, W_POSE, true);
            print_col(f_move, W_MOVE, true);
            printf(" |");
            print_col(f_bat, W_BAT, true);
            print_col(ble_state_word(ble_cup_state()), W_BLE, true);
            print_col(f_sleep, W_SLEEP, true);
            printf(" |");
            print_col(f_live, W_LIVE, true);
            printf("\n");
            fflush(stdout);
            row++;
        }

        tick++;
        xTaskDelayUntil(&last_wake, pdMS_TO_TICKS(SENSE_PERIOD_MS));
    }
}

/* ========================================================================== */
/*  主程式                                                                      */
/* ========================================================================== */
#if LED_DEMO
/* -------------------------------------------------------------------------- */
/*  RGB LED 開機測試：全暗 2 秒 → 藍色呼吸 9 秒 → 綠燈 3 秒 → 紅燈閃 5 秒 → 黃燈閃 2 下 → 全暗          */
/* -------------------------------------------------------------------------- */
static void led_demo_task(void *arg)
{
    (void)arg;
    static const char *TAG = "LED_DEMO";
    static const struct { led_pattern_t p; uint32_t ms; } k_steps[] = {
        { LED_OFF, 2000 },
        { LED_BREATH_BLUE, 9000 },
        { LED_GREEN, 3000 },
        { LED_BLINK_RED, 5000 },     // 閃完自己熄滅
        { LED_BLINK_YELLOW, 1500 },  // 閃 2 下約 1.2 秒，自己熄滅
        { LED_OFF, 0 },
    };
    size_t n = sizeof(k_steps) / sizeof(k_steps[0]);
    ESP_LOGI(TAG, "開始 RGB LED 燈號測試（共 %u 段）", (unsigned)n);
    for (size_t i = 0; i < n; i++) {
        if (k_steps[i].ms) {
            ESP_LOGI(TAG, "第 %u 段：%s，%.1f 秒", (unsigned)(i + 1), led_status_name(k_steps[i].p),
                     k_steps[i].ms / 1000.0);
        } else {
            ESP_LOGI(TAG, "第 %u 段：%s", (unsigned)(i + 1), led_status_name(k_steps[i].p));
        }
        led_status_set(k_steps[i].p);
        vTaskDelay(pdMS_TO_TICKS(k_steps[i].ms));
    }
    ESP_LOGI(TAG, "RGB LED 燈號測試結束");
    s_led_demo_running = false;
    vTaskDelete(NULL);
}
#endif

void app_main(void)
{
    // 這次開機是冷開機，還是從深度睡眠醒來（v6 起用 esp_sleep_get_wakeup_causes 的 bitmap）
    uint32_t causes = esp_sleep_get_wakeup_causes();
    bool by_motion = causes & BIT(ESP_SLEEP_WAKEUP_EXT1);
    bool by_timer = causes & BIT(ESP_SLEEP_WAKEUP_TIMER);
    s_woke_from_sleep = by_motion || by_timer;

    // NVS：喝水事件（drink_log.c）和 BLE 控制器的 PHY 校正資料都存在這裡，整個程式只初始化這一次。
    // 格式不相容時清掉重來（未確認的事件會不見，正常只有改分割表或 IDF 大改版才會發生）
    esp_err_t nvs_err = nvs_flash_init();
    bool nvs_erased = false;
    if (nvs_err == ESP_ERR_NVS_NO_FREE_PAGES || nvs_err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_err = nvs_flash_init();
        nvs_erased = true;
    }

    // USB Serial/JTAG：晶片重開後電腦要重新連上序列埠，先等一下以免開頭的輸出漏掉。
    // 從休眠醒來時跳過，盡快開始廣播
    if (!s_woke_from_sleep) {
        vTaskDelay(pdMS_TO_TICKS(3000));
    }

    printf("\n\n");
    print_rule('=');
    printf("  smart_cup 硬體接線測試（XIAO ESP32-C6）\n");
    printf("  SDA=D4(GPIO22)  SCL=D5(GPIO23)  IMU INT=D1(GPIO1)  MPR121 IRQ=D2(GPIO2)  電池=D0(GPIO0)  插電=D3(GPIO21)\n");
    print_rule('=');
    if (!s_woke_from_sleep && nvs_err == ESP_OK) {
        hydro_load();   // 冷開機：今天累積的喝水量從 flash 讀回來（對時後不是同一天就歸零）
    }
    vbus_sense_init();   // D3 插電偵測（要在第一次 battery_update 之前）
    // RGB LED（D8／D9／D10），亮燈規則見 led_policy
    if (led_status_init() == ESP_OK) {
#if LED_DEMO
        if (!s_woke_from_sleep) {
            s_led_demo_running = true;
            xTaskCreate(led_demo_task, "led_demo", 3072, NULL, 2, NULL);
        }
#endif
    }
    if (nvs_err != ESP_OK) {
        printf("  警告：NVS 初始化失敗（%s），喝水事件不會存進 flash、BLE 可能也起不來\n", esp_err_to_name(nvs_err));
    } else if (nvs_erased) {
        printf("  警告：NVS 格式不相容，已清空（之前未確認的喝水事件不見了）\n");
    }
    if (s_woke_from_sleep) {
        printf("  從休眠喚醒（累計睡過 %" PRIu32 " 次）：%s\n", s_sleep_count,
               by_motion ? "杯子被拿起或晃動（IMU → D1）" : "計時器定期喚醒");
    }

    // GPIO 中斷服務（D1、D2 的計數都靠它）
    esp_err_t err = gpio_install_isr_service(0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        printf("警告：GPIO 中斷服務安裝失敗（%s），INT/IRQ 計數會是 0\n", esp_err_to_name(err));
    }

    printf("[1/6] I2C 掃描 0x%02X～0x%02X …\n", I2C_SCAN_FIRST, I2C_SCAN_LAST);
    test_i2c_scan();

    printf("[2/6] MPR121 重置與設定 …\n");
    test_mpr121();

    printf("[3/6] IMU 識別與設定 …\n");
    test_imu_id();
    if (!s_woke_from_sleep) {
        printf("      IMU 靜止加速度（請讓板子保持不動）…\n");
        test_imu_accel();
        printf("[4/6] IMU INT 中斷計數 1 秒 …\n");
        test_imu_int();
    } else {
        // 醒來時杯子可能正在動，靜止測試沒意義；INT 測試要 1 秒，也略過。
        // D1 仍要設成輸入（gpio_config 會把喚醒時用過的 LP IO 切回一般 GPIO），休眠前要讀它的電位
        gpio_config_t io = {
            .pin_bit_mask = 1ULL << PIN_IMU_INT,
            .mode = GPIO_MODE_INPUT,
            .pull_up_en = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_ENABLE,
            .intr_type = GPIO_INTR_DISABLE,
        };
        (void)gpio_config(&io);
        item_set(&s_items[IT_IMU_ACC], ST_MANUAL, "從休眠喚醒，略過");
        if (by_motion) {
            item_set(&s_items[IT_IMU_INT], ST_PASS, "D1 成功把 ESP32 從休眠叫醒");
        } else {
            item_set(&s_items[IT_IMU_INT], ST_MANUAL, "從休眠喚醒，略過");
        }
    }

    printf("[5/6] 電池電壓 …\n");
    test_battery();

    printf("[6/6] MPR121 IRQ 計數準備 …\n");
    setup_mpr_irq();

    print_summary();
    printf("  提示：在 monitor 按 Ctrl+T 再按 Ctrl+R 可以重開機，重新跑一次測試\n");

    // 姿態零點：冷開機時杯子應該直立放在桌上。從休眠醒來時沿用 RTC 記憶體裡的零點
    //（醒來時杯子可能拿在手上，不能重新歸零）
    if (!s_woke_from_sleep || !cup_motion_has_zero()) {
        if (!zero_nvs_load()) {   // 0.9.4 起：先用 flash 存的（放著時學到的），沒有才用開機這一刻
            motion_zero();
        }
    }

#if CONFIG_PM_ENABLE
    // 電源管理：沒事做時 CPU 降到 40 MHz、自動淺眠（BLE 控制器會在連線事件之間一起睡）。
    // 接著電腦 USB 時不會淺眠（CONFIG_USJ_NO_AUTO_LS_ON_CONNECTION），序列埠才不會斷
    esp_pm_config_t pm = {
        .max_freq_mhz = CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ,
        .min_freq_mhz = CONFIG_XTAL_FREQ,
        .light_sleep_enable = true,
    };
    err = esp_pm_configure(&pm);
    if (err != ESP_OK) {
        printf("  電源管理設定失敗（%s），不會自動淺眠\n", esp_err_to_name(err));
    }
#endif

    // 喝水事件：載入 flash 裡還沒被 App 確認的事件（BLE 啟動前，一連上就能補傳）
    if (nvs_err == ESP_OK) {
        drink_log_init(s_woke_from_sleep);
    }

    // 水位校正值（flash 裡有就用，沒有用預設）、電腦校正工具的序列埠指令（tools/cup_tool.py）
    tool_cmd_init();

    // 從哪個分割區開機、是不是藍牙更新後試用中的新韌體
    ble_ota_print_boot_info();

    // BLE：廣播 SmartCup-XXXX，App 連上並訂閱後開始推送水位、姿態
    err = ble_cup_init();
    if (err != ESP_OK) {
        printf("  BLE 初始化失敗（%s），只有序列埠顯示\n", esp_err_to_name(err));
    }

    live_loop();
}
