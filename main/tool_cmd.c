#include "tool_cmd.h"

#include <stdio.h>
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>
#include <inttypes.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "nvs.h"
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"

#include "ble_gatt_svr.h"
#include "drink_log.h"
#include "led_status.h"
#include "cup_state.h"
#include "boot_log.h"

/* ========================================================================== */
/*  可調參數                                                                    */
/* ========================================================================== */
#define TOOL_KEEPAWAKE_MS       60000   // 最後一個指令之後多久內不休眠（工具連著時每 20 秒送一次 PING）
#define TOOL_LIVE_EVERY_MS      500     // LIVE 1 時多久送一筆 @LIVE
#define TOOL_MEASURE_MIN_MS     1000
#define TOOL_MEASURE_MAX_MS     30000
#define TOOL_FRESH_WAIT_MS      3000    // MEASURE 開始前最多等多久拿到新資料（休眠中要先醒來）
#define TOOL_APPLY_WAIT_MS      2000    // 新校正值最多等多久讓主迴圈套用
#define TOOL_LINE_MAX           64
#define TOOL_BATLOG_N           720     // 電池紀錄幾筆（每筆 8 bytes）：休眠中 30 秒一筆 = 6 小時，活動中 10 秒一筆 = 2 小時
#define TOOL_BATLOG_PER_LINE    7       // BATLOG 一次回幾筆（一行要放得進一個 Notify：MTU 185 時最多 182 bytes）
#define TOOL_BLE_QUEUE_LEN      4       // 藍牙收到、還沒處理的指令（一次一個指令，校正工具等回覆才送下一個）
#define TOOL_TASK_STACK         4096

#define NVS_NS                  "cupcal"
#define KEY_EMPTY               "e0_empty"
#define KEY_FULL                "e0_full"
#define KEY_PTS                 "pts"       // 電子秤對照表（0.9.7 起）：nvs_pts_t
#define KEY_CDC                 "e0_cdc"    // 校正時電極0 的充電電流（0.9.5 起；沒有這個 = 16 µA 時量的）
#define KEY_PLUG                "plugoff"   // 插線偏移（0.9.8 起，插拔時自動學的）：nvs_plug_t
#define KEY_PCAL                "plugcal"   // 插線校正（0.9.8 起，工具量的）：nvs_pcal_t

/* ========================================================================== */
/*  狀態                                                                        */
/* ========================================================================== */
// 主迴圈（tool_cmd_feed）和背景工作共用，用 spinlock 保護
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static tool_sample_t s_sample;
static uint32_t s_sample_seq;           // 每 feed 一次加 1，用來判斷「有新資料」
static bool s_pending_cal;              // 工具寫入的新校正值，等主迴圈套用
static uint16_t s_pending_empty, s_pending_full;
static bool s_pending_pts;              // 工具寫入（或清掉）的電子秤對照表，等主迴圈套用
static cup_water_pts_t s_pending_pts_val;
static cup_water_pts_t s_pts_new;       // CALP BEGIN／ADD 收集中的表
static volatile bool s_pending_plug_reset;   // PLUG RESET：等主迴圈清掉學到的插線偏移
static volatile bool s_pending_pcal;         // PLUGCAL：等主迴圈套用插線校正
static cup_plug_cal_t s_pending_pcal_val;
static uint32_t s_applied_seq;          // 主迴圈每套用一次加 1

static volatile uint32_t s_last_cmd_ms;   // 32 bits：RISC-V 上一次讀寫完成，兩個 task 不會讀到一半
static volatile bool s_had_cmd;
static volatile int s_bat_mv = -1;      // 最近一次量到的電池電壓（main.c 給），@PONG 顯示用
static volatile uint8_t s_charge;       // cup_charge_state_t
static volatile bool s_live_usb;        // LIVE 1 是從 USB 下的：@LIVE 印到序列埠
static volatile bool s_live_ble;        // LIVE 1 是從藍牙下的：@LIVE 也用藍牙送（藍牙斷線就停）
static bool s_reply_ble;                // 正在處理藍牙來的指令：回覆也用藍牙送（只在 tool task 裡用）
static bool s_usb_ok;                   // USB 序列埠驅動裝好了
static QueueHandle_t s_ble_q;           // 藍牙（NimBLE host task）→ tool task 的指令
static bool s_cal_from_nvs;             // 目前的校正值是 NVS 來的（不是預設值）

// 電池紀錄：環狀，s_batlog_total = 總共記過幾筆（也是下一筆的序號），只有最近 TOOL_BATLOG_N 筆還在
typedef struct {
    uint32_t t_s;     // drink_log_clock_ms() / 1000
    int16_t mv;       // 電池電壓，-1 = 讀不到
    uint8_t flags;    // bit0 USB 接著電腦、bit1 休眠中、bit2-3 充電判斷（cup_charge_state_t）
    uint8_t reserved;
} batlog_t;
static batlog_t s_batlog[TOOL_BATLOG_N];
static uint32_t s_batlog_total;

/* ========================================================================== */
/*  小工具                                                                      */
/* ========================================================================== */
static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

// @ 開頭的回覆一次印完整行，避免被主迴圈的輸出切開
static void reply(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void reply(const char *fmt, ...)
{
    char buf[200];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    flockfile(stdout);
    fputs(buf, stdout);
    fputc('\n', stdout);
    fflush(stdout);
    funlockfile(stdout);
    if (s_reply_ble) {
        ble_cup_tool_notify(buf);   // 藍牙來的指令：同一行也用 Notify 回（0.8.0 起）
    }
}

static const char *pose_word(cup_pose_t p)
{
    switch (p) {
    case CUP_POSE_UPRIGHT:  return "upright";
    case CUP_POSE_TILTED:   return "tilted";
    case CUP_POSE_DRINKING: return "drinking";
    case CUP_POSE_LYING:    return "lying";
    default:                return "unknown";
    }
}

static void take_sample(tool_sample_t *out, uint32_t *seq)
{
    portENTER_CRITICAL(&s_lock);
    *out = s_sample;
    *seq = s_sample_seq;
    portEXIT_CRITICAL(&s_lock);
}

static void reply_cal(void)
{
    uint16_t e, f, de, df;
    cup_water_get_calibration(&e, &f);
    cup_water_default_calibration(&de, &df);
    cup_water_pts_t p;
    cup_water_get_points(&p);
    reply("@CAL empty=%u full=%u src=%s def_empty=%u def_full=%u pts=%u full_ml=%u",
          (unsigned)e, (unsigned)f, s_cal_from_nvs ? "nvs" : "default", (unsigned)de, (unsigned)df,
          (unsigned)p.n, (unsigned)(p.n ? p.full_ml : 0));
}

static void reply_pts(void)
{
    cup_water_pts_t p;
    cup_water_get_points(&p);
    char buf[160];
    int len = 0;
    buf[0] = 0;
    for (int i = 0; i < p.n && len < (int)sizeof(buf) - 12; i++) {
        len += snprintf(buf + len, sizeof(buf) - len, "%s%u:%u", i ? "," : "", (unsigned)p.e0[i], (unsigned)p.ml[i]);
    }
    reply("@CALP n=%u full_ml=%u pts=%s", (unsigned)p.n, (unsigned)p.full_ml, p.n ? buf : "-");
}

// 電子秤對照表交給主迴圈套用（n = 0 = 清掉），等它套用完
static bool apply_pts(const cup_water_pts_t *p)
{
    portENTER_CRITICAL(&s_lock);
    uint32_t before = s_applied_seq;
    s_pending_pts_val = *p;
    s_pending_pts = true;
    portEXIT_CRITICAL(&s_lock);
    uint32_t start = now_ms();
    while (now_ms() - start < TOOL_APPLY_WAIT_MS) {
        vTaskDelay(pdMS_TO_TICKS(20));
        portENTER_CRITICAL(&s_lock);
        bool done = s_applied_seq != before;
        portEXIT_CRITICAL(&s_lock);
        if (done) {
            return true;
        }
    }
    return false;
}

// 把新校正值交給主迴圈套用，等它套用完才回覆（主迴圈在休眠時最慢約 250 ms 醒來）
static bool apply_cal(uint16_t empty, uint16_t full)
{
    portENTER_CRITICAL(&s_lock);
    uint32_t before = s_applied_seq;
    s_pending_empty = empty;
    s_pending_full = full;
    s_pending_cal = true;
    portEXIT_CRITICAL(&s_lock);
    uint32_t start = now_ms();
    while (now_ms() - start < TOOL_APPLY_WAIT_MS) {
        vTaskDelay(pdMS_TO_TICKS(20));
        portENTER_CRITICAL(&s_lock);
        bool done = s_applied_seq != before;
        portEXIT_CRITICAL(&s_lock);
        if (done) {
            return true;
        }
    }
    return false;
}

/* ========================================================================== */
/*  NVS                                                                         */
/* ========================================================================== */
static esp_err_t nvs_save_cal(uint16_t empty, uint16_t full)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NS, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        return err;
    }
    err = nvs_set_u16(h, KEY_EMPTY, empty);
    if (err == ESP_OK) {
        err = nvs_set_u16(h, KEY_FULL, full);
    }
    if (err == ESP_OK) {
        err = nvs_set_u8(h, KEY_CDC, CUP_LEVEL_E0_CDC_UA);
    }
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);
    return err;
}

// flash 裡的電子秤對照表：連同量的時候電極0 的充電電流一起存（電流不同，讀值比例整個不一樣）
typedef struct {
    uint8_t cdc;
    cup_water_pts_t p;
} nvs_pts_t;

static esp_err_t nvs_save_pts(const cup_water_pts_t *p)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NS, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        return err;
    }
    if (p->n == 0) {
        err = nvs_erase_key(h, KEY_PTS);
        if (err == ESP_ERR_NVS_NOT_FOUND) {
            err = ESP_OK;
        }
    } else {
        nvs_pts_t v = { .cdc = CUP_LEVEL_E0_CDC_UA, .p = *p };
        err = nvs_set_blob(h, KEY_PTS, &v, sizeof(v));
    }
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);
    return err;
}

// flash 裡的插線偏移：和電極0 的充電電流一起存（電流不同，偏移也整個不一樣）
typedef struct {
    uint8_t cdc;
    cup_plug_offsets_t o;
} nvs_plug_t;

static esp_err_t nvs_save_plug(const cup_plug_offsets_t *o)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NS, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        return err;
    }
    if (o->have == 0) {
        err = nvs_erase_key(h, KEY_PLUG);
        if (err == ESP_ERR_NVS_NOT_FOUND) {
            err = ESP_OK;
        }
    } else {
        nvs_plug_t v = { .cdc = CUP_LEVEL_E0_CDC_UA, .o = *o };
        err = nvs_set_blob(h, KEY_PLUG, &v, sizeof(v));
    }
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);
    return err;
}

typedef struct {
    uint8_t cdc;
    cup_plug_cal_t c;
} nvs_pcal_t;

static esp_err_t nvs_save_pcal(const cup_plug_cal_t *c)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NS, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        return err;
    }
    if (!c->valid) {
        err = nvs_erase_key(h, KEY_PCAL);
        if (err == ESP_ERR_NVS_NOT_FOUND) {
            err = ESP_OK;
        }
    } else {
        nvs_pcal_t v = { .cdc = CUP_LEVEL_E0_CDC_UA, .c = *c };
        err = nvs_set_blob(h, KEY_PCAL, &v, sizeof(v));
    }
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);
    return err;
}

// 交給主迴圈套用（水位計算在主迴圈），最多等 1 秒
static bool apply_pcal(const cup_plug_cal_t *c)
{
    portENTER_CRITICAL(&s_lock);
    s_pending_pcal_val = *c;
    s_pending_pcal = true;
    portEXIT_CRITICAL(&s_lock);
    for (int i = 0; i < 20 && s_pending_pcal; i++) {
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    return !s_pending_pcal;
}

static void plug_off_text(char *buf, size_t len, const cup_plug_offsets_t *o, int k)
{
    if (o->have & (1u << k)) {
        snprintf(buf, len, "%.1f", (double)o->off[k]);
    } else {
        snprintf(buf, len, "-");
    }
}

static esp_err_t nvs_clear_cal(void)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NS, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        return err;
    }
    err = nvs_erase_all(h);
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);
    return err;
}

static void load_cal(void)
{
    nvs_handle_t h;
    uint16_t e = 0, f = 0;
    uint8_t cdc = 16;   // 沒存這個 key = 0.9.5 以前，用全域 16 µA 量的
    bool have = false;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) == ESP_OK) {
        have = nvs_get_u16(h, KEY_EMPTY, &e) == ESP_OK && nvs_get_u16(h, KEY_FULL, &f) == ESP_OK;
        (void)nvs_get_u8(h, KEY_CDC, &cdc);
        nvs_close(h);
    }
    uint16_t de, df;
    cup_water_default_calibration(&de, &df);
    if (have && cdc != CUP_LEVEL_E0_CDC_UA) {
        // 充電電流不同，讀值的比例整個不一樣，舊的校正值會差很多：不用，等重新校正
        printf("[校正] flash 裡的校正值（空杯 %u、滿杯 %u）是電極0 %u µA 時量的，現在是 %u µA，不能用，"
               "改用預設值，請重新校正\n", (unsigned)e, (unsigned)f, (unsigned)cdc, (unsigned)CUP_LEVEL_E0_CDC_UA);
        have = false;
    }
    nvs_pcal_t pc;
    size_t pcsz = sizeof(pc);
    if (nvs_open(NVS_NS, NVS_READONLY, &h) == ESP_OK) {
        if (nvs_get_blob(h, KEY_PCAL, &pc, &pcsz) == ESP_OK && pcsz == sizeof(pc) && pc.cdc == CUP_LEVEL_E0_CDC_UA &&
            cup_water_set_plug_cal(&pc.c) && pc.c.valid) {
            printf("[校正] 插線校正：沒插線 空杯 %.1f、滿杯 %.1f；插著線 空杯 %.1f、滿杯 %.1f\n", (double)pc.c.e,
                   (double)pc.c.f, (double)pc.c.ep, (double)pc.c.fp);
        }
        nvs_close(h);
    }
    nvs_plug_t pl;
    size_t psz = sizeof(pl);
    if (nvs_open(NVS_NS, NVS_READONLY, &h) == ESP_OK) {
        if (nvs_get_blob(h, KEY_PLUG, &pl, &psz) == ESP_OK && psz == sizeof(pl) && pl.cdc == CUP_LEVEL_E0_CDC_UA) {
            cup_water_set_plug_offsets(&pl.o);
            char a[12], b[12];
            plug_off_text(a, sizeof(a), &pl.o, CUP_PLUG_COMPUTER);
            plug_off_text(b, sizeof(b), &pl.o, CUP_PLUG_CHARGER);
            printf("[校正] 插線偏移：插電腦 %s、插充電頭 %s\n", a, b);
        }
        nvs_close(h);
    }
    nvs_pts_t v;
    size_t sz = sizeof(v);
    if (nvs_open(NVS_NS, NVS_READONLY, &h) == ESP_OK) {
        if (nvs_get_blob(h, KEY_PTS, &v, &sz) == ESP_OK && sz == sizeof(v)) {
            if (v.cdc != CUP_LEVEL_E0_CDC_UA) {
                printf("[校正] flash 裡的電子秤對照表是電極0 %u µA 時量的，現在是 %u µA，不能用，請重新量\n",
                       (unsigned)v.cdc, (unsigned)CUP_LEVEL_E0_CDC_UA);
            } else if (cup_water_set_points(&v.p)) {
                printf("[校正] 使用電子秤對照表：%u 點，100%% = %u mL（空杯讀值 %u → 滿杯 %u）\n", (unsigned)v.p.n,
                       (unsigned)v.p.full_ml, (unsigned)v.p.e0[0], (unsigned)v.p.e0[v.p.n - 1]);
            } else {
                printf("[校正] flash 裡的電子秤對照表不合理，不用\n");
            }
        }
        nvs_close(h);
    }
    if (have && cup_water_set_calibration(e, f)) {
        s_cal_from_nvs = true;
        printf("[校正] 使用 flash 裡的校正值：空杯 %u、滿杯 %u（程式預設 %u／%u）\n",
               (unsigned)e, (unsigned)f, (unsigned)de, (unsigned)df);
    } else {
        if (have) {
            printf("[校正] flash 裡的校正值不合理（空杯 %u、滿杯 %u），改用預設值\n", (unsigned)e, (unsigned)f);
        }
        printf("[校正] 使用程式預設的校正值：空杯 %u、滿杯 %u（可以用 tools/cup_tool.py 重新校正）\n",
               (unsigned)de, (unsigned)df);
    }
}

/* ========================================================================== */
/*  指令                                                                        */
/* ========================================================================== */
static void cmd_measure(uint32_t ms)
{
    if (ms < TOOL_MEASURE_MIN_MS || ms > TOOL_MEASURE_MAX_MS) {
        reply("@ERR MEASURE 的時間要在 %d～%d 毫秒", TOOL_MEASURE_MIN_MS, TOOL_MEASURE_MAX_MS);
        return;
    }
    // 先等一筆新資料（休眠中收到指令，主迴圈要先醒來）
    tool_sample_t s;
    uint32_t seq0, seq;
    take_sample(&s, &seq0);
    uint32_t start = now_ms();
    do {
        vTaskDelay(pdMS_TO_TICKS(50));
        take_sample(&s, &seq);
    } while (seq == seq0 && now_ms() - start < TOOL_FRESH_WAIT_MS);
    if (seq == seq0) {
        reply("@ERR 沒有即時資料（水杯還沒進入即時量測？）");
        return;
    }

    uint32_t n = 0, n_e = 0, still = 0;
    uint32_t sum0 = 0, sum1 = 0;
    uint16_t min0 = UINT16_MAX, max0 = 0, min1 = UINT16_MAX, max1 = 0;
    uint32_t last_seq = seq - 1;
    start = now_ms();
    while (now_ms() - start < ms) {
        s_last_cmd_ms = now_ms();   // 量測中保持清醒
        take_sample(&s, &seq);
        if (seq != last_seq) {
            last_seq = seq;
            n++;
            if (s.have_e) {
                n_e++;
                sum0 += s.e0;
                sum1 += s.e1;
                if (s.e0 < min0) min0 = s.e0;
                if (s.e0 > max0) max0 = s.e0;
                if (s.e1 < min1) min1 = s.e1;
                if (s.e1 > max1) max1 = s.e1;
            }
            if (s.have_motion && s.pose == CUP_POSE_UPRIGHT && !s.moving) {
                still++;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    if (n_e == 0) {
        reply("@ERR 量測期間讀不到 MPR121（電極0）");
        return;
    }
    float avg0 = (float)sum0 / n_e;
    float avg1 = (float)sum1 / n_e;
    // e0 是原始讀值（校正用）；pct 扣掉插線偏移後換算；plug = 量的時候插著線（0.9.8 起，校正工具會擋）
    reply("@MEAS n=%" PRIu32 " e0=%.1f e0min=%u e0max=%u e1=%.1f e1min=%u e1max=%u still=%" PRIu32
          " pct=%.1f plug=%d",
          n_e, avg0, (unsigned)min0, (unsigned)max0, avg1, (unsigned)min1, (unsigned)max1, still,
          cup_water_e0_to_pct(cup_water_correct(avg0)), cup_water_plugged() ? 1 : 0);
}

static void cmd_cal_set(const char *args)
{
    char *end;
    long e = strtol(args, &end, 10);
    long f = strtol(end, &end, 10);
    if (end == args || e < 0 || f < 0 || e > UINT16_MAX || f > UINT16_MAX) {
        reply("@ERR 用法：CAL SET <空杯讀值> <滿杯讀值>");
        return;
    }
    if (!cup_water_calibration_valid((uint16_t)e, (uint16_t)f)) {
        reply("@ERR 校正值不合理（滿杯要比空杯小至少 20、都在 0～1023）：空杯 %ld、滿杯 %ld", e, f);
        return;
    }
    esp_err_t err = nvs_save_cal((uint16_t)e, (uint16_t)f);
    if (err != ESP_OK) {
        reply("@ERR 寫入 flash 失敗（%s）", esp_err_to_name(err));
        return;
    }
    // 兩點校正會蓋掉電子秤對照表（不然換算還是用舊的表，新的空杯／滿杯不會生效）
    cup_water_pts_t none = { 0 };
    if (nvs_save_pts(&none) != ESP_OK || !apply_pts(&none)) {
        reply("@ERR 清掉電子秤對照表失敗");
        return;
    }
    if (!apply_cal((uint16_t)e, (uint16_t)f)) {
        reply("@ERR 已存進 flash，但主迴圈沒有回應（重開機後會生效）");
        return;
    }
    s_cal_from_nvs = true;
    printf("[校正] 新的校正值已存進 flash 並生效：空杯 %ld、滿杯 %ld\n", e, f);
    reply_cal();
}

static void cmd_cal_reset(void)
{
    esp_err_t err = nvs_clear_cal();
    if (err != ESP_OK) {
        reply("@ERR 清除 flash 的校正值失敗（%s）", esp_err_to_name(err));
        return;
    }
    uint16_t de, df;
    cup_water_default_calibration(&de, &df);
    cup_water_pts_t none = { 0 };
    cup_plug_cal_t no_pcal = { 0 };
    if (!apply_pts(&none) || !apply_cal(de, df) || !apply_pcal(&no_pcal)) {
        reply("@ERR 已清除 flash，但主迴圈沒有回應（重開機後會生效）");
        return;
    }
    s_cal_from_nvs = false;
    printf("[校正] 已清除 flash 的校正值，回到程式預設：空杯 %u、滿杯 %u\n", (unsigned)de, (unsigned)df);
    reply_cal();
}

// PLUG?：插線偏移（0.9.8）。plug = 現在插著線、pc = 插的是電腦、off = 現在扣掉的偏移、
// off_pc／off_chg = 學到的插電腦／插充電頭偏移（- = 還沒學過）。PLUG RESET 清掉學到的
static void reply_plug(void)
{
    cup_plug_offsets_t o;
    cup_water_get_plug_offsets(&o);
    char a[12], b[12];
    plug_off_text(a, sizeof(a), &o, CUP_PLUG_COMPUTER);
    plug_off_text(b, sizeof(b), &o, CUP_PLUG_CHARGER);
    cup_plug_cal_t c;
    cup_water_get_plug_cal(&c);
    char cal[48] = "-";
    if (c.valid) {
        snprintf(cal, sizeof(cal), "%.1f,%.1f,%.1f,%.1f", (double)c.e, (double)c.f, (double)c.ep, (double)c.fp);
    }
    reply("@PLUG plug=%d off=%.1f off_pc=%s off_chg=%s cal=%s", cup_water_plugged() ? 1 : 0,
          (double)cup_water_plug_offset(), a, b, cal);
}

// PLUGCAL <沒插線空杯×10> <沒插線滿杯×10> <插線空杯×10> <插線滿杯×10>：工具量的插線校正（存 flash、生效）；
// PLUGCAL CLEAR 清掉（回到插拔時自動學）
static void cmd_plugcal(const char *arg)
{
    while (*arg == ' ') arg++;
    cup_plug_cal_t c = { 0 };
    if (strcmp(arg, "CLEAR") != 0) {
        int e, f, ep, fp;
        if (sscanf(arg, "%d %d %d %d", &e, &f, &ep, &fp) != 4) {
            reply("@ERR 用法：PLUGCAL <空杯×10> <滿杯×10> <插線空杯×10> <插線滿杯×10>｜PLUGCAL CLEAR");
            return;
        }
        c = (cup_plug_cal_t){ .valid = true, .e = e / 10.0f, .f = f / 10.0f, .ep = ep / 10.0f, .fp = fp / 10.0f };
        if (!cup_water_plug_cal_valid(&c)) {
            reply("@ERR 插線校正不合理（空杯要比滿杯大 20 以上、插線前後差 ≤ 200）");
            return;
        }
    }
    esp_err_t err = nvs_save_pcal(&c);
    if (err != ESP_OK) {
        reply("@ERR 寫入 flash 失敗（%s）", esp_err_to_name(err));
        return;
    }
    if (!apply_pcal(&c)) {
        reply("@ERR 已存進 flash，但主迴圈沒有回應（重開機後會生效）");
        return;
    }
    printf("[校正] 插線校正%s\n", c.valid ? "已存進 flash 並生效" : "已清掉");
    reply_plug();
}

static void cmd_plug_reset(void)
{
    cup_plug_offsets_t none = { 0 };
    esp_err_t err = nvs_save_plug(&none);
    if (err != ESP_OK) {
        reply("@ERR 清除 flash 的插線偏移失敗（%s）", esp_err_to_name(err));
        return;
    }
    s_pending_plug_reset = true;
    for (int i = 0; i < 20 && s_pending_plug_reset; i++) {
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    if (s_pending_plug_reset) {
        reply("@ERR 已清除 flash，但主迴圈沒有回應（重開機後會生效）");
        return;
    }
    printf("[校正] 已清掉學到的插線偏移\n");
    reply_plug();
}

// CALP：電子秤對照表（校正工具 tools/cup_tool.py 的「電子秤（水量）」分頁用）。一行最多 63 bytes，所以一點一行：
//   CALP BEGIN → CALP ADD <讀值> <mL>（由空杯到滿杯）… → CALP END <100% 的 mL>（檢查、存 flash、生效）
//   CALP? 看目前的表；CALP CLEAR 清掉，回到空杯／滿杯兩點直線
static void cmd_calp(const char *arg)
{
    while (*arg == ' ') arg++;
    if (strcmp(arg, "BEGIN") == 0) {
        memset(&s_pts_new, 0, sizeof(s_pts_new));
        reply("@OK CALP BEGIN");
    } else if (strncmp(arg, "ADD", 3) == 0) {
        unsigned e, ml;
        if (sscanf(arg + 3, "%u %u", &e, &ml) != 2 || e > 1023 || ml > 60000) {
            reply("@ERR 用法：CALP ADD <讀值 0～1023> <mL>");
        } else if (s_pts_new.n >= CUP_WATER_MAX_PTS) {
            reply("@ERR 最多 %d 點", CUP_WATER_MAX_PTS);
        } else {
            s_pts_new.e0[s_pts_new.n] = (uint16_t)e;
            s_pts_new.ml[s_pts_new.n] = (uint16_t)ml;
            s_pts_new.n++;
            reply("@OK CALP ADD %u", (unsigned)s_pts_new.n);
        }
    } else if (strncmp(arg, "END", 3) == 0) {
        unsigned full;
        if (sscanf(arg + 3, "%u", &full) != 1) {
            reply("@ERR 用法：CALP END <100%% 的 mL>");
            return;
        }
        s_pts_new.full_ml = (uint16_t)full;
        if (s_pts_new.n == 0 || !cup_water_points_valid(&s_pts_new)) {
            reply("@ERR 對照表不合理（2～%d 點、讀值要一路變小、mL 要一路變大、讀值總共差 ≥ 20、100%% 的 mL 要在表裡）",
                  CUP_WATER_MAX_PTS);
            return;
        }
        esp_err_t err = nvs_save_pts(&s_pts_new);
        if (err != ESP_OK) {
            reply("@ERR 寫入 flash 失敗（%s）", esp_err_to_name(err));
            return;
        }
        if (!apply_pts(&s_pts_new)) {
            reply("@ERR 已存進 flash，但主迴圈沒有回應（重開機後會生效）");
            return;
        }
        printf("[校正] 電子秤對照表已存進 flash 並生效：%u 點，100%% = %u mL\n", (unsigned)s_pts_new.n,
               (unsigned)s_pts_new.full_ml);
        reply_pts();
    } else if (strcmp(arg, "CLEAR") == 0) {
        cup_water_pts_t none = { 0 };
        esp_err_t err = nvs_save_pts(&none);
        if (err != ESP_OK || !apply_pts(&none)) {
            reply("@ERR 清除失敗");
            return;
        }
        printf("[校正] 已清掉電子秤對照表，回到空杯／滿杯兩點直線\n");
        reply_pts();
    } else {
        reply("@ERR 用法：CALP BEGIN｜ADD <讀值> <mL>｜END <100%% 的 mL>｜CLEAR；CALP? 看目前的表");
    }
}

// ZERO：杯子現在直立放好 → 當姿態零點（主迴圈做：要靜止 ≥ 1 秒，3 秒內一直在動就失敗）
static volatile bool s_zero_req;
static volatile int s_zero_result;   // 0 = 還沒好、1 = 成功、2 = 失敗

bool tool_cmd_zero_requested(void)
{
    return s_zero_req;
}

void tool_cmd_zero_done(bool ok)
{
    s_zero_result = ok ? 1 : 2;
    s_zero_req = false;
}

static void reply_zero(const char *tag)
{
    cup_zero_t z;
    cup_motion_get_zero(&z);
    reply("%s pitch0=%.2f roll0=%.2f gyro0=%.2f,%.2f,%.2f learn_n=%u valid=%d", tag, z.pitch0, z.roll0, z.gx0, z.gy0,
          z.gz0, (unsigned)z.learn_n, cup_motion_has_zero() ? 1 : 0);
}

static void cmd_zero(void)
{
    s_zero_result = 0;
    s_zero_req = true;
    uint32_t start = now_ms();
    while (s_zero_result == 0 && now_ms() - start < 4000) {
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    s_zero_req = false;
    if (s_zero_result == 1) {
        reply_zero("@OK ZERO");
    } else {
        reply("@ERR ZERO 失敗：杯子一直在動（要直立放好、不要碰，靜止 1 秒以上）");
    }
}

// AFE <電流 µA> [充電時間代碼]：暫時改電極0 的充電電流（MPR121 0x5F，平常是 CUP_LEVEL_E0_CDC_UA，0 = 用全域的 16 µA）
// 和充電時間（0x6C 低 3 bits，0 = 用全域的 1 µs；1 = 0.5 µs、2 = 1 µs、3 = 2 µs、4 = 4 µs），不存 flash，重開機就回來。
// 用來試「空杯到滿杯讀值差多少」。主迴圈做（I2C 只有主迴圈在用）
static volatile bool s_afe_req;
static volatile int s_afe_result;    // 0 = 還沒好、1 = 成功、2 = 失敗
static volatile uint8_t s_afe_cdc, s_afe_cdt;
static volatile uint8_t s_afe_now_cdc = CUP_LEVEL_E0_CDC_UA, s_afe_now_cdt;   // 目前生效的值（主迴圈套用後更新）

bool tool_cmd_afe_requested(uint8_t *cdc_ua, uint8_t *cdt)
{
    if (!s_afe_req) {
        return false;
    }
    *cdc_ua = s_afe_cdc;
    *cdt = s_afe_cdt;
    return true;
}

void tool_cmd_afe_done(bool ok)
{
    if (ok) {
        s_afe_now_cdc = s_afe_cdc;
        s_afe_now_cdt = s_afe_cdt;
    }
    s_afe_result = ok ? 1 : 2;
    s_afe_req = false;
}

static void reply_afe(const char *tag)
{
    reply("%s cdc0=%u cdt0=%u（0 = 用全域：16 µA、1 µs）", tag, (unsigned)s_afe_now_cdc, (unsigned)s_afe_now_cdt);
}

static void cmd_afe(const char *arg)
{
    unsigned cdc = 0, cdt = s_afe_now_cdt;
    int n = sscanf(arg, "%u %u", &cdc, &cdt);
    if (n < 1 || cdc > 63 || cdt > 7) {
        reply("@ERR 用法：AFE <電流 0～63 µA> [充電時間 0～7]（0 = 用全域設定）");
        return;
    }
    s_afe_cdc = (uint8_t)cdc;
    s_afe_cdt = (uint8_t)cdt;
    s_afe_result = 0;
    s_afe_req = true;
    uint32_t start = now_ms();
    while (s_afe_result == 0 && now_ms() - start < 3000) {
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    s_afe_req = false;
    if (s_afe_result == 1) {
        reply_afe("@OK AFE");
    } else {
        reply("@ERR AFE 失敗（寫 MPR121 失敗或主迴圈沒回應）");
    }
}

// LED <OFF|BLUE|GREEN|RED|YELLOW> [紅% 綠%]：測試燈號（亮燈規則下一次改變時會蓋掉）。
// YELLOW 後面給比例 = 暫時改黃色的紅、綠比例再閃（不存 flash）
static void cmd_led(const char *arg)
{
    static const struct { const char *name; led_pattern_t p; } k_map[] = {
        { "OFF", LED_OFF }, { "BLUE", LED_BREATH_BLUE }, { "GREEN", LED_GREEN },
        { "RED", LED_BLINK_RED }, { "YELLOW", LED_BLINK_YELLOW },
    };
    while (*arg == ' ') arg++;
    for (size_t i = 0; i < sizeof(k_map) / sizeof(k_map[0]); i++) {
        size_t n = strlen(k_map[i].name);
        if (strncmp(arg, k_map[i].name, n) == 0 && (arg[n] == 0 || arg[n] == ' ')) {
            int r, g;
            if (k_map[i].p == LED_BLINK_YELLOW && sscanf(arg + n, "%d %d", &r, &g) == 2) {
                led_status_set_yellow(r, g);
            }
            led_status_set(k_map[i].p);
            reply("@OK LED %s", led_status_name(k_map[i].p));
            return;
        }
    }
    reply("@ERR 用法：LED OFF|BLUE|GREEN|RED|YELLOW [紅%% 綠%%]");
}

static void cmd_help(void)
{
    flockfile(stdout);
    printf("校正工具指令（一行一個，Enter 結束）：\n"
           "  PING                 確認連線、看韌體版本與校正值\n"
           "  CAL?                 看目前的校正值\n"
           "  CAL SET <空杯> <滿杯>  寫入新的校正值（存 flash、馬上生效）\n"
           "  CAL RESET            清掉 flash 的校正值（含電子秤對照表），回到程式預設\n"
           "  CALP BEGIN／ADD <讀值> <mL>／END <100%% mL>／CLEAR／CALP?  電子秤對照表\n"
           "  PLUG? / PLUG RESET    插線偏移（插著線時扣掉）／清掉學到的\n"
           "  PLUGCAL <e f ep fp ×10>／CLEAR  插線校正（空杯、滿杯，沒插線／插著線）\n"
           "  MEASURE <毫秒>        量一段時間的電極平均（1000～30000）\n"
           "  LIVE 1 / LIVE 0      每 0.5 秒送即時讀值 / 停止\n"
           "  BATLOG <序號>        讀電池紀錄（從這個序號開始，一次最多 7 筆）\n"
           "  ZERO                 杯子直立放好後送：現在的姿態當零點（存 flash）\n"
           "  ZERO?                看目前的姿態零點、自動學過幾次\n"
           "  BOOTLOG              看最近 8 次重開機的原因和當時的電池、插電狀態\n"
           "  LED <OFF|BLUE|GREEN|RED|YELLOW> [紅%% 綠%%]  測試燈號；YELLOW 可暫時改紅綠比例\n"
           "  AFE <µA> [充電時間]   暫時改電極0 的充電電流／時間（不存 flash）；AFE? 看目前的值\n");
    fflush(stdout);
    funlockfile(stdout);
}

// @BATLOG from=<第一筆的序號> next=<下次要的序號> now=<現在，秒> d=<秒>,<mV>,<旗標>;...
// 要的序號太舊（已經被蓋掉）就從還在的最舊一筆開始；from == next 代表沒有新的
static void cmd_batlog(uint32_t from)
{
    batlog_t rec[TOOL_BATLOG_PER_LINE];
    portENTER_CRITICAL(&s_lock);
    uint32_t total = s_batlog_total;
    uint32_t oldest = total > TOOL_BATLOG_N ? total - TOOL_BATLOG_N : 0;
    if (from < oldest || from > total) {
        from = from > total ? total : oldest;
    }
    uint32_t n = total - from;
    if (n > TOOL_BATLOG_PER_LINE) {
        n = TOOL_BATLOG_PER_LINE;
    }
    for (uint32_t i = 0; i < n; i++) {
        rec[i] = s_batlog[(from + i) % TOOL_BATLOG_N];
    }
    portEXIT_CRITICAL(&s_lock);

    char d[TOOL_BATLOG_PER_LINE * 18 + 1];
    size_t len = 0;
    d[0] = '\0';
    for (uint32_t i = 0; i < n && len < sizeof(d); i++) {
        len += (size_t)snprintf(d + len, sizeof(d) - len, "%s%" PRIu32 ",%d,%u", i ? ";" : "", rec[i].t_s,
                                (int)rec[i].mv, (unsigned)rec[i].flags);
    }
    reply("@BATLOG from=%" PRIu32 " next=%" PRIu32 " now=%" PRIu32 " d=%s", from, from + n,
          drink_log_clock_ms() / 1000u, d);
}

static void handle_line(char *line, bool from_ble)
{
    // 去掉前後空白、轉大寫比對指令
    while (*line == ' ' || *line == '\t') line++;
    size_t len = strlen(line);
    while (len > 0 && (line[len - 1] == ' ' || line[len - 1] == '\t')) line[--len] = '\0';
    if (len == 0) {
        return;
    }
    for (char *p = line; *p; p++) {
        if (*p >= 'a' && *p <= 'z') *p = (char)(*p - 'a' + 'A');
    }
    if (strncmp(line, "BATLOG", 6) == 0) {
        // 讀電池紀錄不算「有人在用」：不讓水杯醒著，記錄時的耗電才和平常一樣
        cmd_batlog((uint32_t)strtoul(line + 6, NULL, 10));
        return;
    }
    s_last_cmd_ms = now_ms();
    s_had_cmd = true;

    if (strcmp(line, "PING") == 0) {
        uint16_t e, f;
        cup_water_get_calibration(&e, &f);
        reply("@PONG fw=%d.%d.%d name=%s empty=%u full=%u src=%s bat=%d chg=%u rst=%s up=%" PRIu32, CUP_FW_MAJOR,
              CUP_FW_MINOR, CUP_FW_PATCH, ble_cup_name()[0] ? ble_cup_name() : "-", (unsigned)e, (unsigned)f,
              s_cal_from_nvs ? "nvs" : "default", s_bat_mv, (unsigned)s_charge, boot_log_this_reason(),
              now_ms() / 1000);
    } else if (strcmp(line, "CAL?") == 0) {
        reply_cal();
    } else if (strncmp(line, "CAL SET", 7) == 0) {
        cmd_cal_set(line + 7);
    } else if (strcmp(line, "CAL RESET") == 0) {
        cmd_cal_reset();
    } else if (strncmp(line, "MEASURE", 7) == 0) {
        cmd_measure((uint32_t)strtoul(line + 7, NULL, 10));
    } else if (strcmp(line, "ZERO") == 0) {
        cmd_zero();
    } else if (strcmp(line, "ZERO?") == 0) {
        reply_zero("@ZERO");
    } else if (strcmp(line, "BOOTLOG") == 0) {
        char b[160];
        reply("@BOOTLOG n=%d（最新在前；prev = 重開機前最後一次量到的狀態，- = 完全斷電沒留下）", boot_log_count());
        for (int i = 0; boot_log_format(i, b, sizeof(b)); i++) {
            reply("@BOOT %s", b);
        }
    } else if (strcmp(line, "PLUG?") == 0) {
        reply_plug();
    } else if (strcmp(line, "PLUG RESET") == 0) {
        cmd_plug_reset();
    } else if (strncmp(line, "PLUGCAL", 7) == 0 && (line[7] == ' ' || line[7] == 0)) {
        cmd_plugcal(line + 7);
    } else if (strcmp(line, "CALP?") == 0) {
        reply_pts();
    } else if (strncmp(line, "CALP ", 5) == 0) {
        cmd_calp(line + 5);
    } else if (strcmp(line, "AFE?") == 0) {
        reply_afe("@AFE");
    } else if (strncmp(line, "AFE ", 4) == 0) {
        cmd_afe(line + 4);
    } else if (strncmp(line, "LED", 3) == 0 && (line[3] == ' ' || line[3] == 0)) {
        cmd_led(line + 3);
    } else if (strcmp(line, "LIVE 1") == 0) {
        if (from_ble) s_live_ble = true; else s_live_usb = true;
        reply("@OK LIVE 1");
    } else if (strcmp(line, "LIVE 0") == 0) {
        if (from_ble) s_live_ble = false; else s_live_usb = false;
        reply("@OK LIVE 0");
    } else if (strcmp(line, "HELP") == 0) {
        cmd_help();
    } else {
        reply("@ERR 不認得的指令：%s（輸入 HELP 看說明）", line);
    }
}

static void send_live(void)
{
    tool_sample_t s;
    uint32_t seq;
    take_sample(&s, &seq);
    if (!s.have_e) {
        return;
    }
    s_reply_ble = s_live_ble;
    reply("@LIVE e0=%u e1=%u pct=%.1f pose=%s moving=%d", (unsigned)s.e0, (unsigned)s.e1,
          cup_water_e0_to_pct(cup_water_correct((float)s.e0)), s.have_motion ? pose_word(s.pose) : "unknown",
          s.have_motion && s.moving ? 1 : 0);
    s_reply_ble = false;
}

static void tool_task(void *arg)
{
    char line[TOOL_LINE_MAX];
    size_t n = 0;
    bool overflow = false;
    uint32_t last_live = now_ms();
    char ble_line[TOOL_LINE_MAX];
    for (;;) {
        uint8_t buf[32];
        int r = 0;
        if (s_usb_ok) {
            r = usb_serial_jtag_read_bytes(buf, sizeof(buf), pdMS_TO_TICKS(100));
        } else {
            xQueuePeek(s_ble_q, ble_line, pdMS_TO_TICKS(100));   // 沒有 USB：只等藍牙的指令
        }
        // 藍牙來的指令（0.8.0 起）：一樣的處理，回覆也用藍牙送
        while (xQueueReceive(s_ble_q, ble_line, 0) == pdTRUE) {
            s_reply_ble = true;
            handle_line(ble_line, true);
            s_reply_ble = false;
        }
        for (int i = 0; i < r; i++) {
            char c = (char)buf[i];
            if (c == '\n' || c == '\r') {
                if (!overflow && n > 0) {
                    line[n] = '\0';
                    handle_line(line, false);
                } else if (overflow) {
                    reply("@ERR 指令太長");
                }
                n = 0;
                overflow = false;
            } else if (n < sizeof(line) - 1) {
                line[n++] = c;
            } else {
                overflow = true;
            }
        }
        bool live = s_live_usb || s_live_ble;
        if (live && tool_cmd_active() && now_ms() - last_live >= TOOL_LIVE_EVERY_MS) {
            last_live = now_ms();
            send_live();
        }
        if (live && !tool_cmd_active()) {
            s_live_usb = false;   // 工具不見了（拔線、關掉）就停止
            s_live_ble = false;
        }
    }
}

/* ========================================================================== */
/*  對外                                                                        */
/* ========================================================================== */
void tool_cmd_init(void)
{
    load_cal();

    // USB Serial/JTAG 驅動：才收得到電腦送來的指令。printf 也改走驅動
    // （沒接電腦或送不出去時最多等 50 ms 就丟掉，不會卡住；驅動本身不擋自動淺眠）
    usb_serial_jtag_driver_config_t cfg = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
    cfg.tx_buffer_size = 1024;
    esp_err_t err = usb_serial_jtag_driver_install(&cfg);
    if (err == ESP_OK) {
        usb_serial_jtag_vfs_use_driver();
        s_usb_ok = true;
    } else {
        printf("[校正] USB 序列埠驅動安裝失敗（%s），校正工具只能用藍牙\n", esp_err_to_name(err));
    }
    // 藍牙的指令（0.8.0 起）：BLE 的 callback 放進 queue，這個 task 處理
    s_ble_q = xQueueCreate(TOOL_BLE_QUEUE_LEN, TOOL_LINE_MAX);
    if (s_ble_q == NULL || xTaskCreate(tool_task, "tool_cmd", TOOL_TASK_STACK, NULL, 2, NULL) != pdPASS) {
        printf("[校正] 建立指令工作失敗，校正工具不能用\n");
    }
}

// 插線偏移：學到新的就存 flash；PLUG RESET 在這裡清（主迴圈的 task，和水位計算同一個）
static void plug_poll(void)
{
    if (s_pending_pcal) {
        cup_plug_cal_t c;
        portENTER_CRITICAL(&s_lock);
        c = s_pending_pcal_val;
        portEXIT_CRITICAL(&s_lock);
        (void)cup_water_set_plug_cal(&c);   // 指令那邊驗證過了
        cup_event_reset();                  // 插著線時的換算變了：舊的基準不能比（0.9.10）
        s_pending_pcal = false;
    }
    if (s_pending_plug_reset) {
        cup_plug_offsets_t none = { 0 };
        cup_water_set_plug_offsets(&none);
        (void)cup_water_plug_learned();
        cup_event_reset();
        s_pending_plug_reset = false;
    }
    if (cup_water_plug_learned()) {
        cup_plug_offsets_t o;
        cup_water_get_plug_offsets(&o);
        char a[12], b[12];
        plug_off_text(a, sizeof(a), &o, CUP_PLUG_COMPUTER);
        plug_off_text(b, sizeof(b), &o, CUP_PLUG_CHARGER);
        esp_err_t err = nvs_save_plug(&o);
        printf("[校正] 學到插線偏移：插電腦 %s、插充電頭 %s（%s）\n", a, b,
               err == ESP_OK ? "已存 flash" : esp_err_to_name(err));
    }
}

void tool_cmd_feed(const tool_sample_t *s)
{
    plug_poll();
    bool apply = false, apply_p = false;
    uint16_t e = 0, f = 0;
    static cup_water_pts_t p;   // 放 static：主迴圈的堆疊不用多 70 bytes
    portENTER_CRITICAL(&s_lock);
    s_sample = *s;
    s_sample_seq++;
    if (s_pending_cal) {
        apply = true;
        e = s_pending_empty;
        f = s_pending_full;
        s_pending_cal = false;
    }
    if (s_pending_pts) {
        apply_p = true;
        p = s_pending_pts_val;
        s_pending_pts = false;
    }
    portEXIT_CRITICAL(&s_lock);
    if (apply_p) {
        (void)cup_water_set_points(&p);   // 工具那邊驗證過了
        ble_cup_refresh_status();         // Device Status 的滿杯 mL 跟著變（0.9.10）
    }
    if (apply || apply_p) {
        if (apply) {
            (void)cup_water_set_calibration(e, f);   // 工具那邊驗證過了
        }
        // 換算方式變了，舊的基準和新的水位不能比：清掉，下一次放穩只建立基準、不產生事件（0.9.10）
        cup_event_reset();
        portENTER_CRITICAL(&s_lock);
        s_applied_seq++;
        portEXIT_CRITICAL(&s_lock);
    }
}

bool tool_cmd_active(void)
{
    return s_had_cmd && now_ms() - s_last_cmd_ms < TOOL_KEEPAWAKE_MS;
}

void tool_cmd_ble_line(const uint8_t *data, size_t len)
{
    if (s_ble_q == NULL) {
        return;
    }
    char line[TOOL_LINE_MAX];
    if (len >= sizeof(line)) {
        len = sizeof(line) - 1;   // 太長的截掉（之後會變成「不認得的指令」）
    }
    memcpy(line, data, len);
    while (len > 0 && (line[len - 1] == '\n' || line[len - 1] == '\r')) {
        len--;
    }
    line[len] = '\0';
    // 在 NimBLE host task 裡：不等，滿了就丟（校正工具一次只送一個指令、會等回覆）
    xQueueSend(s_ble_q, line, 0);
}

void tool_cmd_ble_disconnected(void)
{
    s_live_ble = false;
}

void tool_cmd_set_battery(int bat_mv, uint8_t charge)
{
    s_bat_mv = bat_mv;
    s_charge = charge;
}

void tool_cmd_log_battery(uint32_t t_ms, int bat_mv, bool usb_host, bool doze, uint8_t charge)
{
    batlog_t r = {
        .t_s = t_ms / 1000u,
        .mv = (int16_t)(bat_mv < -1 ? -1 : (bat_mv > 32767 ? 32767 : bat_mv)),
        .flags = (uint8_t)((usb_host ? 1u : 0u) | (doze ? 2u : 0u) | ((charge & 3u) << 2)),
        .reserved = 0,
    };
    portENTER_CRITICAL(&s_lock);
    s_batlog[s_batlog_total % TOOL_BATLOG_N] = r;
    s_batlog_total++;
    portEXIT_CRITICAL(&s_lock);
}
