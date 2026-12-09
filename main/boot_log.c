/*
 * 開機紀錄：每次開機（深度睡眠醒來不算）記下重開機原因，和重開機「之前」最後一次量到的電池、插電狀態。
 * 查「插拔電源會重開機」用：
 *   - BROWNOUT（電壓掉太低）、POWERON（完全斷電）、USB（電腦送重設）、PANIC／WDT（當機）分得出來
 *   - 重開機前的狀態放 RTC_NOINIT 記憶體：沒完全斷電時會留著（prev 有值），完全斷電就沒有
 * 最近 BOOT_LOG_N 筆存 NVS（"bootlog"/"r"），校正工具指令 BOOTLOG 讀；PING 的 @PONG 也帶這次的原因（rst=）
 */
#include "boot_log.h"

#include <stdio.h>
#include <string.h>

#include "esp_attr.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "nvs.h"

#define BOOT_LOG_N      8
#define PREV_MAGIC      0xB007CAFEu

typedef struct {
    uint32_t magic;
    uint32_t uptime_s;      // 上次（重開機前）最後一次記錄時開機了幾秒
    int16_t bat_mv;
    uint8_t vbus;
    uint8_t usb;
} prev_state_t;

typedef struct {
    uint8_t reason;         // esp_reset_reason_t
    uint8_t prev_ok;        // 1 = 重開機前的狀態有留下來（沒有完全斷電）
    uint8_t prev_vbus;
    uint8_t prev_usb;
    int16_t prev_mv;
    int16_t boot_mv;        // 開機後第一次量到的電池
    uint32_t prev_up_s;
    uint8_t boot_vbus;
    uint8_t boot_usb;
    uint16_t seq;           // 第幾次開機（只算有記錄的）
} boot_rec_t;

static RTC_NOINIT_ATTR prev_state_t s_prev;
static boot_rec_t s_recs[BOOT_LOG_N];   // [0] = 最新
static uint8_t s_n;
static esp_reset_reason_t s_reason = ESP_RST_UNKNOWN;
static bool s_recorded;

const char *boot_log_reason_name(int r)
{
    switch ((esp_reset_reason_t)r) {
    case ESP_RST_POWERON:   return "POWERON";
    case ESP_RST_EXT:       return "EXT";
    case ESP_RST_SW:        return "SW";
    case ESP_RST_PANIC:     return "PANIC";
    case ESP_RST_INT_WDT:   return "INT_WDT";
    case ESP_RST_TASK_WDT:  return "TASK_WDT";
    case ESP_RST_WDT:       return "WDT";
    case ESP_RST_DEEPSLEEP: return "DEEPSLEEP";
    case ESP_RST_BROWNOUT:  return "BROWNOUT";
    case ESP_RST_SDIO:      return "SDIO";
    case ESP_RST_USB:       return "USB";
    case ESP_RST_JTAG:      return "JTAG";
    case ESP_RST_EFUSE:     return "EFUSE";
    case ESP_RST_PWR_GLITCH: return "PWR_GLITCH";
    case ESP_RST_CPU_LOCKUP: return "CPU_LOCKUP";
    default:                return "UNKNOWN";
    }
}

const char *boot_log_this_reason(void)
{
    return boot_log_reason_name(s_reason);
}

void boot_log_note(int bat_mv, bool vbus, bool usb)
{
    s_prev.uptime_s = (uint32_t)(esp_timer_get_time() / 1000000);
    s_prev.bat_mv = (int16_t)bat_mv;
    s_prev.vbus = vbus;
    s_prev.usb = usb;
    s_prev.magic = PREV_MAGIC;
}

void boot_log_record(int bat_mv, bool vbus, bool usb)
{
    if (s_recorded) {
        return;
    }
    s_recorded = true;
    s_reason = esp_reset_reason();
    bool prev_ok = (s_prev.magic == PREV_MAGIC);

    nvs_handle_t h;
    size_t len = sizeof(s_recs);
    if (nvs_open("bootlog", NVS_READWRITE, &h) != ESP_OK) {
        return;
    }
    if (nvs_get_blob(h, "r", s_recs, &len) == ESP_OK && len == sizeof(s_recs)) {
        s_n = 0;
        while (s_n < BOOT_LOG_N && s_recs[s_n].seq != 0) {
            s_n++;
        }
    } else {
        memset(s_recs, 0, sizeof(s_recs));
        s_n = 0;
    }
    if (s_reason == ESP_RST_DEEPSLEEP) {
        nvs_close(h);   // 深度睡眠醒來是正常的，不佔紀錄（也不寫 flash）
        return;
    }
    boot_rec_t r = {
        .reason = (uint8_t)s_reason,
        .prev_ok = prev_ok,
        .prev_vbus = prev_ok ? s_prev.vbus : 0,
        .prev_usb = prev_ok ? s_prev.usb : 0,
        .prev_mv = prev_ok ? s_prev.bat_mv : -1,
        .boot_mv = (int16_t)bat_mv,
        .prev_up_s = prev_ok ? s_prev.uptime_s : 0,
        .boot_vbus = vbus,
        .boot_usb = usb,
    };
    s_prev.magic = 0;   // 這次的狀態之後由 boot_log_note 重新填
    r.seq = (uint16_t)((s_n ? s_recs[0].seq : 0) + 1);
    if (r.seq == 0) {
        r.seq = 1;
    }
    memmove(&s_recs[1], &s_recs[0], sizeof(boot_rec_t) * (BOOT_LOG_N - 1));
    s_recs[0] = r;
    if (s_n < BOOT_LOG_N) {
        s_n++;
    }
    nvs_set_blob(h, "r", s_recs, sizeof(s_recs));
    nvs_commit(h);
    nvs_close(h);
    printf("[開機] 重開機原因 %s；重開機前：%s\n", boot_log_reason_name(r.reason),
           prev_ok ? "有留下狀態（沒完全斷電）" : "沒有留下狀態（完全斷電或第一次開機）");
    if (prev_ok) {
        printf("        重開機前 %" PRIu32 " 秒時：電池 %d mV、%s%s\n", r.prev_up_s, r.prev_mv,
               r.prev_vbus ? "有插電" : "沒插電", r.prev_usb ? "、USB 接著電腦" : "");
    }
}

int boot_log_count(void)
{
    return s_n;
}

bool boot_log_format(int i, char *buf, size_t n)
{
    if (i < 0 || i >= s_n) {
        return false;
    }
    const boot_rec_t *r = &s_recs[i];
    if (r->prev_ok) {
        snprintf(buf, n, "#%u %s prev[up=%" PRIu32 "s mv=%d vbus=%u usb=%u] boot[mv=%d vbus=%u usb=%u]",
                 (unsigned)r->seq, boot_log_reason_name(r->reason), r->prev_up_s, r->prev_mv,
                 (unsigned)r->prev_vbus, (unsigned)r->prev_usb, r->boot_mv, (unsigned)r->boot_vbus,
                 (unsigned)r->boot_usb);
    } else {
        snprintf(buf, n, "#%u %s prev[-] boot[mv=%d vbus=%u usb=%u]", (unsigned)r->seq,
                 boot_log_reason_name(r->reason), r->boot_mv, (unsigned)r->boot_vbus, (unsigned)r->boot_usb);
    }
    return true;
}
