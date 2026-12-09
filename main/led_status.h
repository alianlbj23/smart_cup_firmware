#pragma once
/*
 * RGB LED 燈號（共陰極模組，模組上已有限流電阻；輸出高電位 = 亮）
 *   R → D8（GPIO19）、G → D9（GPIO20）、B → D10（GPIO18）
 * 用 LEDC PWM 控制亮度；閃爍、呼吸由背景 task 和 LEDC 硬體漸變處理，led_status_set 馬上返回、不會卡住主程式。
 */
#include <stdbool.h>
#include "esp_err.h"

typedef enum {
    LED_OFF = 0,           // 全暗
    LED_BREATH_BLUE,       // 藍色呼吸燈（約 3 秒一個循環，硬體漸變）
    LED_GREEN,             // 綠燈恆亮
    LED_BLINK_RED,         // 紅燈閃爍：每秒 1 次，5 秒後自動熄滅
    LED_BLINK_YELLOW,      // 黃燈閃 2 下後熄滅（黃 = 紅 + 綠，比例見 led_status.c 最上面）
    LED_PATTERN_COUNT,
} led_pattern_t;

// 設定 LEDC、開背景 task。開機時呼叫一次；失敗時之後的 led_status_set 什麼都不做
esp_err_t led_status_init(void);

// 換燈號：馬上換成新的（正在閃的、正在呼吸的直接停掉），不等待。任何 task 都可以呼叫
void led_status_set(led_pattern_t pattern);

// 目前的燈號（閃完自動熄滅後是 LED_OFF）
led_pattern_t led_status_get(void);

// 燈號名稱（log 用）
const char *led_status_name(led_pattern_t pattern);

// 暫時改黃色的紅、綠比例（0～100%，不存 flash，重開機恢復 led_status.c 的 LED_YELLOW_*_PCT）。調顏色用
void led_status_set_yellow(int r_pct, int g_pct);

// 準備睡眠：停掉燈號、關掉 LEDC，三支腳改成一般 GPIO 輸出低電位，並關閉內部上拉／下拉（避免睡眠時漏電）。
// 之後再呼叫 led_status_set（不是 LED_OFF）會自動重新接回 LEDC
void led_status_prepare_sleep(void);
