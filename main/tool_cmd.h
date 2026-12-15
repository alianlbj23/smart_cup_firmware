/*
 * tool_cmd — 給電腦校正工具（tools/cup_tool.py）用的指令：USB 序列埠（韌體 0.5.0 起）或藍牙（0.8.0 起，
 *            Service 3c8b0020／特徵值 0021：Write 一行指令，Notify 一行 @ 回覆）
 *
 *   水位校正值存在 NVS（namespace "cupcal"），開機時載入；沒存過就用 cup_state.c 的預設值。
 *   電腦送一行文字指令（\n 或 \r 結尾），水杯回一行「@」開頭的結果：
 *     PING                    → @PONG fw=0.5.0 name=SmartCup-XXXX empty=480 full=356 src=nvs
 *     CAL?                    → @CAL empty=480 full=356 src=nvs|default def_empty=480 def_full=356
 *     CAL SET <空杯> <滿杯>   → 存進 NVS、馬上生效，回 @CAL …；不合理的值回 @ERR
 *     CAL RESET               → 清掉 NVS 的校正值，回到預設值，回 @CAL …
 *     MEASURE <毫秒>          → 量一段時間（1000～30000 ms）的電極平均，
 *                               回 @MEAS n= e0= e0min= e0max= e1= e1min= e1max= still= pct=
 *     LIVE 1 / LIVE 0         → 每 0.5 秒送 @LIVE e0= e1= pct= pose= moving=（即時顯示用）
 *     HELP                    → 指令說明（給人看）
 *   錯誤回 @ERR <原因>。
 *
 *   收到任何指令後 TOOL_KEEPAWAKE_MS（60 秒）內不休眠（休眠中會醒來），量測才有即時資料；
 *   這段期間 main.c 不印序列埠表格，避免和 @ 開頭的回覆混在同一行，也不偵測喝水／加水（0.9.10：
 *   校正時倒水、倒掉、拿來拿去都不算；開始、結束都清掉基準，見 cup_state.h 的 cup_event_set_paused）。
 *   校正值、電子秤對照表、插線校正一套用就 cup_event_reset()（換算變了，舊的基準不能比）。
 *   BATLOG 不算「有人在用」（tools/bat_log.py 一連就是好幾個小時，不能讓偵測停那麼久）；
 *   只訂閱藍牙校正的特徵值、沒送指令也不算（bat_log.py 也會訂閱）。
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "cup_state.h"

// 開機時呼叫一次（nvs_flash_init 之後）：從 NVS 載入校正值、安裝 USB 序列埠驅動、開背景工作
void tool_cmd_init(void);

// 一筆即時資料（main.c 的 live_loop 每 100 ms 給一次）
typedef struct {
    bool have_e;          // 這一刻有讀到 MPR121
    uint16_t e0, e1;
    bool have_motion;     // 有 IMU 資料
    cup_pose_t pose;
    bool moving;
} tool_sample_t;

// live_loop 每一輪呼叫：更新即時資料；工具寫入的新校正值也在這裡（主迴圈的 task）套用
void tool_cmd_feed(const tool_sample_t *s);

// ZERO 指令（0.9.4 起）：主迴圈每一輪問一次有沒有要求，做完（或放棄）呼叫 tool_cmd_zero_done
bool tool_cmd_zero_requested(void);
void tool_cmd_zero_done(bool ok);

// AFE 指令：主迴圈看到要求就把電極0 的充電電流／時間寫進 MPR121（要先停止量測），做完呼叫 done
bool tool_cmd_afe_requested(uint8_t *cdc_ua, uint8_t *cdt);
void tool_cmd_afe_done(bool ok);

// 校正工具最近（TOOL_KEEPAWAKE_MS 內）有送指令（BATLOG 不算）：不要休眠、不要印表格、不偵測喝水（0.9.10）
bool tool_cmd_active(void);

// 藍牙校正（0.8.0 起）：ble_gatt_svr.c 的 Tool Service（3c8b0020／特徵值 0021）收到一行指令時呼叫（NimBLE host task）。
// 指令和 USB 完全一樣，由同一個 task 處理；回覆照樣印到序列埠，另外用 ble_cup_tool_notify 回給藍牙
void tool_cmd_ble_line(const uint8_t *data, size_t len);

// 藍牙斷線：停止送 @LIVE 給藍牙
void tool_cmd_ble_disconnected(void);

// 最近一次的電池電壓（mV，-1 = 讀不到）和充電判斷（cup_charge_state_t），@PONG 的 bat=、chg= 會帶出來（0.9.0 起）
void tool_cmd_set_battery(int bat_mv, uint8_t charge);

// 電池紀錄（0.9.1 起）：每量一次電池就記一筆（RAM，最近 TOOL_BATLOG_N 筆，重開機清掉），
// 「BATLOG <序號>」指令讀出來，用來看實機的電壓變化、調充電判斷的門檻。
//   t_ms：drink_log_clock_ms()；bat_mv：-1 = 讀不到；usb_host：USB 接著電腦；doze：休眠中量的
void tool_cmd_log_battery(uint32_t t_ms, int bat_mv, bool usb_host, bool doze, uint8_t charge);
