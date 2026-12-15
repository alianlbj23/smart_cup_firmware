/*
 * ble_gatt_svr — 智慧水杯 BLE GATT Server（NimBLE）
 *
 * 協定與 App（smart_cup_app 的 lib/services/cup_protocol.dart）一致：
 *   Service      3c8b0001-efc1-4061-946c-e5916790df93
 *   Time Sync    3c8b0002-…  App→杯  Write   Unix 秒數 uint32 LE
 *   Data Notify  3c8b0003-…  杯→App  Notify  type(1) + value(uint32 LE) + timestamp(uint32 LE) = 9 bytes
 *   ACK          3c8b0004-…  App→杯  Write   1 byte [0x01] = 收到（只計數）；
 *                                              3 bytes [0x07, seq 低 8 bits, seq 高 3 bits] = 確認某一筆 DRINK_EVENT
 *   Device Status 3c8b0005-… 杯→App  Read/Notify  13 bytes（0.9.10 起；0.4.0～0.8.x 10 bytes、0.9.0～0.9.9 11 bytes、
 *                                              更早是前 4 bytes）：
 *                                              [電量 %（0xFF=未知）, 韌體 major, minor, patch,
 *                                               BLE 位址 6 bytes，顯示順序（最高位元組在前）,
 *                                               byte 10 旗標（0.9.0 起，充電狀態）,
 *                                               bytes 11..12 滿杯 mL uint16 LE（0.9.10 起，電子秤對照表的 100% 水量；只有兩點校正 = 0）]
 *                                              例：位址 58:E6:C5:12:E0:CE → 58 E6 C5 12 E0 CE。
 *                                              App 用這 6 bytes 當 cup_hardware_id（iOS 拿不到 BLE 位址）。
 *                                              讀得比較短的舊 App 照樣能用（多的 bytes 不看）。
 *                                              內容由 cup_state.c 的 cup_status_encode 組出來
 *
 * Data Notify 的 type：
 *   0x02 WATER    bits 24..0 = 水量 25-bit 分數（0～2^25-1），bits 28..25 = 刻度 0～10
 *   0x03 RAW      電極0 濾波後讀值（除錯用）
 *   0x04 POSE     bits 15..0 = 傾斜角 0.1°（0～1800），bits 23..16 = 姿態代碼，bits 31..24 = 移動中
 *   0x05 ATTITUDE bits 15..0 = pitch int16 0.1°，bits 31..16 = roll int16 0.1°（App 不回 ACK）
 *   0x06 STATE    bits 7..0 = 狀態（0 活動中、1 休眠中），bits 31..8 = 進入目前狀態幾秒
 *                 狀態改變時、App 訂閱後 1.5 秒送；休眠中每 10 秒送一次
 *   0x07 DRINK_EVENT（韌體 0.3.0 起）喝水／加水事件，偵測在 cup_state.c、存 flash 與補傳在 drink_log.c。
 *                 韌體 0.4.0 起，直立不動時水位下降（用吸管喝）也會產生喝水事件：種類 0、saw_drinking = 0，格式不變
 *                 bits 7..0   = 拿起前水位 A，單位 0.5%（0～200）
 *                 bits 15..8  = 放回後水位 B，單位 0.5%（0～200）
 *                 bits 17..16 = 種類（0 喝水、1 加水，其他保留）
 *                 bit 18      = saw_drinking（過程中出現過「飲用中」姿態）
 *                 bit 19      = too_long（過程超過 10 分鐘）
 *                 bit 20      = time_unknown（時間不可信，timestamp 填 0）
 *                 bits 31..21 = seq（0～2047 循環）
 *                 timestamp   = 事件開始時間（Unix 秒）
 *                 App 收到後要寫 3-byte ACK，韌體才把它從 flash 刪除；沒收到 ACK 會重送（同一筆可能收到不只一次，
 *                 App 要回 ACK 並自己去重）。連線中即時送，斷線時存著，重新訂閱 1.5 秒後依序補傳，一次只在途一筆
 *   0x08 WATER_LIVE（韌體 0.9.9 起）即時水位，只給 App 的水位畫面顯示（不拿來記錄、不算喝水；App 1.1.10 起不回 ACK、
 *                 不寫 log，1.1.9 以前會回，見下面「注意」）。
 *                 value 格式和 0x02 WATER 完全一樣（同一個編碼函式）。
 *                 0x02 要等杯子靜止、讀值穩定才更新（喝水事件、紀錄用），倒水、水面在晃時一直送舊值；
 *                 0x08 只要直立（移動中也送）就每 200 ms 送一次：最近 3 筆電極0 平均，換算和 0x02 相同。
 *                 靜置時數值不抖：變化 ≥ 約 1.8%（讀值 3）才更新，0x02 每次穩定更新時 0x08 對齊成同一個值；
 *                 剛放回直立的第一個值直接採用（放下後馬上反映喝掉的量）
 *                 不送：傾斜／飲用中／倒下／姿態未知、這一輪電極沒讀到、休眠中、插拔線後讀值還在跳的約 1 秒、
 *                 剛直立還沒收滿 3 筆。沒有 IMU 時當成一直直立（和 0x02 一樣）
 *   0x09 DETECT（韌體 0.9.10 起）喝水偵測的進度，只給 App 顯示（不記錄；不需要 ACK）。格式見 cup_state.h 的 cup_detect_t：
 *                 bits 2..0   = 階段：0 idle（放穩、沒有待確認）、1 lifted（拿起／傾斜／移動中）、2 settling（放回直立，
 *                               等 3 秒放穩）、3 rise_pending（直立不動的加水確認中）、4 drop_pending（直立不動的喝水確認中）、
 *                               5 paused（校正工具在用、插拔線後等讀值穩定：不偵測）、6 result_none（剛結算，沒有事件；送一次就回 idle）
 *                 bit 3       = saw_drinking（這段過程出現過飲用中姿態）
 *                 bits 11..4  = 參考水位，0.5%（0～200）：過程的基準 A／加水確認的起點 P／基準；沒有基準 = 0
 *                 bits 19..12 = 目前水位，0.5%（最新的穩定水位；拿起中是最後一次的）
 *                 bits 25..20 = 再幾秒有結果（0～62），63 = 沒有／不知道
 *                 bits 31..26 = 0
 *                 什麼時候送：階段改變馬上送（相隔至少 300 ms）；階段 1～5 每秒送一次；App 訂閱後 1.5 秒補送一次；
 *                 休眠中只在階段／參考水位／saw 改變時送（目前水位、倒數不算）。產生事件後回到 idle（結果就是那筆 0x07）
 *   注意：App 1.1.9 以前看到不認得的 type（0x08、0x09）照樣寫 1-byte ACK [0x01] 並寫 log（不是「忽略」），
 *   所以每送一筆舊 App 就多一次寫入；0x09 只在偵測有進度時每秒一筆，平常放著只在改變時送
 *
 * 藍牙更新韌體（0.7.0 起）：另一個 Service 3c8b0010-…（Control 0011、Data 0012），格式見 ota_proto.h，
 * 電腦端 tools/ble_ota.py。和 App 的資料協定無關，App 不用改。
 * 藍牙校正（0.8.0 起）：Service 3c8b0020-…，特徵值 0021（Write 一行指令、Notify 一行 @ 回覆），
 * 指令和 USB 序列埠一樣（tool_cmd.h），電腦端是校正工具。App 不用改。
 *
 * 改協定時 App（smart_cup_app）的 lib/services/cup_protocol.dart 要同步改。
 *
 * 廣播名稱「SmartCup-XXXX」，XXXX = BLE 位址最後兩個 byte。
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#define CUP_FW_MAJOR 0
#define CUP_FW_MINOR 9
#define CUP_FW_PATCH 10

// App 訂閱 Data Notify 後等多久才補送目前狀態與未確認的事件（太早送，App 可能還沒準備好接收而漏掉）
#define SUBSCRIBE_RESEND_MS 1500

// 初始化 NimBLE、GATT 服務並開始廣播（NVS 要先在 app_main 初始化好）
esp_err_t ble_cup_init(void);

typedef enum {
    BLE_CUP_OFF,          // 還沒初始化或初始化失敗
    BLE_CUP_ADVERTISING,  // 廣播中，等待 App 連線
    BLE_CUP_CONNECTED,    // 已連線，App 還沒訂閱 Data Notify
    BLE_CUP_SUBSCRIBED,   // 已訂閱，資料會送出
} ble_cup_state_t;

ble_cup_state_t ble_cup_state(void);
const char *ble_cup_name(void);   // 廣播名稱，sync 之前是空字串

// 送出 Data Notify（沒有訂閱時直接略過）
void ble_cup_send_water(float pct);
void ble_cup_send_water_live(float pct);   // 0x08 WATER_LIVE（0.9.9）：value 和 0x02 同格式
void ble_cup_send_detect(uint32_t value);  // 0x09 DETECT（0.9.10）：value 由 cup_detect_encode 產生
void ble_cup_send_raw(uint16_t count);
void ble_cup_send_pose(float tilt_deg, uint8_t pose, bool moving);
void ble_cup_send_attitude(float pitch_deg, float roll_deg);

#define CUP_STATE_ACTIVE 0
#define CUP_STATE_DOZING 1
void ble_cup_send_state(uint8_t state, uint32_t seconds_in_state);

// 送 0x07 DRINK_EVENT（value 由 cup_event_encode 產生，timestamp = 事件開始 Unix 秒或 0）。
// 交給 NimBLE 成功回傳 true（不代表 App 收到，要等 ACK）
bool ble_cup_send_drink_event(uint32_t value, uint32_t timestamp);

// 取出一筆 App 寫來的 DRINK_EVENT ACK（seq）；沒有時回傳 false。只在主迴圈呼叫
bool ble_cup_take_event_ack(uint16_t *seq);

// App 每寫一次 Time Sync 就加 1（主程式用來判斷「剛對時」）
uint32_t ble_cup_time_sync_count(void);

// 喝水目標（0.9.1 起，App 寫進 …0006、存 flash）：每日目標 ml、杯子容量 ml；App 還沒設定時兩個都是 0
void ble_cup_goal(uint16_t *daily_ml, uint16_t *cup_ml);

// 休眠（淺眠）時呼叫 true：連線中改用長連線間隔（約 0.5～1 秒）、沒連線時放慢廣播（1 秒），省電但連線不斷；
// 醒來呼叫 false 恢復
void ble_cup_set_low_power(bool on);

// 藍牙更新韌體中（ble_ota.c 呼叫）：連線間隔改成 15～30 ms，結束後恢復（休眠中就用休眠的參數）
void ble_cup_set_ota_mode(bool on);

// 藍牙校正（0.8.0 起）：把 tool_cmd 的一行 @ 回覆用 Notify 送給連著的校正工具（沒訂閱就不送）
bool ble_cup_tool_notify(const char *line);

// 主迴圈定期呼叫：連著、但沒有 App 訂閱、校正工具和藍牙更新都沒在用的連線，閒置 2 分鐘就斷開，
// 讓水杯恢復廣播（一次只能連一個裝置，被沒人用的連線卡住時手機和電腦都找不到它）
void ble_cup_check_idle(void);

// 最後一次量到的電量 %（0xFF = 未知）
uint8_t ble_cup_battery(void);
// 有外部供電：Device Status byte 10 = 充電中（0.9.3 起有焊 D3 時插任何充電頭都算）。藍牙更新的電量檢查用
bool ble_cup_external_power(void);

// App 每訂閱一次 Data Notify 就加 1（主程式用來判斷「剛訂閱」，馬上補送目前狀態）
uint32_t ble_cup_subscribe_count(void);

// 更新電量（0～100，0xFF = 未知）與 Device Status byte 10 的旗標（0.9.0 起，CUP_STATUS_FLAG_*：充電狀態）；
// 任何一個有變而且 App 有訂閱時馬上 Notify
void ble_cup_set_status(uint8_t pct, uint8_t flags);
// 只更新電量（旗標不變）；數值有變而且 App 有訂閱時會 Notify
void ble_cup_set_battery(uint8_t pct);
// 內容不是電量／旗標的部分變了（0.9.10：電子秤對照表改了 → 滿杯 mL）：馬上 Notify 給訂閱的 App
void ble_cup_refresh_status(void);

// 休眠前呼叫：主動斷開連線、停止廣播，App 會立刻知道水杯斷線（不必等連線逾時）
void ble_cup_shutdown(void);

// 統計（序列埠顯示用）
uint32_t ble_cup_notify_count(void);
uint32_t ble_cup_ack_count(void);
