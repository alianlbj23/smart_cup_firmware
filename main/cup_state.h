/*
 * cup_state — 水杯狀態計算（純計算，不碰硬體，方便日後單獨測試）
 *
 *   姿態：由加速度算俯仰角、翻滾角、總傾斜角，由陀螺儀判斷是否移動，再分類成
 *         直立／傾斜／飲用中／倒下（代碼與 App 的 CupPose 一致）
 *   水位：只在「直立且靜止」時更新；傾斜或移動時保持最後一次有效的水位
 *         另有即時水位（0.9.9）：直立就跟著讀值走，只給 App 顯示，不拿來偵測事件
 *   零點與最後的水位存在 RTC 記憶體，深度睡眠喚醒後沿用
 *   事件：由姿態與水位偵測喝水／加水（拿起來喝的規則和 App 的 lib/state/drink_detector.dart 一致；
 *         0.4.0 起另外有「直立不動時水位下降也算喝水」，給用吸管喝的情況），
 *         產生 BLE 0x07 DRINK_EVENT 的 value；儲存與補傳在 drink_log.c
 *   Device Status：BLE 3c8b0005 的內容（電量、版本、BLE 位址、旗標）
 *   電量：電池電壓 → 百分比
 *   充電：由電池電壓的變化（和「USB 接在電腦上」）推測是否在充電
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// 姿態代碼：BLE POSE 封包 bits 23..16，必須和 App 的 CupPose 列舉順序一致
typedef enum {
    CUP_POSE_UNKNOWN  = 0,
    CUP_POSE_UPRIGHT  = 1,   // 直立
    CUP_POSE_TILTED   = 2,   // 傾斜
    CUP_POSE_DRINKING = 3,   // 飲用中
    CUP_POSE_LYING    = 4,   // 倒下
} cup_pose_t;

typedef struct {
    float pitch_deg;     // 前後傾斜（正 = 杯口往前），扣掉開機時的零點
    float roll_deg;      // 左右傾斜（正 = 杯口往右），扣掉開機時的零點
    float tilt_deg;      // 相對直立的總傾斜角 0～180
    bool moving;         // 最近 0.5 秒內有轉動或晃動
    uint32_t still_ms;   // 已經連續靜止多久
    cup_pose_t pose;
    bool water_ok;       // 這一刻量到的水位可信（直立且靜止夠久）
} cup_motion_t;

// 開機時把「直立靜止」的重力方向與陀螺儀偏移記成零點。
// 傳入多次取樣的平均值；傾斜超過 10° 或不是靜止時不採用（回傳 false，零點維持 0）。
bool cup_motion_set_zero(float ax, float ay, float az, float gx, float gy, float gz);

// 是否已經有零點（冷開機後設定過；深度睡眠喚醒後仍保留）
bool cup_motion_has_zero(void);

// 每次讀到 IMU 就呼叫一次（加速度單位 g、角速度單位 度/秒）
void cup_motion_update(float ax, float ay, float az, float gx, float gy, float gz,
                       uint32_t now_ms, cup_motion_t *out);

// 從休眠醒來時呼叫：把「最後一次移動」設成現在，避免醒來後馬上又因為「已靜止很久」睡回去
void cup_motion_mark_moving(uint32_t now_ms);

// ---- 姿態零點自動學習（0.9.4 起）----
// 零點補的是「IMU 裝在杯子裡歪了幾度」（固定的，不會漂移），問題只在「什麼時候記」：
// 開機那一刻杯子可能拿在手上。所以每次杯子靜靜放著要進休眠時，用這段時間的平均重力方向學零點：
//   - 學過的零點存 flash，開機直接用（開機時記的只是暫時的，learn_n = 0）
//   - 靜止夠久（CUP_ZL_MIN_N 筆）、讀值很穩、而且和目前零點差 ≤ CUP_ZL_MAX_DEV_DEG 才學
//     （還沒學過時：原始傾斜 ≤ 10°，和開機規則一樣）
//   - 每次只往新的量測靠一點（前幾次平均、之後 20%），偶爾斜靠著放影響很小
//   - 零點差太多（IMU 被碰歪、零點記錯超過 8°）自動學不回來 → 用 ZERO 指令
typedef struct {
    float pitch0, roll0;    // 零點（度）
    float gx0, gy0, gz0;    // 陀螺儀偏移（度/秒）
    uint16_t learn_n;       // 學過幾次；0 = 開機時暫時記的（或沒有）
} cup_zero_t;

typedef enum {
    CUP_ZERO_LEARNED = 0,
    CUP_ZERO_SKIP_SHORT,    // 靜止的紀錄不夠多
    CUP_ZERO_SKIP_UNSTEADY, // 讀值不穩（桌子在震、不是放著）
    CUP_ZERO_SKIP_TILTED,   // 和目前零點差太多（斜靠著、倒放）
} cup_zero_learn_t;

#define CUP_ZL_MIN_N            100     // 至少靜止這麼多筆（主迴圈 100 ms 一筆 = 10 秒）
#define CUP_ZL_MAX_N            600     // 最多累積這麼多筆
#define CUP_ZL_RANGE_G          0.03f   // 每軸最大 − 最小 ≤ 這個
#define CUP_ZL_TOTAL_G          0.05f   // 平均重力大小和 1 g 差 ≤ 這個
#define CUP_ZL_MAX_DEV_DEG      8.0f    // 學過之後：和目前零點差 ≤ 這個才學
#define CUP_ZL_ALPHA            0.2f    // 學過 4 次之後每次往新量測靠多少
#define CUP_ZL_FORCE_MIN_N      10      // ZERO 指令：至少靜止這麼多筆（約 1 秒）
#define CUP_ZL_FORCE_TRUST      4       // ZERO 指令之後當成學過這麼多次（之後只會慢慢調）

void cup_motion_get_zero(cup_zero_t *z);
// 從 flash 讀回來的零點（learn_n = 0 → 當成沒有零點）；也會清掉靜止累積
void cup_motion_load_zero(const cup_zero_t *z);
// 進休眠時呼叫：用這次靜止的平均學零點。dev_deg 不是 NULL 時填這次量到的和原本零點差幾度
cup_zero_learn_t cup_motion_learn_zero(float *dev_deg);
// ZERO 指令：杯子現在是直立放好的，直接當零點（不管傾斜幾度，但要靜止 ≥ CUP_ZL_FORCE_MIN_N 筆）
bool cup_motion_force_zero(void);
// 目前連續靜止累積了幾筆
int cup_motion_still_samples(void);
const char *cup_zero_learn_name(cup_zero_learn_t r);

const char *cup_pose_label(cup_pose_t pose);

// 水位：每次讀到電極0 就呼叫；valid = 這一刻量到的值可信（cup_motion_t.water_ok：直立、IMU 沒在動）。
// 收滿最近 10 筆（1 秒）而且最大 − 最小 ≤ 3 就用平均更新，否則保持舊值（cup_water_holding() = true）
void cup_water_add_sample(uint16_t e0, bool valid);

// 休眠中一次量好的一組讀值（例如 200 ms 內 10 筆）：夠穩定就用平均更新水位並回傳 true；
// 不穩定或 valid = false（杯子不是直立、沒讀齊）回傳 false、水位保持舊值。也會清掉 cup_water_add_sample 的暫存
bool cup_water_add_burst(const uint16_t *e0, int n, bool valid);

// 電極0 的充電電流（µA，MPR121 0x5F）。校正值和這個綁在一起：改了電流，讀值整個放大縮小，
// flash 裡用別的電流量的校正值就不能用（tool_cmd.c 存校正值時一起存這個數字，對不上就改用預設值）。
// 0.9.5 從全域預設 16 µA 改成 26 µA：空杯到滿杯從約 113 變成約 164，雜訊一樣 ±1
#define CUP_LEVEL_E0_CDC_UA     26

// 水位校正值（電極0 在空杯、滿杯時的讀值）。開機時是預設值（cup_state.c 的 LEVEL_E0_*），
// main.c 從 NVS 載入、tools/cup_tool.py 寫入時用 cup_water_set_calibration 換掉。
// 不合理的值（滿杯 ≥ 空杯、差距太小、超過 10 bits）回傳 false，校正值不變
bool cup_water_calibration_valid(uint16_t empty, uint16_t full);
bool cup_water_set_calibration(uint16_t empty, uint16_t full);
void cup_water_get_calibration(uint16_t *empty, uint16_t *full);
void cup_water_default_calibration(uint16_t *empty, uint16_t *full);

// 電子秤多點校正（0.9.7）：電極0 讀值 ↔ 實際水量（mL = g）的對照表，由校正工具（tools/cup_tool.py「電子秤（水量）」分頁）量好寫入。
// 有對照表時，水位 % 改成「水量比例」= 分段直線換算的 mL ÷ full_ml × 100（杯子上寬下窄、電極不成直線都對），
// 沒有時照舊用空杯／滿杯兩點直線（高度比例）。
#define CUP_WATER_MAX_PTS       16
typedef struct {
    uint8_t n;                          // 幾個點（0 = 沒有對照表）
    uint16_t full_ml;                   // 100% 的水量（水面切齊主條銅箔頂端時秤到的克數）
    uint16_t e0[CUP_WATER_MAX_PTS];     // 由少到多：讀值要一路變小（水越多讀值越小）
    uint16_t ml[CUP_WATER_MAX_PTS];     //           水量要一路變大
} cup_water_pts_t;

// 合理：2～16 點、讀值嚴格遞減（≤ 1023）、水量嚴格遞增、讀值總共差 ≥ 20、full_ml 在第 2 點～最後一點的水量之間
bool cup_water_points_valid(const cup_water_pts_t *p);
// 換成這張對照表（n = 0 = 清掉，回到兩點直線）；不合理回傳 false、不變
bool cup_water_set_points(const cup_water_pts_t *p);
void cup_water_get_points(cup_water_pts_t *p);
// 用目前的對照表把讀值換成 mL（沒有對照表回傳 false）
bool cup_water_e0_to_ml(float e0, float *ml);

// 100% 的水量 mL（Device Status bytes 11..12，0.9.10）：有電子秤對照表時是 full_ml，只有兩點校正時 0
uint16_t cup_water_full_ml(void);

// 用目前的校正值把電極0 讀值換成水位 %（0～100，超出的截掉；< 3% 當成空杯 0%）
float cup_water_e0_to_pct(float e0);

// 取得目前的水位 %（0～100）。開機後還沒有任何有效讀值時回傳 false。
bool cup_water_get(float *pct);

// 目前的水位是不是「保持中」（傾斜或移動，沿用之前的值）
bool cup_water_holding(void);

// ---- 即時水位（0.9.9，BLE 0x08 WATER_LIVE，只給 App 的水位畫面顯示）----
// 上面的水位要等 IMU 靜止、讀值穩定才更新（喝水／加水事件、紀錄都用它），倒水、水面在晃時 App 的水位不動。
// 即時水位只要直立就跟著讀值走（移動中也算）：最近 3 筆直立時的電極0 平均，換算和上面的水位完全一樣
// （cup_water_correct → cup_water_e0_to_pct：插線修正、校正值／對照表、< 3% 當 0、截在 0～100），放穩後兩個會一樣。
// 靜置時數值不抖（遲滯）：新的平均和上次輸出差 ≥ WATER_LIVE_DEADBAND（3，約 1.8%）才換，否則照給上次的值；
// 上面的水位每次真的穩定更新時，輸出直接對齊成同一個讀值（放著時 0x08 和 0x02 是同一個數字）；
// 剛回到直立（暫存剛清掉）的第一個平均直接採用，放下後馬上反映喝掉的量。
// 不碰上面水位的暫存、保持狀態、事件偵測（只有上面的水位更新時會把即時水位對齊過來，反過來不會）。
//   upright：這一刻是直立（cup_motion_t.pose == CUP_POSE_UPRIGHT；沒有 IMU 時傳 true）；
//            不是直立就清掉暫存，回到直立後重新收，不會混到傾斜時的讀值
// 每次讀到電極0 就呼叫，而且要在同一筆的 cup_water_add_sample 之前呼叫（插拔後丟掉的讀值才會和上面的水位一樣）
void cup_water_live_add_sample(uint16_t e0, bool upright);
// 目前的即時水位 %（0～100）。還沒收滿 3 筆、插拔後讀值還在跳（上面的水位也不收的那段）回傳 false
bool cup_water_live_get(float *pct);
// 清掉暫存（從休眠醒來時呼叫：暫存裡是休眠前的讀值）
void cup_water_live_reset(void);

// ---- 插線偏移（0.9.8）----
// 插上 USB 線／充電頭後電路板的地接到外面，同樣的水讀值會整個跳一截（實測插電讀值比較小）。
// 校正一律在拔線（只用電池）時做，插著線時把讀值扣掉偏移再換算，水位和喝水事件就和拔線時一樣。
// 偏移 = 插著時的讀值 − 拔掉時的讀值。插拔那一下水量不會變：插拔前最後一次穩定讀值和插拔後第一次
// 穩定讀值的差就是偏移（插線時杯子晃一下沒關係，等放穩再量；中間傾斜過 = 可能喝過、倒過水，就不學，用上次學到的）。
// 插電腦、插充電頭接地不一樣，分開記。
#define CUP_PLUG_COMPUTER       0
#define CUP_PLUG_CHARGER        1
typedef struct {
    float off[2];       // [CUP_PLUG_COMPUTER]、[CUP_PLUG_CHARGER]
    uint8_t have;       // bit i = off[i] 學過
} cup_plug_offsets_t;
// 目前插電狀態（battery_update 每次都呼叫；computer = USB 接著電腦）。開機後第一次只記下狀態不學
void cup_water_set_plug(bool plugged, bool computer);
// 學過的偏移（開機從 flash 載入；學到新的之後 cup_water_plug_learned 回傳 true 一次，讓 main 存 flash）
void cup_water_set_plug_offsets(const cup_plug_offsets_t *o);
void cup_water_get_plug_offsets(cup_plug_offsets_t *o);
bool cup_water_plug_learned(void);
// 目前要扣的偏移（拔線時 0；這種插法還沒學過就用另一種，都沒有就 0）、原始讀值扣掉後的值
float cup_water_plug_offset(void);
float cup_water_correct(float raw_e0);
bool cup_water_plugged(void);

// 插線校正（0.9.8，校正工具簡易模式量的）：空杯、滿杯各量一次「沒插線」e/f 和「插著線」ep/fp。
// 插著線時讀值用這兩點直線換回沒插線的讀值：e + (raw − ep) × (e − f) ÷ (ep − fp)，水量多少都對得上
// （偏移會隨水量變，一個固定的數字修不準）。有這組就不用插拔時自動學的偏移
typedef struct {
    bool valid;
    float e, f;         // 沒插線：空杯、滿杯
    float ep, fp;       // 插著線：空杯、滿杯
} cup_plug_cal_t;
// 合理：valid = false（清掉）；或 e > f、ep > fp、兩邊都差 ≥ 20、讀值 ≤ 1023、插線前後差 ≤ 200
bool cup_water_plug_cal_valid(const cup_plug_cal_t *c);
bool cup_water_set_plug_cal(const cup_plug_cal_t *c);
void cup_water_get_plug_cal(cup_plug_cal_t *c);

/* ========================================================================== */
/*  喝水／加水事件                                                              */
/* ========================================================================== */
// 「穩定」= 直立、不在移動，持續 ≥ EVT_SETTLE_MS，而且有新鮮的水位讀值。穩定時的水位是基準 A。
//
// 拿起來喝／加水：離開穩定 → 開始一段「過程」；再次穩定得到水位 B：A − B ≥ 門檻 → 喝水，
//   B − A ≥ 門檻 → 加水，基準改成 B。變化不到門檻時不產生事件：上升 → 基準改成 B；
//   下降 → 基準不往下跟，維持 A（0.4.0 起；小口可以跨過好幾次拿起放回累積到門檻再記。
//   App 的 drink_detector.dart 這裡是改成 B，兩邊不再一致）。還沒有基準時，第一次穩定只建立基準。
//
// 直立不動（韌體 0.4.0 起，用吸管喝、杯子不會被拿起）：穩定期間每一筆水位和基準比
//   比基準低、還不到門檻  → 基準不往下跟（小口喝可以累積到門檻；這時拿起杯子，過程用原本的基準結算，不會漏）
//   比基準低 ≥ 門檻，而且連續 EVT_STATIC_MIN_SAMPLES 筆、持續 EVT_STATIC_HOLD_MS 都是
//                         → 喝水事件（saw_drinking = false、stationary = true），A = 原基準、B = 這一筆水位，
//                           基準改成 B。中間只要有一筆回到門檻以內就重新算，單筆雜訊不會觸發
//   比基準高（0.9.10 改寫）→ 記下起點 P = 目前的基準，確認之前基準一直留在 P、不往上推：
//                           水位 ≥ P + 門檻持續 EVT_STATIC_HOLD_MS、而且 EVT_STATIC_HOLD_MS 沒有新高（倒完了）
//                           → 加水事件 A = P、B = 確認當下的水位（不是最高值），基準改成 B；
//                           一直有新高最多等 60 秒。還沒確認就被拿起／移動／醒來：當場不記，過程從 A = P 結算
//                           （B ≥ P + 3% → 加水、B ≤ P − 3% → 喝水）。1 分鐘都沒高於門檻 → 漂移，基準接受目前的水位
//                           規則和原因見 cup_state.c 的 EVT_STATIC_RISE_* 說明
//   休眠中每 5 秒量到的水位（cup_event_doze_water）套用同一條規則。
//   兩條路徑共用同一個基準，而且基準只會經由喝水事件往下走：直立不動產生事件後基準已經是 B，
//   之後拿起來只會從 B 算起，不會重複計算；所有喝水事件的量加起來 = 基準下降的量。
//
// 暫停（0.9.10）：校正工具在用時不偵測（cup_event_set_paused），開始、結束都清掉基準，之後第一次放穩只建立基準；
//   插拔線後讀值跳一截：等插拔後第一次穩定的水位，基準（和起點 P）平移同樣的量，不產生事件；
//   等待期間傾斜過（可能喝過、倒過水）就清掉基準。
//
// 「待確認」由 App 決定，這裡只給原始旗標（saw_drinking、too_long）。
typedef enum {
    CUP_EVT_DRINK  = 0,   // 水位下降
    CUP_EVT_REFILL = 1,   // 水位上升
} cup_event_kind_t;

typedef struct {
    cup_event_kind_t kind;
    float before_pct;     // 拿起前的水位 A（%）；直立不動的事件 = 原本的基準
    float after_pct;      // 放回穩定後的水位 B（%）；直立不動的事件 = 確認當下的水位
    bool saw_drinking;    // 過程中出現過「飲用中」姿態（直立不動的事件一定是 false）
    bool too_long;        // 過程超過 EVT_MAX_EPISODE_MS
    bool stationary;      // 這筆是「直立不動時水位下降／上升」產生的（只給序列埠顯示用，不會送給 App）
    uint32_t start_ms;    // 過程開始（離開穩定）的時間，和呼叫端傳入的 now_ms 同一個時鐘。
                          // 直立不動的喝水 = 水位開始「連續低於基準 ≥ 門檻」的那一筆的時間；
                          // 直立不動的加水 = 水位第一次「高於起點 P + 門檻」的時間
    uint32_t end_ms;      // 重新穩定的時間；直立不動的事件 = 確認（產生事件）的時間
} cup_event_t;

// 每次姿態更新後呼叫一次（活動中每 100 ms）。
//   water_fresh：這一刻的水位是在目前這段直立靜止期間量到的（cup_water_get 成功且 !cup_water_holding）
// 產生事件時回傳 true 並填 *out。
bool cup_event_update(cup_pose_t pose, bool moving, bool water_fresh, float water_pct,
                      uint32_t now_ms, cup_event_t *out);

// 休眠中量到水位時呼叫（只有進入休眠時是直立靜止才呼叫）：視為穩定，套用「直立不動」的規則
// （上升 ≥ 門檻、倒完了 → 加水事件，還沒確認時基準不動；下降 ≥ 門檻而且持續夠久 → 喝水事件）。now_ms 要和 cup_event_update 用同一個時鐘。
// 產生事件時回傳 true 並填 *out（呼叫端要 drink_log_add）。有進行中的過程時不處理，回傳 false。
bool cup_event_doze_water(float water_pct, uint32_t now_ms, cup_event_t *out);

// 從休眠喚醒時呼叫：視為離開穩定（有基準時開始一段過程；還沒確認的上升當場不記，過程從起點 P 結算）
void cup_event_wake(uint32_t now_ms);

// 目前的基準水位（序列埠顯示用）；還沒有基準時回傳 false
bool cup_event_baseline(float *pct);
bool cup_event_in_episode(void);

// 清掉基準、進行中的過程、待確認的上升／下降（冷開機時 RTC 記憶體本來就會清掉）。0.9.10 起校正值改了
// （tool_cmd.c 套用新的校正值、對照表、插線校正，AFE 指令）也呼叫：換算方式變了，舊的基準不能比，
// 下一次放穩只建立基準、不產生事件。不動 cup_event_set_paused 的狀態
void cup_event_reset(void);

// 校正工具在用（main.c：tool_cmd_active()）時 true：不偵測，0x09 顯示 paused。
// 改變時（開始、結束）都清掉基準和過程（校正時倒水、倒掉、拿來拿去都不算）
void cup_event_set_paused(bool paused);
// 暫停中（校正工具在用，或插拔線後還在等讀值穩定）
bool cup_event_paused(void);

// ---- BLE 0x09 DETECT（0.9.10）：偵測進度，只給 App 顯示（App 不回 ACK、不記錄）----
// value bits 2..0 = 階段、bit 3 = saw_drinking（這段過程）、bits 11..4 = 參考水位（0.5%，0～200；沒有基準 = 0）、
//   bits 19..12 = 目前水位（0.5%：最新的穩定水位，拿起中是最後一次的）、bits 25..20 = 再幾秒有結果（0～62，63 = 沒有／不知道）、
//   bits 31..26 = 0
typedef enum {
    CUP_DETECT_IDLE         = 0,   // 放穩了，沒有待確認的事
    CUP_DETECT_LIFTED       = 1,   // 過程中：拿起、傾斜、移動中
    CUP_DETECT_SETTLING     = 2,   // 放回直立了，等 EVT_SETTLE_MS 放穩結算
    CUP_DETECT_RISE_PENDING = 3,   // 直立不動的上升（加水）確認中
    CUP_DETECT_DROP_PENDING = 4,   // 直立不動的下降（喝水）確認中
    CUP_DETECT_PAUSED       = 5,   // 不偵測：校正工具在用、插拔線後等讀值穩定
    CUP_DETECT_RESULT_NONE  = 6,   // 剛結算／確認結束，沒有事件（顯示 EVT_RESULT_SHOW_MS 就回到 idle）
} cup_detect_phase_t;

#define CUP_DETECT_COUNTDOWN_MAX    62
#define CUP_DETECT_COUNTDOWN_NONE   63

typedef struct {
    cup_detect_phase_t phase;
    bool saw_drinking;
    bool have_ref;
    float ref_pct;        // 拿起中／放穩中 = 過程的基準 A；加水確認中 = 起點 P；其他 = 基準
    bool have_level;
    float level_pct;
    uint8_t countdown_s;  // 0～62；CUP_DETECT_COUNTDOWN_NONE = 沒有／不知道
} cup_detect_t;

// 目前的偵測進度（now_ms 和 cup_event_update 同一個時鐘）。產生事件後回到 idle（結果是 0x07）
void cup_event_detect(uint32_t now_ms, cup_detect_t *d);
uint32_t cup_detect_encode(const cup_detect_t *d);

// 0x07 DRINK_EVENT 的 value（uint32）：
//   bits 7..0 = A（0.5%，0～200）、bits 15..8 = B（0.5%）、bits 17..16 = 種類、bit 18 = saw_drinking、
//   bit 19 = too_long、bit 20 = time_unknown、bits 31..21 = seq（0～2047）
#define CUP_EVT_SEQ_MASK        0x7FFu
#define CUP_EVT_TIME_UNKNOWN    (1u << 20)
uint32_t cup_event_encode(const cup_event_t *ev, uint16_t seq, bool time_unknown);

/* ========================================================================== */
/*  Device Status（BLE 3c8b0005）                                               */
/* ========================================================================== */
// 13 bytes（0.9.10 起）：[電量 %（0xFF = 未知）, 韌體 major, minor, patch, BLE 位址 6 bytes, 旗標, 滿杯 mL（uint16 LE）]。
//   韌體 0.4.0～0.8.x 是 10 bytes（沒有旗標）、0.9.0～0.9.9 是 11 bytes（沒有滿杯 mL）；
//   舊 App 只讀前 10／11 bytes，後面多的 byte 不影響。
// 位址是「顯示順序」（最高位元組在前）：58:E6:C5:12:E0:CE → 58 E6 C5 12 E0 CE。
//   addr_le：NimBLE ble_hs_id_copy_addr 給的位址（最低位元組在前），這裡會反過來；
//            NULL = 位址還沒準備好（BLE 還沒 sync）→ 只填前 4 bytes（旗標、滿杯 mL 也不送）。
//   flags：byte 10，CUP_STATUS_FLAG_*（cup_charge_flags 算出來的），沒用到的 bit 填 0。
//   full_ml：bytes 11..12，電子秤對照表的 100% 水量 mL（cup_water_full_ml）；只有兩點校正時 0
// 回傳寫進 out 的長度：有位址 CUP_STATUS_LEN，沒有位址 CUP_STATUS_LEN_NO_ADDR
// （App 看到長度 < 10 會改用手機平台給的 remoteId，不會拿到一個全 0 的假位址；
//   長度 < 11 = 沒有旗標，當成充電狀態未知；長度 < 13 = 不知道滿杯 mL）。
#define CUP_STATUS_LEN          13
#define CUP_STATUS_LEN_NO_ADDR  4
#define CUP_STATUS_FLAG_CHARGING        0x01   // bit 0：1 = 充電中
#define CUP_STATUS_FLAG_CHARGING_KNOWN  0x02   // bit 1：1 = bit 0 可信；0 = 未知（App 不顯示充電圖示）
size_t cup_status_encode(uint8_t battery, uint8_t major, uint8_t minor, uint8_t patch,
                         const uint8_t *addr_le, uint8_t flags, uint16_t full_ml, uint8_t out[CUP_STATUS_LEN]);

// 電池電壓（mV）→ 電量 %；電壓太低（沒接電池）回傳 0xFF 代表未知
uint8_t cup_battery_percent(int bat_mv);

/* ========================================================================== */
/*  充電狀態                                                                    */
/* ========================================================================== */
// 硬體上讀不到充電 IC 的狀態（SGM40567 的 CHRG 腳只接紅色 LED），VBUS 也沒有接到任何 ESP32 腳位
// （對過 Seeed 原廠 KiCad 檔 XIAO_ESP32_C6_v1.0_SCH&PCB_260114），只能推測。原則：沒把握就回報「未知」，
// 寧可漏報充電中，也不要沒插線卻顯示充電中（0.9.1 起）：
//   usb_host = true（USB 接在電腦上、有 USB 主機）→ 一定有 5 V → 充電中（包含已經充飽還插著）
//   其他情況看最近 CHG_WINDOW_MS（預設 10 分鐘）的電池電壓，切成前／中／後三段，各取中位數（不怕單筆跳動）：
//     三段一段比一段高、每段都高 CHG_SEG_RISE_MV 以上，而且持續 CHG_CONFIRM_MS → 充電中
//     （一次跳動，例如負載變小、從活動進休眠，只會讓其中一段變高，不會兩段都高）
//     最新幾筆比前面掉了 CHG_DROP_MV 以上，或三段整體掉了 CHG_DROP_MV 以上 → 沒在充電
//     （插著充電時杯子的電由 USB 供應，電池不帶負載，不會往下掉）
//     電壓低於 CHG_CC_MAX_MV 而且 10 分鐘幾乎沒升 → 沒在充電（充電 IC 在這個電壓是 120 mA 定電流充，一定會升）
//     其他（電壓高而且平平的：可能充飽了還插著，也可能剛充飽拔掉）→ 未知
//   規則和門檻見 cup_state.c「充電狀態」的說明。
typedef enum {
    CUP_CHARGE_UNKNOWN = 0,   // 看不出來（剛開機資料不夠、沒接電池、電壓高而且平平的）
    CUP_CHARGE_NO      = 1,   // 沒在充電
    CUP_CHARGE_YES     = 2,   // 充電中（USB 接電腦時也包含充飽了還插著）
} cup_charge_state_t;

// 最近的電壓紀錄（固定大小，不用 malloc）。呼叫端自己保存；全部填 0 = 剛開始（和 cup_charge_init 一樣）。
// 量得比預期密時會平均拿掉幾筆，留下的平均分布在整個窗裡
#define CUP_CHARGE_HIST_N   40
typedef struct {
    uint32_t t_ms[CUP_CHARGE_HIST_N];   // 量測時間（由舊到新）
    int16_t mv[CUP_CHARGE_HIST_N];      // 電池電壓（mV）
    uint8_t n;                          // 目前幾筆
    uint8_t state;                      // cup_charge_state_t
    uint8_t usb;                        // 上一筆是 usb_host
    uint8_t rising;                     // 「三段一段比一段高」從 rise_since_ms 起一直成立
    uint8_t low_load;                   // 上一筆是休眠中量的
    uint32_t rise_since_ms;
    uint32_t load_since_ms;             // 負載模式（活動／休眠）最後一次改變的時間
    uint32_t yes_ok_ms;                 // 最後一次確認「還在充電」的時間（資料不夠時，充電中最多保留 CHG_STALE_MS）
} cup_charge_t;

void cup_charge_init(cup_charge_t *st);

// 每量到一次電池電壓就呼叫一次（活動中約 10 秒、休眠中約 30 秒一次，間隔不固定也可以），回傳目前的判斷。
//   bat_mv：電池電壓（mV）；< 2500 = 沒接電池 → UNKNOWN，紀錄清掉
//   usb_host：USB 接在電腦上（有 USB 主機 = 一定有 5 V）
//   low_load：休眠中量的（耗電小；和活動中比電壓會高一點，判斷「一路上升」時不能混在一起比）
//   now_ms：量測時間，毫秒，uint32 繞回沒關係
cup_charge_state_t cup_charge_update(cup_charge_t *st, int bat_mv, bool usb_host, bool low_load, uint32_t now_ms);

// 目前的判斷（不加新資料）
cup_charge_state_t cup_charge_get(const cup_charge_t *st);

// 判斷用的三段中位數（前、中、後，mV）；資料不夠判斷時回傳 false。給序列埠紀錄和測試看。
// same_load = true：只看負載模式最後一次改變之後的紀錄（判斷「一路上升」用的）
bool cup_charge_window(const cup_charge_t *st, uint32_t now_ms, bool same_load, int *m1, int *m2, int *m3);

// 給 App 看的電量 %（0.9.1 起）：直接拿單筆電壓換算會跳來跳去（讀值會因為藍牙發射等瞬間負載上下跳約 50 mV；
// 插著線時充電電流把電壓撐高、拔掉後負載把電壓拉低，插拔一下就差 10% 以上），所以：
//   1. 用最近 CUP_BATT_AVG_N 筆去掉最高、最低再平均
//   2. 充電中時扣掉充電造成的偏高（BATT_CHG_OFFSET_MV）
//   3. 充電中只升不降、其他時候只降不升，每分鐘最多變 1%
typedef struct {
#define CUP_BATT_AVG_N 6
    int16_t mv[CUP_BATT_AVG_N];
    uint8_t n;          // 目前幾筆（最多 CUP_BATT_AVG_N）
    uint8_t head;       // 下一筆寫在哪
    uint8_t pct;        // 目前回報的電量
    uint8_t valid;      // pct 有值了
    uint32_t step_ms;   // 從這個時間開始累積「可以變動的額度」（每分鐘 1%）
} cup_batt_pct_t;

void cup_batt_pct_init(cup_batt_pct_t *st);

// 每量到一次電池電壓呼叫一次，回傳要給 App 的電量 %（0xFF = 未知：沒接電池）。
// charge：同一筆的 cup_charge_update 結果
uint8_t cup_batt_pct_update(cup_batt_pct_t *st, int bat_mv, cup_charge_state_t charge, uint32_t now_ms);

// 最近幾筆去掉最高、最低的平均電壓（mV，沒有補償充電偏高）；還沒有資料 → -1
int cup_batt_avg_mv(const cup_batt_pct_t *st);

/* ========================================================================== */
/*  喝水進度（0.9.1 起，LED 提醒用）                                             */
/* ========================================================================== */
// 一天從當地 07:00 開始累積（07:00 歸零）。檢查點 11:00、15:00、19:00，累積量要分別達到每日目標的 1/3、2/3、全部：
// 檢查點到了還沒達標 → 落後；之後喝到該檢查點要求的量就解除。19:00～隔天 07:00 不算落後（不亮黃燈）。
#define CUP_HYDRO_DAY_START_H       7
#define CUP_HYDRO_DAY_END_H         19

typedef struct {
    int32_t day_id;         // 目前累積的是哪一天（當地時間 − 7 小時的日數），-1 = 還不知道
    uint32_t drunk_ml;      // 從 07:00 起累積喝了多少
} cup_hydro_t;

void cup_hydro_init(cup_hydro_t *st);

// 當地時間（Unix 秒 + 時區）是不是在 07:00～19:00
bool cup_hydro_in_day(uint32_t unix_s, int32_t tz_offset_s);

// 喝了 ml（07:00 換日會先歸零）
void cup_hydro_add_ml(cup_hydro_t *st, uint32_t unix_s, int32_t tz_offset_s, uint32_t ml);

// 現在這個時間要求累積到多少（還沒到 11:00 = 0、11:00 起 1/3、15:00 起 2/3、19:00 起全部）
uint32_t cup_hydro_required(uint32_t unix_s, int32_t tz_offset_s, uint16_t goal_ml);

// 現在是否落後（要亮黃燈）：07:00～19:00 之間、過了檢查點、累積量不到要求。goal_ml = 0（App 沒設定）→ false。
// deficit_ml 不是 NULL 時填還差多少
bool cup_hydro_behind(cup_hydro_t *st, uint32_t unix_s, int32_t tz_offset_s, uint16_t goal_ml, int *deficit_ml);

/* ========================================================================== */
/*  喝水目標 …0006 的格式（0.9.1 起；0.9.2 起每日目標 0 = 清除目標）                */
/* ========================================================================== */
// 4 bytes：每日目標 ml（uint16 LE）+ 杯子容量 ml（uint16 LE）。
// 水杯內部存成一個 uint32（packed）：低 16 bits = 每日目標、高 16 bits = 杯子容量。
//   packed = 0                    → App 從沒寫過（Read 回 00 00 00 00）
//   每日目標 = 0、杯子容量 ≠ 0     → 目標已清除（照護系統沒設定或取消目標）：不判斷落後、不亮黃燈
#define CUP_GOAL_MIN_ML             100
#define CUP_GOAL_MAX_ML             10000
#define CUP_GOAL_CUP_MIN_ML         50
#define CUP_GOAL_CUP_MAX_ML         3000

typedef enum {
    CUP_GOAL_OK = 0,
    CUP_GOAL_BAD_LEN,       // 長度不是 4
    CUP_GOAL_BAD_VALUE,     // 每日目標不是 0 也不在 100～10000，或杯子容量不在 50～3000
} cup_goal_result_t;

// App 寫入的 bytes → packed（只有 CUP_GOAL_OK 時才填 *packed）
cup_goal_result_t cup_goal_decode(const uint8_t *buf, size_t len, uint32_t *packed);
// packed → Read 回給 App 的 4 bytes
void cup_goal_encode(uint32_t packed, uint8_t out[4]);
static inline uint16_t cup_goal_daily_ml(uint32_t packed) { return (uint16_t)(packed & 0xFFFF); }
static inline uint16_t cup_goal_cup_ml(uint32_t packed)   { return (uint16_t)(packed >> 16); }

// 充電狀態 → Device Status 的旗標：UNKNOWN → 0、NO → CHARGING_KNOWN、YES → CHARGING | CHARGING_KNOWN
uint8_t cup_charge_flags(cup_charge_state_t s);
