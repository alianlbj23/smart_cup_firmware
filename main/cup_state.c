#include "cup_state.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "esp_attr.h"   // RTC_DATA_ATTR：深度睡眠時保留

/* ========================================================================== */
/*  可調參數                                                                    */
/* ========================================================================== */
// 水位校正（電極0 的濾波後資料）：水越多讀值越小，兩點之間用直線換算。
// 韌體 0.5.0 起：校正值存在 NVS（用 tools/cup_tool.py 量測並寫入，不必重新編譯），
// NVS 沒有存過（或存的是別的充電電流量的）時才用這裡的預設值。
// 預設值是電極0 充電 26 µA、1 µs 時實測（2026-12-10，杯子擦乾、壓到保護套底部、手放開）：
// 空杯 704.7（704～705）；滿杯 = 水面和主條銅箔頂端切齊：541.0（540～542）。總變化 164、雜訊 ±1
// （0.9.5 以前是 16 µA：空杯 456.6、滿杯 343.5，只差 113，見 CUP_LEVEL_E0_CDC_UA）
// 水倒得比銅箔頂端高時讀值會再低，所以 100% 一定要用「切齊銅箔頂端」當標準
// 注意：杯壁殘留水、手碰到杯子都會讓讀值變低；杯子沒壓到底，滿杯會少算約 10%（見 HANDOFF）
#define LEVEL_E0_EMPTY          705     // 空杯時電極0 的讀值
#define LEVEL_E0_FULL           541     // 滿杯（水面切齊主條頂端）時電極0 的讀值
#define LEVEL_E0_MAX            1023    // MPR121 濾波後資料是 10 bits
#define LEVEL_MIN_SPAN          20      // 空杯 − 滿杯至少要差這麼多才接受（雜訊約 ±1～2，太小換算會亂跳）

// 軸向：IMU 裝在杯底、Z 軸朝上。實際裝好後如果 App 上左右或前後顛倒，把對應的值改成 -1
#define ROLL_SIGN               (+1.0f)
#define PITCH_SIGN              (+1.0f)

// 姿態分類門檻（度）
#define UPRIGHT_ENTER_DEG       20.0f   // 傾斜 < 20° → 直立
#define UPRIGHT_EXIT_DEG        25.0f   // 已經是直立時，超過 25° 才離開（避免在門檻附近跳來跳去）
#define DRINKING_DEG            35.0f   // ≥ 35° 且不是倒下 → 飲用中
#define LYING_DEG               60.0f   // ≥ 60° 且靜止夠久 → 倒下
#define LYING_STILL_MS          2000    // 倒下要連續靜止 2 秒（手拿著喝水一定會有微小晃動）

// 移動判斷：陀螺儀角速度或加速度偏離 1 g 超過門檻 → 這一刻在動；之後 0.5 秒內都算移動中
#define MOVE_GYRO_DPS           10.0f
#define MOVE_ACC_G              0.10f
#define MOVE_HOLD_MS            500

// 水位什麼時候更新（0.9.6）：IMU 判斷直立、沒在動（移動判斷本身會延續 MOVE_HOLD_MS），
// 而且電極0 最近 10 筆（1 秒）最大 − 最小 ≤ WATER_STABLE_RANGE（水面、手都穩了）→ 用這 10 筆的平均更新。
// 放下後約 1.5 秒更新。不穩定時保持舊值（倒水中、水面在晃、手正在扶）。
// 0.9.5 要靜止 1 秒後再收 3 秒、差距 ≤ 2，放下後 5～8 秒水位才變（IMU 放下時常常又判斷在動一兩下，每次都重算），太慢。
// 0.9.4 以前只看 IMU，放下時手還扶著的讀值會被當成水位，空杯跳出 10～70%。
// 還擋不掉的：手扶著時讀值慢慢爬（每秒變不到 WATER_STABLE_RANGE），會短暫顯示幾 %
#define WATER_SETTLE_MS         MOVE_HOLD_MS
#define WATER_AVG_N             10
#define WATER_STABLE_RANGE      3       // 讀值單位；靜置時雜訊 ±1，26 µA 時 3 約等於 1.8%（空杯到滿杯 ~164）
// 一直不穩定（雜訊特別大、一直在倒水）：連續這麼多筆都不穩定，就不管穩不穩定照常更新，免得水位卡住
#define WATER_UNSTABLE_MAX_N    100     // 10 秒
// 空杯附近的死區：換算出來 < 3% 一律當 0%。玻璃杯每次放進杯套的位置不一樣，空杯讀值會差好幾個單位，
// 放穩後量到 1～2% 的「假水位」
#define WATER_EMPTY_DEADBAND_PCT 3.0f
// 即時水位（0.9.9，BLE 0x08，只給 App 顯示）：最近幾筆直立時的電極0 平均。
// 3 筆 = 300 ms：雜訊 ±1 平均掉一點，倒水時 App 的水位慢不到半秒
#define WATER_LIVE_N            3
// 即時水位的遲滯：新的平均和上次輸出差 ≥ 這個（讀值單位）才換，否則照送上次的值，杯子放著時不會 48%～50% 來回跳。
// 和 WATER_STABLE_RANGE 一樣 3（26 µA 時約 1.8%）。穩定的水位每次更新都把輸出對齊過去；剛回到直立的第一個平均直接採用
#define WATER_LIVE_DEADBAND     3

// 喝水／加水事件：拿起來喝／加水（和 App 的 drink_detector.dart 一致）
#ifndef EVT_SETTLE_MS
#define EVT_SETTLE_MS           3000    // 直立、不在移動持續 3 秒才算「穩定」
#endif
#ifndef EVT_MIN_DELTA_PCT
#define EVT_MIN_DELTA_PCT       3.0f    // 水位變化 ≥ 3%（電極解析度約 2%）才算事件，否則當雜訊
#endif
#ifndef EVT_MAX_EPISODE_MS
#define EVT_MAX_EPISODE_MS      (10u * 60u * 1000u)   // 過程超過 10 分鐘：照樣產生事件，但帶 too_long
#endif

// 直立不動時水位下降也算喝水（韌體 0.4.0：用吸管喝，杯子放在桌上不會被拿起）。
// 穩定期間水位比基準低 ≥ EVT_STATIC_DELTA_PCT，而且「連續 EVT_STATIC_MIN_SAMPLES 筆」又「持續
// EVT_STATIC_HOLD_MS」都是，才產生一筆喝水事件；兩個條件都要滿足，中間有一筆回到門檻以內就重新算。
//   活動中每 100 ms 一筆（每筆是最近 1 秒 10 個讀值的平均）→ 預設實際上是「連續 8 秒」（80 筆）
//   休眠中每 5 秒一筆（每筆是 200 ms 內 10 個讀值的平均）  → 預設實際上是「連續 3 筆」（跨約 10 秒）
#ifndef EVT_STATIC_DROP_ENABLE
#define EVT_STATIC_DROP_ENABLE  1       // 0 = 關掉，回到 0.3.0 的行為：穩定期間水位升降都只更新基準，
                                        // 拿起放回結算時下降不到門檻，基準也照舊往下改成 B（小口不累積）
#endif
#ifndef EVT_STATIC_DELTA_PCT
#define EVT_STATIC_DELTA_PCT    EVT_MIN_DELTA_PCT   // 直立不動時下降多少（%）才算；預設和拿起來喝同一個門檻（合約 3%）。
                                                    // 漂移造成誤判時可以單獨調大，不影響拿起來喝的偵測
#endif
#ifndef EVT_STATIC_HOLD_MS
#define EVT_STATIC_HOLD_MS      8000    // 要持續多久（ms）。8 秒：水位是 1 秒的移動平均，單筆雜訊最多影響 1 秒，留 8 倍；
                                        // 又比休眠中 3 筆的跨度（約 10 秒）短一點，RTC 時鐘有 1% 誤差也不會卡在邊界多等一輪
#endif
#ifndef EVT_STATIC_MIN_SAMPLES
#define EVT_STATIC_MIN_SAMPLES  3       // 至少連續幾筆。主要管休眠（5 秒才一筆）：1 筆是單筆雜訊、2 筆仍可能是巧合，
                                        // 取 3；也避免量測間隔被拉長時，只靠 2 筆就滿足「持續 8 秒」
#endif

// 直立不動時水位上升也算加水（韌體 0.6.0 起：杯子放在桌上，直接把水倒進去，沒有被拿起；0.9.10 改寫確認規則）。
// 水位比基準高時記下起點 P（上升之前的基準）。確認之前基準一直留在 P、不往上推（喝水、拿起來的過程都從 P 算）：
//   確認：水位 ≥ P + EVT_STATIC_RISE_PCT「連續 EVT_STATIC_MIN_SAMPLES 筆、持續 EVT_STATIC_HOLD_MS」，
//         而且已經 EVT_STATIC_HOLD_MS 沒有「新高」（比上一次新高再高 ≥ EVT_STATIC_RISE_NEWHIGH_PCT）= 水倒完、停了
//         → 一筆加水 A = P、B = 確認當下的水位（不是看過的最高值），之後基準 = B
//   一直有新高（倒很久、慢慢倒）：從第一次超過門檻起等到 EVT_STATIC_RISE_MAX_WAIT_MS 就用當下的水位確認
//   還沒確認就離開穩定（拿起、移動、傾斜、休眠醒來）：當場不記任何事件；這段過程的基準 A 就是 P，
//         放穩後照拿起放回的規則結算：B ≥ P + 3% → 加水（saw_drinking 照常，App 會提示「可能漏記一次喝水」）、
//         B ≤ P − 3% → 喝水、其他不記
//   一直沒高於門檻（或超過之後又掉回門檻以下）超過 EVT_STATIC_RISE_WINDOW_MS：當成漂移或手碰到，不記，
//         基準接受目前的水位（只往上；漂移要被接受，不然累積到 3% 會變成假的加水）
// 為什麼這樣改（0.9.9 以前的問題）：
//   - 以前基準馬上跟著往上推：倒完水、還沒確認就拿起來 → 加水整筆漏掉（過程的基準已經是倒完的水位）
//   - 以前「連續高於門檻 2 秒就在拿起時補記加水」：手握著杯子時空杯會讀到 10～77%（HANDOFF 第 8 點），
//     握著不動 2 秒再拿起來就變成假的加水 → 拿掉，改成放穩後結算
//   - 倒水超過 10 秒（水位層放棄等穩定、每筆照常更新）時，倒到一半就滿 8 秒 → 一次倒水拆成兩筆；
//     現在要「沒有新高」8 秒才確認，倒水中一直有新高
//   - 以前 B = 看過的最高水位：倒水濺起、手靠近電極讀值會衝高，落回來之後又被直立不動的下降當成喝水（假的喝水）
//   - 休眠中量到倒水的一半就把基準往上推，醒來後只算得到後半
// 代價（寧可少記、不要亂記）：倒完水 8 秒內就用吸管喝掉一些，只會記一筆淨加水（喝的那一口不記）
#ifndef EVT_STATIC_RISE_ENABLE
#define EVT_STATIC_RISE_ENABLE  EVT_STATIC_DROP_ENABLE   // 預設和「直立不動下降」一起開關
#endif
#ifndef EVT_STATIC_RISE_PCT
#define EVT_STATIC_RISE_PCT     EVT_MIN_DELTA_PCT   // 比起點 P 高多少（%）才算；預設和拿起來加水同一個門檻
#endif
#ifndef EVT_STATIC_RISE_NEWHIGH_PCT
#define EVT_STATIC_RISE_NEWHIGH_PCT 1.0f    // 比上一次「新高」再高這麼多（%）才算新高（還在倒）；
                                            // 雜訊約 ±1%，放著不動的小跳動不會一直把確認往後延
#endif
#ifndef EVT_STATIC_RISE_MAX_WAIT_MS
#define EVT_STATIC_RISE_MAX_WAIT_MS 60000   // 從第一次超過門檻起最多等這麼久（一直有新高也確認，用當下的水位）
#endif
#ifndef EVT_STATIC_RISE_WINDOW_MS
#define EVT_STATIC_RISE_WINDOW_MS 60000 // 記下起點後這麼久都沒有（或不再）高於門檻：當成讀值漂移／手碰到，起點作廢，
                                        // 基準接受目前的水位（只往上）。倒水是幾秒內的事；漂移要 1 分鐘內升 3% 才會誤判
#endif
// 0.9.9 的 EVT_STATIC_RISE_QUICK_MS（連續高於門檻 2 秒就在拿起時補記加水）0.9.10 拿掉了，原因見上面

// BLE 0x09 DETECT（0.9.10，只給 App 顯示偵測進度）：放穩後「沒有事件」的結果（result_none）顯示多久
#ifndef EVT_RESULT_SHOW_MS
#define EVT_RESULT_SHOW_MS      1000
#endif

// 充電狀態（推測）：硬體讀不到充電 IC 的狀態，只能看電池電壓的變化（0.9.1 起改寫，見下面「充電狀態」）。
// 電池電壓是 32 次平均；活動中約 10 秒、休眠中約 30 秒量一次。充電 IC SGM40567-4.2 固定 120 mA 充電，充飽是 4.2 V。
// 插著 USB 時杯子的電由 USB 經二極體供應（電池那邊的 P-MOS 關掉），電池只接充電 IC、不帶負載。
// 門檻依實機紀錄（BATLOG）調整，數字見 README「充電狀態」。
#ifndef CHG_NO_BATTERY_MV
#define CHG_NO_BATTERY_MV       2500    // 低於這個 = 沒接電池（和 cup_battery_percent 一樣）→ 未知
#endif
#ifndef CHG_WINDOW_MS
#define CHG_WINDOW_MS           (10u * 60u * 1000u)  // 看最近 10 分鐘，切成三段（每段 3 分 20 秒）
#endif
#ifndef CHG_SEG_MIN_N
#define CHG_SEG_MIN_N           3       // 每段至少幾筆才判斷（休眠中 30 秒一筆，一段約 6 筆）
#endif
#ifndef CHG_SEG_RISE_MV
#define CHG_SEG_RISE_MV         6       // 充電中：後段中位數 − 中段 ≥ 這個，而且中段 − 前段 ≥ 這個
#endif
#ifndef CHG_SEG_RATIO_PCT
#define CHG_SEG_RATIO_PCT       40      // 而且兩段的升幅要差不多：小的 ≥ 大的 × 這個 %（一路穩定上升，不是一次跳動加慢慢回升）
#endif
#ifndef CHG_SETTLE_MS
#define CHG_SETTLE_MS           (5u * 60u * 1000u)   // 進休眠後這段時間的紀錄不拿來判斷「一路上升」（沒插線時電池從活動的負載恢復，
                                                      // 電壓會先快後慢回升十幾 mV，前幾分鐘像在充電）
#endif
#ifndef CHG_CONFIRM_MS
#define CHG_CONFIRM_MS          (2u * 60u * 1000u)   // 上面那條要連續成立這麼久才改成充電中
#endif
#ifndef CHG_HOLD_MV
#define CHG_HOLD_MV             4       // 已經是充電中：後段 − 前段 ≥ 這個（還在升）就維持；否則改成未知或沒在充電
#endif
#ifndef CHG_DROP_MV
#define CHG_DROP_MV             20      // 掉這麼多 → 沒在充電：前段 − 後段，或「最新 3 筆中位數」比「再前面 6 筆中位數」
#endif
#ifndef CHG_FLAT_MV
#define CHG_FLAT_MV             3       // 後段 − 前段 ≤ 這個（10 分鐘幾乎沒升）…
#endif
#ifndef CHG_CC_MAX_MV
#define CHG_CC_MAX_MV           4050    // …而且後段 < 這個 → 沒在充電（這個電壓以下充電 IC 是定電流充，一定會升）
#endif
#ifndef CHG_STALE_MS
#define CHG_STALE_MS            (5u * 60u * 1000u)   // 資料不夠判斷（中間很久沒量）時，充電中最多保留這麼久就改成未知
#endif
#ifndef BATT_CHG_OFFSET_MV
#define BATT_CHG_OFFSET_MV      80      // 充電中電池電壓比「沒插線、同樣電量」高多少（實測：USB 3825 mV、拔掉後平均約 3745 mV）
#endif
#ifndef BATT_PCT_STEP_MS
#define BATT_PCT_STEP_MS        (60u * 1000u)   // 回報的電量每這麼久最多變 1%
#endif
#define CHG_MAX_MV              6000    // 超過這個當成讀錯，截掉（紀錄用 int16）

#define RAD_TO_DEG_F            57.2957795f
#define ZERO_MAX_TILT_DEG       10.0f

/* ========================================================================== */
/*  姿態                                                                        */
/* ========================================================================== */
// 零點存在 RTC 記憶體：深度睡眠喚醒後沿用（醒來時杯子可能是拿在手上的，不能重新歸零）；
// 拔電、重新燒錄等冷開機時會清成 0
static RTC_DATA_ATTR float s_pitch0, s_roll0;        // 開機零點（度）
static RTC_DATA_ATTR float s_gx0, s_gy0, s_gz0;      // 陀螺儀偏移（度/秒）
static RTC_DATA_ATTR bool s_zero_valid;
static RTC_DATA_ATTR uint16_t s_learn_n;              // 零點學過幾次（0 = 開機時暫時記的）

// 連續靜止時的累積（學零點用）
static struct {
    int n;
    float sa[3], sg[3];
    float amin[3], amax[3];
} s_zl;
static uint32_t s_last_move_ms;
static bool s_have_sample;
static cup_pose_t s_pose = CUP_POSE_UNKNOWN;

static float wrap180(float deg)
{
    while (deg > 180.0f) deg -= 360.0f;
    while (deg < -180.0f) deg += 360.0f;
    return deg;
}

static void raw_angles(float ax, float ay, float az, float *pitch, float *roll)
{
    *roll = atan2f(ay, az) * RAD_TO_DEG_F;
    *pitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG_F;
}

bool cup_motion_set_zero(float ax, float ay, float az, float gx, float gy, float gz)
{
    float total = sqrtf(ax * ax + ay * ay + az * az);
    float p, r;
    raw_angles(ax, ay, az, &p, &r);
    float tilt = acosf(fminf(1.0f, fmaxf(-1.0f, cosf(p / RAD_TO_DEG_F) * cosf(r / RAD_TO_DEG_F)))) * RAD_TO_DEG_F;
    float gyro = sqrtf(gx * gx + gy * gy + gz * gz);
    if (fabsf(total - 1.0f) > MOVE_ACC_G || tilt > ZERO_MAX_TILT_DEG || gyro > 3 * MOVE_GYRO_DPS) {
        return false;
    }
    s_pitch0 = p;
    s_roll0 = r;
    s_gx0 = gx;
    s_gy0 = gy;
    s_gz0 = gz;
    s_zero_valid = true;
    s_learn_n = 0;   // 開機時記的只是暫時的：之後第一次放著學到的會整個取代
    return true;
}

static void still_reset(void)
{
    s_zl.n = 0;
}

static void still_add(float ax, float ay, float az, float gx, float gy, float gz)
{
    if (s_zl.n >= CUP_ZL_MAX_N) {
        return;
    }
    const float a[3] = { ax, ay, az }, g[3] = { gx, gy, gz };
    if (s_zl.n == 0) {
        for (int k = 0; k < 3; k++) {
            s_zl.sa[k] = s_zl.sg[k] = 0.0f;
            s_zl.amin[k] = s_zl.amax[k] = a[k];
        }
    }
    for (int k = 0; k < 3; k++) {
        s_zl.sa[k] += a[k];
        s_zl.sg[k] += g[k];
        if (a[k] < s_zl.amin[k]) s_zl.amin[k] = a[k];
        if (a[k] > s_zl.amax[k]) s_zl.amax[k] = a[k];
    }
    s_zl.n++;
}

// 靜止累積的平均；range_ok = 每軸變動 ≤ range_g 而且重力大小接近 1 g
static bool still_mean(float range_g, float a[3], float g[3])
{
    bool ok = true;
    for (int k = 0; k < 3; k++) {
        a[k] = s_zl.sa[k] / (float)s_zl.n;
        g[k] = s_zl.sg[k] / (float)s_zl.n;
        if (s_zl.amax[k] - s_zl.amin[k] > range_g) {
            ok = false;
        }
    }
    float total = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    return ok && fabsf(total - 1.0f) <= CUP_ZL_TOTAL_G;
}

static float tilt_of(float pitch, float roll)
{
    float c = cosf(pitch / RAD_TO_DEG_F) * cosf(roll / RAD_TO_DEG_F);
    return acosf(fminf(1.0f, fmaxf(-1.0f, c))) * RAD_TO_DEG_F;
}

void cup_motion_get_zero(cup_zero_t *z)
{
    z->pitch0 = s_pitch0;
    z->roll0 = s_roll0;
    z->gx0 = s_gx0;
    z->gy0 = s_gy0;
    z->gz0 = s_gz0;
    z->learn_n = s_zero_valid ? s_learn_n : 0;
}

void cup_motion_load_zero(const cup_zero_t *z)
{
    s_pitch0 = z->pitch0;
    s_roll0 = z->roll0;
    s_gx0 = z->gx0;
    s_gy0 = z->gy0;
    s_gz0 = z->gz0;
    s_learn_n = z->learn_n;
    s_zero_valid = z->learn_n > 0;
    still_reset();
}

cup_zero_learn_t cup_motion_learn_zero(float *dev_deg)
{
    if (dev_deg) {
        *dev_deg = 0.0f;
    }
    if (s_zl.n < CUP_ZL_MIN_N) {
        return CUP_ZERO_SKIP_SHORT;
    }
    float a[3], g[3];
    if (!still_mean(CUP_ZL_RANGE_G, a, g)) {
        return CUP_ZERO_SKIP_UNSTEADY;
    }
    float p, r;
    raw_angles(a[0], a[1], a[2], &p, &r);
    bool learned = s_zero_valid && s_learn_n > 0;
    float dev = learned ? tilt_of(p - s_pitch0, wrap180(r - s_roll0)) : tilt_of(p, r);
    if (dev_deg) {
        *dev_deg = dev;
    }
    if (dev > (learned ? CUP_ZL_MAX_DEV_DEG : ZERO_MAX_TILT_DEG)) {
        return CUP_ZERO_SKIP_TILTED;
    }
    // 前幾次用平均（1、1/2、1/3、1/4），之後固定往新量測靠 CUP_ZL_ALPHA
    float alpha = !learned ? 1.0f : (s_learn_n < 4 ? 1.0f / (float)(s_learn_n + 1) : CUP_ZL_ALPHA);
    s_pitch0 += alpha * (p - s_pitch0);
    s_roll0 = wrap180(s_roll0 + alpha * wrap180(r - s_roll0));
    s_gx0 += alpha * (g[0] - s_gx0);
    s_gy0 += alpha * (g[1] - s_gy0);
    s_gz0 += alpha * (g[2] - s_gz0);
    s_zero_valid = true;
    s_learn_n = learned ? (uint16_t)(s_learn_n < 60000 ? s_learn_n + 1 : s_learn_n) : 1;
    still_reset();
    return CUP_ZERO_LEARNED;
}

bool cup_motion_force_zero(void)
{
    float a[3], g[3];
    if (s_zl.n < CUP_ZL_FORCE_MIN_N || !still_mean(2.0f * CUP_ZL_RANGE_G, a, g)) {
        return false;
    }
    raw_angles(a[0], a[1], a[2], &s_pitch0, &s_roll0);
    s_gx0 = g[0];
    s_gy0 = g[1];
    s_gz0 = g[2];
    s_zero_valid = true;
    if (s_learn_n < CUP_ZL_FORCE_TRUST) {
        s_learn_n = CUP_ZL_FORCE_TRUST;
    }
    still_reset();
    return true;
}

int cup_motion_still_samples(void)
{
    return s_zl.n;
}

const char *cup_zero_learn_name(cup_zero_learn_t r)
{
    switch (r) {
    case CUP_ZERO_LEARNED:       return "已學";
    case CUP_ZERO_SKIP_SHORT:    return "靜止不夠久";
    case CUP_ZERO_SKIP_UNSTEADY: return "讀值不穩";
    case CUP_ZERO_SKIP_TILTED:   return "和零點差太多";
    default:                     return "?";
    }
}

bool cup_motion_has_zero(void)
{
    return s_zero_valid;
}

void cup_motion_update(float ax, float ay, float az, float gx, float gy, float gz,
                       uint32_t now_ms, cup_motion_t *out)
{
    float p, r;
    raw_angles(ax, ay, az, &p, &r);
    float pitch = PITCH_SIGN * (p - s_pitch0);
    float roll = ROLL_SIGN * wrap180(r - s_roll0);
    float c = cosf(pitch / RAD_TO_DEG_F) * cosf(roll / RAD_TO_DEG_F);
    float tilt = acosf(fminf(1.0f, fmaxf(-1.0f, c))) * RAD_TO_DEG_F;

    // 移動判斷
    float dgx = gx - s_gx0, dgy = gy - s_gy0, dgz = gz - s_gz0;
    float gyro = sqrtf(dgx * dgx + dgy * dgy + dgz * dgz);
    float total = sqrtf(ax * ax + ay * ay + az * az);
    if (!s_have_sample || gyro > MOVE_GYRO_DPS || fabsf(total - 1.0f) > MOVE_ACC_G) {
        s_last_move_ms = now_ms;
        s_have_sample = true;
        still_reset();   // 動了：學零點的累積重來
    } else {
        still_add(ax, ay, az, gx, gy, gz);
    }
    uint32_t still_ms = now_ms - s_last_move_ms;
    bool moving = still_ms < MOVE_HOLD_MS;

    // 姿態分類
    float upright_limit = (s_pose == CUP_POSE_UPRIGHT) ? UPRIGHT_EXIT_DEG : UPRIGHT_ENTER_DEG;
    cup_pose_t pose;
    if (tilt < upright_limit) {
        pose = CUP_POSE_UPRIGHT;
    } else if (tilt >= LYING_DEG && still_ms >= LYING_STILL_MS) {
        pose = CUP_POSE_LYING;
    } else if (tilt >= DRINKING_DEG) {
        pose = CUP_POSE_DRINKING;
    } else {
        pose = CUP_POSE_TILTED;
    }
    s_pose = pose;

    out->pitch_deg = pitch;
    out->roll_deg = roll;
    out->tilt_deg = tilt;
    out->moving = moving;
    out->still_ms = still_ms;
    out->pose = pose;
    out->water_ok = (pose == CUP_POSE_UPRIGHT) && still_ms >= WATER_SETTLE_MS;
}

void cup_motion_mark_moving(uint32_t now_ms)
{
    s_last_move_ms = now_ms;
    s_have_sample = true;
    still_reset();
}

const char *cup_pose_label(cup_pose_t pose)
{
    switch (pose) {
    case CUP_POSE_UPRIGHT:  return "直立";
    case CUP_POSE_TILTED:   return "傾斜";
    case CUP_POSE_DRINKING: return "飲用中";
    case CUP_POSE_LYING:    return "倒下";
    default:                return "未知";
    }
}

/* ========================================================================== */
/*  水位                                                                        */
/* ========================================================================== */
static uint16_t s_buf[WATER_AVG_N];
static int s_buf_n, s_buf_pos;
static int s_unstable_n;   // 收滿之後連續幾筆不穩定
// 最後一次有效的水位（電極0 平均）存在 RTC 記憶體：喚醒後杯子還沒放穩前，App 也能先拿到上次的水位。
// 存讀值而不是 %：改校正值後，目前的水位馬上用新的校正值換算
static RTC_DATA_ATTR bool s_have_water;
static RTC_DATA_ATTR float s_water_e0;
static bool s_holding = true;
static uint16_t s_cal_empty = LEVEL_E0_EMPTY;
static uint16_t s_cal_full = LEVEL_E0_FULL;

bool cup_water_calibration_valid(uint16_t empty, uint16_t full)
{
    return empty <= LEVEL_E0_MAX && full < empty && (empty - full) >= LEVEL_MIN_SPAN;
}

bool cup_water_set_calibration(uint16_t empty, uint16_t full)
{
    if (!cup_water_calibration_valid(empty, full)) {
        return false;
    }
    s_cal_empty = empty;
    s_cal_full = full;
    return true;
}

void cup_water_get_calibration(uint16_t *empty, uint16_t *full)
{
    *empty = s_cal_empty;
    *full = s_cal_full;
}

void cup_water_default_calibration(uint16_t *empty, uint16_t *full)
{
    *empty = LEVEL_E0_EMPTY;
    *full = LEVEL_E0_FULL;
}

static cup_water_pts_t s_pts;   // n = 0：沒有電子秤對照表

bool cup_water_points_valid(const cup_water_pts_t *p)
{
    if (p->n == 0) {
        return true;   // 清掉
    }
    if (p->n < 2 || p->n > CUP_WATER_MAX_PTS || p->e0[0] > LEVEL_E0_MAX) {
        return false;
    }
    for (int i = 1; i < p->n; i++) {
        if (p->e0[i] >= p->e0[i - 1] || p->ml[i] <= p->ml[i - 1]) {
            return false;
        }
    }
    if (p->e0[0] - p->e0[p->n - 1] < LEVEL_MIN_SPAN) {
        return false;
    }
    return p->full_ml >= p->ml[1] && p->full_ml <= p->ml[p->n - 1] && p->full_ml > 0;
}

bool cup_water_set_points(const cup_water_pts_t *p)
{
    if (!cup_water_points_valid(p)) {
        return false;
    }
    s_pts = *p;
    return true;
}

void cup_water_get_points(cup_water_pts_t *p)
{
    *p = s_pts;
}

bool cup_water_e0_to_ml(float e0, float *ml)
{
    const cup_water_pts_t *p = &s_pts;
    if (p->n < 2) {
        return false;
    }
    if (e0 >= p->e0[0]) {
        *ml = p->ml[0];            // 比第一點（空杯）還高 → 空杯
        return true;
    }
    int i = 1;
    while (i < p->n - 1 && e0 < p->e0[i]) {
        i++;
    }
    // 第 i−1 點和第 i 點之間（比最後一點還低：用最後一段延伸，換成 % 時會截在 100）
    float t = ((float)p->e0[i - 1] - e0) / (float)(p->e0[i - 1] - p->e0[i]);
    *ml = (float)p->ml[i - 1] + t * (float)(p->ml[i] - p->ml[i - 1]);
    return true;
}

uint16_t cup_water_full_ml(void)
{
    return s_pts.n >= 2 ? s_pts.full_ml : 0;
}

float cup_water_e0_to_pct(float e0)
{
    float ml;
    float pct = cup_water_e0_to_ml(e0, &ml)
                    ? ml * 100.0f / (float)s_pts.full_ml
                    : ((float)s_cal_empty - e0) * 100.0f / (float)(s_cal_empty - s_cal_full);
    if (pct < WATER_EMPTY_DEADBAND_PCT) pct = 0.0f;
    if (pct > 100.0f) pct = 100.0f;
    return pct;
}

static void water_reset_window(void)
{
    s_buf_n = 0;
    s_buf_pos = 0;
    s_unstable_n = 0;
}

/* ---- 插線偏移（0.9.8）：說明見 cup_state.h ---- */
#define PLUG_SETTLE_N       10      // 插拔後前 10 筆（約 1 秒；休眠中 = 下一組）不算：讀值剛跳
#define PLUG_PRE_MAX_GAP    50      // 插拔前的穩定讀值最多是幾次判斷之前的（約 5 秒；讀值偶爾跳 4 也抓得到）
#define PLUG_MAX_OFF        80.0f   // 學到的偏移超過這個不信（插拔時杯子被碰到、剛好在倒水）

static bool s_plug_known;           // 收過插電狀態了（開機第一次只記狀態）
static bool s_plugged, s_plug_pc;   // 目前插著線、插的是電腦
static cup_plug_offsets_t s_plug;   // 學過的偏移
static cup_plug_cal_t s_pcal;       // 工具量的插線校正（有的話優先，不自動學）
static bool s_plug_new;             // 學到新的，還沒存 flash
static int s_settle_n;              // 插拔後還要丟掉幾筆
// 插拔前的穩定讀值：最近兩次穩定的平均（原始讀值）和它是第幾次判斷；s_try_n = 目前是第幾次判斷。
// 偵測到插拔的那一輪，讀值可能已經先跳了：最新一次判斷不算，用它之前的
static uint32_t s_try_n;
static float s_raw_v[2];
static uint32_t s_raw_at[2];
static int s_raw_cnt;               // 0～2：杯子動過就清掉
// 等插拔後第一次穩定：s_pend = 有可信的插拔前讀值 s_pend_pre；s_pend_kind = 學到的要記在哪一種
static bool s_pend, s_pend_to_plug;
static float s_pend_pre;
static int s_pend_kind;

// 插拔時通知事件偵測（0.9.10，在下面「喝水／加水事件」）：插拔那一下讀值跳一截，不能變成事件
static void evt_plug_begin(bool pre_ok, float pre_pct);
static void evt_plug_tilted(void);
static void evt_plug_end(bool reliable, float post_pct);

static int plug_kind(bool pc)
{
    return pc ? CUP_PLUG_COMPUTER : CUP_PLUG_CHARGER;
}

float cup_water_plug_offset(void)
{
    if (!s_plugged) {
        return 0.0f;
    }
    int k = plug_kind(s_plug_pc);
    if (s_plug.have & (1u << k)) {
        return s_plug.off[k];
    }
    if (s_plug.have & (1u << (k ^ 1))) {
        return s_plug.off[k ^ 1];
    }
    return 0.0f;
}

bool cup_water_plugged(void)
{
    return s_plugged;
}

float cup_water_correct(float raw_e0)
{
    if (s_plugged && s_pcal.valid) {
        return s_pcal.e + (raw_e0 - s_pcal.ep) * (s_pcal.e - s_pcal.f) / (s_pcal.ep - s_pcal.fp);
    }
    return raw_e0 - cup_water_plug_offset();
}

bool cup_water_plug_cal_valid(const cup_plug_cal_t *c)
{
    if (!c->valid) {
        return true;
    }
    return c->e <= (float)LEVEL_E0_MAX && c->ep <= (float)LEVEL_E0_MAX && c->f > 0.0f && c->fp > 0.0f &&
           c->e - c->f >= (float)LEVEL_MIN_SPAN && c->ep - c->fp >= (float)LEVEL_MIN_SPAN &&
           fabsf(c->e - c->ep) <= 200.0f && fabsf(c->f - c->fp) <= 200.0f;
}

bool cup_water_set_plug_cal(const cup_plug_cal_t *c)
{
    if (!cup_water_plug_cal_valid(c)) {
        return false;
    }
    s_pcal = *c;
    if (s_pcal.valid) {
        s_pend = false;   // 有校正就不用學
    }
    return true;
}

void cup_water_get_plug_cal(cup_plug_cal_t *c)
{
    *c = s_pcal;
}

void cup_water_set_plug(bool plugged, bool computer)
{
    if (!s_plug_known || plugged == s_plugged) {
        s_plug_known = true;
        s_plugged = plugged;
        s_plug_pc = computer;   // 插電腦時 D3 先變高、USB 連上晚一點：插著時插法可以再更新
        return;
    }
    int was_kind = plug_kind(s_plug_pc);
    // 插拔前的讀值：最新一次判斷之前的那次穩定
    int i = (s_raw_cnt >= 1 && s_raw_at[0] < s_try_n) ? 0 : 1;
    bool pre_recent = s_raw_cnt > i && s_try_n - s_raw_at[i] <= PLUG_PRE_MAX_GAP;
    // 事件偵測用的插拔前水位：同一筆讀值，用插拔前的插線狀態修正（要在改 s_plugged 之前算）；
    // 沒有夠新的就用目前的水位
    evt_plug_begin(s_have_water,
                   cup_water_e0_to_pct(pre_recent ? cup_water_correct(s_raw_v[i]) : s_water_e0));
    s_plugged = plugged;
    s_plug_pc = computer;
    s_pend = !s_pcal.valid && pre_recent;
    s_pend_pre = s_raw_v[i];
    s_pend_to_plug = plugged;
    s_pend_kind = was_kind;
    s_raw_cnt = 0;
    water_reset_window();
    s_settle_n = PLUG_SETTLE_N;
    s_holding = true;
}

void cup_water_set_plug_offsets(const cup_plug_offsets_t *o)
{
    s_plug = *o;
    s_plug.have &= 3u;
}

void cup_water_get_plug_offsets(cup_plug_offsets_t *o)
{
    *o = s_plug;
}

bool cup_water_plug_learned(void)
{
    bool r = s_plug_new;
    s_plug_new = false;
    return r;
}

// 插拔後第一次穩定：和插拔前比，學偏移
static void plug_learn(float post)
{
    s_pend = false;
    float off = s_pend_to_plug ? post - s_pend_pre : s_pend_pre - post;
    if (off > PLUG_MAX_OFF || off < -PLUG_MAX_OFF) {
        return;
    }
    // 插上：插法用現在的（插電腦時 USB 晚一點才連上）；拔掉：用拔之前的
    int k = s_pend_to_plug ? plug_kind(s_plug_pc) : s_pend_kind;
    s_plug.off[k] = off;
    s_plug.have |= (uint8_t)(1u << k);
    s_plug_new = true;
}

// 杯子傾斜過（拿起來喝、倒水）：插拔前後的水量可能不一樣，不能比。
// 直立時晃一下不算：插拔線本來就會碰到杯子，等它再放穩量到的水量還是一樣
static void plug_tilted(void)
{
    s_raw_cnt = 0;
    s_pend = false;
    evt_plug_tilted();
}

static void live_snap(float e0);

// 一組讀值夠穩定（最大 − 最小 ≤ WATER_STABLE_RANGE 或 force）就把平均存成目前的水位，否則保持舊值
static bool water_take(const uint16_t *v, int n, bool force)
{
    uint32_t sum = 0;
    uint16_t lo = v[0], hi = v[0];
    for (int i = 0; i < n; i++) {
        sum += v[i];
        if (v[i] < lo) lo = v[i];
        if (v[i] > hi) hi = v[i];
    }
    s_try_n++;
    if (!force && hi - lo > WATER_STABLE_RANGE) {
        s_holding = true;
        return false;
    }
    float raw = (float)sum / n;
    if (force) {
        s_pend = false;   // 一直不穩定：這次插拔不學，用之前學到的
    } else {
        if (s_pend) {
            plug_learn(raw);
        }
        s_raw_v[1] = s_raw_v[0];
        s_raw_at[1] = s_raw_at[0];
        s_raw_v[0] = raw;
        s_raw_at[0] = s_try_n;
        if (s_raw_cnt < 2) {
            s_raw_cnt++;
        }
    }
    s_water_e0 = cup_water_correct(raw);
    s_have_water = true;
    s_holding = false;
    // 插拔後第一次有水位：事件偵測把基準平移過去（force = 一直不穩定、放棄等待的值，不可信 → 基準重來）
    evt_plug_end(!force, cup_water_e0_to_pct(s_water_e0));
    if (!force) {
        // 真的穩定了：即時水位對齊過去，放著時 0x08 和 0x02 是同一個數字。
        // 一直不穩定、放棄等待的更新（force）不對齊：那是倒水中的 1 秒平均，會把即時水位往回拉
        live_snap(s_water_e0);
    }
    return true;
}

void cup_water_add_sample(uint16_t e0, bool valid)
{
    if (!valid) {
        // 傾斜或移動：清掉暫存，回到直立靜止後重新累積，避免混到晃動中的讀值
        water_reset_window();
        s_holding = true;
        if (s_pose != CUP_POSE_UPRIGHT && s_pose != CUP_POSE_UNKNOWN) {
            plug_tilted();
        }
        return;
    }
    if (s_settle_n > 0) {
        s_settle_n--;   // 剛插拔：讀值還在跳
        s_holding = true;
        return;
    }
    s_buf[s_buf_pos] = e0;
    s_buf_pos = (s_buf_pos + 1) % WATER_AVG_N;
    if (s_buf_n < WATER_AVG_N) {
        s_buf_n++;
    }
    if (s_buf_n < WATER_AVG_N) {
        s_holding = true;   // 還沒收滿 1 秒
        return;
    }
    if (water_take(s_buf, s_buf_n, s_unstable_n >= WATER_UNSTABLE_MAX_N)) {
        // 穩定（或已經放棄等穩定）：放棄等待後就一直照常更新，直到杯子被動到
        if (s_unstable_n < WATER_UNSTABLE_MAX_N) {
            s_unstable_n = 0;
        }
    } else {
        s_unstable_n++;
    }
}

bool cup_water_add_burst(const uint16_t *e0, int n, bool valid)
{
    // 休眠中一次量好的一組讀值（200 ms 內 10 筆），自己就是一個判斷窗；順便清掉活動中的暫存，喚醒後重新收
    water_reset_window();
    if (!valid || n <= 0) {
        s_holding = true;
        plug_tilted();   // 休眠中不是直立
        return false;
    }
    if (s_settle_n > 0) {
        s_settle_n = 0;   // 剛插拔：這組不算，下一組再量
        s_holding = true;
        return false;
    }
    return water_take(e0, n, false);
}

bool cup_water_get(float *pct)
{
    if (!s_have_water) {
        return false;
    }
    *pct = cup_water_e0_to_pct(s_water_e0);
    return true;
}

bool cup_water_holding(void)
{
    return s_holding;
}

/* ---- 即時水位（0.9.9）：說明見 cup_state.h。自己的暫存，不碰上面的 s_buf、s_holding、s_unstable_n ---- */
static uint16_t s_live[WATER_LIVE_N];
static int s_live_n, s_live_pos;
static bool s_live_fresh = true;    // 暫存剛清掉（剛回到直立）：下一個收滿的平均直接採用，不看遲滯
static bool s_live_have_out;
static float s_live_out;            // 上次輸出的讀值（已經 cup_water_correct 過，和 s_water_e0 同單位）

void cup_water_live_reset(void)
{
    s_live_n = 0;
    s_live_pos = 0;
    s_live_fresh = true;
}

// 穩定的水位更新了（water_take）：輸出直接用穩定的讀值
static void live_snap(float e0)
{
    s_live_out = e0;
    s_live_have_out = true;
}

void cup_water_live_add_sample(uint16_t e0, bool upright)
{
    // 不是直立、剛插拔（上面的水位也還在丟讀值，s_settle_n 由 cup_water_add_sample 遞減）→ 重新收
    if (!upright || s_settle_n > 0) {
        cup_water_live_reset();
        return;
    }
    s_live[s_live_pos] = e0;
    s_live_pos = (s_live_pos + 1) % WATER_LIVE_N;
    if (s_live_n < WATER_LIVE_N) {
        s_live_n++;
    }
    if (s_live_n < WATER_LIVE_N) {
        return;
    }
    uint32_t sum = 0;
    for (int i = 0; i < s_live_n; i++) {
        sum += s_live[i];
    }
    // 和穩定的水位同一個單位（water_take 存的是 cup_water_correct(平均)）
    float avg = cup_water_correct((float)sum / (float)s_live_n);
    if (s_live_fresh || !s_live_have_out || fabsf(avg - s_live_out) >= (float)WATER_LIVE_DEADBAND) {
        s_live_out = avg;
        s_live_have_out = true;
        s_live_fresh = false;
    }
}

bool cup_water_live_get(float *pct)
{
    if (s_settle_n > 0 || s_live_n < WATER_LIVE_N || !s_live_have_out) {
        return false;
    }
    // 和穩定的水位同一條換算（cup_water_get 也是 cup_water_e0_to_pct）
    *pct = cup_water_e0_to_pct(s_live_out);
    return true;
}

/* ========================================================================== */
/*  喝水／加水事件                                                              */
/* ========================================================================== */
static uint32_t pct_to_half(float pct);   // 0.5% 單位（0～200），0x07 和 0x09 共用，在下面
// 基準與進行中的過程存在 RTC 記憶體：深度睡眠（若打開）醒來後接著算；斷電重開時清空。
// 時間（now_ms）由呼叫端提供，main.c 用 RTC 計時器（深度睡眠時也繼續走），過程的開始時間醒來後仍有效
static RTC_DATA_ATTR bool s_have_base;
static RTC_DATA_ATTR float s_base_pct;          // 基準水位 A（直立不動的上升還沒確認時 = 起點 P，見 track_rise）
static RTC_DATA_ATTR bool s_episode;            // 是否有進行中的過程（拿起還沒放回穩定）
static RTC_DATA_ATTR uint32_t s_episode_start;
static RTC_DATA_ATTR bool s_saw_drinking;
static bool s_still;                            // 目前直立且不在移動
static uint32_t s_still_since;
// 直立不動時的下降確認。故意不放 RTC 記憶體：深度睡眠醒來後從頭確認（基準有保留、而且沒有往下跟，不會漏算）；
// 放了反而會讓「睡前 1 筆 + 醒來 1 筆」就滿足持續時間
static int s_drop_n;                            // 已經連續幾筆「比基準低 ≥ 門檻」（0 = 目前沒有）
static uint32_t s_drop_since;                   // 這一串第一筆的時間

static void drop_clear(void)
{
    s_drop_n = 0;
}

static void result_none(uint32_t now_ms);

// 下降確認中（超過 1 秒）水位又回到門檻以內：沒有事件（0x09 顯示 result_none；更短的是單筆雜訊，不顯示）
static void drop_back(uint32_t now_ms)
{
    if (s_drop_n > 0 && (uint32_t)(now_ms - s_drop_since) >= 1000) {
        result_none(now_ms);
    }
    drop_clear();
}

// 直立不動時的上升確認（0.9.10 改寫，規則見上面 EVT_STATIC_RISE_* 的說明）。和下降一樣不放 RTC 記憶體：
// 深度睡眠醒來後從頭確認。基準在確認之前一直是起點 P（RTC 記憶體裡存的就是 P），醒來後的過程從 P 結算，不會漏
static bool s_rise;                             // 有待確認的上升（水位比基準高過）
static float s_rise_from;                       // 起點 P：開始上升之前的基準（確認前基準一直 = P）
static uint32_t s_rise_start;                   // 記下起點的時間（EVT_STATIC_RISE_WINDOW_MS 從這裡算）
static int s_rise_n;                            // 已經連續幾筆「≥ P + 門檻」（0 = 目前沒有）
static uint32_t s_rise_since;                   // 這一串連續高於門檻的第一筆的時間
static bool s_rise_crossed;                     // 這段上升超過過門檻（BLE 0x09 顯示「加水確認中」）
static uint32_t s_rise_first;                   // 第一次超過門檻的時間（EVT_STATIC_RISE_MAX_WAIT_MS 從這裡算；事件的開始時間）
static float s_rise_high;                       // 最近一次「新高」的水位
static uint32_t s_rise_high_at;                 // 最近一次新高的時間

static void rise_clear(void)
{
    s_rise = false;
    s_rise_n = 0;
    s_rise_crossed = false;
}

// BLE 0x09 DETECT 顯示用（0.9.10）：最新的穩定水位、「沒有事件」的結果
static bool s_have_level;
static float s_level_pct;
static bool s_result_none;
static uint32_t s_result_at;

static void result_none(uint32_t now_ms)
{
    s_result_none = true;
    s_result_at = now_ms;
}

// 暫停偵測（0.9.10）：校正工具在用（cup_event_set_paused），插拔線後等讀值穩定（s_plug_wait）
static bool s_paused;
static bool s_plug_wait;                        // 插拔後還沒拿到第一次穩定的水位
static bool s_plug_pre_ok;                      // 有插拔前的水位
static float s_plug_pre_pct;                    // 插拔前的水位（用插拔前的插線狀態修正）
static bool s_plug_tilt;                        // 等待期間杯子傾斜過（可能喝過、倒過水）

// 清掉基準、過程與待確認的上升／下降（不動暫停、插拔等待：那是外面的狀態）
static void evt_clear(void)
{
    s_have_base = false;
    s_base_pct = 0.0f;
    s_episode = false;
    s_episode_start = 0;
    s_saw_drinking = false;
    s_still = false;
    s_still_since = 0;
    s_drop_n = 0;
    s_drop_since = 0;
    rise_clear();
    s_rise_from = 0.0f;
    s_rise_start = 0;
    s_rise_since = 0;
    s_rise_first = 0;
    s_rise_high = 0.0f;
    s_rise_high_at = 0;
    s_result_none = false;
}

static float clamp_pct(float pct)
{
    return pct < 0.0f ? 0.0f : pct > 100.0f ? 100.0f : pct;
}

// 插拔線（cup_water_set_plug 偵測到插上／拔掉）：讀值會跳一截，等插拔後第一次穩定的水位再處理，期間暫停
static void evt_plug_begin(bool pre_ok, float pre_pct)
{
    s_plug_wait = true;
    s_plug_pre_ok = pre_ok;
    s_plug_pre_pct = pre_pct;
    s_plug_tilt = false;
    drop_clear();
}

static void evt_plug_tilted(void)
{
    if (s_plug_wait) {
        s_plug_tilt = true;
    }
}

// 插拔後第一次穩定的水位：插拔那一下水量不會變，前後的差就是讀值跳的量 → 基準、起點 P 一起平移，不產生事件。
// 中間傾斜過（可能喝過、倒過水）、沒有插拔前的水位、這次是放棄等穩定的值 → 基準重來（下次放穩只建立基準）
static void evt_plug_end(bool reliable, float post_pct)
{
    if (!s_plug_wait) {
        return;
    }
    s_plug_wait = false;
    if (!s_have_base) {
        return;
    }
    if (!reliable || !s_plug_pre_ok || s_plug_tilt) {
        evt_clear();
        return;
    }
    float jump = post_pct - s_plug_pre_pct;
    s_base_pct = clamp_pct(s_base_pct + jump);
    if (s_rise) {
        s_rise_from = clamp_pct(s_rise_from + jump);
        s_rise_high += jump;
    }
    if (s_have_level) {
        s_level_pct = clamp_pct(s_level_pct + jump);
    }
    drop_clear();
}

// 穩定、沒有進行中的過程時，每一筆水位都看一次：直立不動時水位上升的規則。確認時回傳 true（加水事件）。
// 有待確認的上升時基準一直是起點 P，不往上推；確認時基準 = B
static bool track_rise(float level, uint32_t now_ms, cup_event_t *out)
{
    if (!s_rise) {
        if (level <= s_base_pct + 1e-4f) {
            return false;
        }
        s_rise = true;         // 比基準高：記下起點（就是現在的基準），基準不動
        s_rise_from = s_base_pct;
        s_rise_start = now_ms;
        s_rise_n = 0;
        s_rise_crossed = false;
        s_rise_high = level;
        s_rise_high_at = now_ms;
    } else if (level >= s_rise_high + EVT_STATIC_RISE_NEWHIGH_PCT - 1e-4f) {
        s_rise_high = level;   // 新高：還在倒
        s_rise_high_at = now_ms;
    }
    if (level - s_rise_from < EVT_STATIC_RISE_PCT - 1e-4f) {
        s_rise_n = 0;          // 還不到門檻（或掉回門檻以下）：連續筆數重新算
        if ((uint32_t)(now_ms - s_rise_start) > EVT_STATIC_RISE_WINDOW_MS) {
            // 太久沒有高於門檻：漂移或手碰到，不記。基準接受目前的水位（只往上）
            bool crossed = s_rise_crossed;
            rise_clear();
            if (level > s_base_pct) {
                s_base_pct = level;
            }
            if (crossed) {
                result_none(now_ms);
            }
        }
        return false;
    }
    if (s_rise_n == 0) {
        s_rise_since = now_ms;
    }
    if (!s_rise_crossed) {
        s_rise_crossed = true;
        s_rise_first = now_ms;
    }
    if (s_rise_n < 1000000) {
        s_rise_n++;
    }
    bool quiet = (uint32_t)(now_ms - s_rise_since) >= EVT_STATIC_HOLD_MS &&
                 (uint32_t)(now_ms - s_rise_high_at) >= EVT_STATIC_HOLD_MS;   // 倒完了：持續夠久、而且沒有新高
    bool capped = (uint32_t)(now_ms - s_rise_first) >= EVT_STATIC_RISE_MAX_WAIT_MS;
    if (s_rise_n < EVT_STATIC_MIN_SAMPLES || !(quiet || capped)) {
        return false;
    }
    out->kind = CUP_EVT_REFILL;
    out->before_pct = s_rise_from;
    out->after_pct = level;         // B = 確認當下的水位（不是最高值：倒水濺起、手靠近時的衝高不算）
    out->saw_drinking = false;
    out->too_long = false;
    out->stationary = true;
    out->start_ms = s_rise_first;   // 水位第一次高於「起點 + 門檻」的時間
    out->end_ms = now_ms;
    s_base_pct = level;
    rise_clear();
    drop_clear();
    return true;
}

static void episode_begin(uint32_t now_ms)
{
    // 還沒有基準（剛開機）時不開始過程：第一次穩定只建立基準
    if (s_have_base && !s_episode) {
        s_episode = true;
        s_episode_start = now_ms;
        s_saw_drinking = false;
    }
}

// 離開穩定（拿起、移動、傾斜、喚醒）：還沒確認的下降、上升都交給這段過程結算，當場不記任何事件。
// 基準沒有往下跟、也沒有往上推（還是 P），過程放穩後從它算起，不會漏也不會重複
static void leave_still(uint32_t now_ms)
{
    s_still = false;
    drop_clear();
    rise_clear();
    episode_begin(now_ms);
}

// 穩定、沒有進行中的過程時拿到一筆水位（活動中每 100 ms、休眠中每 5 秒）：直立不動的規則
static bool track_stable(float level, uint32_t now_ms, cup_event_t *out)
{
    // 先看是不是加水（有待確認的上升時基準不動，見 track_rise）
    if (EVT_STATIC_RISE_ENABLE && track_rise(level, now_ms, out)) {
        return true;
    }
    if (!EVT_STATIC_DROP_ENABLE) {
        // 0.3.0 的行為：基準跟著水位走（有待確認的上升時留在起點）
        if (!s_rise) {
            s_base_pct = level;
        }
        return false;
    }
    if (level >= s_base_pct) {
        if (!EVT_STATIC_RISE_ENABLE) {
            s_base_pct = level;   // 沒有上升的規則：基準照舊跟著往上
        }
        drop_back(now_ms);
        return false;
    }
    // 比基準低：基準不往下跟（小口喝可以累積；這時拿起杯子，過程會用原本的基準結算）
    const float th = EVT_STATIC_DELTA_PCT - 1e-4f;   // 容許浮點誤差，剛好等於門檻也算
    if (s_base_pct - level < th) {
        drop_back(now_ms);     // 還不到門檻（或回到門檻以內）：連續筆數重新算
        return false;
    }
    if (s_drop_n == 0) {
        s_drop_since = now_ms;
    }
    if (s_drop_n < 1000000) {
        s_drop_n++;
    }
    if (s_drop_n < EVT_STATIC_MIN_SAMPLES || (uint32_t)(now_ms - s_drop_since) < EVT_STATIC_HOLD_MS) {
        return false;          // 還沒持續夠久
    }
    out->kind = CUP_EVT_DRINK;
    out->before_pct = s_base_pct;
    out->after_pct = level;
    out->saw_drinking = false;
    out->too_long = (uint32_t)(now_ms - s_drop_since) > EVT_MAX_EPISODE_MS;
    out->stationary = true;
    out->start_ms = s_drop_since;   // 水位開始連續低於「基準 − 門檻」的時間
    out->end_ms = now_ms;
    s_base_pct = level;             // 之後（包括拿起來喝）都從 B 算起，不會重複計算
    drop_clear();
    rise_clear();                   // 待確認的上升（起點 = 原本的基準）作廢：水位已經比起點低了
    return true;
}

// 穩定時拿到水位 B：還沒有基準 → 建立基準；有過程 → 結算。
// 結算後基準 = B，只有「下降不到門檻」例外（維持 A）。這樣基準只會經由喝水事件往下走，
// 所有喝水事件的量加起來 = 基準下降的量，不會多記也不會漏
static bool settle(float level, uint32_t now_ms, cup_event_t *out)
{
    float before = s_base_pct;
    bool had_base = s_have_base;
    s_base_pct = level;
    s_have_base = true;
    drop_clear();
    rise_clear();
    if (!had_base || !s_episode) {
        return false;
    }
    bool saw = s_saw_drinking;
    uint32_t start = s_episode_start;
    s_episode = false;
    s_saw_drinking = false;

    // 容許浮點誤差，剛好等於門檻也算
    const float th = EVT_MIN_DELTA_PCT - 1e-4f;
    cup_event_kind_t kind;
    if (before - level >= th) {
        kind = CUP_EVT_DRINK;
    } else if (level - before >= th) {
        kind = CUP_EVT_REFILL;
    } else {
        // 變化不到門檻，不產生事件。上升：基準照舊跟著往上（上面已經改成 B）。
        // 下降：基準不往下跟，維持 A（和直立不動的規則一致），這一小口留著和之後的下降累積到門檻再記；
        // 之後不論由哪一條規則記，都是從 A 算起、記完基準才改成 B，所以只會被記一次。
        // EVT_STATIC_DROP_ENABLE = 0 時照 0.3.0 改成 B（那時穩定期間基準本來就會往下跟，留著也沒有用）
        if (EVT_STATIC_DROP_ENABLE && level < before) {
            s_base_pct = before;
        }
        result_none(now_ms);
        return false;
    }
    out->kind = kind;
    out->before_pct = before;
    out->after_pct = level;
    out->saw_drinking = saw;
    out->too_long = (uint32_t)(now_ms - start) > EVT_MAX_EPISODE_MS;
    out->stationary = false;
    out->start_ms = start;
    out->end_ms = now_ms;
    return true;
}

bool cup_event_update(cup_pose_t pose, bool moving, bool water_fresh, float water_pct,
                      uint32_t now_ms, cup_event_t *out)
{
    if (water_fresh) {
        s_have_level = true;
        s_level_pct = water_pct;
    }
    if (s_paused) {
        return false;   // 校正工具在用：不偵測（恢復時 cup_event_set_paused 會清掉基準）
    }
    bool still = (pose == CUP_POSE_UPRIGHT) && !moving;
    if (!still) {
        // 離開穩定（傾斜／飲用中／倒下／移動／姿態未知）：開始或延續一段過程。
        // 放下不到 3 秒又拿起，過程還沒結算，算同一段
        leave_still(now_ms);
        if (s_episode && pose == CUP_POSE_DRINKING) {
            s_saw_drinking = true;
        }
        return false;
    }
    if (!s_still) {
        s_still = true;
        s_still_since = now_ms;
    }
    if (!water_fresh || (uint32_t)(now_ms - s_still_since) < EVT_SETTLE_MS) {
        return false;
    }
    if (!s_have_base || s_episode) {
        return settle(water_pct, now_ms, out);
    }
    return track_stable(water_pct, now_ms, out);
}

bool cup_event_doze_water(float water_pct, uint32_t now_ms, cup_event_t *out)
{
    s_have_level = true;
    s_level_pct = water_pct;
    // 休眠中的讀值視為穩定（進入休眠前已經直立靜止 30 秒）。有進行中的過程時不處理：
    // 正常不會發生，留給喚醒後的 cup_event_update 結算
    if (s_paused || s_episode) {
        return false;
    }
    if (!s_have_base) {
        s_base_pct = water_pct;
        s_have_base = true;
        drop_clear();
        rise_clear();
        return false;
    }
    return track_stable(water_pct, now_ms, out);
}

void cup_event_wake(uint32_t now_ms)
{
    // 休眠中還沒確認的下降、上升都交給接下來這段過程結算（基準還是原本的 / 起點 P）
    leave_still(now_ms);
}

bool cup_event_baseline(float *pct)
{
    if (!s_have_base) {
        return false;
    }
    *pct = s_base_pct;
    return true;
}

bool cup_event_in_episode(void)
{
    return s_episode;
}

void cup_event_reset(void)
{
    evt_clear();
    s_have_level = false;
    s_level_pct = 0.0f;
    s_plug_wait = false;   // 沒有基準了，插拔後也不用平移（只是 0x09 不再顯示 paused）
}

void cup_event_set_paused(bool paused)
{
    if (paused == s_paused) {
        return;
    }
    s_paused = paused;
    // 開始、結束都清掉：校正中倒水、倒掉、拿來拿去都不算；結束後第一次放穩只建立基準
    evt_clear();
}

bool cup_event_paused(void)
{
    return s_paused || s_plug_wait;
}

// 還要多久（ms）才有結果 → 0x09 的倒數秒數（無條件進位，最多 62）
static uint8_t countdown_s(int32_t left_ms)
{
    if (left_ms < 0) {
        left_ms = 0;
    }
    int32_t s = (left_ms + 999) / 1000;
    return (uint8_t)(s > CUP_DETECT_COUNTDOWN_MAX ? CUP_DETECT_COUNTDOWN_MAX : s);
}

static int32_t ms_left(uint32_t since, uint32_t span, uint32_t now_ms)
{
    return (int32_t)span - (int32_t)(now_ms - since);
}

void cup_event_detect(uint32_t now_ms, cup_detect_t *d)
{
    d->saw_drinking = s_episode && s_saw_drinking;
    d->have_ref = s_have_base;
    d->ref_pct = s_have_base ? s_base_pct : 0.0f;
    d->have_level = s_have_level;
    d->level_pct = s_have_level ? s_level_pct : 0.0f;
    d->countdown_s = CUP_DETECT_COUNTDOWN_NONE;
    if (s_paused || s_plug_wait) {
        d->phase = CUP_DETECT_PAUSED;
    } else if (!s_still) {
        d->phase = CUP_DETECT_LIFTED;
    } else if (!s_have_base || s_episode) {
        d->phase = CUP_DETECT_SETTLING;
        d->countdown_s = countdown_s(ms_left(s_still_since, EVT_SETTLE_MS, now_ms));
    } else if (s_drop_n > 0) {
        d->phase = CUP_DETECT_DROP_PENDING;
        d->countdown_s = countdown_s(ms_left(s_drop_since, EVT_STATIC_HOLD_MS, now_ms));
    } else if (s_rise && s_rise_crossed) {
        d->phase = CUP_DETECT_RISE_PENDING;
        int32_t left;
        if (s_rise_n > 0) {
            // 要「持續夠久」也要「沒有新高」，取晚的；最多等到 EVT_STATIC_RISE_MAX_WAIT_MS
            int32_t a = ms_left(s_rise_since, EVT_STATIC_HOLD_MS, now_ms);
            int32_t b = ms_left(s_rise_high_at, EVT_STATIC_HOLD_MS, now_ms);
            int32_t c = ms_left(s_rise_first, EVT_STATIC_RISE_MAX_WAIT_MS, now_ms);
            left = a > b ? a : b;
            if (c < left) {
                left = c;
            }
        } else {
            left = ms_left(s_rise_start, EVT_STATIC_RISE_WINDOW_MS, now_ms);   // 掉回門檻以下：到時候作廢
        }
        d->countdown_s = countdown_s(left);
    } else if (s_result_none && (uint32_t)(now_ms - s_result_at) < EVT_RESULT_SHOW_MS) {
        d->phase = CUP_DETECT_RESULT_NONE;
    } else {
        s_result_none = false;
        d->phase = CUP_DETECT_IDLE;
    }
    if (d->phase != CUP_DETECT_RESULT_NONE && d->phase != CUP_DETECT_IDLE) {
        s_result_none = false;   // 有新的進度：舊的「沒有事件」不再顯示
    }
}

uint32_t cup_detect_encode(const cup_detect_t *d)
{
    uint32_t ref = d->have_ref ? pct_to_half(d->ref_pct) : 0;
    uint32_t level = d->have_level ? pct_to_half(d->level_pct) : 0;
    uint32_t cd = d->countdown_s > CUP_DETECT_COUNTDOWN_NONE ? CUP_DETECT_COUNTDOWN_NONE : d->countdown_s;
    return ((uint32_t)d->phase & 0x7u)
         | ((d->saw_drinking ? 1u : 0u) << 3)
         | (ref << 4)
         | (level << 12)
         | (cd << 20);
}

static uint32_t pct_to_half(float pct)
{
    long v = lroundf(pct * 2.0f);   // 單位 0.5%
    if (v < 0) v = 0;
    if (v > 200) v = 200;
    return (uint32_t)v;
}

uint32_t cup_event_encode(const cup_event_t *ev, uint16_t seq, bool time_unknown)
{
    return pct_to_half(ev->before_pct)
         | (pct_to_half(ev->after_pct) << 8)
         | (((uint32_t)ev->kind & 0x3u) << 16)
         | ((ev->saw_drinking ? 1u : 0u) << 18)
         | ((ev->too_long ? 1u : 0u) << 19)
         | (time_unknown ? CUP_EVT_TIME_UNKNOWN : 0u)
         | (((uint32_t)seq & CUP_EVT_SEQ_MASK) << 21);
}

/* ========================================================================== */
/*  Device Status                                                               */
/* ========================================================================== */
size_t cup_status_encode(uint8_t battery, uint8_t major, uint8_t minor, uint8_t patch,
                         const uint8_t *addr_le, uint8_t flags, uint16_t full_ml, uint8_t out[CUP_STATUS_LEN])
{
    out[0] = battery;
    out[1] = major;
    out[2] = minor;
    out[3] = patch;
    if (addr_le == NULL) {
        return CUP_STATUS_LEN_NO_ADDR;
    }
    for (int i = 0; i < 6; i++) {
        out[4 + i] = addr_le[5 - i];   // 最低位元組在前 → 顯示順序（最高位元組在前）
    }
    out[10] = flags;
    out[11] = (uint8_t)(full_ml & 0xFF);   // 0.9.10：滿杯 mL（uint16 LE），沒有電子秤對照表 = 0
    out[12] = (uint8_t)(full_ml >> 8);
    return CUP_STATUS_LEN;
}

/* ========================================================================== */
/*  電量                                                                        */
/* ========================================================================== */
uint8_t cup_battery_percent(int bat_mv)
{
    // 低於 2.5 V：沒接電池（只插 USB 時 BAT+ 浮動，實測約 0.5～0.9 V）
    if (bat_mv < 2500) {
        return 0xFF;
    }
    // 鋰電池放電曲線（粗略），區間內線性內插
    static const struct { int mv; int pct; } k_curve[] = {
        { 3000, 0 }, { 3300, 5 }, { 3500, 10 }, { 3600, 20 }, { 3700, 35 },
        { 3800, 50 }, { 3900, 65 }, { 4000, 80 }, { 4100, 90 }, { 4200, 100 },
    };
    const size_t n = sizeof(k_curve) / sizeof(k_curve[0]);
    if (bat_mv <= k_curve[0].mv) return 0;
    if (bat_mv >= k_curve[n - 1].mv) return 100;
    for (size_t i = 1; i < n; i++) {
        if (bat_mv <= k_curve[i].mv) {
            int dv = k_curve[i].mv - k_curve[i - 1].mv;
            int dp = k_curve[i].pct - k_curve[i - 1].pct;
            return (uint8_t)(k_curve[i - 1].pct + (bat_mv - k_curve[i - 1].mv) * dp / dv);
        }
    }
    return 100;
}

/* ========================================================================== */
/*  充電狀態                                                                    */
/* ========================================================================== */
// 每一筆電壓進來（usb_host = false 時），看最近 CHG_WINDOW_MS 的紀錄，按時間切成前／中／後三段，各取中位數 m1、m2、m3
// （每段至少 CHG_SEG_MIN_N 筆，不夠 = 資料不夠，見最後）。只用中位數，單筆偏高偏低（瞬間負載、雜訊）影響不到。
// 負載模式（活動／休眠）：沒插線時，活動→休眠電壓會往上跳十幾～幾十 mV，之後再慢慢回升；插著線時杯子用 USB 的電，
// 電池不帶負載，換模式電壓不會動。所以 rise 只看「最後一次換模式之後」的紀錄（要滿約 8 分鐘才判斷；換成休眠的話
// 再跳過前 CHG_SETTLE_MS，那段是電池從活動的負載恢復、電壓先快後慢回升），drop／flat 看整個窗。
//   rise = m2 − m1、m3 − m2 都 ≥ CHG_SEG_RISE_MV，而且小的 ≥ 大的 × CHG_SEG_RATIO_PCT %（10 分鐘一路穩定往上升）
//          一次跳動（負載變小、活動進休眠、插上的那一下）只會讓其中一段變高；跳動之後慢慢回升（電池的極化恢復）
//          是先快後慢，兩段差很多。等速上升（定電流充電）兩段差不多。插上的那一下要等它離開中段（約 7 分鐘）才算
//   drop = m1 − m3 ≥ CHG_DROP_MV，或「最新 3 筆的中位數」比「再前面 6 筆的中位數」低 CHG_DROP_MV 以上（要 2 筆都低，快一點看出拔掉）
//          插著時電池不帶負載，不會往下掉；會掉 = 沒插（活動耗電大、拔掉）
//   flat = m3 − m1 ≤ CHG_FLAT_MV 而且 m3 < CHG_CC_MAX_MV：這個電壓以下充電 IC 是 120 mA 定電流，插著一定會升，10 分鐘沒升 = 沒插
// 判斷：
//   1. rise 連續成立 CHG_CONFIRM_MS → 充電中
//   2. 充電中：m3 − m1 ≥ CHG_HOLD_MV（還在升）而且沒有 drop → 維持；否則 drop 或 flat → 沒在充電，都不是 → 未知
//      （定電壓階段、充飽還插著時電壓平平的，和剛充飽拔掉分不出來 → 未知。寧可漏報，不要沒插卻說充電中）
//   3. 不是充電中：drop 或 flat → 沒在充電；都不是 → 維持原本的判斷（沒在充電不會因為「看不出來」變回未知，那只是少報）
//   4. 資料不夠（剛開機不滿 10 分鐘、中間很久沒量）：維持原本的判斷，但充電中超過 CHG_STALE_MS 沒再確認 → 未知
//   充電中時換了負載模式：rise 要重新累積，期間靠 2. 的 m3 − m1 ≥ CHG_HOLD_MV 維持（插著線換模式電壓不會跳）
// usb_host = true：直接充電中（紀錄照樣存）。變回 false 時改成未知，重新從電壓判斷（拔掉 → 會看到 drop → 沒在充電）。
// 時間倒退（呼叫端的時鐘重設）時紀錄清掉。0.9.0 的「開機時電壓 ≥ 4150 就當成充飽還插著」拿掉了。
void cup_charge_init(cup_charge_t *st)
{
    memset(st, 0, sizeof(*st));
}

static void charge_remove(cup_charge_t *st, int i)
{
    int rest = st->n - i - 1;
    memmove(&st->t_ms[i], &st->t_ms[i + 1], (size_t)rest * sizeof(st->t_ms[0]));
    memmove(&st->mv[i], &st->mv[i + 1], (size_t)rest * sizeof(st->mv[0]));
    st->n--;
}

// 加一筆紀錄，丟掉比窗還舊的
static void charge_push(cup_charge_t *st, int mv, uint32_t now_ms)
{
    if (st->n > CUP_CHARGE_HIST_N) {
        st->n = 0;   // 不該發生（呼叫端的資料壞了）
    }
    if (st->n > 0 && (int32_t)(now_ms - st->t_ms[st->n - 1]) < 0) {
        st->n = 0;   // 時間倒退：舊紀錄沒辦法比
    }
    while (st->n > 0 && (uint32_t)(now_ms - st->t_ms[0]) > CHG_WINDOW_MS) {
        charge_remove(st, 0);
    }
    // 滿了（量得比預期密）：拿掉和前後兩筆最靠近的一筆，留下的平均分布；最舊和最新的不動
    if (st->n >= CUP_CHARGE_HIST_N) {
        int best = 1;
        uint32_t best_gap = UINT32_MAX;
        for (int i = 1; i < st->n - 1; i++) {
            uint32_t gap = st->t_ms[i + 1] - st->t_ms[i - 1];
            if (gap < best_gap) {
                best_gap = gap;
                best = i;
            }
        }
        charge_remove(st, best);
    }
    st->t_ms[st->n] = now_ms;
    st->mv[st->n] = (int16_t)mv;
    st->n++;
}

// mv[from..to) 的中位數（偶數筆取中間兩筆的平均）
static int charge_median(const int16_t *mv, int from, int to)
{
    int16_t buf[CUP_CHARGE_HIST_N];
    int n = 0;
    for (int i = from; i < to; i++) {
        int16_t v = mv[i];
        int j = n++;
        while (j > 0 && buf[j - 1] > v) {
            buf[j] = buf[j - 1];
            j--;
        }
        buf[j] = v;
    }
    if (n == 0) {
        return 0;
    }
    return (n & 1) ? buf[n / 2] : (buf[n / 2 - 1] + buf[n / 2]) / 2;
}

bool cup_charge_window(const cup_charge_t *st, uint32_t now_ms, bool same_load, int *m1, int *m2, int *m3)
{
    uint32_t seg = CHG_WINDOW_MS / 3u;
    // same_load：只看「負載模式（活動／休眠）最後一次改變」之後的紀錄；換成休眠的話再跳過 CHG_SETTLE_MS
    uint32_t max_ago = CHG_WINDOW_MS;
    if (same_load) {
        uint32_t since = st->load_since_ms + (st->low_load ? CHG_SETTLE_MS : 0u);
        if ((int32_t)(now_ms - since) < 0) {
            return false;
        }
        if ((uint32_t)(now_ms - since) < max_ago) {
            max_ago = now_ms - since;
        }
    }
    int edge[4];   // 每段的第一筆（index），edge[3] = n
    int k = 0;
    edge[3] = st->n;
    for (int s = 0; s < 3; s++) {
        uint32_t start_ago = CHG_WINDOW_MS - seg * (uint32_t)s;   // 這段從「多久以前」開始
        if (start_ago > max_ago) {
            start_ago = max_ago;
        }
        while (k < st->n && (uint32_t)(now_ms - st->t_ms[k]) > start_ago) {
            k++;
        }
        edge[s] = k;
    }
    int out[3];
    for (int s = 0; s < 3; s++) {
        if (edge[s + 1] - edge[s] < CHG_SEG_MIN_N) {
            return false;
        }
        out[s] = charge_median(st->mv, edge[s], edge[s + 1]);
    }
    // 第一段要真的從 10 分鐘前開始（不是剛開機、剛換負載模式、或中間很久沒量後的第一批）：最舊一筆離窗的起點不超過半段
    if ((uint32_t)(now_ms - st->t_ms[edge[0]]) < CHG_WINDOW_MS - seg / 2u) {
        return false;
    }
    *m1 = out[0];
    *m2 = out[1];
    *m3 = out[2];
    return true;
}

cup_charge_state_t cup_charge_update(cup_charge_t *st, int bat_mv, bool usb_host, bool low_load, uint32_t now_ms)
{
    if (bat_mv < CHG_NO_BATTERY_MV) {
        cup_charge_init(st);   // 沒接電池：重新開始，接上電池後從頭判斷
        return CUP_CHARGE_UNKNOWN;
    }
    if (bat_mv > CHG_MAX_MV) {
        bat_mv = CHG_MAX_MV;
    }
    charge_push(st, bat_mv, now_ms);
    if (st->n == 1 || (low_load ? 1 : 0) != st->low_load) {
        st->low_load = low_load ? 1 : 0;   // 剛開始、時間倒退，或負載模式換了：「同一個負載模式」從這筆開始算
        st->load_since_ms = now_ms;
        st->rising = 0;
    }

    if (usb_host) {
        st->state = CUP_CHARGE_YES;
        st->usb = 1;
        st->rising = 0;
        st->yes_ok_ms = now_ms;
        return CUP_CHARGE_YES;
    }
    if (st->usb) {
        st->usb = 0;
        st->state = CUP_CHARGE_UNKNOWN;   // 電腦拔掉了，或改插牆插／電腦休眠：重新從電壓判斷
        st->rising = 0;
    }

    int a1, a2, a3;   // 整個窗（跨負載模式）：看 drop、flat
    int b1, b2, b3;   // 同一個負載模式：看 rise
    bool have_all = cup_charge_window(st, now_ms, false, &a1, &a2, &a3);
    bool have_same = cup_charge_window(st, now_ms, true, &b1, &b2, &b3);

    bool rise = false;
    if (have_same) {
        int d12 = b2 - b1, d23 = b3 - b2;
        int d_lo = d12 < d23 ? d12 : d23, d_hi = d12 < d23 ? d23 : d12;
        rise = d_lo >= CHG_SEG_RISE_MV && d_lo * 100 >= d_hi * CHG_SEG_RATIO_PCT;
    }
    bool drop = have_all && a1 - a3 >= CHG_DROP_MV;
    if (!drop && st->n >= 9) {
        int recent = charge_median(st->mv, st->n - 3, st->n);
        int before = charge_median(st->mv, st->n - 9, st->n - 3);
        drop = before - recent >= CHG_DROP_MV;
    }
    bool flat = have_all && a3 - a1 <= CHG_FLAT_MV && a3 < CHG_CC_MAX_MV;

    if (rise && !drop) {
        if (!st->rising) {
            st->rising = 1;
            st->rise_since_ms = now_ms;
        }
    } else {
        st->rising = 0;
    }

    if (st->rising && (uint32_t)(now_ms - st->rise_since_ms) >= CHG_CONFIRM_MS) {
        st->state = CUP_CHARGE_YES;
        st->yes_ok_ms = now_ms;
    } else if (st->state == CUP_CHARGE_YES) {
        if (drop || flat) {
            st->state = CUP_CHARGE_NO;
        } else if (have_all && a3 - a1 >= CHG_HOLD_MV) {
            st->yes_ok_ms = now_ms;   // 還在升：維持
        } else if (have_all || (uint32_t)(now_ms - st->yes_ok_ms) > CHG_STALE_MS) {
            st->state = CUP_CHARGE_UNKNOWN;   // 不升了（定電壓、充飽，或拔掉但沒看到掉）；或很久沒資料
        }
    } else if (drop || flat) {
        st->state = CUP_CHARGE_NO;
    }
    return cup_charge_get(st);
}

/* ========================================================================== */
/*  給 App 看的電量 %                                                           */
/* ========================================================================== */
void cup_batt_pct_init(cup_batt_pct_t *st)
{
    memset(st, 0, sizeof(*st));
}

int cup_batt_avg_mv(const cup_batt_pct_t *st)
{
    if (st->n == 0 || st->n > CUP_BATT_AVG_N) {
        return -1;
    }
    // 去掉最高、最低再平均（3 筆以上才去）
    int sum = 0, lo = st->mv[0], hi = st->mv[0];
    for (int i = 0; i < st->n; i++) {
        sum += st->mv[i];
        if (st->mv[i] < lo) lo = st->mv[i];
        if (st->mv[i] > hi) hi = st->mv[i];
    }
    return (st->n >= 3) ? (sum - lo - hi) / (st->n - 2) : sum / st->n;
}

uint8_t cup_batt_pct_update(cup_batt_pct_t *st, int bat_mv, cup_charge_state_t charge, uint32_t now_ms)
{
    if (bat_mv < CHG_NO_BATTERY_MV) {
        cup_batt_pct_init(st);   // 沒接電池：之後接上從頭算
        return 0xFF;
    }
    if (bat_mv > CHG_MAX_MV) {
        bat_mv = CHG_MAX_MV;
    }
    if (st->n > CUP_BATT_AVG_N || st->head >= CUP_BATT_AVG_N) {
        cup_batt_pct_init(st);   // 不該發生（資料壞了）
    }
    st->mv[st->head] = (int16_t)bat_mv;
    st->head = (uint8_t)((st->head + 1) % CUP_BATT_AVG_N);
    if (st->n < CUP_BATT_AVG_N) {
        st->n++;
    }
    int avg = cup_batt_avg_mv(st);
    if (charge == CUP_CHARGE_YES) {
        // 定電流階段偏高 BATT_CHG_OFFSET_MV；接近 4.2 V 進定電壓階段，充電電流越來越小，偏高也跟著變小，到 4.2 V 時是 0
        //（不然插著線永遠到不了 100%）
        int off = BATT_CHG_OFFSET_MV;
        if (avg >= 4200) {
            off = 0;
        } else if (avg > 4100) {
            off = BATT_CHG_OFFSET_MV * (4200 - avg) / 100;
        }
        avg -= off;
    }
    int target = cup_battery_percent(avg < CHG_NO_BATTERY_MV ? CHG_NO_BATTERY_MV : avg);
    if (target == 0xFF) {
        target = 0;
    }

    if (!st->valid) {
        st->pct = (uint8_t)target;
        st->valid = 1;
        st->step_ms = now_ms;
        return st->pct;
    }
    if ((int32_t)(now_ms - st->step_ms) < 0) {
        st->step_ms = now_ms;   // 時間倒退
    }
    bool up_ok = (charge == CUP_CHARGE_YES);
    bool want = up_ok ? target > st->pct : target < st->pct;
    if (!want) {
        st->step_ms = now_ms;   // 不用動：不累積額度（不然之後會一次跳很多）
        return st->pct;
    }
    uint32_t steps = (uint32_t)(now_ms - st->step_ms) / BATT_PCT_STEP_MS;
    if (steps == 0) {
        return st->pct;
    }
    int diff = up_ok ? target - st->pct : st->pct - target;
    int move = (uint32_t)diff < steps ? diff : (int)steps;
    st->pct = (uint8_t)(up_ok ? st->pct + move : st->pct - move);
    st->step_ms += steps * BATT_PCT_STEP_MS;
    return st->pct;
}

/* ========================================================================== */
/*  喝水進度                                                                    */
/* ========================================================================== */
void cup_hydro_init(cup_hydro_t *st)
{
    st->day_id = -1;
    st->drunk_ml = 0;
}

// 當地時間從 07:00 起算的日數（07:00 換日）與當日 07:00 之後的秒數
static bool hydro_local(uint32_t unix_s, int32_t tz, int32_t *day, int32_t *sec_from_start)
{
    int64_t t = (int64_t)unix_s + tz - (int64_t)CUP_HYDRO_DAY_START_H * 3600;
    if (t < 0) {
        return false;
    }
    *day = (int32_t)(t / 86400);
    *sec_from_start = (int32_t)(t % 86400);
    return true;
}

static void hydro_sync(cup_hydro_t *st, int32_t day)
{
    if (day != st->day_id) {
        st->day_id = day;   // 07:00 換日：歸零
        st->drunk_ml = 0;
    }
}

bool cup_hydro_in_day(uint32_t unix_s, int32_t tz_offset_s)
{
    int32_t day, sec;
    return hydro_local(unix_s, tz_offset_s, &day, &sec) &&
           sec < (CUP_HYDRO_DAY_END_H - CUP_HYDRO_DAY_START_H) * 3600;
}

void cup_hydro_add_ml(cup_hydro_t *st, uint32_t unix_s, int32_t tz_offset_s, uint32_t ml)
{
    int32_t day, sec;
    if (ml == 0 || !hydro_local(unix_s, tz_offset_s, &day, &sec)) {
        return;
    }
    hydro_sync(st, day);
    st->drunk_ml += ml;
}

uint32_t cup_hydro_required(uint32_t unix_s, int32_t tz_offset_s, uint16_t goal_ml)
{
    int32_t day, sec;
    if (!hydro_local(unix_s, tz_offset_s, &day, &sec)) {
        return 0;
    }
    int32_t h = sec / 3600 + CUP_HYDRO_DAY_START_H;   // 07～30（隔天 06 點 = 30）
    int k = (h >= 19) ? 3 : (h >= 15) ? 2 : (h >= 11) ? 1 : 0;
    return (uint32_t)goal_ml * (uint32_t)k / 3u;
}

bool cup_hydro_behind(cup_hydro_t *st, uint32_t unix_s, int32_t tz_offset_s, uint16_t goal_ml, int *deficit_ml)
{
    if (deficit_ml) {
        *deficit_ml = 0;
    }
    int32_t day, sec;
    if (goal_ml == 0 || !hydro_local(unix_s, tz_offset_s, &day, &sec)) {
        return false;
    }
    hydro_sync(st, day);
    uint32_t need = cup_hydro_required(unix_s, tz_offset_s, goal_ml);
    int deficit = (int)need - (int)st->drunk_ml;
    if (deficit_ml) {
        *deficit_ml = deficit;
    }
    return cup_hydro_in_day(unix_s, tz_offset_s) && deficit > 0;
}

cup_charge_state_t cup_charge_get(const cup_charge_t *st)
{
    switch (st->state) {
    case CUP_CHARGE_NO:  return CUP_CHARGE_NO;
    case CUP_CHARGE_YES: return CUP_CHARGE_YES;
    default:             return CUP_CHARGE_UNKNOWN;
    }
}

uint8_t cup_charge_flags(cup_charge_state_t s)
{
    switch (s) {
    case CUP_CHARGE_YES: return CUP_STATUS_FLAG_CHARGING | CUP_STATUS_FLAG_CHARGING_KNOWN;
    case CUP_CHARGE_NO:  return CUP_STATUS_FLAG_CHARGING_KNOWN;
    default:             return 0;
    }
}

/* ========================================================================== */
/*  喝水目標 …0006 的格式                                                        */
/* ========================================================================== */
cup_goal_result_t cup_goal_decode(const uint8_t *buf, size_t len, uint32_t *packed)
{
    if (buf == NULL || len != 4) {
        return CUP_GOAL_BAD_LEN;
    }
    uint16_t goal = (uint16_t)(buf[0] | (buf[1] << 8));
    uint16_t cup = (uint16_t)(buf[2] | (buf[3] << 8));
    bool goal_ok = (goal == 0) || (goal >= CUP_GOAL_MIN_ML && goal <= CUP_GOAL_MAX_ML);   // 0 = 清除目標
    bool cup_ok = cup >= CUP_GOAL_CUP_MIN_ML && cup <= CUP_GOAL_CUP_MAX_ML;
    if (!goal_ok || !cup_ok) {
        return CUP_GOAL_BAD_VALUE;
    }
    *packed = (uint32_t)goal | ((uint32_t)cup << 16);
    return CUP_GOAL_OK;
}

void cup_goal_encode(uint32_t packed, uint8_t out[4])
{
    out[0] = (uint8_t)packed;
    out[1] = (uint8_t)(packed >> 8);
    out[2] = (uint8_t)(packed >> 16);
    out[3] = (uint8_t)(packed >> 24);
}
