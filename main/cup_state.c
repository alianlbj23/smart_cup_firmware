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
// NVS 沒有存過時才用這裡的預設值。
// 預設值是 1 µs 充電時實測（2026-11-26 重新校正，杯子擦乾、壓到保護套底部）：
// 空杯 480.2（479～481）；滿杯 = 水面和主條銅箔頂端切齊：356（355～357，連續兩次）。總變化 124
// 水倒得比銅箔頂端高時讀值會再低（實測過 339），所以 100% 一定要用「切齊銅箔頂端」當標準
// 注意：杯壁殘留水會讓空杯讀值低約 28；杯子沒壓到底，滿杯會少算約 10%（見 HANDOFF）
#define LEVEL_E0_EMPTY          480     // 空杯時電極0 的讀值
#define LEVEL_E0_FULL           356     // 滿杯（水面切齊主條頂端）時電極0 的讀值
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

// 直立後要再靜止 1 秒，水面平穩了才採用水位讀值
#define WATER_SETTLE_MS         1000
#define WATER_AVG_N             10      // 取最近 10 筆（約 1 秒）平均
#define WATER_MIN_N             5       // 至少 5 筆才更新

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

// 直立不動時水位上升也算加水（韌體 0.6.0：杯子放在桌上，直接把水倒進去，沒有被拿起）。
// 基準照舊跟著水位往上走（喝水的計算完全不變），另外記住「這段上升是從哪個水位開始的」（起點）：
// 水位比起點高 ≥ EVT_STATIC_RISE_PCT，而且「連續 EVT_STATIC_MIN_SAMPLES 筆」又「持續 EVT_STATIC_HOLD_MS」
// 都是，才產生一筆加水事件（A = 起點、B = 這段期間看過的最高水位）。
#ifndef EVT_STATIC_RISE_ENABLE
#define EVT_STATIC_RISE_ENABLE  EVT_STATIC_DROP_ENABLE   // 預設和「直立不動下降」一起開關
#endif
#ifndef EVT_STATIC_RISE_PCT
#define EVT_STATIC_RISE_PCT     EVT_MIN_DELTA_PCT   // 比起點高多少（%）才算；預設和拿起來加水同一個門檻
#endif
#ifndef EVT_STATIC_RISE_QUICK_MS
#define EVT_STATIC_RISE_QUICK_MS 2000   // 還沒滿 EVT_STATIC_HOLD_MS 杯子就被拿起來（倒完水馬上拿去喝）：
                                        // 已經連續高於門檻這麼久（而且至少 2 筆）就補記加水；更短的當成
                                        // 手碰到感應區造成的瞬間跳動，不記
#endif
#ifndef EVT_STATIC_RISE_WINDOW_MS
#define EVT_STATIC_RISE_WINDOW_MS 60000 // 記下起點後這麼久都沒升到門檻：當成讀值漂移，起點作廢重新記。
                                        // 倒水是幾秒內的事；漂移要 1 分鐘內升 3% 才會誤判
#endif

// 充電狀態（推測）：硬體讀不到充電 IC 的狀態，只能看電池電壓的變化，門檻都要上硬體再調。
// 電池電壓是 32 次平均，雜訊約 ±5～10 mV；活動中約 10 秒、休眠中約 60 秒量一次。
// 充電 IC SGM40567-4.2 固定 120 mA 充電，充飽是 4.2 V。
#ifndef CHG_NO_BATTERY_MV
#define CHG_NO_BATTERY_MV       2500    // 低於這個 = 沒接電池（和 cup_battery_percent 一樣）→ 未知
#endif
#ifndef CHG_WINDOW_MS
#define CHG_WINDOW_MS           (2u * 60u * 1000u)   // 看最近 2 分鐘的變化（休眠中 60 秒一筆也有 3 筆）
#endif
#ifndef CHG_RISE_MV
#define CHG_RISE_MV             15      // 最新 − 窗內最低 ≥ 這個 → 上升（插上充電器約跳 30～50 mV）
#endif
#ifndef CHG_DROP_MV
#define CHG_DROP_MV             15      // 窗內最高 − 最新 ≥ 這個 → 下降（拔掉充電器、剛充飽拔掉 1 分鐘內會掉幾十 mV）
#endif
#ifndef CHG_CONFIRM_N
#define CHG_CONFIRM_N           2       // 連續幾筆都是上升（下降）才改判斷。雜訊 ±10 mV 時單筆最高和最新可能差到 20，
                                        // 只看 1 筆會誤判；插拔造成的跳動會一直留著，下一筆一樣看得到
#endif
#ifndef CHG_FULL_MV
#define CHG_FULL_MV             4150    // 剛開機（還沒判斷過）時，窗內沒有升降而且 ≥ 這個 → 當成「充飽了還插著」
#endif
#ifndef CHG_FULL_EXIT_MV
#define CHG_FULL_EXIT_MV        4080    // 上面那種（沒看到上升，只因為電壓高）判斷成充電中的，掉到這個以下就改成沒在充電：
                                        // 插著的話充電 IC 會在電壓掉到再充電門檻時重新充電，不會一直往下掉。
                                        // 要比再充電門檻低（看 datasheet／實測），太高會讓插著的杯子在充電中／沒充電間跳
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
    return true;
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

float cup_water_e0_to_pct(float e0)
{
    float pct = ((float)s_cal_empty - e0) * 100.0f / (float)(s_cal_empty - s_cal_full);
    if (pct < 0.0f) pct = 0.0f;
    if (pct > 100.0f) pct = 100.0f;
    return pct;
}

void cup_water_add_sample(uint16_t e0, bool valid)
{
    if (!valid) {
        // 傾斜或移動：清掉暫存，回到直立靜止後重新累積，避免混到晃動中的讀值
        s_buf_n = 0;
        s_buf_pos = 0;
        s_holding = true;
        return;
    }
    s_buf[s_buf_pos] = e0;
    s_buf_pos = (s_buf_pos + 1) % WATER_AVG_N;
    if (s_buf_n < WATER_AVG_N) {
        s_buf_n++;
    }
    if (s_buf_n >= WATER_MIN_N) {
        uint32_t sum = 0;
        for (int i = 0; i < s_buf_n; i++) {
            sum += s_buf[i];
        }
        s_water_e0 = (float)sum / s_buf_n;
        s_have_water = true;
        s_holding = false;
    }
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

/* ========================================================================== */
/*  喝水／加水事件                                                              */
/* ========================================================================== */
// 基準與進行中的過程存在 RTC 記憶體：深度睡眠（若打開）醒來後接著算；斷電重開時清空。
// 時間（now_ms）由呼叫端提供，main.c 用 RTC 計時器（深度睡眠時也繼續走），過程的開始時間醒來後仍有效
static RTC_DATA_ATTR bool s_have_base;
static RTC_DATA_ATTR float s_base_pct;          // 基準水位 A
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

// 直立不動時的上升確認。和下降一樣不放 RTC 記憶體：深度睡眠醒來後從頭確認
static bool s_rise;                             // 有記住起點
static float s_rise_from;                       // 起點：基準開始被往上推之前的水位
static uint32_t s_rise_start;                   // 記下起點的時間
static int s_rise_n;                            // 已經連續幾筆「比起點高 ≥ 門檻」（0 = 目前沒有）
static uint32_t s_rise_since;                   // 這一串第一筆的時間
static void rise_clear(void)
{
    s_rise = false;
    s_rise_n = 0;
}

// 離開穩定時補記的加水事件，下一次 cup_event_update 回傳（cup_event_wake 沒有回傳事件的管道）
static bool s_handoff_ready;
static cup_event_t s_handoff;

// 離開穩定（拿起、移動、喚醒）時呼叫：加水還沒滿 EVT_STATIC_HOLD_MS、杯子就被動到了。
// 已經連續高於門檻一小段時間 → 補記一筆加水（常見的情況：倒完水馬上拿起來喝）。
// 基準不動（已經跟著水位上去了），接下來喝掉的量照常從倒完的水位算起，不會和加水互相抵銷
static void rise_hand_over(uint32_t now_ms)
{
    if (s_rise && s_rise_n >= 2 && (uint32_t)(now_ms - s_rise_since) >= EVT_STATIC_RISE_QUICK_MS) {
        s_handoff.kind = CUP_EVT_REFILL;
        s_handoff.before_pct = s_rise_from;
        s_handoff.after_pct = s_base_pct;
        s_handoff.saw_drinking = false;
        s_handoff.too_long = false;
        s_handoff.stationary = true;
        s_handoff.start_ms = s_rise_since;
        s_handoff.end_ms = now_ms;
        s_handoff_ready = true;
    }
    rise_clear();
}

// 穩定、沒有進行中的過程時，每一筆水位都看一次（在基準更新之前呼叫）：直立不動時水位上升的規則
static bool track_rise(float level, uint32_t now_ms, cup_event_t *out)
{
    if (s_rise && s_rise_n == 0 && (uint32_t)(now_ms - s_rise_start) > EVT_STATIC_RISE_WINDOW_MS) {
        rise_clear();          // 太久沒升到門檻：是漂移，不是加水
    }
    if (!s_rise) {
        if (level <= s_base_pct) {
            return false;
        }
        s_rise = true;         // 基準要被往上推了：記下推之前的水位
        s_rise_from = s_base_pct;
        s_rise_start = now_ms;
        s_rise_n = 0;
    }
    if (level - s_rise_from < EVT_STATIC_RISE_PCT - 1e-4f) {
        s_rise_n = 0;          // 還不到門檻（或回到門檻以內）：連續筆數重新算
        return false;
    }
    if (s_rise_n == 0) {
        s_rise_since = now_ms;
    }
    if (s_rise_n < 1000000) {
        s_rise_n++;
    }
    if (s_rise_n < EVT_STATIC_MIN_SAMPLES || (uint32_t)(now_ms - s_rise_since) < EVT_STATIC_HOLD_MS) {
        return false;          // 還沒持續夠久
    }
    out->kind = CUP_EVT_REFILL;
    out->before_pct = s_rise_from;
    // B = 看過的最高水位（基準）。倒完馬上又喝掉一些時，喝掉的部分由下降的規則從這個水位算起，兩筆才接得上
    out->after_pct = level > s_base_pct ? level : s_base_pct;
    out->saw_drinking = false;
    out->too_long = false;
    out->stationary = true;
    out->start_ms = s_rise_since;   // 水位開始連續高於「起點 + 門檻」的時間
    out->end_ms = now_ms;
    rise_clear();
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

// 穩定、沒有進行中的過程時拿到一筆水位（活動中每 100 ms、休眠中每 5 秒）：直立不動的規則
static bool track_stable(float level, uint32_t now_ms, cup_event_t *out)
{
    // 先看是不是加水（要在基準更新之前：起點是「基準被往上推之前」的水位）
    bool refill = EVT_STATIC_RISE_ENABLE && track_rise(level, now_ms, out);
    // 上升或持平（杯子放著不動時倒水進去、往上的漂移）：基準跟著走
    if (!EVT_STATIC_DROP_ENABLE || level >= s_base_pct) {
        s_base_pct = level;
        drop_clear();
        return refill;
    }
    if (refill) {
        return true;           // 這一筆已經產生加水事件；下降留給之後的讀值繼續確認（連續筆數不重算）
    }
    // 比基準低：基準不往下跟（小口喝可以累積；這時拿起杯子，過程會用原本的基準結算）
    const float th = EVT_STATIC_DELTA_PCT - 1e-4f;   // 容許浮點誤差，剛好等於門檻也算
    if (s_base_pct - level < th) {
        drop_clear();          // 還不到門檻（或回到門檻以內）：連續筆數重新算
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
    bool still = (pose == CUP_POSE_UPRIGHT) && !moving;
    if (!still) {
        // 離開穩定（傾斜／飲用中／倒下／移動／姿態未知）：開始或延續一段過程。
        // 放下不到 3 秒又拿起，過程還沒結算，算同一段
        s_still = false;
        drop_clear();   // 直立不動時還沒確認的下降交給這段過程結算（基準沒有往下跟，不會漏）
        rise_hand_over(now_ms);   // 還沒確認的加水：持續夠久的補記一筆（下面回傳）
        episode_begin(now_ms);
        if (s_episode && pose == CUP_POSE_DRINKING) {
            s_saw_drinking = true;
        }
        if (s_handoff_ready) {
            *out = s_handoff;
            s_handoff_ready = false;
            return true;
        }
        return false;
    }
    if (s_handoff_ready) {
        // cup_event_wake 補記的加水，喚醒後馬上又直立靜止時從這裡送出（這一輪先不看水位，下一輪照常）
        *out = s_handoff;
        s_handoff_ready = false;
        return true;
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
    // 休眠中的讀值視為穩定（進入休眠前已經直立靜止 30 秒）。有進行中的過程時不處理：
    // 正常不會發生，留給喚醒後的 cup_event_update 結算
    if (s_episode) {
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
    s_still = false;
    drop_clear();   // 休眠中還沒確認的下降交給接下來這段過程結算
    rise_hand_over(now_ms);
    episode_begin(now_ms);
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
    s_handoff_ready = false;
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
                         const uint8_t *addr_le, uint8_t flags, uint8_t out[CUP_STATUS_LEN])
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
// 每一筆電壓進來（usb_host = false 時）：
//   上升 = 最新 − 窗內最低 ≥ CHG_RISE_MV；下降 = 窗內最高 − 最新 ≥ CHG_DROP_MV；兩個都成立（窗內有高有低）當成都沒有。
//   「窗內」= 最近 CHG_WINDOW_MS 的紀錄，再加上「比窗還舊的最新一筆」（錨點）。中間隔很久沒量（休眠、跳過量測）時，
//   錨點可能很舊，照樣拿來比：插拔造成的跳動會一直留在電壓裡，隔多久都比得出來；長時間慢慢升／降本來也代表充電／放電。
//   1. 連續 CHG_CONFIRM_N 筆上升 → 充電中；連續 CHG_CONFIRM_N 筆下降 → 沒在充電（任何狀態都一樣）
//   2. 都沒有時保持原本的判斷（遲滯）：
//      充電中 → 要看到下降才改。定電壓階段、充飽還插著時電壓平平的在 4.2 V 附近，不能因為「不再上升」就改成沒在充電
//      沒在充電 → 要看到上升才改。剛充飽拔掉的杯子 1 分鐘內會掉幾十 mV → 沒在充電，之後放著電壓也還在 4.15 V 以上，
//               不會因為「接近 4.2 V 而且不下降」又被當成充電中（那條規則只用在還沒判斷過的時候，見 3）
//   3. 還沒判斷過（剛開機、剛接上電池）：紀錄還不滿一個窗 → 未知；滿一個窗都沒有升降 →
//      最新 ≥ CHG_FULL_MV → 充電中（充飽了還插著；剛拔掉的會先看到下降，不會走到這裡），否則 → 沒在充電
//      （放電或放著不動的電池 2 分鐘內幾乎不動）。
//      缺點：開機時已經插著牆插、還在定電流階段（120 mA 時 2 分鐘只升幾 mV）的杯子會判斷成沒在充電，
//      直到電壓升進 4.2 V 以前都看不出來；拔掉重插一次就會看到跳動。
//   4. 第 3 條的「≥ CHG_FULL_MV 所以充電中」沒有真正看過上升，也可能是剛充飽、開機前就拔掉的杯子：
//      電壓掉到 CHG_FULL_EXIT_MV 以下就改成沒在充電（插著的話充電 IC 會再充，不會掉這麼低）。
//      看過上升或 USB 主機的「充電中」不套用這條，只有看到下降才會改。
// usb_host = true：直接充電中（紀錄照樣存）。變回 false 時回到上面的規則，從「充電中」開始：
//   拔掉 USB → 電壓下降 → 沒在充電；改插牆插、電腦休眠但還有 5 V → 不會下降 → 維持充電中。
// 時間倒退（呼叫端的時鐘重設）時紀錄清掉，判斷保留。
enum {
    CHG_SRC_NONE = 0,
    CHG_SRC_EVIDENCE = 1,   // 看過上升或 USB 主機
    CHG_SRC_FULL = 2,       // 只因為開機時電壓 ≥ CHG_FULL_MV
};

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

// 加一筆紀錄；回傳紀錄是否已經涵蓋整個窗（最舊一筆至少是 CHG_WINDOW_MS 以前）
static bool charge_push(cup_charge_t *st, int mv, uint32_t now_ms)
{
    if (st->n > CUP_CHARGE_HIST_N) {
        st->n = 0;   // 不該發生（呼叫端的資料壞了）
    }
    if (st->n > 0 && (int32_t)(now_ms - st->t_ms[st->n - 1]) < 0) {
        st->n = 0;   // 時間倒退：舊紀錄沒辦法比
    }
    // 比窗還舊的只留最新一筆（錨點）：第二舊的已經超過窗，最舊的就用不到了
    while (st->n >= 2 && (uint32_t)(now_ms - st->t_ms[1]) >= CHG_WINDOW_MS) {
        charge_remove(st, 0);
    }
    // 滿了（量得比預期密）：拿掉和前後兩筆最靠近的一筆，留下的平均分布；最舊（錨點）和最新的不動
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
    return (uint32_t)(now_ms - st->t_ms[0]) >= CHG_WINDOW_MS;
}

cup_charge_state_t cup_charge_update(cup_charge_t *st, int bat_mv, bool usb_host, uint32_t now_ms)
{
    if (bat_mv < CHG_NO_BATTERY_MV) {
        cup_charge_init(st);   // 沒接電池：重新開始，接上電池後從頭判斷
        return CUP_CHARGE_UNKNOWN;
    }
    if (bat_mv > CHG_MAX_MV) {
        bat_mv = CHG_MAX_MV;
    }
    bool spanned = charge_push(st, bat_mv, now_ms);

    if (usb_host) {
        st->state = CUP_CHARGE_YES;
        st->yes_src = CHG_SRC_EVIDENCE;
        st->rise_n = 0;
        st->drop_n = 0;
        return CUP_CHARGE_YES;
    }

    int lo = bat_mv, hi = bat_mv;
    for (int i = 0; i < st->n; i++) {
        if (st->mv[i] < lo) lo = st->mv[i];
        if (st->mv[i] > hi) hi = st->mv[i];
    }
    bool rise = bat_mv - lo >= CHG_RISE_MV;
    bool drop = hi - bat_mv >= CHG_DROP_MV;
    if (rise && drop) {
        rise = drop = false;   // 窗內有高有低，看不出方向
    }
    st->rise_n = rise ? (uint8_t)(st->rise_n < 255 ? st->rise_n + 1 : 255) : 0;
    st->drop_n = drop ? (uint8_t)(st->drop_n < 255 ? st->drop_n + 1 : 255) : 0;

    if (st->rise_n >= CHG_CONFIRM_N) {
        st->state = CUP_CHARGE_YES;
        st->yes_src = CHG_SRC_EVIDENCE;
    } else if (st->drop_n >= CHG_CONFIRM_N) {
        st->state = CUP_CHARGE_NO;
        st->yes_src = CHG_SRC_NONE;
    } else if (!rise && !drop) {
        if (st->state == CUP_CHARGE_UNKNOWN && spanned) {
            if (bat_mv >= CHG_FULL_MV) {
                st->state = CUP_CHARGE_YES;
                st->yes_src = CHG_SRC_FULL;
            } else {
                st->state = CUP_CHARGE_NO;
            }
        } else if (st->state == CUP_CHARGE_YES && st->yes_src == CHG_SRC_FULL && bat_mv < CHG_FULL_EXIT_MV) {
            st->state = CUP_CHARGE_NO;
            st->yes_src = CHG_SRC_NONE;
        }
    }
    return cup_charge_get(st);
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
