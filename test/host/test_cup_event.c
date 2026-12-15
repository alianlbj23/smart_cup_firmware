/*
 * cup_state.c 喝水／加水事件偵測的情境測試（在電腦上跑：sh test/host/run.sh）
 *
 * 模擬 main.c live_loop 的節奏：每 100 ms 給一次姿態、移動、水位。
 * 「水位新鮮」照 cup_water_add_sample 的行為模擬：直立且沒在動（0.5 秒）後開始收，收滿 1 秒（10 筆）就有新讀值
 * （假設讀值穩定）。
 * 休眠（doze_loop）每 5 秒量一次水位，用 doze_sample() 模擬。
 * 0.9.10 起有些情境從電極讀值一路模擬（tick_e0／run_e0）：讀值 → cup_water_add_sample（穩定的水位、插線修正、
 * 10 秒放棄等穩定的 force）→ cup_event_update，和 main.c 的 live_loop 一樣，不是直接餵理想的水位。
 *
 * run.sh 會編兩次：預設參數，以及 -DEVT_STATIC_DROP_ENABLE=0（關掉「直立不動時水位下降也算喝水」，
 * 這時定義 TEST_STATIC_DISABLED，改測「關掉後回到 0.3.0 的行為」）。
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "cup_state.h"

#define TICK_MS 100
// 要和 cup_state.c 的預設值一致（另外 EVT_STATIC_MIN_SAMPLES = 3：休眠測試裡「連續 3 筆」寫死在情境裡）
#define STATIC_HOLD_MS      8000    // EVT_STATIC_HOLD_MS
#define DOZE_WATER_MS       5000    // main.c 的 DOZE_WATER_CHECK_MS
#define FRESH_AFTER_MS      1400    // WATER_SETTLE_MS 500 + 第 10 筆在收第 1 筆後 900 ms

// 拿起放回結算時「下降不到門檻」之後的基準：0.4.0 起不往下跟，維持 A（小口可以累積）；
// EVT_STATIC_DROP_ENABLE=0 時回到 0.3.0 的行為，改成 B
#ifdef TEST_STATIC_DISABLED
#define SMALL_DROP_BASE(a, b) (b)
#else
#define SMALL_DROP_BASE(a, b) (a)
#endif

static uint32_t s_now;
static uint32_t s_upright_still_since;
static bool s_was_upright_still;
static cup_event_t s_events[16];
static int s_n_events;
static int s_fail;
static int s_checks;

#define CHECK(cond) do { \
    s_checks++; \
    if (!(cond)) { printf("    失敗：%s（第 %d 行）\n", #cond, __LINE__); s_fail++; } \
} while (0)

static void record(const cup_event_t *ev)
{
    if (s_n_events < 16) {
        s_events[s_n_events] = *ev;
    }
    s_n_events++;
}

static void reset_all(void)
{
    cup_event_set_paused(false);
    cup_event_reset();
    s_now = 1000;
    s_was_upright_still = false;
    s_n_events = 0;
}

// 持續 ms 毫秒給同樣的輸入
static void run(cup_pose_t pose, bool moving, float pct, uint32_t ms)
{
    for (uint32_t t = 0; t < ms; t += TICK_MS) {
        bool us = (pose == CUP_POSE_UPRIGHT) && !moving;
        if (us && !s_was_upright_still) {
            s_upright_still_since = s_now;
        }
        s_was_upright_still = us;
        bool fresh = us && (s_now - s_upright_still_since) >= FRESH_AFTER_MS;
        cup_event_t ev;
        if (cup_event_update(pose, moving, fresh, pct, s_now, &ev)) {
            record(&ev);
        }
        s_now += TICK_MS;
    }
}

static void put_down(float pct, uint32_t ms) { run(CUP_POSE_UPRIGHT, false, pct, ms); }

// 休眠中量到一筆水位（時間不前進）
static void doze_water(float pct)
{
    cup_event_t ev;
    if (cup_event_doze_water(pct, s_now, &ev)) {
        record(&ev);
    }
}

// 休眠中量一筆水位，然後過 5 秒（doze_loop 的節奏）
static void doze_sample(float pct)
{
    doze_water(pct);
    s_now += DOZE_WATER_MS;
}

// 一口：拿起（移動）→ 傾斜 → 飲用中 → 傾斜 → 放下（還在晃）
static void sip(float level_during)
{
    run(CUP_POSE_UPRIGHT, true, level_during, 500);
    run(CUP_POSE_TILTED, true, level_during, 500);
    run(CUP_POSE_DRINKING, true, level_during, 2000);
    run(CUP_POSE_TILTED, true, level_during, 500);
    run(CUP_POSE_UPRIGHT, true, level_during, 500);
}

static bool near(float a, float b) { return fabsf(a - b) < 0.01f; }

static void t_first_settle_only_baseline(void)
{
    printf("開機第一次穩定只建立基準\n");
    reset_all();
    run(CUP_POSE_TILTED, true, 50, 2000);
    put_down(50, 5000);
    CHECK(s_n_events == 0);
    float b;
    CHECK(cup_event_baseline(&b) && near(b, 50));
}

static void t_one_sip(void)
{
    printf("喝一口\n");
    reset_all();
    put_down(60, 5000);
    uint32_t lift_at = s_now;
    sip(60);
    put_down(55, 2900);
    CHECK(s_n_events == 0);   // 還沒穩定 3 秒
    put_down(55, 2000);
    CHECK(s_n_events == 1);
    cup_event_t *e = &s_events[0];
    CHECK(e->kind == CUP_EVT_DRINK);
    CHECK(near(e->before_pct, 60) && near(e->after_pct, 55));
    CHECK(e->saw_drinking && !e->too_long);
    CHECK(e->start_ms == lift_at);
    CHECK(e->end_ms - e->start_ms >= 4000 + 3000);
}

static void t_continuous_sips(void)
{
    printf("連續喝（放下不到 3 秒又拿起，算同一段）\n");
    reset_all();
    put_down(80, 5000);
    sip(80);
    put_down(75, 1500);
    sip(75);
    put_down(70, 1000);
    sip(70);
    put_down(66, 5000);
    CHECK(s_n_events == 1);
    CHECK(s_events[0].kind == CUP_EVT_DRINK);
    CHECK(near(s_events[0].before_pct, 80) && near(s_events[0].after_pct, 66));

    printf("喝兩口，中間有放穩 → 兩筆\n");
    reset_all();
    put_down(80, 5000);
    sip(80);
    put_down(75, 5000);
    sip(75);
    put_down(70, 5000);
    CHECK(s_n_events == 2);
    CHECK(near(s_events[0].after_pct, 75) && near(s_events[1].before_pct, 75));
}

static void t_refill(void)
{
    printf("加水（拿去裝水，沒有飲用姿態）\n");
    reset_all();
    put_down(20, 5000);
    run(CUP_POSE_UPRIGHT, true, 20, 3000);
    run(CUP_POSE_TILTED, true, 20, 5000);
    run(CUP_POSE_UPRIGHT, true, 20, 1000);
    put_down(85, 5000);
    CHECK(s_n_events == 1);
    CHECK(s_events[0].kind == CUP_EVT_REFILL);
    CHECK(!s_events[0].saw_drinking && !s_events[0].too_long);
    CHECK(near(s_events[0].before_pct, 20) && near(s_events[0].after_pct, 85));
}

static void t_drink_then_refill(void)
{
    printf("喝了又裝水 → refill + saw_drinking\n");
    reset_all();
    put_down(40, 5000);
    sip(40);
    run(CUP_POSE_TILTED, true, 40, 4000);   // 拿去裝水
    put_down(90, 5000);
    CHECK(s_n_events == 1);
    CHECK(s_events[0].kind == CUP_EVT_REFILL && s_events[0].saw_drinking);
}

static void t_drop_without_drinking(void)
{
    printf("水位下降但沒有飲用姿態（可能是倒掉）→ drink、saw_drinking = 0\n");
    reset_all();
    put_down(70, 5000);
    run(CUP_POSE_TILTED, true, 70, 3000);
    put_down(40, 5000);
    CHECK(s_n_events == 1);
    CHECK(s_events[0].kind == CUP_EVT_DRINK && !s_events[0].saw_drinking);
}

static void t_noise(void)
{
    printf("拿起放回、下降 < 3%% → 不產生事件；基準不往下跟，維持 A（EVT_STATIC_DROP_ENABLE=0 時照 0.3.0 改成 B）\n");
    reset_all();
    put_down(50, 5000);
    sip(50);
    put_down(48, 5000);
    CHECK(s_n_events == 0);
    float b;
    CHECK(cup_event_baseline(&b) && near(b, SMALL_DROP_BASE(50, 48)));
    CHECK(!cup_event_in_episode());
    // 下一口：0.4.0 起從原本的基準 50 算（這 2% 會累積進來）；關掉時和新的基準 48 比
    sip(48);
    put_down(45, 5000);
    CHECK(s_n_events == 1 && near(s_events[0].before_pct, SMALL_DROP_BASE(50, 48)));
    CHECK(near(s_events[0].after_pct, 45));

    printf("剛好等於門檻 3%% 也算\n");
    reset_all();
    put_down(50, 5000);
    sip(50);
    put_down(47, 5000);
    CHECK(s_n_events == 1);

    printf("放在桌上晃一下（直立但移動）、水位不變 → 不產生事件\n");
    reset_all();
    put_down(50, 5000);
    run(CUP_POSE_UPRIGHT, true, 50, 1000);
    put_down(50.5f, 5000);
    CHECK(s_n_events == 0);
}

#ifndef TEST_STATIC_DISABLED
// 所有加水事件的量加起來(%)
static float refill_total(void)
{
    float sum = 0;
    for (int i = 0; i < s_n_events && i < 16; i++) {
        if (s_events[i].kind == CUP_EVT_REFILL) {
            sum += s_events[i].after_pct - s_events[i].before_pct;
        }
    }
    return sum;
}
#endif

static void t_static_drift(void)
{
    reset_all();
    put_down(30, 5000);
    for (int i = 0; i <= 50; i++) {
        put_down(30 + i, 200);
    }
    put_down(80, 12000);
    float b;
    CHECK(cup_event_baseline(&b) && near(b, 80));
#ifdef TEST_STATIC_DISABLED
    printf("杯子不動時倒水進去 → 只更新基準(直立不動的規則關掉時)\n");
    CHECK(s_n_events == 0);
#else
    printf("杯子不動時慢慢倒水進去(10 秒)→ 倒完才確認,剛好一筆 30→80(0.9.9 以前會拆成好幾筆)\n");
    CHECK(s_n_events == 1);
    for (int i = 0; i < s_n_events && i < 16; i++) {
        CHECK(s_events[i].kind == CUP_EVT_REFILL && s_events[i].stationary);
        if (i > 0) {
            CHECK(near(s_events[i].before_pct, s_events[i - 1].after_pct));
        }
    }
    CHECK(near(s_events[0].before_pct, 30));
    CHECK(near(refill_total(), 50));
#endif
}

static void t_too_long(void)
{
    printf("過程超過 10 分鐘 → 照樣產生事件，帶 too_long\n");
    reset_all();
    put_down(90, 5000);
    sip(90);
    run(CUP_POSE_TILTED, true, 90, 11 * 60 * 1000);
    put_down(60, 5000);
    CHECK(s_n_events == 1);
    CHECK(s_events[0].kind == CUP_EVT_DRINK && s_events[0].too_long && s_events[0].saw_drinking);

    printf("倒下靜止 → 一樣算離開穩定\n");
    reset_all();
    put_down(50, 5000);
    run(CUP_POSE_TILTED, true, 50, 1000);
    run(CUP_POSE_LYING, false, 50, 5000);
    put_down(10, 5000);
    CHECK(s_n_events == 1 && s_events[0].kind == CUP_EVT_DRINK && !s_events[0].saw_drinking);
}

static void t_doze(void)
{
    printf("休眠中倒水（還沒確認）→ 基準留在倒水前（0.9.10）；喚醒後喝一口放下 → 一筆淨加水 60→70，帶 saw_drinking\n");
    reset_all();
    put_down(60, 31000);
    // 進入休眠（直立靜止）：休眠中每 5 秒量一次，有人直接往杯子裡倒水
    doze_water(60);
    s_now += 5000;
    doze_water(75);
    s_now += 5000;
    CHECK(s_n_events == 0);
    float b;
#ifdef TEST_STATIC_DISABLED
    CHECK(cup_event_baseline(&b) && near(b, 75));   // 直立不動的規則關掉：基準跟著水位走（0.3.0）
#else
    CHECK(cup_event_baseline(&b) && near(b, 60));   // 0.9.9 以前這裡已經被推到 75，倒的水就漏記了
#endif
    // 拿起杯子 → 喚醒
    uint32_t wake_at = s_now;
    cup_event_wake(s_now);
    CHECK(cup_event_in_episode());
    sip(75);
    put_down(70, 5000);
    CHECK(s_n_events == 1);
#ifdef TEST_STATIC_DISABLED
    CHECK(s_events[0].kind == CUP_EVT_DRINK && near(s_events[0].before_pct, 75) && near(s_events[0].after_pct, 70));
#else
    CHECK(s_events[0].kind == CUP_EVT_REFILL && s_events[0].saw_drinking && !s_events[0].stationary);
    CHECK(near(s_events[0].before_pct, 60) && near(s_events[0].after_pct, 70));
#endif
    CHECK(s_events[0].start_ms == wake_at);

    printf("喚醒後放回、水位沒變 → 不產生事件\n");
    reset_all();
    put_down(60, 5000);
    doze_water(60);
    cup_event_wake(s_now);
    run(CUP_POSE_UPRIGHT, true, 60, 500);
    put_down(60, 5000);
    CHECK(s_n_events == 0 && !cup_event_in_episode());
}

static void t_encode(void)
{
    printf("0x07 value 編碼\n");
    cup_event_t e = {
        .kind = CUP_EVT_REFILL, .before_pct = 60.0f, .after_pct = 55.4f,
        .saw_drinking = true, .too_long = false,
    };
    uint32_t v = cup_event_encode(&e, 2047, true);
    CHECK((v & 0xFF) == 120);
    CHECK(((v >> 8) & 0xFF) == 111);       // 55.4% → 110.8 → 111
    CHECK(((v >> 16) & 0x3) == 1);
    CHECK(((v >> 18) & 1) == 1);
    CHECK(((v >> 19) & 1) == 0);
    CHECK(((v >> 20) & 1) == 1);
    CHECK((v >> 21) == 2047);
    e.before_pct = 100.0f;
    e.after_pct = -3.0f;
    e.kind = CUP_EVT_DRINK;
    e.saw_drinking = false;
    e.too_long = true;
    v = cup_event_encode(&e, 5, false);
    CHECK((v & 0xFF) == 200 && ((v >> 8) & 0xFF) == 0);
    CHECK(((v >> 16) & 0x3) == 0 && ((v >> 18) & 1) == 0 && ((v >> 19) & 1) == 1 && ((v >> 20) & 1) == 0);
    CHECK((v >> 21) == 5);
}


/* ========================================================================== */
/*  直立不動時水位下降也算喝水（韌體 0.4.0，用吸管喝）                           */
/* ========================================================================== */
static bool baseline_is(float want)
{
    float b;
    return cup_event_baseline(&b) && near(b, want);
}

#ifndef TEST_STATIC_DISABLED
static void t_static_drop(void)
{
    printf("直立不動、水位下降 ≥ 3%% 而且持續 → 一筆喝水（沒有飲用姿態）\n");
    reset_all();
    put_down(60, 5000);
    uint32_t drop_at = s_now;
    put_down(55, STATIC_HOLD_MS);          // 還差一筆才滿 8 秒
    CHECK(s_n_events == 0);
    CHECK(baseline_is(60));                // 確認之前基準不往下跟
    put_down(55, 100);
    CHECK(s_n_events == 1);
    cup_event_t *e = &s_events[0];
    CHECK(e->kind == CUP_EVT_DRINK);
    CHECK(near(e->before_pct, 60) && near(e->after_pct, 55));
    CHECK(!e->saw_drinking && !e->too_long && e->stationary);
    CHECK(e->start_ms == drop_at);
    CHECK(e->end_ms - e->start_ms == STATIC_HOLD_MS);
    CHECK(baseline_is(55) && !cup_event_in_episode());
    // 0x07 的 value：種類 0（喝水）、saw_drinking = 0
    uint32_t v = cup_event_encode(e, 7, false);
    CHECK((v & 0xFF) == 120 && ((v >> 8) & 0xFF) == 110);
    CHECK(((v >> 16) & 0x3) == 0 && ((v >> 18) & 1) == 0 && ((v >> 19) & 1) == 0);
    // 之後水位不變 → 不會再產生
    put_down(55, 60000);
    CHECK(s_n_events == 1);

    printf("剛好下降 3%% 也算；只下降 2.5%% 放再久也不算\n");
    reset_all();
    put_down(50, 5000);
    put_down(47, STATIC_HOLD_MS + 100);
    CHECK(s_n_events == 1 && near(s_events[0].before_pct, 50) && near(s_events[0].after_pct, 47));
    reset_all();
    put_down(50, 5000);
    put_down(47.5f, 120000);
    CHECK(s_n_events == 0 && baseline_is(50));

    printf("用吸管慢慢喝（每 2 秒降 0.5%%，共 10%%）→ 事件前後相接，加起來剛好 10%%\n");
    reset_all();
    put_down(60, 5000);
    for (int i = 1; i <= 20; i++) {
        put_down(60 - 0.5f * i, 2000);
    }
    put_down(50, 30000);
    CHECK(s_n_events >= 1 && s_n_events <= 16);
    float sum = 0;
    for (int i = 0; i < s_n_events && i < 16; i++) {
        CHECK(s_events[i].kind == CUP_EVT_DRINK && s_events[i].stationary && !s_events[i].saw_drinking);
        CHECK(near(s_events[i].before_pct, i == 0 ? 60 : s_events[i - 1].after_pct));
        sum += s_events[i].before_pct - s_events[i].after_pct;
    }
    CHECK(near(sum, 10));
    CHECK(baseline_is(50));
}

static void t_static_noise(void)
{
    printf("單筆雜訊（一筆掉 10%% 馬上回來）→ 不產生事件、基準不變\n");
    reset_all();
    put_down(60, 5000);
    put_down(50, 100);
    put_down(60, 20000);
    CHECK(s_n_events == 0 && baseline_is(60));

    printf("掉下去快 8 秒又回到基準 → 不產生事件；再掉要重新連續算滿 8 秒\n");
    reset_all();
    put_down(60, 5000);
    put_down(55, STATIC_HOLD_MS);
    put_down(60, 100);
    uint32_t again_at = s_now;
    put_down(55, STATIC_HOLD_MS);
    CHECK(s_n_events == 0 && baseline_is(60));
    put_down(55, 100);
    CHECK(s_n_events == 1 && s_events[0].start_ms == again_at);

    printf("中間有一筆回到門檻以內（只低 2%%）→ 一樣重新算\n");
    reset_all();
    put_down(60, 5000);
    put_down(55, 4000);
    put_down(58, 100);
    again_at = s_now;
    put_down(55, STATIC_HOLD_MS);
    CHECK(s_n_events == 0 && baseline_is(60));
    put_down(55, 100);
    CHECK(s_n_events == 1 && s_events[0].start_ms == again_at);
    CHECK(near(s_events[0].before_pct, 60) && near(s_events[0].after_pct, 55));
}

// 固定種子的亂數（LCG），回傳 −amp～+amp 的雜訊，每次跑結果都一樣
static uint32_t s_rng;
static float noise(float amp)
{
    s_rng = s_rng * 1664525u + 1013904223u;
    return ((float)(s_rng >> 8) / 8388608.0f - 1.0f) * amp;   // 24 bits → −1～+1
}

static void t_static_with_noise(void)
{
    printf("讀值有 ±1%% 雜訊，靜置 1 小時（活動中）→ 不產生事件；接著用吸管喝 5%% → 剛好一筆\n");
    reset_all();
    s_rng = 12345;
    for (int i = 0; i < 36000; i++) {
        put_down(60 + noise(1.0f), 100);
    }
    CHECK(s_n_events == 0);
    for (int i = 0; i < 300; i++) {
        put_down(55 + noise(1.0f), 100);
    }
    CHECK(s_n_events == 1);
    CHECK(s_events[0].kind == CUP_EVT_DRINK && s_events[0].stationary);
    // 基準是穩定期間看過的最高值，A 會比真正的水位高一點（最多一個雜訊幅度），B 也帶雜訊
    float got = s_events[0].before_pct - s_events[0].after_pct;
    CHECK(got >= 3.0f && got <= 7.0f);
    for (int i = 0; i < 6000; i++) {
        put_down(55 + noise(1.0f), 100);
    }
    CHECK(s_n_events == 1);

    printf("休眠中讀值有 ±1%% 雜訊，靜置 2 小時 → 不產生事件；接著喝 5%% → 剛好一筆\n");
    reset_all();
    s_rng = 67890;
    put_down(60, 31000);
    for (int i = 0; i < 1440; i++) {
        doze_sample(60 + noise(1.0f));
    }
    CHECK(s_n_events == 0);
    for (int i = 0; i < 12; i++) {
        doze_sample(55 + noise(1.0f));
    }
    CHECK(s_n_events == 1);
    got = s_events[0].before_pct - s_events[0].after_pct;
    CHECK(s_events[0].stationary && got >= 3.0f && got <= 7.0f);
    for (int i = 0; i < 720; i++) {
        doze_sample(55 + noise(1.0f));
    }
    CHECK(s_n_events == 1);
}

// 「拿起放回、下降不到門檻時基準不往下跟」：小口可以跨過好幾次拿起放回累積，而且只會被記一次
static void t_small_drop_accumulate(void)
{
    printf("用吸管小口 2%% → 杯子被碰一下 → 再小口 2%% → 一筆（直立不動），量是 4%%\n");
    reset_all();
    put_down(60, 5000);
    put_down(58, 20000);
    run(CUP_POSE_UPRIGHT, true, 58, 1000);      // 被碰一下
    put_down(58, 5000);
    CHECK(s_n_events == 0 && baseline_is(60) && !cup_event_in_episode());
    put_down(56, STATIC_HOLD_MS);
    CHECK(s_n_events == 0);
    put_down(56, 100);
    CHECK(s_n_events == 1);
    CHECK(s_events[0].kind == CUP_EVT_DRINK && s_events[0].stationary && !s_events[0].saw_drinking);
    CHECK(near(s_events[0].before_pct, 60) && near(s_events[0].after_pct, 56));
    put_down(56, 60000);
    CHECK(s_n_events == 1 && baseline_is(56));

    printf("拿起來小口 2%% → 放回 → 再拿起來小口 2%% → 一筆（拿起放回），量是 4%%，之後不重複\n");
    reset_all();
    put_down(60, 5000);
    sip(60);
    put_down(58, 5000);
    CHECK(s_n_events == 0 && baseline_is(60));
    uint32_t second_at = s_now;
    sip(58);
    put_down(56, 5000);
    CHECK(s_n_events == 1);
    CHECK(s_events[0].kind == CUP_EVT_DRINK && !s_events[0].stationary && s_events[0].saw_drinking);
    CHECK(near(s_events[0].before_pct, 60) && near(s_events[0].after_pct, 56));
    CHECK(s_events[0].start_ms == second_at && !s_events[0].too_long);   // 開始時間是跨過門檻的那一次拿起
    put_down(56, 60000);
    CHECK(s_n_events == 1 && baseline_is(56));

    printf("每次拿起來只喝 1%% → 第三次才一筆 60 → 57\n");
    reset_all();
    put_down(60, 5000);
    sip(60);
    put_down(59, 5000);
    sip(59);
    put_down(58, 5000);
    CHECK(s_n_events == 0 && baseline_is(60));
    sip(58);
    put_down(57, 5000);
    CHECK(s_n_events == 1 && near(s_events[0].before_pct, 60) && near(s_events[0].after_pct, 57));

    printf("拿起放回降了 2%%（不到門檻）之後，直立不動再降 2%% → 直立不動的事件從原本的基準算，只有一筆\n");
    reset_all();
    put_down(60, 5000);
    sip(60);
    put_down(58, 5000);
    put_down(56, STATIC_HOLD_MS + 100);
    CHECK(s_n_events == 1 && s_events[0].stationary);
    CHECK(near(s_events[0].before_pct, 60) && near(s_events[0].after_pct, 56));
    sip(56);
    put_down(56, 5000);
    CHECK(s_n_events == 1 && baseline_is(56));

    printf("拿起放回、上升不到門檻 → 基準照舊跟著往上\n");
    reset_all();
    put_down(60, 5000);
    run(CUP_POSE_UPRIGHT, true, 60, 1000);
    put_down(62, 5000);
    CHECK(s_n_events == 0 && baseline_is(62));
    // 先降 2%（基準留在 60），再放回時是 59：還是比基準低，不動；放回時是 61：往上跟
    reset_all();
    put_down(60, 5000);
    sip(60);
    put_down(58, 5000);
    run(CUP_POSE_UPRIGHT, true, 58, 1000);
    put_down(59, 5000);
    CHECK(s_n_events == 0 && baseline_is(60));
    run(CUP_POSE_UPRIGHT, true, 59, 1000);
    put_down(61, 5000);
    CHECK(s_n_events == 0 && baseline_is(61));

    printf("小口降了 2%% 之後拿去加水 → 加水事件從原本的基準算\n");
    reset_all();
    put_down(60, 5000);
    sip(60);
    put_down(58, 5000);
    run(CUP_POSE_TILTED, true, 58, 3000);
    put_down(90, 5000);
    CHECK(s_n_events == 1 && s_events[0].kind == CUP_EVT_REFILL);
    CHECK(near(s_events[0].before_pct, 60) && near(s_events[0].after_pct, 90) && baseline_is(90));

    printf("沒喝水、反覆拿起放下 200 次、讀值有 ±1%% 雜訊 → 不產生事件\n");
    reset_all();
    s_rng = 24680;
    put_down(60, 5000);
    for (int i = 0; i < 200; i++) {
        float lv = 60 + noise(1.0f);
        run(CUP_POSE_UPRIGHT, true, lv, 500);
        run(CUP_POSE_TILTED, true, lv, 1000);
        run(CUP_POSE_UPRIGHT, true, lv, 500);
        put_down(lv, 5000);
    }
    CHECK(s_n_events == 0);

    printf("混合：小口、被碰、拿起來喝、直立不動交錯，共降 20%% → 每一筆前後相接，總和 = 基準下降的量，不多不少\n");
    reset_all();
    put_down(80, 5000);
    float level = 80;
    s_rng = 13579;
    for (int i = 0; i < 20; i++) {
        level -= 1.0f;                          // 每一步喝掉 1%
        s_rng = s_rng * 1664525u + 1013904223u;
        switch ((s_rng >> 16) % 4) {
        case 0:  put_down(level, 12000); break;                                               // 用吸管，杯子沒動
        case 1:  run(CUP_POSE_UPRIGHT, true, level, 800); put_down(level, 5000); break;       // 用吸管時碰到杯子
        case 2:  sip(level + 1.0f); put_down(level, 5000); break;                             // 拿起來喝
        default: sip(level + 1.0f); put_down(level, 1500); break;                             // 拿起來喝，放下不到 3 秒
        }
    }
    put_down(60, 30000);
    CHECK(s_n_events >= 1 && s_n_events <= 16);
    float sum = 0;
    for (int i = 0; i < s_n_events && i < 16; i++) {
        CHECK(s_events[i].kind == CUP_EVT_DRINK);
        CHECK(near(s_events[i].before_pct, i == 0 ? 80 : s_events[i - 1].after_pct));
        sum += s_events[i].before_pct - s_events[i].after_pct;
    }
    float base = 0;
    CHECK(cup_event_baseline(&base));
    CHECK(near(sum, 80 - base));                // 記到的量 = 基準下降的量
    CHECK(base - 60 >= -0.01f && base - 60 < 3.0f);   // 還沒記到的（不到門檻）留在基準和水位之間，沒有丟掉
}

static void t_static_small_sips(void)
{
    printf("多次小口（每次 1%%）→ 累積到 3%% 才一筆，A 是原本的基準\n");
    reset_all();
    put_down(60, 5000);
    put_down(59, 20000);
    CHECK(s_n_events == 0 && baseline_is(60));
    put_down(58, 20000);
    CHECK(s_n_events == 0 && baseline_is(60));
    uint32_t at = s_now;
    put_down(57, STATIC_HOLD_MS);
    CHECK(s_n_events == 0);
    put_down(57, 100);
    CHECK(s_n_events == 1);
    CHECK(s_events[0].kind == CUP_EVT_DRINK && s_events[0].stationary);
    CHECK(near(s_events[0].before_pct, 60) && near(s_events[0].after_pct, 57));
    CHECK(s_events[0].start_ms == at && !s_events[0].too_long);
    CHECK(baseline_is(57));
}

static void t_static_rise(void)
{
    printf("直立不動時倒水進去 → 持續 8 秒（沒有新高）後記一筆加水;之後的下降和新的基準比\n");
    reset_all();
    put_down(30, 5000);
    uint32_t poured_at = s_now;
    put_down(45, STATIC_HOLD_MS - 200);
    CHECK(s_n_events == 0 && baseline_is(30));   // 還沒確認:基準留在起點 P(0.9.10;以前馬上推到 45)
    put_down(45, 400);
    CHECK(s_n_events == 1);
    cup_event_t *e = &s_events[0];
    CHECK(e->kind == CUP_EVT_REFILL && e->stationary && !e->saw_drinking && !e->too_long);
    CHECK(near(e->before_pct, 30) && near(e->after_pct, 45));
    CHECK(e->start_ms == poured_at);
    put_down(45, 60000);
    CHECK(s_n_events == 1 && baseline_is(45));   // 同一次加水只記一筆
    put_down(41, STATIC_HOLD_MS + 100);
    CHECK(s_n_events == 2 && s_events[1].kind == CUP_EVT_DRINK);
    CHECK(near(s_events[1].before_pct, 45) && near(s_events[1].after_pct, 41));

    printf("小口喝了 2%%（還沒到門檻）之後有人倒水進去 → 加水從原本的基準算起\n");
    reset_all();
    put_down(60, 5000);
    put_down(58, 20000);
    put_down(70, 20000);
    CHECK(s_n_events == 1 && s_events[0].kind == CUP_EVT_REFILL && baseline_is(70));
    CHECK(near(s_events[0].before_pct, 60) && near(s_events[0].after_pct, 70));
    put_down(68, 60000);
    CHECK(s_n_events == 1 && baseline_is(70));
}

static void t_static_refill(void)
{
    printf("加水不到 3%% → 不記;1 分鐘後基準才接受新的水位(當成漂移)\n");
    reset_all();
    put_down(50, 5000);
    put_down(52.5f, 60000);
    CHECK(s_n_events == 0 && baseline_is(50));
    put_down(52.5f, 1000);
    CHECK(s_n_events == 0 && baseline_is(52.5f));

    printf("讀值上下跳(±1.5%%)很久 → 不會被當成加水\n");
    reset_all();
    put_down(50, 5000);
    for (int i = 0; i < 600; i++) {
        put_down(50 + (i % 3 == 0 ? 1.5f : i % 3 == 1 ? -1.5f : 0.0f), 500);
    }
    CHECK(s_n_events == 0);

    printf("讀值慢慢往上漂(每分鐘 0.5%%,10 分鐘共 5%%)→ 不會被當成加水\n");
    reset_all();
    put_down(50, 5000);
    for (int i = 1; i <= 10; i++) {
        put_down(50 + 0.5f * i, 60000);
    }
    CHECK(s_n_events == 0 && baseline_is(55));

    printf("水位衝高不到 8 秒又回來(有人碰到感應區)→ 不記\n");
    reset_all();
    put_down(50, 5000);
    put_down(60, 3000);
    put_down(50, 60000);
    CHECK(refill_total() == 0);

    printf("倒完水 3 秒就拿起來喝一口(還沒確認)→ 拿起時不記;放穩後一筆淨加水 30→41,帶 saw_drinking(0.9.10)\n");
    reset_all();
    put_down(30, 5000);
    put_down(45, 3000);
    CHECK(s_n_events == 0);
    uint32_t lift_at = s_now;
    sip(45);
    CHECK(s_n_events == 0);                          // 0.9.9 以前在這裡補記加水 30→45
    put_down(41, 5000);
    CHECK(s_n_events == 1 && s_events[0].kind == CUP_EVT_REFILL && s_events[0].saw_drinking);
    CHECK(near(s_events[0].before_pct, 30) && near(s_events[0].after_pct, 41) && !s_events[0].stationary);
    CHECK(s_events[0].start_ms == lift_at);
    put_down(41, 60000);
    CHECK(s_n_events == 1 && baseline_is(41));

    printf("水位跳高不到 2 秒杯子就被拿起(手碰到感應區)→ 不會被當成加水\n");
    reset_all();
    put_down(50, 5000);
    put_down(56, 1000);
    sip(56);
    put_down(50, 5000);
    CHECK(refill_total() == 0);

    printf("倒水進去之後馬上用吸管喝(還沒確認)→ 一筆淨加水,B = 確認當下的水位(不是最高值),喝的那一口不另外記\n");
    reset_all();
    put_down(30, 5000);
    put_down(45, 3000);
    put_down(41, 30000);
    CHECK(s_n_events == 1);
    CHECK(s_events[0].kind == CUP_EVT_REFILL && s_events[0].stationary);
    CHECK(near(s_events[0].before_pct, 30) && near(s_events[0].after_pct, 41));
    CHECK(baseline_is(41));

    printf("休眠中倒水進去 → 連續 3 筆(約 10 秒)後記一筆加水\n");
    reset_all();
    put_down(30, 5000);
    doze_sample(30);
    doze_sample(50);
    doze_sample(50);
    CHECK(s_n_events == 0);
    doze_sample(50);
    CHECK(s_n_events == 1 && s_events[0].kind == CUP_EVT_REFILL && s_events[0].stationary);
    CHECK(near(s_events[0].before_pct, 30) && near(s_events[0].after_pct, 50));
    doze_sample(50);
    doze_sample(50);
    CHECK(s_n_events == 1);

    printf("休眠中倒水進去、量到 2 筆之後被拿起來(還沒確認)→ 喚醒時不記,放穩後結算一筆加水 30→50\n");
    reset_all();
    put_down(30, 5000);
    doze_sample(30);
    doze_sample(50);
    doze_sample(50);
    CHECK(s_n_events == 0 && baseline_is(30));
    cup_event_wake(s_now);
    run(CUP_POSE_UPRIGHT, true, 50, 1000);
    CHECK(s_n_events == 0);
    put_down(50, 5000);
    CHECK(s_n_events == 1 && s_events[0].kind == CUP_EVT_REFILL && !s_events[0].saw_drinking);
    CHECK(near(s_events[0].before_pct, 30) && near(s_events[0].after_pct, 50));
    put_down(50, 60000);
    CHECK(s_n_events == 1);

    printf("休眠中喚醒後杯子馬上又直立靜止 → 補記的加水照樣送出\n");
    reset_all();
    put_down(30, 5000);
    doze_sample(30);
    doze_sample(50);
    doze_sample(50);
    cup_event_wake(s_now);
    put_down(50, 5000);
    CHECK(s_n_events == 1 && s_events[0].kind == CUP_EVT_REFILL);
    CHECK(near(s_events[0].before_pct, 30) && near(s_events[0].after_pct, 50));

    printf("休眠中只量到 1 筆就被拿起來喝 → 放穩後一筆淨加水 30→45,帶 saw_drinking(0.9.9 以前漏記加水、記喝水 50→45)\n");
    reset_all();
    put_down(30, 5000);
    doze_sample(30);
    doze_sample(50);
    cup_event_wake(s_now);
    sip(50);
    put_down(45, 5000);
    CHECK(s_n_events == 1 && s_events[0].kind == CUP_EVT_REFILL && s_events[0].saw_drinking);
    CHECK(near(s_events[0].before_pct, 30) && near(s_events[0].after_pct, 45));
}

static void t_static_and_lift(void)
{
    printf("直立不動已經產生事件，之後拿起來喝 → 從新的基準算，不重複計算\n");
    reset_all();
    put_down(60, 5000);
    put_down(55, STATIC_HOLD_MS + 100);
    CHECK(s_n_events == 1);
    sip(55);
    put_down(50, 5000);
    CHECK(s_n_events == 2);
    CHECK(s_events[0].stationary && !s_events[0].saw_drinking);
    CHECK(!s_events[1].stationary && s_events[1].saw_drinking);
    CHECK(near(s_events[0].before_pct, 60) && near(s_events[0].after_pct, 55));
    CHECK(near(s_events[1].before_pct, 55) && near(s_events[1].after_pct, 50));
    put_down(50, 60000);
    CHECK(s_n_events == 2);

    printf("小口喝了 2%%（還沒到門檻）就拿起來喝 → 一筆，從原本的基準算，不漏\n");
    reset_all();
    put_down(60, 5000);
    put_down(58, 20000);
    CHECK(s_n_events == 0);
    sip(58);
    put_down(54, 5000);
    CHECK(s_n_events == 1);
    CHECK(s_events[0].kind == CUP_EVT_DRINK && s_events[0].saw_drinking && !s_events[0].stationary);
    CHECK(near(s_events[0].before_pct, 60) && near(s_events[0].after_pct, 54));
    put_down(54, 60000);
    CHECK(s_n_events == 1 && baseline_is(54));

    printf("下降 4%% 才 3 秒（還沒確認）杯子被碰了一下 → 由放穩後的結算算一筆，之後不重複\n");
    reset_all();
    put_down(60, 5000);
    put_down(56, 3000);
    CHECK(s_n_events == 0);
    uint32_t bump_at = s_now;
    run(CUP_POSE_UPRIGHT, true, 56, 1000);
    put_down(56, 5000);
    CHECK(s_n_events == 1);
    CHECK(s_events[0].kind == CUP_EVT_DRINK && !s_events[0].saw_drinking && !s_events[0].stationary);
    CHECK(near(s_events[0].before_pct, 60) && near(s_events[0].after_pct, 56));
    CHECK(s_events[0].start_ms == bump_at);
    put_down(56, 60000);
    CHECK(s_n_events == 1 && baseline_is(56));

    printf("拿起來喝完放回，水位之後又慢慢降 4%%（例如杯壁水膜流下來）→ 兩筆相接，總和等於實際下降\n");
    reset_all();
    put_down(80, 5000);
    sip(80);
    put_down(74, 5000);
    CHECK(s_n_events == 1);
    put_down(70, STATIC_HOLD_MS + 100);
    CHECK(s_n_events == 2);
    CHECK(near(s_events[0].before_pct, 80) && near(s_events[0].after_pct, 74));
    CHECK(near(s_events[1].before_pct, 74) && near(s_events[1].after_pct, 70));
}

static void t_doze_static(void)
{
    printf("休眠中直立不動下降，連續 3 筆（每 5 秒一筆）→ 一筆喝水；喚醒後從新的基準算\n");
    reset_all();
    put_down(60, 31000);
    doze_sample(60);
    doze_sample(60);
    uint32_t at = s_now;
    doze_sample(56);
    doze_sample(56);
    CHECK(s_n_events == 0 && baseline_is(60));
    doze_sample(56);
    CHECK(s_n_events == 1);
    cup_event_t *e = &s_events[0];
    CHECK(e->kind == CUP_EVT_DRINK && e->stationary && !e->saw_drinking && !e->too_long);
    CHECK(near(e->before_pct, 60) && near(e->after_pct, 56));
    CHECK(e->start_ms == at && e->end_ms == at + 2 * DOZE_WATER_MS);
    CHECK(baseline_is(56) && !cup_event_in_episode());
    doze_sample(56);
    doze_sample(56);
    doze_sample(56);
    CHECK(s_n_events == 1);
    cup_event_wake(s_now);
    sip(56);
    put_down(50, 5000);
    CHECK(s_n_events == 2);
    CHECK(near(s_events[1].before_pct, 56) && near(s_events[1].after_pct, 50) && !s_events[1].stationary);

    printf("休眠中單筆雜訊、只連續 2 筆 → 不產生事件、基準不變\n");
    reset_all();
    put_down(60, 31000);
    doze_sample(60);
    doze_sample(50);
    doze_sample(60);
    doze_sample(55);
    doze_sample(55);
    doze_sample(60);
    CHECK(s_n_events == 0 && baseline_is(60));

    printf("休眠中小口累積到 3%% → 一筆\n");
    reset_all();
    put_down(60, 31000);
    doze_sample(60);
    doze_sample(59);
    doze_sample(59);
    doze_sample(58);
    doze_sample(58);
    doze_sample(57);
    doze_sample(57);
    CHECK(s_n_events == 0 && baseline_is(60));
    doze_sample(57);
    CHECK(s_n_events == 1 && near(s_events[0].before_pct, 60) && near(s_events[0].after_pct, 57));

    printf("休眠中下降還沒確認就被拿起 → 喚醒後放穩結算一筆，之後不重複\n");
    reset_all();
    put_down(60, 31000);
    doze_sample(60);
    doze_sample(55);
    doze_sample(55);
    CHECK(s_n_events == 0);
    cup_event_wake(s_now);
    run(CUP_POSE_UPRIGHT, true, 55, 500);
    put_down(55, 5000);
    CHECK(s_n_events == 1);
    CHECK(near(s_events[0].before_pct, 60) && near(s_events[0].after_pct, 55) && !s_events[0].stationary);
    put_down(55, 60000);
    CHECK(s_n_events == 1);

    printf("筆數條件：時間夠久但只有 2 筆 → 還不算，第 3 筆才算\n");
    reset_all();
    put_down(60, 31000);
    doze_water(55);
    s_now += 60000;
    doze_water(55);
    CHECK(s_n_events == 0);
    s_now += 60000;
    doze_water(55);
    CHECK(s_n_events == 1);

    printf("還沒有基準時，休眠中的讀值只建立基準\n");
    reset_all();
    doze_sample(50);
    CHECK(s_n_events == 0 && baseline_is(50));
}

/* ========================================================================== */
/*  0.9.10：直立不動加水的新規則、暫停、插拔、0x09 DETECT                        */
/* ========================================================================== */
// 只算「加水」或「喝水」的筆數
static int count_kind(cup_event_kind_t k)
{
    int n = 0;
    for (int i = 0; i < s_n_events && i < 16; i++) {
        if (s_events[i].kind == k) {
            n++;
        }
    }
    return n;
}

// 拿起來（沒有飲用姿態）：移動 → 傾斜 → 放下（還在晃）
static void lift_no_drink(float level, uint32_t tilt_ms)
{
    run(CUP_POSE_UPRIGHT, true, level, 500);
    run(CUP_POSE_TILTED, true, level, tilt_ms);
    run(CUP_POSE_UPRIGHT, true, level, 500);
}

static void t_refill_pickup(void)
{
    static const uint32_t k_wait[] = { 1000, 3000, 5000 };
    for (size_t k = 0; k < sizeof(k_wait) / sizeof(k_wait[0]); k++) {
        printf("桌上倒水 30→60%%，%u 秒後（還沒確認）拿起來 → 拿起、放回都不記；放穩後一筆加水 30→60\n",
               (unsigned)(k_wait[k] / 1000));
        reset_all();
        put_down(30, 5000);
        for (int i = 1; i <= 10; i++) {
            put_down(30 + 3.0f * i, 200);       // 2 秒倒完
        }
        put_down(60, k_wait[k]);
        CHECK(s_n_events == 0 && baseline_is(30));   // 基準留在倒水前 P
        uint32_t lift_at = s_now;
        lift_no_drink(60, 2000);
        CHECK(s_n_events == 0);                      // 拿起當下不記（手握著時讀值會亂跳）
        put_down(60, 2900);
        CHECK(s_n_events == 0);                      // 還沒放穩 3 秒
        put_down(60, 2000);
        CHECK(s_n_events == 1);
        CHECK(s_events[0].kind == CUP_EVT_REFILL && !s_events[0].saw_drinking && !s_events[0].stationary);
        CHECK(near(s_events[0].before_pct, 30) && near(s_events[0].after_pct, 60));
        CHECK(s_events[0].start_ms == lift_at);
        put_down(60, 60000);
        CHECK(s_n_events == 1 && baseline_is(60));
    }

    printf("桌上倒水 30→60%%，1 秒後拿起來喝到 52%% → 一筆淨加水 30→52、帶 saw_drinking，沒有假的喝水\n");
    reset_all();
    put_down(30, 5000);
    put_down(60, 1000);
    sip(60);
    put_down(52, 5000);
    CHECK(s_n_events == 1 && s_events[0].kind == CUP_EVT_REFILL && s_events[0].saw_drinking);
    CHECK(near(s_events[0].before_pct, 30) && near(s_events[0].after_pct, 52));
    put_down(52, 60000);
    CHECK(s_n_events == 1 && count_kind(CUP_EVT_DRINK) == 0);

    printf("桌上倒水 50→60%%（還沒確認）就拿起來喝光 → 放穩後一筆喝水 50→10（從倒水前的 P 算）\n");
    reset_all();
    put_down(50, 5000);
    put_down(60, 2000);
    sip(60);
    put_down(10, 5000);
    CHECK(s_n_events == 1 && s_events[0].kind == CUP_EVT_DRINK && s_events[0].saw_drinking);
    CHECK(near(s_events[0].before_pct, 50) && near(s_events[0].after_pct, 10));
}

static void t_refill_long_pour(void)
{
    printf("倒 15 秒、每 100 ms 都有新的水位（= 水位層放棄等穩定照常更新）→ 倒完才確認，剛好一筆加水 20→80（0.9.9 倒到一半就記）\n");
    reset_all();
    put_down(20, 5000);
    for (int i = 1; i <= 150; i++) {
        put_down(20 + 0.4f * i, 100);   // 每 100 ms +0.4%
    }
    CHECK(s_n_events == 0);
    put_down(80, STATIC_HOLD_MS + 500);
    CHECK(s_n_events == 1 && s_events[0].kind == CUP_EVT_REFILL && s_events[0].stationary);
    CHECK(near(s_events[0].before_pct, 20) && near(s_events[0].after_pct, 80));
    put_down(80, 60000);
    CHECK(s_n_events == 1);

    printf("一直有新高（讀值一直往上爬）→ 從第一次超過門檻起最多等 60 秒，用當下的水位確認\n");
    reset_all();
    put_down(20, 5000);
    uint32_t start = s_now;
    for (int i = 1; i <= 700; i++) {
        put_down(20 + 0.1f * i, 100);   // 每秒 +1%，一直都是新高
        if (s_n_events) {
            break;
        }
    }
    CHECK(s_n_events == 1 && s_events[0].kind == CUP_EVT_REFILL);
    CHECK(near(s_events[0].before_pct, 20));
    CHECK(s_now - start >= 60000 && s_now - start <= 64000);   // 3 秒超過門檻 + 60 秒
    CHECK(baseline_is(s_events[0].after_pct));
}

static void t_refill_two_stage(void)
{
    printf("分兩次倒，中間停 > 8 秒 → 兩筆加水 30→50、50→70\n");
    reset_all();
    put_down(30, 5000);
    for (int i = 1; i <= 10; i++) put_down(30 + 2.0f * i, 300);
    put_down(50, 9000);
    for (int i = 1; i <= 10; i++) put_down(50 + 2.0f * i, 300);
    put_down(70, 20000);
    CHECK(s_n_events == 2 && count_kind(CUP_EVT_REFILL) == 2);
    CHECK(near(s_events[0].before_pct, 30) && near(s_events[0].after_pct, 50));
    CHECK(near(s_events[1].before_pct, 50) && near(s_events[1].after_pct, 70));

    printf("分兩次倒，中間停 < 8 秒 → 一筆加水 30→70\n");
    reset_all();
    put_down(30, 5000);
    for (int i = 1; i <= 10; i++) put_down(30 + 2.0f * i, 300);
    put_down(50, 6000);
    for (int i = 1; i <= 10; i++) put_down(50 + 2.0f * i, 300);
    put_down(70, 20000);
    CHECK(s_n_events == 1 && s_events[0].kind == CUP_EVT_REFILL);
    CHECK(near(s_events[0].before_pct, 30) && near(s_events[0].after_pct, 70));
}

static void t_refill_overshoot(void)
{
    printf("倒水濺起／手靠近，讀值衝到 85%% 又落回 70%% → 加水 50→70（用確認當下的水位），之後沒有假的喝水\n");
    reset_all();
    put_down(50, 5000);
    put_down(85, 500);
    put_down(78, 500);
    put_down(70, 30000);
    CHECK(s_n_events == 1 && s_events[0].kind == CUP_EVT_REFILL);
    CHECK(near(s_events[0].before_pct, 50) && near(s_events[0].after_pct, 70));
    put_down(70, 60000);
    CHECK(s_n_events == 1 && count_kind(CUP_EVT_DRINK) == 0 && baseline_is(70));

    printf("衝高之後 8 秒內還在往下掉 → B 是確認當下的水位\n");
    reset_all();
    put_down(50, 5000);
    put_down(80, 1000);
    for (int i = 1; i <= 10; i++) put_down(80 - 1.0f * i, 500);   // 5 秒慢慢落回 70
    put_down(70, 20000);
    CHECK(s_n_events == 1 && near(s_events[0].after_pct, 70));
    CHECK(count_kind(CUP_EVT_DRINK) == 0);
}

static void t_refill_doze_wake(void)
{
    printf("休眠中倒水，倒到一半（量到 38%%）杯子被倒水震醒 → 放穩後一筆加水 30→60（從倒水前算）\n");
    reset_all();
    put_down(30, 31000);
    doze_sample(30);
    doze_sample(30);
    doze_water(38);
    CHECK(baseline_is(30));                       // 0.9.9 以前基準會先被推到 38，醒來後只記 38→60
    cup_event_wake(s_now);
    run(CUP_POSE_UPRIGHT, true, 50, 2000);       // 倒水時杯子在晃
    put_down(60, 5000);
    CHECK(s_n_events == 1 && s_events[0].kind == CUP_EVT_REFILL && !s_events[0].saw_drinking);
    CHECK(near(s_events[0].before_pct, 30) && near(s_events[0].after_pct, 60));

    printf("休眠中倒水已經確認（3 筆）→ 醒來後不重複\n");
    reset_all();
    put_down(30, 31000);
    doze_sample(30);
    doze_sample(60);
    doze_sample(60);
    doze_sample(60);
    CHECK(s_n_events == 1 && near(s_events[0].before_pct, 30) && near(s_events[0].after_pct, 60));
    cup_event_wake(s_now);
    run(CUP_POSE_UPRIGHT, true, 60, 1000);
    put_down(60, 5000);
    CHECK(s_n_events == 1 && baseline_is(60));
}

static void t_hand_grip(void)
{
    printf("手握著直立的杯子（讀值從 20%% 跳到 45%%，不動 2 秒／5 秒）→ 拿起、放回原來的水位 → 不記\n");
    static const uint32_t k_grip[] = { 2000, 5000 };
    for (size_t k = 0; k < 2; k++) {
        reset_all();
        put_down(20, 5000);
        put_down(45, k_grip[k]);
        lift_no_drink(45, 2000);
        put_down(20, 10000);
        CHECK(s_n_events == 0 && baseline_is(20));
    }

    printf("空杯手握著讀到 40%% → 拿起來、放回去還是空的 → 不記（0.9.9 以前握 2 秒就補記一筆假的加水）\n");
    reset_all();
    put_down(0, 5000);
    put_down(40, 3000);
    sip(40);
    put_down(0, 10000);
    CHECK(s_n_events == 0);
}

static void t_static_rise_vs_drop(void)
{
    printf("待確認的上升和直立不動的下降不會重複計算：倒一點（2%%，不到門檻）後用吸管喝 → 喝水從原本的基準算\n");
    reset_all();
    put_down(60, 5000);
    put_down(62, 3000);
    put_down(55, STATIC_HOLD_MS + 100);
    CHECK(s_n_events == 1 && s_events[0].kind == CUP_EVT_DRINK);
    CHECK(near(s_events[0].before_pct, 60) && near(s_events[0].after_pct, 55));
    put_down(55, 70000);
    CHECK(s_n_events == 1 && baseline_is(55));

    printf("讀值短暫跳高（手碰到）又掉回來、接著用吸管喝 → 喝水 60→55，沒有加水\n");
    reset_all();
    put_down(60, 5000);
    put_down(70, 2000);
    put_down(60, 2000);
    put_down(55, STATIC_HOLD_MS + 100);
    CHECK(s_n_events == 1 && s_events[0].kind == CUP_EVT_DRINK && near(s_events[0].before_pct, 60));
    put_down(55, 70000);
    CHECK(s_n_events == 1);
}

/* ---- 從電極讀值一路模擬：水位層（cup_water_add_sample）→ 事件偵測，和 main.c 的 live_loop 一樣 ---- */
static float e0_pct_scale(void)
{
    uint16_t e, f;
    cup_water_get_calibration(&e, &f);
    return (float)(e - f) / 100.0f;
}

static uint16_t e0_of(float pct)
{
    uint16_t e, f;
    cup_water_get_calibration(&e, &f);
    return (uint16_t)lroundf((float)e - pct * e0_pct_scale());
}

static void tick_e0(cup_pose_t pose, bool moving, uint16_t e0)
{
    bool water_ok = pose == CUP_POSE_UPRIGHT && !moving;   // cup_motion_t.water_ok：直立、0.5 秒沒在動
    cup_water_add_sample(e0, water_ok);
    float pct = 0.0f;
    bool fresh = cup_water_get(&pct) && !cup_water_holding();
    cup_event_t ev;
    if (cup_event_update(pose, moving, fresh, pct, s_now, &ev)) {
        record(&ev);
    }
    s_now += TICK_MS;
}

// 讀值 e0 加上 ±1 的雜訊（靜置時的實測雜訊）
static void run_e0(cup_pose_t pose, bool moving, float pct, uint32_t ms)
{
    for (uint32_t t = 0; t < ms; t += TICK_MS) {
        tick_e0(pose, moving, (uint16_t)(e0_of(pct) + (int)lroundf(noise(1.0f))));
    }
}

static void water_layer_begin(void)
{
    reset_all();
    s_rng = 4242;
    cup_water_set_plug(false, false);
    uint16_t de, df;
    cup_water_default_calibration(&de, &df);
    CHECK(cup_water_set_calibration(de, df));
    cup_water_pts_t none = { 0 };
    CHECK(cup_water_set_points(&none));
    cup_water_add_sample(0, false);   // 清掉水位層的暫存
}

static void t_water_layer_refill(void)
{
    printf("[水位層] 倒 25 秒（讀值一直變、10 秒後水位層放棄等穩定照常更新）→ 剛好一筆加水 30→80（0.9.9 拆成 3 筆）\n");
    water_layer_begin();
    run_e0(CUP_POSE_UPRIGHT, false, 30, 6000);
    float b30 = 0.0f;
    CHECK(s_n_events == 0 && cup_event_baseline(&b30) && fabsf(b30 - 30) < 1.0f);
    int forced = 0;
    for (int i = 1; i <= 250; i++) {
        run_e0(CUP_POSE_UPRIGHT, false, 30 + 50.0f * (float)i / 250.0f, 100);
        if (!cup_water_holding()) forced++;
    }
    CHECK(forced >= 80);                    // 倒水的後半段水位層真的在照常更新（約 9 秒；0.9.9 在這裡倒到一半就記一筆）
    CHECK(s_n_events == 0);
    run_e0(CUP_POSE_UPRIGHT, false, 80, 30000);
    CHECK(s_n_events == 1 && s_events[0].kind == CUP_EVT_REFILL && s_events[0].stationary);
    CHECK(fabsf(s_events[0].before_pct - 30) < 1.5f && fabsf(s_events[0].after_pct - 80) < 1.5f);
    run_e0(CUP_POSE_UPRIGHT, false, 80, 60000);
    CHECK(s_n_events == 1);

    printf("[水位層] 倒水 3 秒後拿起來、放回 → 拿起時不記，放穩後一筆加水 30→60\n");
    water_layer_begin();
    run_e0(CUP_POSE_UPRIGHT, false, 30, 6000);
    for (int i = 1; i <= 20; i++) {
        run_e0(CUP_POSE_UPRIGHT, false, 30 + 1.5f * i, 100);
    }
    run_e0(CUP_POSE_UPRIGHT, false, 60, 3000);
    CHECK(s_n_events == 0);
    run_e0(CUP_POSE_UPRIGHT, true, 60, 500);
    run_e0(CUP_POSE_TILTED, true, 60, 2000);
    run_e0(CUP_POSE_UPRIGHT, true, 60, 500);
    CHECK(s_n_events == 0);
    run_e0(CUP_POSE_UPRIGHT, false, 60, 6000);
    CHECK(s_n_events == 1 && s_events[0].kind == CUP_EVT_REFILL && !s_events[0].stationary);
    CHECK(fabsf(s_events[0].before_pct - 30) < 1.5f && fabsf(s_events[0].after_pct - 60) < 1.5f);

    printf("[水位層] 手握著空杯（讀值爬到約 40%%，握 2 秒）→ 拿起、放回 → 不記\n");
    water_layer_begin();
    run_e0(CUP_POSE_UPRIGHT, false, 0, 6000);
    for (int i = 1; i <= 10; i++) {
        run_e0(CUP_POSE_UPRIGHT, false, 4.0f * i, 100);   // 手靠上去
    }
    run_e0(CUP_POSE_UPRIGHT, false, 40, 2000);
    run_e0(CUP_POSE_UPRIGHT, true, 40, 500);
    run_e0(CUP_POSE_TILTED, true, 40, 1500);
    run_e0(CUP_POSE_UPRIGHT, true, 20, 500);
    run_e0(CUP_POSE_UPRIGHT, false, 0, 10000);
    CHECK(s_n_events == 0);
    cup_water_add_sample(0, false);
}

static void t_pause(void)
{
    printf("校正工具在用（暫停）：倒水、倒掉、拿來拿去都不記；恢復後第一次放穩只建立基準\n");
    reset_all();
    put_down(50, 5000);
    cup_event_set_paused(true);
    CHECK(cup_event_paused() && !cup_event_baseline(&(float){ 0 }));
    lift_no_drink(50, 3000);
    put_down(90, 20000);
    sip(90);
    put_down(10, 20000);
    CHECK(s_n_events == 0);
    cup_event_set_paused(false);
    CHECK(!cup_event_paused());
    put_down(10, 5000);
    CHECK(s_n_events == 0 && baseline_is(10));
    sip(10);
    put_down(5, 5000);                       // 恢復後照常偵測
    CHECK(s_n_events == 1 && s_events[0].kind == CUP_EVT_DRINK && near(s_events[0].before_pct, 10));

    printf("暫停中有待確認的上升 → 清掉，不記\n");
    reset_all();
    put_down(50, 5000);
    put_down(70, 3000);
    cup_event_set_paused(true);
    put_down(70, 20000);
    cup_event_set_paused(false);
    put_down(70, 20000);
    CHECK(s_n_events == 0 && baseline_is(70));

    printf("寫入校正值（cup_event_reset）：拿起中、加水確認中都清掉，之後第一次放穩只建立基準\n");
    reset_all();
    put_down(50, 5000);
    put_down(70, 3000);
    cup_event_reset();
    put_down(75, 20000);
    CHECK(s_n_events == 0 && baseline_is(75));
    sip(75);
    cup_event_reset();
    put_down(40, 5000);
    CHECK(s_n_events == 0 && baseline_is(40));
}

static void t_plug_rebase(void)
{
    printf("[水位層] 插拔線、插線校正有誤差（插著時多 4.4%%）→ 放 15 秒不記；拔掉也不記；基準跟著平移\n");
    water_layer_begin();
    // 插線校正：e/f = 沒插線的空杯／滿杯，ep/fp = 插著線的；實際插著線的讀值 = 沒插線 − 20（校正有誤差）
    cup_plug_cal_t pc = { .valid = true, .e = 705.0f, .f = 541.0f, .ep = 690.0f, .fp = 530.0f };
    CHECK(cup_water_set_plug_cal(&pc));
    const uint16_t off = 20;
    run_e0(CUP_POSE_UPRIGHT, false, 50, 6000);
    float b0 = 0.0f;
    CHECK(cup_event_baseline(&b0) && fabsf(b0 - 50) < 1.0f);
    cup_water_set_plug(true, false);
    CHECK(cup_event_paused());
    cup_detect_t d;
    cup_event_detect(s_now, &d);
    CHECK(d.phase == CUP_DETECT_PAUSED);
    for (int i = 0; i < 150; i++) {
        tick_e0(CUP_POSE_UPRIGHT, false, (uint16_t)(e0_of(50) - off + (int)lroundf(noise(1.0f))));
    }
    float pct = 0.0f;
    CHECK(cup_water_get(&pct) && pct - 50.0f > 3.5f);      // 插著線的水位多了 3.5% 以上（不平移就是假的加水）
    CHECK(!cup_event_paused());
    float b1 = 0.0f;
    CHECK(cup_event_baseline(&b1) && fabsf(b1 - pct) < 1.0f);
    CHECK(s_n_events == 0);
    cup_water_set_plug(false, false);
    run_e0(CUP_POSE_UPRIGHT, false, 50, 15000);
    CHECK(s_n_events == 0);
    CHECK(cup_event_baseline(&b1) && fabsf(b1 - 50) < 1.0f);

    printf("[水位層] 插線時已經在確認加水（50→60）→ 起點 P 一起平移，加水的量還是約 10%%\n");
    run_e0(CUP_POSE_UPRIGHT, false, 60, 2000);
    cup_water_set_plug(true, false);
    for (int i = 0; i < 200; i++) {
        tick_e0(CUP_POSE_UPRIGHT, false, (uint16_t)(e0_of(60) - off + (int)lroundf(noise(1.0f))));
    }
    CHECK(s_n_events == 1 && s_events[0].kind == CUP_EVT_REFILL);
    CHECK(fabsf((s_events[0].after_pct - s_events[0].before_pct) - 10.0f) < 1.5f);
    cup_water_set_plug(false, false);
    run_e0(CUP_POSE_UPRIGHT, false, 60, 15000);
    CHECK(s_n_events == 1);

    printf("[水位層] 插線之後還沒放穩就拿起來喝（傾斜過）→ 基準重來，放穩後只建立基準、不記\n");
    s_n_events = 0;
    cup_motion_t mo;
    cup_water_set_plug(true, false);
    cup_motion_update(0.7071f, 0.0f, 0.7071f, 0, 0, 0, s_now, &mo);   // 傾斜 45°（水位層看 IMU 的姿態）
    for (int i = 0; i < 30; i++) {
        tick_e0(CUP_POSE_DRINKING, true, e0_of(55));
    }
    cup_motion_update(0.0f, 0.0f, 1.0f, 0, 0, 0, s_now, &mo);
    for (int i = 0; i < 100; i++) {
        tick_e0(CUP_POSE_UPRIGHT, false, (uint16_t)(e0_of(40) - off + (int)lroundf(noise(1.0f))));
    }
    CHECK(s_n_events == 0 && cup_event_baseline(&b1));
    CHECK(cup_water_get(&pct) && fabsf(b1 - pct) < 1.0f);

    // 後面的測試不受影響
    cup_water_set_plug(false, false);
    cup_plug_cal_t clear = { 0 };
    CHECK(cup_water_set_plug_cal(&clear));
    run_e0(CUP_POSE_UPRIGHT, false, 40, 3000);
    cup_water_add_sample(0, false);
    reset_all();
}

static cup_detect_t detect_now(void)
{
    cup_detect_t d;
    cup_event_detect(s_now, &d);
    return d;
}

static void t_detect(void)
{
    printf("0x09 DETECT：階段、參考水位、目前水位、倒數秒數\n");
    reset_all();
    cup_detect_t d = detect_now();
    CHECK(d.phase == CUP_DETECT_LIFTED && !d.have_ref);   // 還沒有任何資料
    put_down(50, 1000);
    d = detect_now();
    CHECK(d.phase == CUP_DETECT_SETTLING && !d.have_ref && d.countdown_s == 2);   // 放穩 3 秒，已經過 1 秒
    put_down(50, 4000);
    d = detect_now();
    CHECK(d.phase == CUP_DETECT_IDLE && d.have_ref && near(d.ref_pct, 50) && near(d.level_pct, 50));
    CHECK(d.countdown_s == CUP_DETECT_COUNTDOWN_NONE);

    printf("    拿起 → lifted（喝的時候 saw_drinking）→ 放下 settling 倒數 → 喝水事件後 idle\n");
    run(CUP_POSE_TILTED, true, 50, 500);
    d = detect_now();
    CHECK(d.phase == CUP_DETECT_LIFTED && !d.saw_drinking && near(d.ref_pct, 50) && d.countdown_s == CUP_DETECT_COUNTDOWN_NONE);
    run(CUP_POSE_DRINKING, true, 50, 1000);
    d = detect_now();
    CHECK(d.phase == CUP_DETECT_LIFTED && d.saw_drinking);
    run(CUP_POSE_UPRIGHT, true, 50, 500);
    put_down(45, 1000);
    d = detect_now();
    CHECK(d.phase == CUP_DETECT_SETTLING && d.saw_drinking && near(d.ref_pct, 50) && d.countdown_s == 2);
    put_down(45, 3000);
    CHECK(s_n_events == 1);
    d = detect_now();
    CHECK(d.phase == CUP_DETECT_IDLE && !d.saw_drinking && near(d.ref_pct, 45) && near(d.level_pct, 45));

    printf("    拿起放回、沒有變化 → result_none 1 秒，再回到 idle\n");
    lift_no_drink(45, 1000);
    put_down(45, 3000);
    d = detect_now();
    CHECK(d.phase == CUP_DETECT_SETTLING && d.countdown_s == 0);   // 下一筆就結算
    put_down(45, 500);                       // 第 3 秒結算：沒有事件
    d = detect_now();
    CHECK(d.phase == CUP_DETECT_RESULT_NONE && s_n_events == 1);
    put_down(45, 1000);
    d = detect_now();
    CHECK(d.phase == CUP_DETECT_IDLE);

    printf("    直立不動倒水 → rise_pending（參考 = 起點 P、倒數到確認）→ 加水事件後 idle\n");
    put_down(60, 2000);
    d = detect_now();
    CHECK(d.phase == CUP_DETECT_RISE_PENDING && near(d.ref_pct, 45) && near(d.level_pct, 60));
    CHECK(d.countdown_s == 6);
    put_down(60, 6500);
    CHECK(s_n_events == 2 && s_events[1].kind == CUP_EVT_REFILL);
    d = detect_now();
    CHECK(d.phase == CUP_DETECT_IDLE && near(d.ref_pct, 60));

    printf("    直立不動下降 → drop_pending（倒數到確認）；回來 → result_none\n");
    put_down(55, 2000);
    d = detect_now();
    CHECK(d.phase == CUP_DETECT_DROP_PENDING && near(d.ref_pct, 60) && near(d.level_pct, 55) && d.countdown_s == 6);
    put_down(60, 200);
    d = detect_now();
    CHECK(d.phase == CUP_DETECT_RESULT_NONE);

    printf("    暫停 → paused；恢復 → 基準清掉，放穩後 idle\n");
    cup_event_set_paused(true);
    d = detect_now();
    CHECK(d.phase == CUP_DETECT_PAUSED && d.countdown_s == CUP_DETECT_COUNTDOWN_NONE);
    cup_event_set_paused(false);
    put_down(60, 5000);
    d = detect_now();
    CHECK(d.phase == CUP_DETECT_IDLE && near(d.ref_pct, 60));

    printf("    編碼：bits 2..0 階段、3 saw、11..4 參考、19..12 目前、25..20 倒數、31..26 = 0\n");
    cup_detect_t e = { .phase = CUP_DETECT_SETTLING, .saw_drinking = true, .have_ref = true, .ref_pct = 60.0f,
                       .have_level = true, .level_pct = 55.4f, .countdown_s = 2 };
    uint32_t v = cup_detect_encode(&e);
    CHECK((v & 0x7) == 2 && ((v >> 3) & 1) == 1);
    CHECK(((v >> 4) & 0xFF) == 120 && ((v >> 12) & 0xFF) == 111);
    CHECK(((v >> 20) & 0x3F) == 2 && (v >> 26) == 0);
    e = (cup_detect_t){ .phase = CUP_DETECT_RESULT_NONE, .countdown_s = CUP_DETECT_COUNTDOWN_NONE,
                        .have_ref = false, .ref_pct = 50.0f, .have_level = true, .level_pct = 150.0f };
    v = cup_detect_encode(&e);
    CHECK((v & 0x7) == 6 && ((v >> 3) & 1) == 0 && ((v >> 4) & 0xFF) == 0 && ((v >> 12) & 0xFF) == 200);
    CHECK(((v >> 20) & 0x3F) == 63 && (v >> 26) == 0);
}
#else
static void t_static_disabled(void)
{
    printf("EVT_STATIC_DROP_ENABLE=0：直立不動下降只更新基準（0.3.0 的行為），不產生事件\n");
    reset_all();
    put_down(60, 5000);
    put_down(55, 60000);
    CHECK(s_n_events == 0 && baseline_is(55));
    reset_all();
    put_down(60, 31000);
    doze_sample(60);
    doze_sample(50);
    doze_sample(50);
    doze_sample(50);
    doze_sample(50);
    CHECK(s_n_events == 0 && baseline_is(50));
    // 拿起來喝照常
    cup_event_wake(s_now);
    sip(50);
    put_down(45, 5000);
    CHECK(s_n_events == 1 && near(s_events[0].before_pct, 50) && near(s_events[0].after_pct, 45));
}
#endif

static void t_status(void)
{
    printf("Device Status：13 bytes，位址是顯示順序（最高位元組在前），byte 10 = 旗標，bytes 11..12 = 滿杯 mL（0.9.10）\n");
    // NimBLE 給的位址是最低位元組在前：58:E6:C5:12:E0:CE → CE E0 12 C5 E6 58
    const uint8_t addr_le[6] = { 0xCE, 0xE0, 0x12, 0xC5, 0xE6, 0x58 };
    const uint8_t want[CUP_STATUS_LEN] = { 87, 0, 4, 0, 0x58, 0xE6, 0xC5, 0x12, 0xE0, 0xCE, 0x03, 0x2C, 0x01 };
    uint8_t out[CUP_STATUS_LEN];
    for (int i = 0; i < CUP_STATUS_LEN; i++) {
        out[i] = 0xAA;
    }
    CHECK(CUP_STATUS_LEN == 13);
    CHECK(cup_status_encode(87, 0, 4, 0, addr_le, cup_charge_flags(CUP_CHARGE_YES), 300, out) == 13);
    for (int i = 0; i < CUP_STATUS_LEN; i++) {
        CHECK(out[i] == want[i]);
    }
    // 前 11 bytes 和 0.9.9 一樣：只讀 10／11 bytes 的舊 App 不受影響
    CHECK(cup_status_encode(87, 0, 4, 0, addr_le, cup_charge_flags(CUP_CHARGE_NO), 0, out) == 13 && out[10] == 0x02);
    CHECK(out[11] == 0 && out[12] == 0);   // 只有兩點校正 → 0
    CHECK(cup_status_encode(87, 0, 4, 0, addr_le, cup_charge_flags(CUP_CHARGE_UNKNOWN), 0x1234, out) == 13 && out[10] == 0x00);
    CHECK(out[11] == 0x34 && out[12] == 0x12);

    printf("Device Status：位址還沒準備好 → 只有 4 bytes（不送全 0 的假位址，旗標、滿杯 mL 也不送）\n");
    for (int i = 0; i < CUP_STATUS_LEN; i++) {
        out[i] = 0xAA;
    }
    CHECK(cup_status_encode(0xFF, 0, 4, 0, NULL, cup_charge_flags(CUP_CHARGE_YES), 300, out) == 4);
    CHECK(out[0] == 0xFF && out[1] == 0 && out[2] == 4 && out[3] == 0);
    for (int i = 4; i < CUP_STATUS_LEN; i++) {
        CHECK(out[i] == 0xAA);   // 後面不動
    }

    printf("滿杯 mL：有電子秤對照表 = full_ml，清掉 → 0\n");
    cup_water_pts_t keep;
    cup_water_get_points(&keep);
    cup_water_pts_t p = { .n = 3, .full_ml = 250, .e0 = { 700, 620, 540 }, .ml = { 0, 120, 260 } };
    CHECK(cup_water_set_points(&p) && cup_water_full_ml() == 250);
    cup_water_pts_t none = { 0 };
    CHECK(cup_water_set_points(&none) && cup_water_full_ml() == 0);
    CHECK(cup_water_set_points(&keep));
}

static void t_calibration(void)
{
    printf("水位校正值：預設、換成新值、拒絕不合理的值\n");
    uint16_t e, f, de, df;
    cup_water_default_calibration(&de, &df);
    cup_water_get_calibration(&e, &f);
    CHECK(e == de && f == df);
    CHECK(near(cup_water_e0_to_pct((float)de), 0.0f));
    CHECK(near(cup_water_e0_to_pct((float)df), 100.0f));

    CHECK(cup_water_set_calibration(500, 300));
    cup_water_get_calibration(&e, &f);
    CHECK(e == 500 && f == 300);
    CHECK(near(cup_water_e0_to_pct(400.0f), 50.0f));
    CHECK(near(cup_water_e0_to_pct(520.0f), 0.0f));     // 比空杯還高 → 截成 0
    CHECK(near(cup_water_e0_to_pct(250.0f), 100.0f));   // 比滿杯還低 → 截成 100

    // 已經有的水位馬上用新的校正值換算（存的是讀值，不是 %）
    cup_water_add_sample(0, false);
    for (int i = 0; i < 10; i++) {
        cup_water_add_sample(400, true);
    }
    float pct;
    CHECK(cup_water_get(&pct) && near(pct, 50.0f));
    CHECK(cup_water_set_calibration(450, 350));
    CHECK(cup_water_get(&pct) && near(pct, 50.0f));
    CHECK(cup_water_set_calibration(400, 300));
    CHECK(cup_water_get(&pct) && near(pct, 0.0f));

    CHECK(!cup_water_set_calibration(300, 400));    // 滿杯 ≥ 空杯
    CHECK(!cup_water_set_calibration(400, 400));
    CHECK(!cup_water_set_calibration(400, 390));    // 差距太小
    CHECK(!cup_water_set_calibration(1100, 300));   // 超過 10 bits
    cup_water_get_calibration(&e, &f);
    CHECK(e == 400 && f == 300);                    // 不合理的值不會改掉原本的

    CHECK(cup_water_set_calibration(de, df));       // 還原，免得影響其他測試
}

// 餵 n 筆同樣的讀值
static void feed(uint16_t e0, int n)
{
    for (int i = 0; i < n; i++) {
        cup_water_add_sample(e0, true);
    }
}

static void t_water_update(void)
{
    printf("水位：IMU 沒在動、電極最近 1 秒差距 ≤ 3 就更新；空杯 3%% 以內當 0（0.9.6）\n");
    uint16_t de, df;
    cup_water_default_calibration(&de, &df);
    CHECK(cup_water_set_calibration(705, 541));     // 實機 26 µA 時的校正值（範圍 164）
    float pct;

    printf("    死區：< 3%% → 0；3%% 以上照算\n");
    CHECK(near(cup_water_e0_to_pct(704.0f), 0.0f));    // 0.6%
    CHECK(near(cup_water_e0_to_pct(701.0f), 0.0f));    // 2.4%
    CHECK(cup_water_e0_to_pct(700.0f) > 3.0f && cup_water_e0_to_pct(700.0f) < 3.1f);
    CHECK(near(cup_water_e0_to_pct(623.0f), 50.0f));

    printf("    放下：收滿 10 筆（1 秒）、讀值穩定就更新\n");
    cup_water_add_sample(0, false);                 // 拿起
    feed(623, 9);
    CHECK(cup_water_holding());                     // 9 筆：還在保持中
    feed(623, 1);
    CHECK(!cup_water_holding() && cup_water_get(&pct) && near(pct, 50.0f));
    cup_water_add_sample(0, false);
    for (int i = 0; i < 10; i++) {
        cup_water_add_sample((uint16_t)(622 + i % 4), true);   // 雜訊 622～625（差距 3）照樣更新
    }
    CHECK(!cup_water_holding() && cup_water_get(&pct) && fabsf(pct - 49.4f) < 0.5f);

    printf("    杯子放著倒水（讀值一直往下）→ 保持舊值；倒完 1 秒後更新\n");
    int pour_held = 0;
    for (int i = 0; i < 30; i++) {
        cup_water_add_sample((uint16_t)(623 - i * 2), true);   // 每 100 ms 少 2
        if (cup_water_holding()) pour_held++;
    }
    CHECK(pour_held >= 28);                         // 開始倒的前 1～2 筆還在差距 3 以內，之後都保持
    CHECK(cup_water_get(&pct) && fabsf(pct - 49.4f) < 1.5f);
    feed(560, 9);
    CHECK(cup_water_holding());                     // 窗裡還有倒水中的讀值（565）
    feed(560, 1);
    CHECK(!cup_water_holding() && cup_water_get(&pct) && fabsf(pct - 88.4f) < 0.5f);

    printf("    放下時手還扶著（讀值跳 690～705）→ 不採用，手放開穩定後 0%%\n");
    cup_water_add_sample(0, false);
    feed(623, 10);                                  // 先有 50%%
    cup_water_add_sample(0, false);                 // 拿起、倒掉
    static const uint16_t hand[] = { 690, 698, 694, 701, 696, 703, 699, 694, 700, 697, 702, 695 };
    for (size_t i = 0; i < sizeof(hand) / sizeof(hand[0]); i++) {
        cup_water_add_sample(hand[i], true);
        CHECK(cup_water_holding());
    }
    CHECK(cup_water_get(&pct) && near(pct, 50.0f)); // App 看到的還是放下前的值
    feed(704, 10);
    CHECK(!cup_water_holding() && cup_water_get(&pct) && near(pct, 0.0f));

    printf("    一直不穩定（600/610 交錯）：10 秒後不等了，照常更新\n");
    cup_water_add_sample(0, false);
    int held = 0;
    for (int i = 0; i < 200; i++) {
        cup_water_add_sample((uint16_t)(i % 2 ? 610 : 600), true);
        if (cup_water_holding()) held++;
    }
    CHECK(held == 9 + 100);                         // 收滿前 9 筆 + 收滿後 100 筆不穩定
    CHECK(!cup_water_holding() && cup_water_get(&pct) && fabsf(pct - 61.0f) < 0.5f);   // 平均 605

    printf("    休眠的一組讀值：穩定才更新；不穩定、不是直立 → 保持舊值\n");
    uint16_t ok[10] = { 623, 623, 624, 623, 623, 622, 623, 623, 623, 623 };
    uint16_t bad[10] = { 623, 623, 623, 623, 640, 623, 623, 623, 623, 623 };
    uint16_t empty[10] = { 704, 704, 704, 704, 704, 704, 704, 704, 704, 704 };
    CHECK(cup_water_add_burst(ok, 10, true) && !cup_water_holding());
    CHECK(cup_water_get(&pct) && fabsf(pct - 50.0f) < 0.5f);
    CHECK(!cup_water_add_burst(bad, 10, true) && cup_water_holding());
    CHECK(!cup_water_add_burst(empty, 10, false) && cup_water_holding());
    CHECK(cup_water_get(&pct) && fabsf(pct - 50.0f) < 0.5f);
    CHECK(cup_water_add_burst(empty, 10, true) && cup_water_get(&pct) && near(pct, 0.0f));
    feed(704, 9);
    CHECK(cup_water_holding());                     // 休眠的一組會清掉活動中的暫存：醒來後重新收滿 10 筆

    cup_water_add_sample(0, false);
    CHECK(cup_water_set_calibration(de, df));       // 還原
}

static void t_water_live(void)
{
    printf("即時水位（0.9.9，0x08）：直立就跟著讀值走（最近 3 筆平均），換算和穩定的水位一樣；不影響穩定的水位\n");
    uint16_t de, df;
    cup_water_default_calibration(&de, &df);
    CHECK(cup_water_set_calibration(705, 541));
    cup_water_set_plug(false, false);                   // 插電狀態先確定（第一次只記狀態）
    float live, pct;

    printf("    放下：收滿 3 筆才有值，之後就是最近 3 筆的平均\n");
    cup_water_live_add_sample(0, false);
    cup_water_add_sample(0, false);
    CHECK(!cup_water_live_get(&live));
    for (int i = 0; i < 2; i++) {
        cup_water_live_add_sample(623, true);
        cup_water_add_sample(623, true);
        CHECK(!cup_water_live_get(&live));
    }
    cup_water_live_add_sample(623, true);
    cup_water_add_sample(623, true);
    CHECK(cup_water_live_get(&live) && near(live, 50.0f));
    CHECK(cup_water_holding());                         // 穩定的水位還要收滿 10 筆

    printf("    倒水（讀值一直往下）：即時水位每筆都跟著變，穩定的水位保持舊值\n");
    for (int i = 0; i < 10; i++) {
        cup_water_live_add_sample(623, true);
        cup_water_add_sample(623, true);
    }
    CHECK(!cup_water_holding() && cup_water_get(&pct) && near(pct, 50.0f));
    float prev = 50.0f;
    int rising = 0;
    for (int i = 1; i <= 20; i++) {
        uint16_t e0 = (uint16_t)(623 - i * 3);
        cup_water_live_add_sample(e0, true);
        cup_water_add_sample(e0, true);
        CHECK(cup_water_live_get(&live));
        if (live > prev + 0.5f) rising++;
        prev = live;
    }
    CHECK(rising >= 18);                                // 開頭一兩筆在遲滯門檻內（穩定的水位也還在對齊），之後每筆差 3 都換
    CHECK(near(live, cup_water_e0_to_pct((563.0f + 566.0f + 569.0f) / 3.0f)));   // 最後 3 筆的平均
    CHECK(cup_water_holding() && cup_water_get(&pct) && fabsf(pct - 50.0f) < 2.0f);

    printf("    倒完放穩：穩定的水位更新後和即時水位一樣\n");
    for (int i = 0; i < 10; i++) {
        cup_water_live_add_sample(563, true);
        cup_water_add_sample(563, true);
    }
    CHECK(!cup_water_holding() && cup_water_get(&pct) && cup_water_live_get(&live) && near(pct, live));

    printf("    遲滯：放著時雜訊（差 < 3）不換；穩定的水位更新就對齊過去；差 ≥ 3 馬上換\n");
    static const uint16_t jitter[] = { 562, 564, 565, 563, 562, 565, 564, 562, 563, 565, 564, 562 };
    for (size_t i = 0; i < sizeof(jitter) / sizeof(jitter[0]); i++) {
        cup_water_live_add_sample(jitter[i], true);
        CHECK(cup_water_live_get(&live) && near(live, cup_water_e0_to_pct(563.0f)));   // 一直是同一個數字
    }
    for (int i = 0; i < 10; i++) {                      // 穩定的水位更新成 564（平均）→ 即時水位對齊
        cup_water_live_add_sample(564, true);
        cup_water_add_sample(564, true);
    }
    CHECK(cup_water_get(&pct) && near(pct, cup_water_e0_to_pct(564.0f)));
    CHECK(cup_water_live_get(&live) && near(live, pct));
    cup_water_live_add_sample(566, true);               // 平均 564.7：還在門檻內
    CHECK(cup_water_live_get(&live) && near(live, pct));
    cup_water_live_add_sample(570, true);               // 平均 566.7：差 2.7，還在門檻內
    CHECK(cup_water_live_get(&live) && near(live, pct));
    cup_water_live_add_sample(570, true);               // 平均 568.7：差 ≥ 3 → 換
    CHECK(cup_water_live_get(&live) && near(live, cup_water_e0_to_pct((566.0f + 570.0f + 570.0f) / 3.0f)));

    printf("    一直不穩定、穩定的水位放棄等待照常更新：不對齊（那是倒水中的 1 秒平均）\n");
    cup_water_live_add_sample(0, false);
    cup_water_add_sample(0, false);
    for (int i = 0; i < 9 + 100 + 1; i++) {
        uint16_t e0 = (uint16_t)(i % 2 ? 610 : 600);
        cup_water_live_add_sample(e0, true);
        cup_water_add_sample(e0, true);
    }
    CHECK(!cup_water_holding() && cup_water_get(&pct) && fabsf(pct - cup_water_e0_to_pct(605.0f)) < 0.5f);
    CHECK(cup_water_live_get(&live));
    cup_water_live_add_sample(0, false);
    cup_water_add_sample(0, false);
    for (int i = 0; i < 10; i++) {
        cup_water_live_add_sample(563, true);
        cup_water_add_sample(563, true);
    }

    printf("    空杯附近也一樣套 < 3%% 當 0、超過滿杯截在 100\n");
    for (int i = 0; i < 3; i++) cup_water_live_add_sample(702, true);
    CHECK(cup_water_live_get(&live) && near(live, 0.0f));
    for (int i = 0; i < 3; i++) cup_water_live_add_sample(500, true);
    CHECK(cup_water_live_get(&live) && near(live, 100.0f));

    printf("    離開直立 → 清掉；回到直立要重新收 3 筆，不混到傾斜時的讀值；第一個平均直接採用（不看遲滯）\n");
    for (int i = 0; i < 3; i++) cup_water_live_add_sample(623, true);
    CHECK(cup_water_live_get(&live) && near(live, 50.0f));
    cup_water_live_add_sample(400, false);
    CHECK(!cup_water_live_get(&live));
    cup_water_live_add_sample(624, true);
    cup_water_live_add_sample(624, true);
    CHECK(!cup_water_live_get(&live));
    cup_water_live_add_sample(624, true);               // 只差 1：一般時候在門檻內，剛放下時照樣採用
    CHECK(cup_water_live_get(&live) && near(live, cup_water_e0_to_pct(624.0f)));
    cup_water_live_add_sample(623, true);
    CHECK(cup_water_live_get(&live) && near(live, cup_water_e0_to_pct(624.0f)));   // 之後恢復遲滯
    cup_water_live_reset();                             // 休眠醒來
    CHECK(!cup_water_live_get(&live));

    printf("    插拔線：穩定的水位丟掉的那 10 筆，即時水位也不收；插著線時一樣扣插線偏移\n");
    for (int i = 0; i < 12; i++) {                      // 插拔前至少兩次穩定（學偏移用的是倒數第二次）
        cup_water_live_add_sample(623, true);
        cup_water_add_sample(623, true);
    }
    cup_plug_offsets_t off = { .off = { 0.0f, -10.0f }, .have = 1u << CUP_PLUG_CHARGER };
    cup_water_set_plug_offsets(&off);
    cup_water_set_plug(true, false);
    CHECK(!cup_water_live_get(&live));
    for (int i = 0; i < 10; i++) {
        cup_water_live_add_sample(613, true);
        cup_water_add_sample(613, true);
        CHECK(!cup_water_live_get(&live));
    }
    for (int i = 0; i < 2; i++) {
        cup_water_live_add_sample(613, true);
        cup_water_add_sample(613, true);
        CHECK(!cup_water_live_get(&live));                  // 插拔後才收 1、2 筆
    }
    cup_water_live_add_sample(613, true);
    cup_water_add_sample(613, true);
    CHECK(cup_water_live_get(&live) && near(live, cup_water_e0_to_pct(623.0f)));   // 613 − (−10)
    for (int i = 0; i < 10; i++) {
        cup_water_live_add_sample(613, true);
        cup_water_add_sample(613, true);
    }
    CHECK(near(cup_water_plug_offset(), -10.0f));          // 插拔前後差 −10，學到的和 flash 的一樣
    CHECK(cup_water_get(&pct) && cup_water_live_get(&live) && near(pct, live) && near(live, cup_water_e0_to_pct(623.0f)));

    // 後面的測試不受影響
    cup_water_set_plug(false, false);
    cup_plug_offsets_t zero = { 0 };
    cup_water_set_plug_offsets(&zero);
    (void)cup_water_plug_learned();
    cup_water_live_reset();
    cup_water_add_sample(0, false);
    CHECK(cup_water_set_calibration(de, df));
}

static void t_water_points(void)
{
    printf("電子秤對照表（0.9.7）：分段直線換成 mL、%% = mL ÷ 100%% 的 mL\n");
    float ml, pct;
    // 上寬下窄的杯子：讀值每段差一樣，水量越往上越多
    cup_water_pts_t p = { .n = 4, .full_ml = 260, .e0 = { 700, 650, 600, 550 }, .ml = { 0, 60, 140, 260 } };
    CHECK(cup_water_points_valid(&p));
    CHECK(cup_water_set_points(&p));

    printf("    點上：剛好等於表裡的值\n");
    CHECK(cup_water_e0_to_ml(650.0f, &ml) && near(ml, 60.0f));
    CHECK(near(cup_water_e0_to_pct(600.0f), 140.0f * 100.0f / 260.0f));
    CHECK(near(cup_water_e0_to_pct(550.0f), 100.0f));
    printf("    兩點中間：直線內插（625 → 100 mL、575 → 200 mL）\n");
    CHECK(cup_water_e0_to_ml(625.0f, &ml) && near(ml, 100.0f));
    CHECK(cup_water_e0_to_ml(575.0f, &ml) && near(ml, 200.0f));
    printf("    比空杯高 → 0；比最後一點低 → 延伸、%% 截在 100\n");
    CHECK(cup_water_e0_to_ml(720.0f, &ml) && near(ml, 0.0f));
    CHECK(near(cup_water_e0_to_pct(720.0f), 0.0f));
    CHECK(cup_water_e0_to_ml(525.0f, &ml) && near(ml, 320.0f));
    CHECK(near(cup_water_e0_to_pct(525.0f), 100.0f));
    printf("    空杯死區照用：< 3%% 當 0（698 → 2.4 mL = 0.9%%）\n");
    CHECK(near(cup_water_e0_to_pct(698.0f), 0.0f));
    printf("    100%% 可以不是最後一點（倒得比銅箔頂端高也量了）\n");
    p.full_ml = 140;
    CHECK(cup_water_set_points(&p));
    CHECK(near(cup_water_e0_to_pct(600.0f), 100.0f) && near(cup_water_e0_to_pct(650.0f), 60.0f * 100.0f / 140.0f));

    printf("    不合理的表不採用、原本的表不變\n");
    cup_water_pts_t bad = p;
    bad.e0[2] = 660;                                     // 讀值沒有一路變小
    CHECK(!cup_water_set_points(&bad));
    bad = p; bad.ml[2] = 60;                             // 水量沒有一路變大
    CHECK(!cup_water_set_points(&bad));
    bad = p; bad.n = 1;                                  // 只有 1 點
    CHECK(!cup_water_set_points(&bad));
    bad = p; bad.n = CUP_WATER_MAX_PTS + 1;
    CHECK(!cup_water_set_points(&bad));
    bad = p; bad.full_ml = 300;                          // 100% 比表裡最多的還多
    CHECK(!cup_water_set_points(&bad));
    bad = p; bad.full_ml = 0;
    CHECK(!cup_water_set_points(&bad));
    cup_water_pts_t narrow = { .n = 2, .full_ml = 100, .e0 = { 700, 690 }, .ml = { 0, 100 } };   // 讀值只差 10
    CHECK(!cup_water_set_points(&narrow));
    CHECK(cup_water_e0_to_ml(650.0f, &ml) && near(ml, 60.0f));

    printf("    清掉（n = 0）→ 回到空杯／滿杯兩點直線\n");
    cup_water_pts_t none = { 0 };
    CHECK(cup_water_set_points(&none));
    CHECK(!cup_water_e0_to_ml(650.0f, &ml));
    uint16_t e, f;
    cup_water_get_calibration(&e, &f);
    pct = cup_water_e0_to_pct((float)(e + f) / 2.0f);
    CHECK(fabsf(pct - 50.0f) < 0.5f);
}

static void feed_e0(int n, uint16_t e0)
{
    for (int i = 0; i < n; i++) {
        cup_water_add_sample(e0, true);
    }
}

static float water_pct_now(void)
{
    float pct = -1.0f;
    (void)cup_water_get(&pct);
    return pct;
}

static void t_plug_offset(void)
{
    printf("插線偏移（0.9.8）：插拔那一下學偏移，插著線時扣掉\n");
    uint16_t de, df;
    cup_water_default_calibration(&de, &df);
    CHECK(cup_water_set_calibration(de, df));
    cup_water_pts_t none = { 0 };
    CHECK(cup_water_set_points(&none));
    const float pct650 = ((float)de - 650.0f) * 100.0f / (float)(de - df);
    cup_plug_offsets_t o;

    printf("    開機時就插著充電頭：用 flash 裡的偏移（−10），不學\n");
    cup_plug_offsets_t saved = { .off = { 0.0f, -10.0f }, .have = 1u << CUP_PLUG_CHARGER };
    cup_water_set_plug_offsets(&saved);
    cup_water_set_plug(true, false);
    feed_e0(20, 640);
    CHECK(near(cup_water_plug_offset(), -10.0f));
    CHECK(near(water_pct_now(), pct650));
    CHECK(!cup_water_plug_learned());

    printf("    拔掉（真的偏移是 −13）：讀值先跳到 653 才偵測到 → 用跳之前的 640 比，學到 −13\n");
    cup_water_add_sample(653, true);
    cup_water_set_plug(false, false);
    CHECK(cup_water_holding());
    feed_e0(10, 653);   // 剛插拔，不算
    CHECK(cup_water_holding());
    feed_e0(10, 653);
    CHECK(!cup_water_holding());
    CHECK(cup_water_plug_learned());
    CHECK(!cup_water_plug_learned());   // 只回報一次
    cup_water_get_plug_offsets(&o);
    CHECK(near(o.off[CUP_PLUG_CHARGER], -13.0f));
    CHECK(near(cup_water_plug_offset(), 0.0f));   // 拔掉了：不扣
    CHECK(near(water_pct_now(), ((float)de - 653.0f) * 100.0f / (float)(de - df)));

    printf("    插上充電頭（放著不動）：插拔前後差 −13 → 水位和拔線時一樣\n");
    feed_e0(10, 650);
    float before = water_pct_now();
    cup_water_add_sample(637, true);
    cup_water_set_plug(true, false);
    feed_e0(10, 637);
    CHECK(near(water_pct_now(), before));   // 還在等：保持插之前的
    feed_e0(10, 637);
    CHECK(cup_water_plug_learned());
    CHECK(near(cup_water_plug_offset(), -13.0f));
    CHECK(near(water_pct_now(), pct650));

    printf("    插線時杯子晃了一下（還是直立）：放穩後照樣學（拔掉 → 學到 −13）\n");
    feed_e0(5, 637);   // 插著放著
    cup_motion_t mo;
    cup_motion_update(0.0f, 0.0f, 1.0f, 0, 0, 0, 1000, &mo);   // 直立
    CHECK(mo.pose == CUP_POSE_UPRIGHT);
    for (int i = 0; i < 5; i++) {
        cup_water_add_sample(650, false);   // 直立但在晃
    }
    cup_water_set_plug(false, false);
    for (int i = 0; i < 5; i++) {
        cup_water_add_sample(652, false);
    }
    feed_e0(20, 650);
    CHECK(cup_water_plug_learned());
    cup_water_get_plug_offsets(&o);
    CHECK(near(o.off[CUP_PLUG_CHARGER], -13.0f));

    printf("    插電腦，插的時候拿起來喝了（傾斜過）：不學，先借用充電頭的 −13\n");
    feed_e0(10, 650);
    cup_motion_update(0.7071f, 0.0f, 0.7071f, 0, 0, 0, 2000, &mo);   // 傾斜 45°
    CHECK(mo.pose != CUP_POSE_UPRIGHT);
    cup_water_add_sample(650, false);
    cup_motion_update(0.0f, 0.0f, 1.0f, 0, 0, 0, 3000, &mo);
    cup_water_set_plug(true, true);
    feed_e0(30, 630);
    CHECK(!cup_water_plug_learned());
    cup_water_get_plug_offsets(&o);
    CHECK(!(o.have & (1u << CUP_PLUG_COMPUTER)));
    CHECK(near(cup_water_plug_offset(), -13.0f));
    CHECK(near(water_pct_now(), ((float)de - 643.0f) * 100.0f / (float)(de - df)));

    printf("    拔掉再插電腦（放著）：學到插電腦的 −20，和充電頭分開記\n");
    cup_water_set_plug(false, false);
    feed_e0(30, 650);
    (void)cup_water_plug_learned();
    cup_water_set_plug(true, false);   // D3 先變高（還沒認出電腦）
    cup_water_set_plug(true, true);    // 下一輪 USB 才連上
    feed_e0(20, 630);
    CHECK(cup_water_plug_learned());
    cup_water_get_plug_offsets(&o);
    CHECK(near(o.off[CUP_PLUG_COMPUTER], -20.0f) && near(o.off[CUP_PLUG_CHARGER], -13.0f));
    CHECK(near(water_pct_now(), pct650));

    printf("    插著線喝水：照樣扣偏移（600 → 當成 620）\n");
    cup_water_add_sample(600, false);
    feed_e0(15, 600);
    CHECK(near(water_pct_now(), ((float)de - 620.0f) * 100.0f / (float)(de - df)));

    printf("    差太多（> 80，插拔時剛好在倒水）：不學\n");
    cup_water_set_plug(false, true);
    feed_e0(20, 500);
    CHECK(!cup_water_plug_learned());
    cup_water_get_plug_offsets(&o);
    CHECK(near(o.off[CUP_PLUG_COMPUTER], -20.0f));

    printf("    插拔後一直不穩定（10 秒後放棄等）：不學，用之前的\n");
    feed_e0(20, 650);
    (void)cup_water_plug_learned();
    cup_water_set_plug(true, false);
    for (int i = 0; i < 10 + 10 + 100 + 5; i++) {
        cup_water_add_sample((i % 2) ? 630 : 644, true);
    }
    CHECK(!cup_water_plug_learned());
    CHECK(near(cup_water_plug_offset(), -13.0f));

    printf("    休眠中（一組一組量）：插拔後第一組不算，第二組才學\n");
    uint16_t b650[10], b638[10];
    for (int i = 0; i < 10; i++) { b650[i] = 650; b638[i] = 638; }
    cup_water_set_plug(false, false);
    CHECK(cup_water_add_burst(b650, 10, true) == false);   // 剛拔掉：第一組不算
    CHECK(cup_water_add_burst(b650, 10, true));
    (void)cup_water_plug_learned();
    CHECK(cup_water_add_burst(b650, 10, true));
    cup_water_set_plug(true, false);
    CHECK(!cup_water_add_burst(b638, 10, true));
    CHECK(!cup_water_plug_learned());
    CHECK(cup_water_add_burst(b638, 10, true));
    CHECK(cup_water_plug_learned());
    CHECK(near(cup_water_plug_offset(), -12.0f));
    CHECK(near(water_pct_now(), pct650));

    printf("    插線校正（工具量的兩點）：插著線的讀值照直線換回沒插線的，空杯、滿杯、中間都對\n");
    cup_plug_cal_t pc = { .valid = true, .e = 712.0f, .f = 562.0f, .ep = 700.0f, .fp = 540.0f };
    CHECK(cup_water_set_plug_cal(&pc));
    cup_water_set_plug(false, false);
    feed_e0(20, 650);
    CHECK(near(cup_water_correct(700.0f), 700.0f));   // 沒插線：不換
    cup_water_set_plug(true, false);
    CHECK(near(cup_water_correct(700.0f), 712.0f));
    CHECK(near(cup_water_correct(540.0f), 562.0f));
    CHECK(near(cup_water_correct(620.0f), 637.0f));   // 中間：偏移 −15 → −17 照比例
    feed_e0(20, 620);
    CHECK(near(water_pct_now(), ((float)de - 637.0f) * 100.0f / (float)(de - df)));
    CHECK(!cup_water_plug_learned());   // 有校正就不自動學
    printf("    不合理的插線校正不採用（滿杯 ≥ 空杯、插線前後差太多）\n");
    cup_plug_cal_t bad = pc;
    bad.fp = 710.0f;
    CHECK(!cup_water_set_plug_cal(&bad));
    bad = pc; bad.ep = 950.0f;
    CHECK(!cup_water_set_plug_cal(&bad));
    CHECK(near(cup_water_correct(700.0f), 712.0f));   // 原本的還在
    printf("    清掉插線校正 → 回到自動學的偏移\n");
    cup_plug_cal_t clear = { 0 };
    CHECK(cup_water_set_plug_cal(&clear));
    CHECK(near(cup_water_correct(700.0f), 700.0f - cup_water_plug_offset()));

    // 後面的測試不受影響：拔掉、清掉偏移
    cup_water_set_plug(false, false);
    cup_plug_offsets_t zero = { 0 };
    cup_water_set_plug_offsets(&zero);
    cup_water_add_sample(650, false);
}

int main(void)
{
    t_first_settle_only_baseline();
    t_one_sip();
    t_continuous_sips();
    t_refill();
    t_drink_then_refill();
    t_drop_without_drinking();
    t_noise();
    t_static_drift();
    t_too_long();
    t_doze();
    t_encode();
#ifndef TEST_STATIC_DISABLED
    t_static_drop();
    t_static_noise();
    t_static_with_noise();
    t_static_small_sips();
    t_static_rise();
    t_static_refill();
    t_static_and_lift();
    t_doze_static();
    t_small_drop_accumulate();
    t_refill_pickup();
    t_refill_long_pour();
    t_refill_two_stage();
    t_refill_overshoot();
    t_refill_doze_wake();
    t_hand_grip();
    t_static_rise_vs_drop();
    t_water_layer_refill();
    t_pause();
    t_plug_rebase();
    t_detect();
#else
    t_static_disabled();
#endif
    t_status();
    t_calibration();
    t_water_update();
    t_water_live();
    t_water_points();
    t_plug_offset();
    if (s_fail) {
        printf("\n%d 項失敗（共 %d 項檢查）\n", s_fail, s_checks);
        return 1;
    }
    printf("\n全部通過（%d 項檢查）\n", s_checks);
    return 0;
}
