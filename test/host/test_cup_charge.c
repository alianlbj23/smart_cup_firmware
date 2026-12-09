/*
 * cup_state.c 充電狀態推測（cup_charge_update）的情境測試（在電腦上跑：sh test/host/run.sh）
 *
 * 模擬 main.c 量電池電壓的節奏：活動中每 10 秒、休眠中每 30 秒一筆，電壓是 32 次平均。
 * 門檻是 cup_state.c 的預設值：窗 10 分鐘切三段、每段升 6 mV、連續 2 分鐘才改成充電中、
 * 掉 20 mV → 沒在充電、4050 mV 以下 10 分鐘沒升 → 沒在充電。
 *
 * 最重要的一條（0.9.1）：沒插線的情況，不管雜訊、瞬間負載、開機電壓多高，都不能判成充電中。
 */
#include <stdio.h>
#include <string.h>

#include "cup_state.h"

#define SEC 1000u
#define MIN (60u * SEC)

static cup_charge_t s_st;
static uint32_t s_now;
static bool s_doze;   // 接下來的紀錄是休眠中量的
static int s_fail;
static int s_checks;

#define CHECK(cond) do { \
    s_checks++; \
    if (!(cond)) { printf("    失敗：%s（第 %d 行）\n", #cond, __LINE__); s_fail++; } \
} while (0)

// 可重現的亂數（LCG），雜訊用
static uint32_t s_rng = 1;
static int rnd_pm(int amp)   // -amp～+amp 均勻分布
{
    s_rng = s_rng * 1664525u + 1013904223u;
    return (int)((s_rng >> 8) % (uint32_t)(2 * amp + 1)) - amp;
}

static void reset_at(uint32_t t0)
{
    cup_charge_init(&s_st);
    s_now = t0;
    s_doze = false;
}

// 一筆：先等 dt，再量到 mv
static cup_charge_state_t feed(int mv, bool usb, uint32_t dt)
{
    s_now += dt;
    return cup_charge_update(&s_st, mv, usb, s_doze, s_now);
}

// 統計一段時間內各種判斷出現幾筆
typedef struct {
    int n, yes, no, unk;
    int first_yes;   // 第幾筆第一次充電中（-1 = 沒有）
    int first_no;
} tally_t;

static void tally_add(tally_t *t, cup_charge_state_t s)
{
    if (s == CUP_CHARGE_YES) { if (t->first_yes < 0) t->first_yes = t->n; t->yes++; }
    else if (s == CUP_CHARGE_NO) { if (t->first_no < 0) t->first_no = t->n; t->no++; }
    else t->unk++;
    t->n++;
}

static tally_t tally_new(void)
{
    tally_t t = { 0, 0, 0, 0, -1, -1 };
    return t;
}

// 從 from 線性變到 to（mV，可以是小數斜率），共 n 筆、每筆間隔 dt，加 ±noise 的均勻雜訊
static tally_t ramp(double from, double to, int n, uint32_t dt, int noise)
{
    tally_t t = tally_new();
    for (int i = 0; i < n; i++) {
        double mv = (n > 1) ? from + (to - from) * i / (n - 1) : to;
        int v = (int)(mv + (mv >= 0 ? 0.5 : -0.5)) + (noise ? rnd_pm(noise) : 0);
        tally_add(&t, feed(v, false, dt));
    }
    return t;
}

/* ========================================================================== */
/*  回報的三種誤判（0.9.0 會判成充電中）                                          */
/* ========================================================================== */
static void t_report_dip(void)
{
    printf("回報 1：沒充電、每分鐘降 0.2 mV、每 10 秒一筆，中間一筆瞬間負載低 25 mV → 120 分鐘都不能是充電中\n");
    reset_at(1000);
    tally_t t = tally_new();
    for (int i = 0; i < 720; i++) {
        int mv = 3900 - (int)(0.2 * i / 6.0);
        if (i == 100) mv -= 25;
        tally_add(&t, feed(mv, false, 10 * SEC));
    }
    printf("    充電中 %d 筆、沒在充電 %d 筆、未知 %d 筆\n", t.yes, t.no, t.unk);
    CHECK(t.yes == 0);
    CHECK(cup_charge_get(&s_st) == CUP_CHARGE_NO);   // 4050 以下、10 分鐘沒升 → 沒在充電

    printf("    同上，每 10 分鐘就有一筆低 25 mV、一筆高 25 mV\n");
    reset_at(1000);
    t = tally_new();
    for (int i = 0; i < 720; i++) {
        int mv = 3900 - (int)(0.2 * i / 6.0);
        if (i % 60 == 17) mv -= 25;
        if (i % 60 == 43) mv += 25;
        tally_add(&t, feed(mv, false, 10 * SEC));
    }
    CHECK(t.yes == 0);
}

static void t_report_noise(void)
{
    printf("回報 2：同上加 ±10 mV 雜訊（各種亂數種子 × 120 分鐘，活動中 10 秒／休眠中 30 秒一筆）→ 都不能是充電中\n");
    int yes_total = 0, no_total = 0, n_total = 0;
    for (uint32_t seed = 1; seed <= 300; seed++) {
        s_rng = seed;
        reset_at(1000 + seed);
        uint32_t dt = (seed & 1) ? 10 * SEC : 30 * SEC;
        int n = (int)(120u * MIN / dt);
        double per = 0.2 * dt / MIN;
        tally_t t = ramp(3900, 3900 - per * (n - 1), n, dt, 10);
        yes_total += t.yes;
        no_total += t.no;
        n_total += t.n;
    }
    printf("    共 %d 筆：充電中 %d、沒在充電 %d\n", n_total, yes_total, no_total);
    CHECK(yes_total == 0);
    CHECK(no_total > n_total / 2);   // 大部分時間看得出沒在充電（不是一直未知）

    printf("    雜訊 ±20 mV（比註解寫的大一倍）也一樣\n");
    yes_total = 0;
    for (uint32_t seed = 1; seed <= 300; seed++) {
        s_rng = seed * 7919u;
        reset_at(1000);
        tally_t t = ramp(3800, 3800 - 0.2 * 120, 720, 10 * SEC, 20);
        yes_total += t.yes;
    }
    CHECK(yes_total == 0);
}

static void t_report_boot_high(void)
{
    printf("回報 3：4170 mV 開機、沒插線、每分鐘降 0.2 mV（±10 mV 雜訊）→ 240 分鐘都不能是充電中\n");
    for (uint32_t seed = 1; seed <= 50; seed++) {
        s_rng = seed;
        reset_at(1000);
        tally_t t = ramp(4170, 4170 - 0.2 * 240, 1440, 10 * SEC, 10);
        CHECK(t.yes == 0);
        if (seed == 1) {
            printf("    （種子 1）充電中 %d、沒在充電 %d、未知 %d（電壓高而且平平的 → 未知，不猜）\n", t.yes, t.no, t.unk);
        }
    }
    printf("    沒有雜訊、剛好 4170 不動 4 小時 → 未知（不是充電中）\n");
    reset_at(1000);
    tally_t t = ramp(4170, 4170, 1440, 10 * SEC, 0);
    CHECK(t.yes == 0);
    CHECK(cup_charge_get(&s_st) == CUP_CHARGE_UNKNOWN);
}

/* ========================================================================== */
/*  負載變化（活動 ↔ 休眠）不能當成充電                                         */
/* ========================================================================== */
// 沒插線、活動 ↔ 休眠交替：活動中電壓低 step mV；進休眠後跳回一部分，剩下的 relax mV 以時間常數 tau_min 慢慢回升
static int load_cycle_yes(uint32_t seed, int step, int relax, double tau_min, int noise)
{
    s_rng = seed;
    reset_at(1000);
    tally_t t = tally_new();
    double base = 3950;
    for (int cycle = 0; cycle < 8; cycle++) {
        s_doze = false;
        for (int i = 0; i < 30; i++) {   // 活動中 10 秒一筆，5 分鐘
            base -= 0.2 / 6;
            tally_add(&t, feed((int)(base - step) + rnd_pm(noise), false, 10 * SEC));
        }
        s_doze = true;
        for (int i = 0; i < 30; i++) {   // 休眠中 30 秒一筆，15 分鐘
            base -= 0.1;
            double min = (i + 1) * 0.5;
            double r = relax * (1.0 - __builtin_exp(-min / tau_min));
            tally_add(&t, feed((int)(base - relax + r) + rnd_pm(noise), false, 30 * SEC));
        }
    }
    return t.yes;
}

static void t_load_steps(void)
{
    printf("沒插線：活動 5 分鐘 ↔ 休眠 15 分鐘，進休眠後電壓跳回、再慢慢回升（各種大小與速度）→ 都不能是充電中\n");
    static const struct { int step, relax; double tau; } k[] = {
        { 25, 10, 2 }, { 25, 10, 5 }, { 30, 15, 3 }, { 40, 20, 4 }, { 40, 20, 8 }, { 20, 15, 10 },
        { 50, 30, 6 }, { 50, 30, 10 },
    };
    for (size_t j = 0; j < sizeof(k) / sizeof(k[0]); j++) {
        int yes = 0;
        for (uint32_t seed = 1; seed <= 100; seed++) {
            yes += load_cycle_yes(seed, k[j].step, k[j].relax, k[j].tau, 8);
        }
        printf("    負載跳 %d mV、回升 %d mV（時間常數 %.0f 分鐘）：充電中 %d 筆\n", k[j].step, k[j].relax, k[j].tau, yes);
        CHECK(yes == 0);
    }
}

/* ========================================================================== */
/*  真的在充電                                                                  */
/* ========================================================================== */
static void t_plug_in_and_unplug(void)
{
    printf("插上充電器：電壓跳 +35 mV、之後每分鐘升 3 mV → 充電中；拔掉（掉 40 mV）→ 沒在充電\n");
    s_rng = 42;
    reset_at(1000);
    ramp(3800, 3798, 72, 10 * SEC, 5);   // 12 分鐘沒插
    CHECK(cup_charge_get(&s_st) == CUP_CHARGE_NO);
    tally_t t = ramp(3835, 3835 + 3.0 * 40, 240, 10 * SEC, 5);   // 插上，40 分鐘
    printf("    插上後 %.1f 分鐘判成充電中\n", t.first_yes / 6.0);
    CHECK(t.first_yes >= 0 && t.first_yes <= 6 * 12);   // 12 分鐘內
    CHECK(t.yes == t.n - t.first_yes);                    // 之後一直是充電中，不會跳來跳去

    t = ramp(3915, 3913, 60, 10 * SEC, 5);   // 拔掉：從 3955 掉到 3915
    printf("    拔掉後 %.1f 分鐘判成沒在充電\n", (t.first_no + 1) / 6.0);
    CHECK(t.first_no >= 0 && t.first_no <= 3);   // 30 秒內
    CHECK(t.no == t.n - t.first_no);

    printf("實際的樣子：休眠中（30 秒一筆）→ 插線時拿起杯子醒來（活動 2 分鐘，10 秒一筆）→ 放著又休眠 → 拔掉\n");
    s_rng = 7;
    reset_at(1000);
    s_doze = true;
    ramp(3800, 3799, 30, 30 * SEC, 5);
    CHECK(cup_charge_get(&s_st) == CUP_CHARGE_NO);
    s_doze = false;                                        // 插線：杯子被拿起來
    tally_t a = ramp(3835, 3835 + 3.0 * 2, 12, 10 * SEC, 5);
    s_doze = true;                                         // 放著：休眠（插著線，電壓不會因為換模式跳）
    t = ramp(3841, 3841 + 3.0 * 40, 80, 30 * SEC, 5);
    printf("    插上後 %.1f 分鐘判成充電中\n", 2.0 + t.first_yes / 2.0);
    CHECK(a.yes == 0);
    CHECK(t.first_yes >= 0 && t.first_yes <= 2 * 18);   // 進休眠後 18 分鐘內
    CHECK(t.yes == t.n - t.first_yes);
    s_doze = false;                                        // 拔線：又拿起來
    t = ramp(3921, 3920, 20, 10 * SEC, 5);
    CHECK(t.yes <= 1);
    CHECK(t.first_no >= 0 && t.first_no <= 3);
    printf("    拔掉後 %.1f 分鐘判成沒在充電\n", (t.first_no + 1) / 6.0);

    printf("充電中拿起來看一下又放回去（換模式但插著線，電壓不跳）→ 一直是充電中\n");
    reset_at(1000);
    s_doze = true;
    ramp(3800, 3800, 20, 30 * SEC, 5);
    t = ramp(3835, 3835 + 3.0 * 15, 30, 30 * SEC, 5);
    CHECK(cup_charge_get(&s_st) == CUP_CHARGE_YES);
    int yes = 0, n = 0;
    double v = 3880;
    for (int k = 0; k < 6; k++) {
        s_doze = false;
        for (int i = 0; i < 12; i++, n++) { v += 0.5; yes += feed((int)v + rnd_pm(5), false, 10 * SEC) == CUP_CHARGE_YES; }
        s_doze = true;
        for (int i = 0; i < 16; i++, n++) { v += 1.5; yes += feed((int)v + rnd_pm(5), false, 30 * SEC) == CUP_CHARGE_YES; }
    }
    CHECK(yes == n);
}

static void t_boot_while_charging(void)
{
    printf("開機時就插著牆插（定電流，每分鐘升 2.5 mV）→ 資料滿 10 分鐘後判成充電中\n");
    s_rng = 3;
    reset_at(1000);
    tally_t t = ramp(3700, 3700 + 2.5 * 30, 180, 10 * SEC, 5);
    printf("    開機後 %.1f 分鐘判成充電中\n", t.first_yes / 6.0);
    CHECK(t.first_yes >= 6 * 10 && t.first_yes <= 6 * 13);
    CHECK(t.no == 0);
}

static void t_full_and_plugged(void)
{
    printf("一路充到 4.2 V 以後一直插著（電壓平平）→ 從充電中變成未知，不會變成沒在充電\n");
    s_rng = 11;
    reset_at(1000);
    ramp(4000, 4000, 72, 10 * SEC, 5);
    tally_t t = ramp(4035, 4195, 360, 10 * SEC, 5);   // 60 分鐘升 160 mV
    CHECK(t.first_yes >= 0);
    t = ramp(4198, 4198, 180, 10 * SEC, 5);           // 定電壓／充飽 30 分鐘
    CHECK(t.no == 0);
    CHECK(cup_charge_get(&s_st) == CUP_CHARGE_UNKNOWN);

    printf("充飽拔掉（之後 1 小時慢慢掉 25 mV）→ 不能是充電中\n");
    t = ramp(4190, 4165, 360, 10 * SEC, 5);
    CHECK(t.yes == 0);
}

/* ========================================================================== */
/*  USB 接電腦                                                                  */
/* ========================================================================== */
static void t_usb_host(void)
{
    printf("USB 接電腦 → 第一筆就充電中；拔掉 USB → 未知，電壓掉 → 沒在充電\n");
    s_rng = 5;
    reset_at(1000);
    CHECK(feed(3900, true, 0) == CUP_CHARGE_YES);
    for (int i = 0; i < 90; i++) {
        CHECK(feed(3900 + i / 2 + rnd_pm(5), true, 10 * SEC) == CUP_CHARGE_YES);
    }
    CHECK(feed(3905, false, 10 * SEC) == CUP_CHARGE_UNKNOWN);   // 掉 40 mV
    tally_t t = ramp(3905, 3904, 30, 10 * SEC, 5);
    CHECK(t.yes == 0);
    CHECK(t.first_no >= 0 && t.first_no <= 3);

    printf("USB 主機消失但還在充（改插牆插／電腦休眠，電壓照樣升）→ 未知 → 2 分鐘後充電中\n");
    reset_at(1000);
    for (int i = 0; i < 90; i++) {
        feed(3900 + i / 2 + rnd_pm(5), true, 10 * SEC);
    }
    t = ramp(3945, 3945 + 3.0 * 10, 60, 10 * SEC, 5);
    CHECK(t.no == 0);
    CHECK(t.first_yes >= 11 && t.first_yes <= 15);

    printf("USB 接電腦、電池充飽（4.2 V 不動）→ 充電中；拔掉 USB 後不能是充電中\n");
    reset_at(1000);
    for (int i = 0; i < 90; i++) {
        CHECK(feed(4200 + rnd_pm(5), true, 10 * SEC) == CUP_CHARGE_YES);
    }
    t = ramp(4185, 4180, 120, 10 * SEC, 5);
    CHECK(t.yes == 0);
}

/* ========================================================================== */
/*  邊界                                                                        */
/* ========================================================================== */
static void t_not_enough_data(void)
{
    printf("剛開機：不滿 10 分鐘 → 未知；滿了、3.8 V 平平的 → 沒在充電\n");
    s_rng = 9;
    reset_at(1000);
    tally_t t = ramp(3800, 3800, 48, 10 * SEC, 5);   // 8 分鐘
    CHECK(t.unk == t.n);
    t = ramp(3800, 3800, 12, 10 * SEC, 5);
    CHECK(cup_charge_get(&s_st) == CUP_CHARGE_NO);
}

static void t_no_battery(void)
{
    printf("沒接電池（< 2.5 V）→ 未知，USB 接電腦也一樣；接上電池後從頭判斷\n");
    reset_at(1000);
    ramp(3800, 3800, 70, 10 * SEC, 0);
    CHECK(cup_charge_get(&s_st) == CUP_CHARGE_NO);
    CHECK(feed(700, false, 10 * SEC) == CUP_CHARGE_UNKNOWN);
    CHECK(feed(900, true, 10 * SEC) == CUP_CHARGE_UNKNOWN);
    CHECK(feed(2499, false, 10 * SEC) == CUP_CHARGE_UNKNOWN);
    tally_t t = ramp(3800, 3800, 48, 10 * SEC, 0);   // 不會把 0.9 V → 3.8 V 當成上升
    CHECK(t.unk == t.n);

    printf("全部填 0 的結構 = 剛開始\n");
    cup_charge_t z = { 0 };
    CHECK(cup_charge_get(&z) == CUP_CHARGE_UNKNOWN);
    CHECK(cup_charge_update(&z, 3800, false, false, 5000) == CUP_CHARGE_UNKNOWN);
}

static void t_gaps_and_clock(void)
{
    printf("充電中然後 20 分鐘沒量：資料不夠 → 5 分鐘後改成未知（不會一直留著充電中）\n");
    s_rng = 13;
    reset_at(1000);
    ramp(3800, 3800, 72, 10 * SEC, 5);
    ramp(3835, 3835 + 3.0 * 20, 120, 10 * SEC, 5);
    CHECK(cup_charge_get(&s_st) == CUP_CHARGE_YES);
    CHECK(feed(3900, false, 20 * MIN) == CUP_CHARGE_UNKNOWN);

    printf("量得比預期密（每秒一筆、15 分鐘）：紀錄滿了也照樣涵蓋 10 分鐘，能判斷\n");
    reset_at(1000);
    ramp(3800, 3800, 900, SEC, 5);
    CHECK(s_st.n <= CUP_CHARGE_HIST_N);
    CHECK((uint32_t)(s_now - s_st.t_ms[0]) >= 9 * MIN);
    CHECK(cup_charge_get(&s_st) == CUP_CHARGE_NO);

    printf("時間倒退（時鐘重設）：紀錄清掉\n");
    reset_at(1000000);
    ramp(3800, 3800, 70, 10 * SEC, 0);
    s_now = 5000;
    feed(3900, false, 0);
    CHECK(s_st.n == 1);

    printf("毫秒計數 uint32 繞回：判斷照常\n");
    reset_at(0xFFFFFFFFu - 5u * MIN);
    tally_t t = ramp(3800, 3800, 70, 10 * SEC, 0);   // 跨過繞回點
    CHECK(s_now < 0x80000000u);
    CHECK(t.yes == 0);
    CHECK(cup_charge_get(&s_st) == CUP_CHARGE_NO);
    t = ramp(3835, 3835 + 3.0 * 30, 180, 10 * SEC, 0);
    CHECK(t.first_yes >= 0);
}

/* ========================================================================== */
/*  給 App 看的電量 %                                                           */
/* ========================================================================== */
static void t_batt_pct(void)
{
    cup_batt_pct_t b;
    uint32_t now = 1000;
    printf("電量 %%：實機（2026-12-09）插著 USB 3820～3828 mV，拔掉後在 3716～3772 mV 之間跳 → 插拔時電量不能跳\n");
    cup_batt_pct_init(&b);
    int p_usb = 0;
    for (int i = 0; i < 30; i++) {
        now += 10 * SEC;
        p_usb = cup_batt_pct_update(&b, 3820 + (i % 3) * 4, CUP_CHARGE_YES, now);
    }
    // 拔掉後實際記到的電壓（醒著、每 10 秒一筆）
    static const int k_unplugged[] = {
        3718, 3762, 3716, 3764, 3718, 3718, 3718, 3766, 3726, 3718, 3768, 3722, 3744, 3736, 3766, 3766,
        3766, 3768, 3766, 3712, 3766, 3754, 3756, 3790, 3806, 3806, 3812, 3770, 3786, 3722, 3786, 3786,
    };
    int lo = 100, hi = 0;
    static const cup_charge_state_t k_states[] = { CUP_CHARGE_UNKNOWN, CUP_CHARGE_NO };
    for (size_t i = 0; i < sizeof(k_unplugged) / sizeof(k_unplugged[0]); i++) {
        now += 10 * SEC;
        int p = cup_batt_pct_update(&b, k_unplugged[i], k_states[i > 3], now);
        if (p < lo) lo = p;
        if (p > hi) hi = p;
    }
    printf("    插著 %d%%；拔掉後 5 分鐘內 %d%%～%d%%（0.9.0 會在 36%%～47%% 之間跳）\n", p_usb, lo, hi);
    CHECK(p_usb - lo <= 3);
    CHECK(hi <= p_usb);    // 沒在充電不會往上升
    CHECK(hi - lo <= 3);

    printf("電量 %%：單筆偏低 50 mV 不影響；每分鐘最多變 1%%\n");
    cup_batt_pct_init(&b);
    now = 1000;
    for (int i = 0; i < 30; i++) {
        now += 10 * SEC;
        cup_batt_pct_update(&b, (i % 4 == 1) ? 3750 : 3800, CUP_CHARGE_NO, now);
    }
    CHECK(b.pct >= 48 && b.pct <= 50);
    uint8_t before = b.pct;
    for (int i = 0; i < 6; i++) {   // 突然掉到 3.6 V（20%），1 分鐘
        now += 10 * SEC;
        cup_batt_pct_update(&b, 3600, CUP_CHARGE_NO, now);
    }
    CHECK(before - b.pct <= 1);
    for (int i = 0; i < 6 * 40; i++) {   // 40 分鐘後追上
        now += 10 * SEC;
        cup_batt_pct_update(&b, 3600, CUP_CHARGE_NO, now);
    }
    CHECK(b.pct == 20);

    printf("電量 %%：接電腦充到 4.2 V → 會到 100%%；沒在充電時電壓回升不會讓電量變多\n");
    cup_batt_pct_init(&b);
    now = 1000;
    for (int i = 0; i < 6 * 120; i++) {
        now += 10 * SEC;
        int mv = 4000 + i / 3;
        if (mv > 4200) mv = 4200;
        cup_batt_pct_update(&b, mv, CUP_CHARGE_YES, now);
    }
    CHECK(b.pct == 100);
    cup_batt_pct_init(&b);
    now = 1000;
    for (int i = 0; i < 12; i++) { now += 10 * SEC; cup_batt_pct_update(&b, 3700, CUP_CHARGE_NO, now); }
    uint8_t p0 = b.pct;
    for (int i = 0; i < 60; i++) { now += 10 * SEC; cup_batt_pct_update(&b, 3760, CUP_CHARGE_UNKNOWN, now); }
    CHECK(b.pct == p0);

    printf("電量 %%：沒接電池 → 0xFF\n");
    CHECK(cup_batt_pct_update(&b, 900, CUP_CHARGE_NO, now) == 0xFF);
}

/* ========================================================================== */
/*  喝水進度（7～19 點、每 4 小時一段、段內按比例）                                  */
/* ========================================================================== */
#define TW (8 * 3600)
// 台灣時間 2026-12-09 的 h:m → Unix 秒（2026-12-09 00:00 UTC = 1796774400）
static uint32_t tw(int h, int m)
{
    return 1796774400u - TW + (uint32_t)(h * 3600 + m * 60);
}

static void t_hydro(void)
{
    cup_hydro_t h;
    int def;
    printf("喝水進度：每日 1800 ml → 11:00 要 600、15:00 要 1200、19:00 要 1800（07:00 歸零）\n");
    cup_hydro_init(&h);
    CHECK(!cup_hydro_in_day(tw(6, 59), TW));
    CHECK(cup_hydro_in_day(tw(7, 0), TW));
    CHECK(cup_hydro_in_day(tw(18, 59), TW));
    CHECK(!cup_hydro_in_day(tw(19, 0), TW));
    CHECK(cup_hydro_required(tw(10, 59), TW, 1800) == 0);
    CHECK(cup_hydro_required(tw(11, 0), TW, 1800) == 600);
    CHECK(cup_hydro_required(tw(15, 0), TW, 1800) == 1200);
    CHECK(cup_hydro_required(tw(19, 0), TW, 1800) == 1800);
    CHECK(cup_hydro_required(tw(6, 59) + 86400, TW, 1800) == 1800);

    printf("    11:00 以前不算落後；喝了 500 → 11:00 差 100 → 落後；再喝 100 → 解除\n");
    CHECK(!cup_hydro_behind(&h, tw(7, 30), TW, 1800, &def));
    cup_hydro_add_ml(&h, tw(8, 0), TW, 500);
    CHECK(!cup_hydro_behind(&h, tw(10, 59), TW, 1800, &def));
    CHECK(cup_hydro_behind(&h, tw(11, 0), TW, 1800, &def));
    CHECK(def == 100);
    cup_hydro_add_ml(&h, tw(11, 20), TW, 100);
    CHECK(!cup_hydro_behind(&h, tw(11, 21), TW, 1800, &def));
    printf("    15:00 要 1200：已喝 600 → 落後，直到喝到 1200\n");
    CHECK(!cup_hydro_behind(&h, tw(14, 59), TW, 1800, &def));
    CHECK(cup_hydro_behind(&h, tw(15, 0), TW, 1800, &def));
    CHECK(def == 600);
    cup_hydro_add_ml(&h, tw(16, 0), TW, 599);
    CHECK(cup_hydro_behind(&h, tw(16, 1), TW, 1800, &def));
    cup_hydro_add_ml(&h, tw(16, 2), TW, 1);
    CHECK(!cup_hydro_behind(&h, tw(16, 3), TW, 1800, &def));
    printf("    19:00～07:00 不亮黃燈（就算沒達標）\n");
    CHECK(!cup_hydro_behind(&h, tw(19, 0), TW, 1800, &def));
    CHECK(def == 600);   // 還差 600，但不提醒
    CHECK(!cup_hydro_behind(&h, tw(23, 0), TW, 1800, &def));
    CHECK(!cup_hydro_behind(&h, tw(6, 59) + 86400, TW, 1800, &def));
    printf("    隔天 07:00 歸零；11:00 以前不落後\n");
    CHECK(!cup_hydro_behind(&h, tw(7, 0) + 86400, TW, 1800, &def));
    CHECK(h.drunk_ml == 0);
    CHECK(cup_hydro_behind(&h, tw(11, 0) + 86400, TW, 1800, &def));
    CHECK(def == 600);
    printf("    深夜喝的（07:00 以前）算昨天，07:00 歸零\n");
    cup_hydro_add_ml(&h, tw(6, 0) + 2 * 86400, TW, 300);
    CHECK(h.drunk_ml == 300);
    CHECK(!cup_hydro_behind(&h, tw(7, 0) + 2 * 86400, TW, 1800, &def));
    CHECK(h.drunk_ml == 0);
    printf("    App 沒設定目標（0）→ 不提醒\n");
    CHECK(!cup_hydro_behind(&h, tw(12, 0) + 2 * 86400, TW, 0, &def));
}

static void t_goal(void)
{
    uint32_t v, cur = 0;
    uint8_t out[4];
    printf("喝水目標 …0006：每日目標 0 = 清除（0.9.2）\n");

    printf("    從沒寫過 → Read 00 00 00 00、不提醒\n");
    cup_goal_encode(cur, out);
    CHECK(out[0] == 0 && out[1] == 0 && out[2] == 0 && out[3] == 0);

    printf("    寫 2000/276 → 採用；Read D0 07 14 01\n");
    const uint8_t set[4] = { 0xD0, 0x07, 0x14, 0x01 };
    CHECK(cup_goal_decode(set, 4, &v) == CUP_GOAL_OK);
    CHECK(cup_goal_daily_ml(v) == 2000 && cup_goal_cup_ml(v) == 276);
    cur = v;
    cup_goal_encode(cur, out);
    CHECK(memcmp(out, set, 4) == 0);

    printf("    落後中（11:00 已喝 0）→ 寫 0/276 → 採用並清除，不再落後；Read 00 00 14 01\n");
    cup_hydro_t h;
    int def;
    cup_hydro_init(&h);
    CHECK(cup_hydro_behind(&h, tw(11, 0), TW, cup_goal_daily_ml(cur), &def));
    const uint8_t clr[4] = { 0x00, 0x00, 0x14, 0x01 };
    CHECK(cup_goal_decode(clr, 4, &v) == CUP_GOAL_OK);
    CHECK(v != cur);   // 值變了 → 寫 flash 一次
    cur = v;
    CHECK(cup_goal_daily_ml(cur) == 0 && cup_goal_cup_ml(cur) == 276);
    CHECK(cur != 0);   // 和「從沒寫過」分得出來
    CHECK(!cup_hydro_behind(&h, tw(11, 0), TW, cup_goal_daily_ml(cur), &def));
    CHECK(!cup_hydro_behind(&h, tw(15, 0), TW, cup_goal_daily_ml(cur), &def));
    CHECK(!cup_hydro_behind(&h, tw(18, 59), TW, cup_goal_daily_ml(cur), &def));
    cup_goal_encode(cur, out);
    CHECK(memcmp(out, clr, 4) == 0);

    printf("    再寫一次 0/276 → 值相同（不重寫 flash）\n");
    CHECK(cup_goal_decode(clr, 4, &v) == CUP_GOAL_OK);
    CHECK(v == cur);

    printf("    拒絕（不採用、舊值不變）：目標 0 + 容量 49／3001／0、目標 1／99／10001、長度不是 4\n");
    static const uint16_t bad[][2] = {
        { 0, 49 }, { 0, 3001 }, { 0, 0 }, { 1, 276 }, { 99, 276 }, { 10001, 276 }, { 0xFFFF, 276 },
        { 2000, 49 }, { 2000, 3001 },
    };
    for (size_t i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
        uint8_t b[4] = { (uint8_t)bad[i][0], (uint8_t)(bad[i][0] >> 8), (uint8_t)bad[i][1], (uint8_t)(bad[i][1] >> 8) };
        v = 0x12345678;
        CHECK(cup_goal_decode(b, 4, &v) == CUP_GOAL_BAD_VALUE);
        CHECK(v == 0x12345678);
    }
    CHECK(cup_goal_decode(clr, 3, &v) == CUP_GOAL_BAD_LEN);
    CHECK(cup_goal_decode(clr, 5, &v) == CUP_GOAL_BAD_LEN);
    CHECK(cup_goal_decode(NULL, 4, &v) == CUP_GOAL_BAD_LEN);

    printf("    邊界：目標 100／10000、容量 50／3000 都接受\n");
    const uint8_t lo[4] = { 100, 0, 50, 0 };
    const uint8_t hi[4] = { 0x10, 0x27, 0xB8, 0x0B };
    CHECK(cup_goal_decode(lo, 4, &v) == CUP_GOAL_OK && v == (100u | (50u << 16)));
    CHECK(cup_goal_decode(hi, 4, &v) == CUP_GOAL_OK && v == (10000u | (3000u << 16)));
}

static void t_flags(void)
{
    printf("旗標：未知 → 0、沒在充電 → 0x02、充電中 → 0x03\n");
    CHECK(cup_charge_flags(CUP_CHARGE_UNKNOWN) == 0x00);
    CHECK(cup_charge_flags(CUP_CHARGE_NO) == 0x02);
    CHECK(cup_charge_flags(CUP_CHARGE_YES) == 0x03);
}

int main(void)
{
    t_report_dip();
    t_report_noise();
    t_report_boot_high();
    t_load_steps();
    t_plug_in_and_unplug();
    t_boot_while_charging();
    t_full_and_plugged();
    t_usb_host();
    t_not_enough_data();
    t_no_battery();
    t_gaps_and_clock();
    t_batt_pct();
    t_hydro();
    t_goal();
    t_flags();
    if (s_fail) {
        printf("\n%d 項失敗（共 %d 項檢查）\n", s_fail, s_checks);
        return 1;
    }
    printf("\n全部通過（%d 項檢查）\n", s_checks);
    return 0;
}
