/*
 * cup_state.c 充電狀態推測（cup_charge_update）的情境測試（在電腦上跑：sh test/host/run.sh）
 *
 * 模擬 main.c 量電池電壓的節奏：活動中每 10 秒、休眠中每 60 秒一筆，電壓是 32 次平均（雜訊約 ±5～10 mV）。
 * 門檻要和 cup_state.c 的預設值一致：窗 2 分鐘、上升／下降 15 mV、連續 2 筆才改、充飽 4150 mV、
 * 「開機時電壓高所以算充電中」掉到 4080 mV 以下改成沒在充電。
 */
#include <stdio.h>

#include "cup_state.h"

#define SEC 1000u
#define MIN (60u * SEC)

static cup_charge_t s_st;
static uint32_t s_now;
static int s_fail;
static int s_checks;

#define CHECK(cond) do { \
    s_checks++; \
    if (!(cond)) { printf("    失敗：%s（第 %d 行）\n", #cond, __LINE__); s_fail++; } \
} while (0)

// 固定的「雜訊」：±5 mV 以內，最高和最低差 10（< 15 門檻）
static const int k_noise[] = { 0, 5, -4, 3, -5, 4, -2, 5, -5, 1, -3, 2 };
static int s_noise_i;

static void reset_at(uint32_t t0)
{
    cup_charge_init(&s_st);
    s_now = t0;
    s_noise_i = 0;
}

// 一筆：先等 dt，再量到 mv
static cup_charge_state_t feed(int mv, bool usb, uint32_t dt)
{
    s_now += dt;
    return cup_charge_update(&s_st, mv, usb, s_now);
}

static int noisy(int mv)
{
    int n = k_noise[s_noise_i % (int)(sizeof(k_noise) / sizeof(k_noise[0]))];
    s_noise_i++;
    return mv + n;
}

// 從 from 線性變到 to，共 n 筆、每筆間隔 dt（加雜訊），回傳最後的判斷；
// all_eq 不是 NULL 時：檢查每一筆的判斷都等於 *all_eq
static cup_charge_state_t ramp(int from, int to, int n, uint32_t dt, bool noise, const cup_charge_state_t *all_eq)
{
    cup_charge_state_t s = CUP_CHARGE_UNKNOWN;
    bool ok = true;
    for (int i = 0; i < n; i++) {
        int mv = (n > 1) ? from + (to - from) * i / (n - 1) : to;
        s = feed(noise ? noisy(mv) : mv, false, dt);
        if (all_eq && s != *all_eq) ok = false;
    }
    if (all_eq) CHECK(ok);
    return s;
}

static const cup_charge_state_t K_YES = CUP_CHARGE_YES;
static const cup_charge_state_t K_NO = CUP_CHARGE_NO;
static const cup_charge_state_t K_UNK = CUP_CHARGE_UNKNOWN;

static void t_not_enough_data(void)
{
    printf("剛開機：紀錄不滿 2 分鐘 → 未知；滿 2 分鐘電壓平平（3.8 V，含雜訊）→ 沒在充電\n");
    reset_at(1000);
    CHECK(feed(3800, false, 0) == CUP_CHARGE_UNKNOWN);
    ramp(3800, 3800, 11, 10 * SEC, true, &K_UNK);   // 到 110 秒還是未知
    CHECK(cup_charge_get(&s_st) == CUP_CHARGE_UNKNOWN);
    CHECK(feed(3800, false, 10 * SEC) == CUP_CHARGE_NO);   // 滿 120 秒
    ramp(3800, 3795, 60, 10 * SEC, true, &K_NO);           // 放電中 10 分鐘，一直是沒在充電
}

static void t_plug_in_and_unplug(void)
{
    printf("插上充電器：電壓跳 +35 mV 再慢慢上升 → 連續 2 筆後充電中\n");
    reset_at(1000);
    ramp(3800, 3800, 18, 10 * SEC, true, NULL);   // 前 2 分鐘未知，不檢查每筆
    CHECK(cup_charge_get(&s_st) == CUP_CHARGE_NO);
    CHECK(feed(3835, false, 10 * SEC) == CUP_CHARGE_NO);    // 第 1 筆上升：還不改
    CHECK(feed(3836, false, 10 * SEC) == CUP_CHARGE_YES);   // 第 2 筆：充電中
    ramp(3837, 3900, 120, 10 * SEC, true, &K_YES);           // 20 分鐘慢慢上升（定電流），一直是充電中

    printf("充電中拔掉：電壓掉 40 mV → 沒在充電，之後放著不動一直是沒在充電\n");
    CHECK(feed(3860, false, 10 * SEC) == CUP_CHARGE_YES);   // 第 1 筆下降
    CHECK(feed(3858, false, 10 * SEC) == CUP_CHARGE_NO);
    ramp(3858, 3850, 90, 10 * SEC, true, &K_NO);
}

static void t_steady_rise(void)
{
    printf("剛開機就在上升（每 10 秒 +2 mV），還不滿 2 分鐘就看出充電中\n");
    reset_at(1000);
    cup_charge_state_t s = CUP_CHARGE_UNKNOWN;
    int i = 0;
    for (; i < 12 && s != CUP_CHARGE_YES; i++) {
        s = feed(3900 + 2 * i, false, 10 * SEC);
    }
    CHECK(s == CUP_CHARGE_YES);
    CHECK(i <= 10);   // 第 9 筆（+16 mV）開始上升，第 10 筆確認
}

static void t_full_and_plugged(void)
{
    printf("充到 4.2 V 以後一直插著：電壓平平（雜訊 ±5 mV）30 分鐘 → 一直是充電中\n");
    reset_at(1000);
    ramp(4100, 4100, 13, 10 * SEC, false, NULL);   // 4.1 V 放著 → 沒在充電（還不到 4150）
    CHECK(cup_charge_get(&s_st) == CUP_CHARGE_NO);
    CHECK(feed(4140, false, 10 * SEC) == CUP_CHARGE_NO);
    CHECK(feed(4142, false, 10 * SEC) == CUP_CHARGE_YES);
    ramp(4142, 4195, 60, 10 * SEC, true, &K_YES);    // 定電壓階段
    ramp(4195, 4195, 180, 10 * SEC, true, &K_YES);   // 充飽了還插著

    printf("充飽拔掉：1 分鐘內掉 30 mV → 沒在充電，之後停在 4.16 V（≥ 4150）也一直是沒在充電\n");
    feed(4180, false, 10 * SEC);
    feed(4172, false, 10 * SEC);
    CHECK(feed(4166, false, 10 * SEC) == CUP_CHARGE_NO);
    ramp(4165, 4160, 360, 10 * SEC, true, &K_NO);   // 1 小時
}

static void t_boot_near_full(void)
{
    printf("開機時就在 4.19 V 不動 → 當成充飽了還插著（充電中）；之後一直慢慢掉到 4080 以下 → 沒在充電\n");
    reset_at(1000);
    ramp(4190, 4190, 13, 10 * SEC, true, NULL);
    CHECK(cup_charge_get(&s_st) == CUP_CHARGE_YES);
    // 其實沒插：每分鐘掉 1 mV 左右，2 分鐘內看不到下降
    cup_charge_state_t s = ramp(4190, 4081, 110, MIN, false, &K_YES);
    CHECK(s == CUP_CHARGE_YES);
    CHECK(feed(4079, false, MIN) == CUP_CHARGE_NO);
    ramp(4079, 4075, 10, MIN, false, &K_NO);

    printf("開機時 4.19 V、後來看過上升（真的在充電）：掉到 4080 以下也不改，要看到下降\n");
    reset_at(1000);
    ramp(4190, 4190, 13, 10 * SEC, false, NULL);
    feed(4060, false, 10 * SEC);   // 下降（例如負載變重）
    CHECK(feed(4060, false, 10 * SEC) == CUP_CHARGE_NO);
    ramp(4060, 4060, 13, 10 * SEC, false, NULL);
    feed(4090, false, 10 * SEC);
    CHECK(feed(4090, false, 10 * SEC) == CUP_CHARGE_YES);
    ramp(4090, 4070, 120, MIN, false, &K_YES);   // 慢慢掉（沒有一次掉 15 mV）→ 還是充電中

    printf("開機時 4.10 V 不動 → 沒在充電\n");
    reset_at(1000);
    ramp(4100, 4100, 13, 10 * SEC, true, NULL);
    CHECK(cup_charge_get(&s_st) == CUP_CHARGE_NO);
}

static void t_no_battery(void)
{
    printf("沒接電池（< 2.5 V）→ 未知，USB 接電腦也一樣；接上電池後從頭判斷\n");
    reset_at(1000);
    ramp(3800, 3800, 20, 10 * SEC, false, NULL);
    CHECK(cup_charge_get(&s_st) == CUP_CHARGE_NO);
    CHECK(feed(700, false, 10 * SEC) == CUP_CHARGE_UNKNOWN);
    CHECK(cup_charge_get(&s_st) == CUP_CHARGE_UNKNOWN);
    CHECK(feed(900, true, 10 * SEC) == CUP_CHARGE_UNKNOWN);
    CHECK(feed(2499, false, 10 * SEC) == CUP_CHARGE_UNKNOWN);
    // 接上電池：之前的紀錄清掉了，不會把 0.9 V → 3.8 V 當成上升
    CHECK(feed(3800, false, 10 * SEC) == CUP_CHARGE_UNKNOWN);
    ramp(3800, 3800, 11, 10 * SEC, true, &K_UNK);
    CHECK(feed(3800, false, 10 * SEC) == CUP_CHARGE_NO);

    printf("全部填 0 的結構 = 剛開始\n");
    cup_charge_t z = { 0 };
    CHECK(cup_charge_get(&z) == CUP_CHARGE_UNKNOWN);
    CHECK(cup_charge_update(&z, 3800, false, 5000) == CUP_CHARGE_UNKNOWN);
}

static void t_usb_host(void)
{
    printf("USB 接電腦 → 第一筆就充電中；拔掉 USB（電壓掉）→ 沒在充電\n");
    reset_at(1000);
    CHECK(feed(3900, true, 0) == CUP_CHARGE_YES);
    for (int i = 0; i < 30; i++) {
        CHECK(feed(noisy(3910), true, 10 * SEC) == CUP_CHARGE_YES);
    }
    CHECK(feed(3870, false, 10 * SEC) == CUP_CHARGE_YES);   // 拔掉：第 1 筆下降
    CHECK(feed(3868, false, 10 * SEC) == CUP_CHARGE_NO);
    ramp(3868, 3866, 30, 10 * SEC, true, &K_NO);

    printf("USB 主機消失但電壓沒掉（改插牆插／電腦休眠還有 5 V）→ 回到看電壓，維持充電中；之後拔掉 → 沒在充電\n");
    reset_at(1000);
    for (int i = 0; i < 20; i++) {
        feed(noisy(4000 + i), true, 10 * SEC);
    }
    ramp(4020, 4030, 60, 10 * SEC, true, &K_YES);
    feed(3990, false, 10 * SEC);
    CHECK(feed(3988, false, 10 * SEC) == CUP_CHARGE_NO);

    printf("USB 接電腦、電池充飽（4.2 V 不動）→ 充電中；拔掉 USB 後回到看電壓\n");
    reset_at(1000);
    for (int i = 0; i < 20; i++) {
        CHECK(feed(noisy(4200), true, 10 * SEC) == CUP_CHARGE_YES);
    }
    feed(4175, false, 10 * SEC);
    CHECK(feed(4170, false, 10 * SEC) == CUP_CHARGE_NO);
    ramp(4170, 4165, 30, 10 * SEC, true, &K_NO);
}

static void t_noise_spike(void)
{
    printf("單筆跳動 ±20 mV 不會改判斷（要連續 2 筆）\n");
    reset_at(1000);
    ramp(3800, 3800, 20, 10 * SEC, false, NULL);
    CHECK(cup_charge_get(&s_st) == CUP_CHARGE_NO);
    CHECK(feed(3820, false, 10 * SEC) == CUP_CHARGE_NO);
    CHECK(feed(3800, false, 10 * SEC) == CUP_CHARGE_NO);
    ramp(3800, 3800, 13, 10 * SEC, false, &K_NO);
    // 充電中時往下跳一筆
    feed(3840, false, 10 * SEC);
    CHECK(feed(3841, false, 10 * SEC) == CUP_CHARGE_YES);
    ramp(3842, 3845, 13, 10 * SEC, false, &K_YES);
    CHECK(feed(3825, false, 10 * SEC) == CUP_CHARGE_YES);
    CHECK(feed(3846, false, 10 * SEC) == CUP_CHARGE_YES);
    ramp(3846, 3848, 13, 10 * SEC, false, &K_YES);
}

static void t_irregular(void)
{
    printf("休眠中 60 秒一筆：第 3 筆（滿 2 分鐘）才判斷；插上後 2 筆（2 分鐘）看出充電中\n");
    reset_at(1000);
    CHECK(feed(3800, false, 0) == CUP_CHARGE_UNKNOWN);
    CHECK(feed(3803, false, MIN) == CUP_CHARGE_UNKNOWN);
    CHECK(feed(3798, false, MIN) == CUP_CHARGE_NO);
    ramp(3800, 3800, 10, MIN, true, &K_NO);
    CHECK(feed(3835, false, MIN) == CUP_CHARGE_NO);
    CHECK(feed(3837, false, MIN) == CUP_CHARGE_YES);
    ramp(3838, 3850, 10, MIN, true, &K_YES);

    printf("活動中 10 秒、休眠中 60 秒交錯：判斷穩定\n");
    for (int k = 0; k < 5; k++) {
        ramp(3851, 3852, 6, 10 * SEC, true, &K_YES);
        ramp(3852, 3853, 5, MIN, true, &K_YES);
    }
    feed(3815, false, 10 * SEC);
    CHECK(feed(3812, false, MIN) == CUP_CHARGE_NO);
    for (int k = 0; k < 5; k++) {
        ramp(3812, 3811, 6, 10 * SEC, true, &K_NO);
        ramp(3811, 3810, 5, MIN, true, &K_NO);
    }

    printf("中間 20 分鐘沒量：跳動照樣和隔很久以前的那筆比得出來\n");
    reset_at(1000);
    ramp(3800, 3800, 15, 10 * SEC, false, NULL);
    CHECK(cup_charge_get(&s_st) == CUP_CHARGE_NO);
    CHECK(feed(3840, false, 20 * MIN) == CUP_CHARGE_NO);   // 這段時間插上了
    CHECK(feed(3841, false, 10 * SEC) == CUP_CHARGE_YES);
    CHECK(feed(3800, false, 30 * MIN) == CUP_CHARGE_YES);  // 這段時間拔掉了
    CHECK(feed(3799, false, 10 * SEC) == CUP_CHARGE_NO);

    printf("剛開機隔很久才有第 2 筆：一個窗以上都沒有升降 → 直接判斷\n");
    reset_at(1000);
    CHECK(feed(3800, false, 0) == CUP_CHARGE_UNKNOWN);
    CHECK(feed(3802, false, 10 * MIN) == CUP_CHARGE_NO);

    printf("量得比預期密（每秒一筆、5 分鐘）：紀錄滿了也照樣涵蓋 2 分鐘，能判斷、看得出跳動\n");
    reset_at(1000);
    CHECK(feed(3800, false, 0) == CUP_CHARGE_UNKNOWN);
    ramp(3800, 3800, 118, SEC, true, &K_UNK);
    ramp(3800, 3800, 200, SEC, true, NULL);
    CHECK(cup_charge_get(&s_st) == CUP_CHARGE_NO);
    CHECK(s_st.n <= CUP_CHARGE_HIST_N);
    CHECK((uint32_t)(s_now - s_st.t_ms[0]) >= 120 * SEC);
    feed(3840, false, SEC);
    CHECK(feed(3840, false, SEC) == CUP_CHARGE_YES);

    printf("時間倒退（時鐘重設）：紀錄清掉、判斷保留\n");
    reset_at(1000000);
    ramp(3800, 3800, 15, 10 * SEC, false, NULL);
    CHECK(cup_charge_get(&s_st) == CUP_CHARGE_NO);
    s_now = 5000;
    CHECK(feed(3900, false, 0) == CUP_CHARGE_NO);   // 不會拿倒退前的 3.8 V 來比
    CHECK(s_st.n == 1);
}

static void t_wraparound(void)
{
    printf("毫秒計數 uint32 繞回：判斷照常\n");
    reset_at(0xFFFFFFFFu - 60u * SEC);
    CHECK(feed(3800, false, 0) == CUP_CHARGE_UNKNOWN);
    ramp(3800, 3800, 11, 10 * SEC, true, &K_UNK);   // 跨過繞回點
    CHECK(s_now < 0x80000000u);
    CHECK(feed(3800, false, 10 * SEC) == CUP_CHARGE_NO);

    reset_at(0xFFFFFFFFu - 200u * SEC);
    ramp(3800, 3800, 20, 10 * SEC, true, NULL);   // 到繞回前 10 秒
    CHECK(cup_charge_get(&s_st) == CUP_CHARGE_NO);
    CHECK(feed(3840, false, 10 * SEC) == CUP_CHARGE_NO);    // 繞回前
    CHECK(feed(3841, false, 10 * SEC) == CUP_CHARGE_YES);   // 繞回後
    ramp(3841, 3850, 30, 10 * SEC, true, &K_YES);
    feed(3810, false, 10 * SEC);
    CHECK(feed(3808, false, 10 * SEC) == CUP_CHARGE_NO);
}

static void t_flags(void)
{
    printf("旗標：未知 → 0、沒在充電 → 0x02、充電中 → 0x03\n");
    CHECK(cup_charge_flags(CUP_CHARGE_UNKNOWN) == 0x00);
    CHECK(cup_charge_flags(CUP_CHARGE_NO) == CUP_STATUS_FLAG_CHARGING_KNOWN);
    CHECK(cup_charge_flags(CUP_CHARGE_YES) == (CUP_STATUS_FLAG_CHARGING | CUP_STATUS_FLAG_CHARGING_KNOWN));
    CHECK(cup_charge_flags(CUP_CHARGE_NO) == 0x02 && cup_charge_flags(CUP_CHARGE_YES) == 0x03);
}

int main(void)
{
    t_not_enough_data();
    t_plug_in_and_unplug();
    t_steady_rise();
    t_full_and_plugged();
    t_boot_near_full();
    t_no_battery();
    t_usb_host();
    t_noise_spike();
    t_irregular();
    t_wraparound();
    t_flags();
    if (s_fail) {
        printf("\n%d 項失敗（共 %d 項檢查）\n", s_fail, s_checks);
        return 1;
    }
    printf("\n全部通過（%d 項檢查）\n", s_checks);
    return 0;
}
