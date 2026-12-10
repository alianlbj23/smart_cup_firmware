/*
 * 姿態零點自動學習（0.9.4）的單元測試：在電腦上跑（sh test/host/run.sh）
 *
 * 模擬 IMU：杯子的「真正直立」對應到某個 IMU 原始角度（IMU 裝歪的角度 mount），
 * 杯子實際傾斜 = 原始角度 − mount。量的是：學完之後，杯子真的直立放著時 tilt_deg 接近 0。
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "cup_state.h"

static int s_fail, s_checks;
#define CHECK(c) do { s_checks++; if (!(c)) { s_fail++; printf("  ✗ %s:%d  %s\n", __FILE__, __LINE__, #c); } } while (0)

#define D2R (3.14159265f / 180.0f)

static uint32_t s_now;
static unsigned s_seed = 1;

static float noise(float amp)
{
    s_seed = s_seed * 1103515245u + 12345u;
    return amp * (((float)((s_seed >> 8) & 0xFFFF) / 65535.0f) * 2.0f - 1.0f);
}

// 原始角度（IMU 自己的 pitch／roll）→ 加速度
static void accel_of(float pitch, float roll, float a[3])
{
    a[0] = -sinf(pitch * D2R);
    a[1] = cosf(pitch * D2R) * sinf(roll * D2R);
    a[2] = cosf(pitch * D2R) * cosf(roll * D2R);
}

// 靜靜放著 secs 秒（100 ms 一筆），原始角度 (p, r)，加速度雜訊 ±acc_n g、陀螺儀偏移 gb
static cup_motion_t rest(float p, float r, float secs, float acc_n, const float gb[3])
{
    cup_motion_t m;
    float a[3];
    accel_of(p, r, a);
    int n = (int)(secs * 10.0f);
    for (int i = 0; i < n; i++) {
        s_now += 100;
        cup_motion_update(a[0] + noise(acc_n), a[1] + noise(acc_n), a[2] + noise(acc_n),
                          (gb ? gb[0] : 0) + noise(0.3f), (gb ? gb[1] : 0) + noise(0.3f), (gb ? gb[2] : 0) + noise(0.3f),
                          s_now, &m);
    }
    return m;
}

// 拿起來晃一下
static void shake(void)
{
    cup_motion_t m;
    for (int i = 0; i < 20; i++) {
        s_now += 100;
        cup_motion_update(0.3f, 0.2f, 1.2f, 80.0f, -40.0f, 20.0f, s_now, &m);
    }
}

// 真正直立（原始角度 = mount）時 tilt_deg 是多少
static float upright_tilt(float mp, float mr)
{
    return rest(mp, mr, 1.0f, 0.0f, NULL).tilt_deg;
}

static void fresh(void)
{
    cup_zero_t z = { 0 };
    cup_motion_load_zero(&z);
    shake();
}

static void t_boot_in_hand(void)
{
    printf("開機時拿在手上、斜 6°（零點記歪）→ 放桌上一次就學回來\n");
    const float mp = 3.0f, mr = -2.0f;   // IMU 裝歪 3°／−2°
    fresh();
    float a[3];
    accel_of(mp + 6.0f, mr, a);          // 開機那一刻杯子在手上，往前斜 6°（原始 9°，開機規則收）
    CHECK(cup_motion_set_zero(a[0], a[1], a[2], 0, 0, 0));
    float before = upright_tilt(mp, mr);
    printf("    學之前：真的直立時傾角 %.1f°\n", before);
    CHECK(before > 5.0f);
    shake();
    rest(mp, mr, 35.0f, 0.004f, NULL);
    float dev;
    cup_zero_learn_t r = cup_motion_learn_zero(&dev);
    CHECK(r == CUP_ZERO_LEARNED);
    float after = upright_tilt(mp, mr);
    printf("    學之後：%.2f°（學到 %s）\n", after, cup_zero_learn_name(r));
    CHECK(after < 0.5f);
    cup_zero_t z;
    cup_motion_get_zero(&z);
    CHECK(z.learn_n == 1);
}

static void t_boot_shaking(void)
{
    printf("開機時在晃（沒記零點）→ 放桌上學到\n");
    const float mp = -4.0f, mr = 5.0f;
    fresh();
    CHECK(!cup_motion_set_zero(0.3f, 0.2f, 1.2f, 80.0f, 0, 0));
    CHECK(!cup_motion_has_zero());
    CHECK(upright_tilt(mp, mr) > 5.0f);
    shake();
    rest(mp, mr, 40.0f, 0.004f, NULL);
    CHECK(cup_motion_learn_zero(NULL) == CUP_ZERO_LEARNED);
    CHECK(cup_motion_has_zero());
    CHECK(upright_tilt(mp, mr) < 0.5f);
}

static void t_occasional_lean(void)
{
    printf("學過很多次後：偶爾斜靠 6° 只偏一點、之後正常放幾次就回來；斜 15° 不學\n");
    const float mp = 2.0f, mr = 1.0f;
    fresh();
    for (int i = 0; i < 10; i++) {
        shake();
        rest(mp, mr, 31.0f, 0.004f, NULL);
        CHECK(cup_motion_learn_zero(NULL) == CUP_ZERO_LEARNED);
    }
    CHECK(upright_tilt(mp, mr) < 0.3f);
    shake();
    rest(mp + 6.0f, mr, 31.0f, 0.004f, NULL);   // 斜靠著東西 6°（在 8° 內，會學）
    CHECK(cup_motion_learn_zero(NULL) == CUP_ZERO_LEARNED);
    float lean = upright_tilt(mp, mr);
    printf("    斜靠 6° 一次：直立時傾角 %.2f°（約 6 × 20%%）\n", lean);
    CHECK(lean > 0.9f && lean < 1.5f);
    for (int i = 0; i < 6; i++) {
        shake();
        rest(mp, mr, 31.0f, 0.004f, NULL);
        CHECK(cup_motion_learn_zero(NULL) == CUP_ZERO_LEARNED);
    }
    float back = upright_tilt(mp, mr);
    printf("    再正常放 6 次：%.2f°\n", back);
    CHECK(back < 0.4f);

    cup_zero_t z0, z1;
    cup_motion_get_zero(&z0);
    shake();
    rest(mp + 15.0f, mr, 31.0f, 0.004f, NULL);
    float dev;
    CHECK(cup_motion_learn_zero(&dev) == CUP_ZERO_SKIP_TILTED);
    CHECK(dev > 14.0f);
    cup_motion_get_zero(&z1);
    CHECK(z0.pitch0 == z1.pitch0 && z0.roll0 == z1.roll0 && z0.learn_n == z1.learn_n);

    printf("    倒下（90°）不學\n");
    shake();
    rest(90.0f, 0.0f, 31.0f, 0.004f, NULL);
    CHECK(cup_motion_learn_zero(NULL) == CUP_ZERO_SKIP_TILTED);
}

static void t_skips(void)
{
    printf("不學：靜止不到 10 秒、中間動過、讀值不穩、第一次就斜 > 10°\n");
    const float mp = 1.0f, mr = 1.0f;
    fresh();
    rest(mp, mr, 5.0f, 0.004f, NULL);
    CHECK(cup_motion_learn_zero(NULL) == CUP_ZERO_SKIP_SHORT);

    fresh();
    rest(mp, mr, 20.0f, 0.004f, NULL);
    shake();
    rest(mp, mr, 8.0f, 0.004f, NULL);
    CHECK(cup_motion_still_samples() == 80);
    CHECK(cup_motion_learn_zero(NULL) == CUP_ZERO_SKIP_SHORT);

    fresh();
    rest(mp, mr, 30.0f, 0.04f, NULL);   // 桌子在震：每軸 ±0.04 g（還沒大到算「在動」）
    CHECK(cup_motion_learn_zero(NULL) == CUP_ZERO_SKIP_UNSTEADY);

    fresh();
    rest(14.0f, 0.0f, 30.0f, 0.004f, NULL);   // 還沒學過：原始傾斜 14° > 10°
    CHECK(cup_motion_learn_zero(NULL) == CUP_ZERO_SKIP_TILTED);
    CHECK(!cup_motion_has_zero());
}

static void t_gyro_bias(void)
{
    printf("陀螺儀偏移也一起學\n");
    const float gb[3] = { 1.5f, -0.8f, 0.3f };
    fresh();
    rest(0.0f, 0.0f, 30.0f, 0.004f, gb);
    CHECK(cup_motion_learn_zero(NULL) == CUP_ZERO_LEARNED);
    cup_zero_t z;
    cup_motion_get_zero(&z);
    CHECK(fabsf(z.gx0 - 1.5f) < 0.1f && fabsf(z.gy0 + 0.8f) < 0.1f && fabsf(z.gz0 - 0.3f) < 0.1f);
}

static void t_force(void)
{
    printf("ZERO 指令：靜止 1 秒以上就直接採用（斜 12° 也收）；在動時拒絕\n");
    fresh();
    rest(12.0f, 5.0f, 0.5f, 0.004f, NULL);
    CHECK(!cup_motion_force_zero());
    rest(12.0f, 5.0f, 1.5f, 0.004f, NULL);
    CHECK(cup_motion_force_zero());
    CHECK(upright_tilt(12.0f, 5.0f) < 0.3f);
    cup_zero_t z;
    cup_motion_get_zero(&z);
    CHECK(z.learn_n == CUP_ZL_FORCE_TRUST);
    printf("    之後自動學只會慢慢調（20%%）\n");
    shake();
    rest(15.0f, 5.0f, 31.0f, 0.004f, NULL);
    CHECK(cup_motion_learn_zero(NULL) == CUP_ZERO_LEARNED);
    float t = upright_tilt(12.0f, 5.0f);
    CHECK(t > 0.4f && t < 0.8f);
}

static void t_persist(void)
{
    printf("存 flash → 重開機讀回來：結果一樣；learn_n = 0 的不算\n");
    const float mp = -3.0f, mr = 4.0f;
    fresh();
    rest(mp, mr, 30.0f, 0.004f, NULL);
    CHECK(cup_motion_learn_zero(NULL) == CUP_ZERO_LEARNED);
    cup_zero_t saved;
    cup_motion_get_zero(&saved);

    cup_zero_t empty = { 0 };
    cup_motion_load_zero(&empty);   // 模擬重開機
    CHECK(!cup_motion_has_zero());
    CHECK(upright_tilt(mp, mr) > 4.0f);
    cup_motion_load_zero(&saved);
    CHECK(cup_motion_has_zero());
    CHECK(upright_tilt(mp, mr) < 0.5f);
    CHECK(cup_motion_still_samples() == 10);   // upright_tilt 量了 1 秒
}

int main(void)
{
    t_boot_in_hand();
    t_boot_shaking();
    t_occasional_lean();
    t_skips();
    t_gyro_bias();
    t_force();
    t_persist();
    if (s_fail) {
        printf("\n%d 項失敗（共 %d 項檢查）\n", s_fail, s_checks);
        return 1;
    }
    printf("\n全部通過（%d 項檢查）\n", s_checks);
    return 0;
}
