/*
 * 把實機的電池紀錄（tools/bat_log.py 存的 CSV）重新餵給 cup_charge_update，印出判斷的變化。調門檻用：
 *   cc -std=c11 -I test/host/stub -I main [-DCHG_SEG_RISE_MV=8 ...] main/cup_state.c test/host/replay_charge.c -lm -o build/replay
 *   ./build/replay test/host/data/bat_0.9.1.csv [--expect 起秒:迄秒:不能是的判斷 ...]
 *
 * CSV 欄位：host_time, seq, cup_t_s, mv, usb, doze, chg（第一行是標題）
 * --expect a:b:Y  水杯時間 a～b 秒之間不能判成 Y（Y = 0 未知、1 沒在充電、2 充電中），違反就回傳 1（給測試用）
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "cup_state.h"

#define MAX_EXPECT 16

int main(int argc, char **argv)
{
    if (argc < 2) {
        fprintf(stderr, "用法：%s <bat.csv> [--quiet] [--expect 起秒:迄秒:不能是的判斷 ...]\n", argv[0]);
        return 2;
    }
    struct { long a, b; int bad; int hits; } ex[MAX_EXPECT];
    int n_ex = 0;
    int quiet = 0;
    for (int i = 2; i < argc; i++) {
        if (strcmp(argv[i], "--quiet") == 0) {
            quiet = 1;
        } else if (strcmp(argv[i], "--expect") == 0 && i + 1 < argc && n_ex < MAX_EXPECT) {
            if (sscanf(argv[++i], "%ld:%ld:%d", &ex[n_ex].a, &ex[n_ex].b, &ex[n_ex].bad) == 3) {
                ex[n_ex].hits = 0;
                n_ex++;
            }
        }
    }
    FILE *f = fopen(argv[1], "r");
    if (!f) {
        perror(argv[1]);
        return 2;
    }
    static const char *const k_words[] = { "未知", "沒在充電", "充電中" };
    cup_charge_t st;
    cup_charge_init(&st);
    char line[256];
    int prev = -1, rows = 0;
    long t0 = -1;
    int cnt[3] = { 0, 0, 0 };
    if (!fgets(line, sizeof(line), f)) {
        return 2;
    }
    while (fgets(line, sizeof(line), f)) {
        // host_time 裡有空白，用逗號切
        char *tok[8];
        int k = 0;
        for (char *p = strtok(line, ",\r\n"); p && k < 8; p = strtok(NULL, ",\r\n")) {
            tok[k++] = p;
        }
        if (k < 7) {
            continue;
        }
        long t_s = atol(tok[2]);
        int mv = atoi(tok[3]), usb = atoi(tok[4]), doze = atoi(tok[5]), dev = atoi(tok[6]);
        if (t0 < 0) {
            t0 = t_s;
        }
        cup_charge_state_t s = cup_charge_update(&st, mv < 0 ? 0 : mv, usb != 0, doze != 0, (uint32_t)(t_s * 1000));
        cnt[s]++;
        rows++;
        for (int j = 0; j < n_ex; j++) {
            if (t_s >= ex[j].a && t_s <= ex[j].b && (int)s == ex[j].bad) {
                ex[j].hits++;
            }
        }
        if ((int)s != prev && !quiet) {
            int m1 = 0, m2 = 0, m3 = 0;
            bool ok = cup_charge_window(&st, (uint32_t)(t_s * 1000), true, &m1, &m2, &m3);
            printf("%7.1f 分（水杯 %ld 秒）%4d mV %s%s → %s（韌體當時：%s）",
                   (t_s - t0) / 60.0, t_s, mv, usb ? "USB " : "", doze ? "休眠" : "活動",
                   k_words[s], dev >= 0 && dev <= 2 ? k_words[dev] : "?");
            if (ok) {
                printf("  同模式三段 %d / %d / %d", m1, m2, m3);
            }
            printf("\n");
            prev = (int)s;
        }
    }
    fclose(f);
    printf("共 %d 筆：充電中 %d、沒在充電 %d、未知 %d\n", rows, cnt[2], cnt[1], cnt[0]);
    int fail = 0;
    for (int j = 0; j < n_ex; j++) {
        if (ex[j].hits) {
            printf("✗ %ld～%ld 秒之間有 %d 筆判成%s\n", ex[j].a, ex[j].b, ex[j].hits, k_words[ex[j].bad]);
            fail = 1;
        }
    }
    return fail;
}
