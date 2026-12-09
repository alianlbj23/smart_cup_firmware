#pragma once
/*
 * 開機紀錄：重開機原因 + 重開機前最後的電池／插電狀態（查插拔電源重開機用）。說明見 boot_log.c
 */
#include <inttypes.h>
#include <stdbool.h>
#include <stddef.h>

// 開機後第一次量完電池時呼叫一次（之後再呼叫不做事）。深度睡眠醒來不記錄
void boot_log_record(int bat_mv, bool vbus, bool usb);
// 每次量電池時呼叫：把目前狀態放 RTC 記憶體，下次重開機（沒完全斷電時）讀得到
void boot_log_note(int bat_mv, bool vbus, bool usb);

const char *boot_log_reason_name(int reason);
const char *boot_log_this_reason(void);   // 這次開機的原因（PONG 用）
int boot_log_count(void);
// 第 i 筆（0 = 最新）排成一行文字；沒有這一筆回 false
bool boot_log_format(int i, char *buf, size_t n);
