/*
 * ble_ota — 用藍牙更新韌體（韌體 0.7.0 起）
 *
 *   封包格式在 ota_proto.h。電腦端是 tools/ble_ota.py。
 *   流程：BEGIN（大小、SHA-256）→ Data 一筆一筆送 → END → 杯子比對 SHA-256、ESP-IDF 驗證映像檔、
 *   切換開機分割區、重開機。新韌體開機後由 main.c 呼叫 ble_ota_mark_valid_if_pending() 確認成功，
 *   確認前當機或重開機會由 bootloader 自動退回舊版（CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE）。
 *
 *   寫 flash 在獨立的 task（不卡 NimBLE host task），收到的資料用 FreeRTOS queue 轉交。
 *   更新期間：不休眠、CPU 全速（PM lock）、連線間隔縮短（ble_cup_set_ota_mode）、要求 2M PHY 與長封包。
 */
#pragma once

#include <stdbool.h>

#include "host/ble_hs.h"

// ble_cup_init 裡、註冊 GATT 服務前呼叫：建立 queue、task、PM lock
void ble_ota_init(void);

// OTA 的 GATT 服務定義（ble_cup_init 一起註冊）
const struct ble_gatt_svc_def *ble_ota_services(void);

// 連線斷開時呼叫（ble_gatt_svr.c 的 GAP 事件）：斷的是正在更新的那條連線，就取消更新
void ble_ota_on_disconnect(uint16_t conn);

// 正在接收新韌體：main.c 不休眠
bool ble_ota_active(void);

// 開機時印出目前從哪個分割區開機、是不是「試用中」的新韌體
void ble_ota_print_boot_info(void);

// 新韌體確認可以正常運作後呼叫（main.c：BLE 已啟動、開機 15 秒後）；不是試用中的韌體什麼都不做
void ble_ota_mark_valid_if_pending(void);
