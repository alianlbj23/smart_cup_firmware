/*
 * ota_proto — 藍牙更新韌體（OTA）的封包格式（純計算，不碰硬體，host 單元測試在 test/host）
 *
 * OTA Service   3c8b0010-efc1-4061-946c-e5916790df93（和資料用的 3c8b0001 分開，手機 App 不受影響）
 *   Control     3c8b0011-…  電腦→杯 Write（with response）、杯→電腦 Notify
 *   Data        3c8b0012-…  電腦→杯 Write Without Response
 *
 * Control 寫入（電腦 → 杯）：
 *   BEGIN  [0x01, 大小 u32 LE, SHA-256 32 bytes]（37 bytes）：開始，大小 = 整個 .bin 檔的 bytes
 *   END    [0x02]：全部送完，杯子驗證後切換開機分割區、約 1.5 秒後重開機
 *   ABORT  [0x03]：取消
 * Data 寫入：[位置 u32 LE, 韌體內容 1～OTA_CHUNK_MAX bytes]，位置要從 0 開始、一筆接一筆
 *
 * Control Notify（杯 → 電腦），一律 6 bytes [代碼, 狀態, u32 LE]：
 *   0x81 BEGIN 結果  u32 = 0（狀態 SIZE 時 = 能收的最大大小）
 *   0x82 END 結果    u32 = 已收到的 bytes
 *   0x83 ABORT 結果
 *   0x90 進度        狀態 0，u32 = 已寫入 flash 的 bytes（每 OTA_PROGRESS_EVERY bytes 一次）
 *   0x91 資料錯誤    u32 = 杯子要的下一個位置：位置不對（可以從這裡續傳）、映像檔不對、寫 flash 失敗
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define OTA_CMD_BEGIN           0x01
#define OTA_CMD_END             0x02
#define OTA_CMD_ABORT           0x03
#define OTA_RSP_BEGIN           0x81
#define OTA_RSP_END             0x82
#define OTA_RSP_ABORT           0x83
#define OTA_EVT_PROGRESS        0x90
#define OTA_EVT_DATA_ERROR      0x91
#define OTA_BEGIN_LEN           37
#define OTA_NOTIFY_LEN          6
#define OTA_CHUNK_HDR           4
#define OTA_CHUNK_MAX           512     // 一筆資料最多幾 bytes 韌體內容（MTU 256 時實際約 249）
#define OTA_PROGRESS_EVERY      4096    // 電腦端最多領先 16 KB，回報要比這個密，才不會空等

typedef enum {
    OTA_OK          = 0,
    OTA_ERR_STATE   = 1,   // 狀態不對（沒有 BEGIN 就送資料／END、更新中又 BEGIN 不會報這個，會先取消舊的）
    OTA_ERR_SIZE    = 2,   // 大小是 0 或超過分割區
    OTA_ERR_BATTERY = 3,   // 電量太低（0.9.3 以前：只靠電池時 < 30%；0.9.4 起不再回這個）
    OTA_ERR_OFFSET  = 4,   // 資料位置不連續（u32 = 要的位置，從那裡續傳）
    OTA_ERR_IMAGE   = 5,   // 不是給這個水杯的韌體（晶片或專案名稱不對）
    OTA_ERR_FLASH   = 6,   // 寫 flash 失敗
    OTA_ERR_HASH    = 7,   // SHA-256 不符
    OTA_ERR_VERIFY  = 8,   // ESP-IDF 驗證映像檔失敗（esp_ota_end）
    OTA_ERR_BAD_CMD = 9,   // 看不懂的指令或長度不對
    OTA_ERR_INCOMPLETE = 10, // END 時還沒收完
} ota_status_t;

typedef struct {
    uint32_t size;
    uint8_t sha256[32];
} ota_begin_t;

// Control 寫入的 BEGIN（37 bytes）
bool ota_parse_begin(const uint8_t *buf, size_t len, ota_begin_t *out);

// Data 寫入：拆出位置和內容。長度不對（沒有內容、超過 OTA_CHUNK_MAX）回傳 false
bool ota_parse_chunk(const uint8_t *buf, size_t len, uint32_t *offset, const uint8_t **data, size_t *data_len);

// 6 bytes 的 Notify
void ota_encode_notify(uint8_t code, uint8_t status, uint32_t value, uint8_t out[OTA_NOTIFY_LEN]);

// 檢查映像檔開頭（ESP 映像檔標頭 + 第一段的 esp_app_desc_t）是不是給這個晶片、這個專案的韌體。
//   img/len：目前收到的開頭（不必一次收齊）
//   回傳 1 = 確認是、0 = 還不夠長（需要 OTA_IMAGE_CHECK_LEN bytes）、-1 = 不是
#define OTA_IMAGE_CHECK_LEN     (32 + 112)   // 標頭 24 + 段標頭 8 + app_desc 到 project_name 結尾
int ota_check_image(const uint8_t *img, size_t len, uint16_t chip_id, const char *project_name);

// 從映像檔開頭讀出 app_desc 的版本字串（給序列埠顯示用）；不夠長或不是 app 回傳 false
bool ota_image_version(const uint8_t *img, size_t len, char *out, size_t out_size);
