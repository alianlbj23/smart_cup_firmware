#include "ota_proto.h"

#include <string.h>

// ESP 映像檔格式（esp_app_format）：
//   0      esp_image_header_t（24 bytes）：byte 0 = 0xE9，byte 12..13 = chip_id（LE）
//   24     esp_image_segment_header_t（8 bytes）
//   32     esp_app_desc_t：magic_word u32 = 0xABCD5432、secure_version u32、reserv1[2]、
//          version[32]（偏移 48）、project_name[32]（偏移 80）…
#define IMG_MAGIC               0xE9
#define IMG_CHIP_ID_OFF         12
#define APP_DESC_OFF            32
#define APP_DESC_MAGIC          0xABCD5432u
#define APP_VERSION_OFF         (APP_DESC_OFF + 16)
#define APP_PROJECT_OFF         (APP_DESC_OFF + 48)
#define APP_STR_LEN             32

static uint32_t get_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

bool ota_parse_begin(const uint8_t *buf, size_t len, ota_begin_t *out)
{
    if (len != OTA_BEGIN_LEN || buf[0] != OTA_CMD_BEGIN) {
        return false;
    }
    out->size = get_u32(&buf[1]);
    memcpy(out->sha256, &buf[5], sizeof(out->sha256));
    return true;
}

bool ota_parse_chunk(const uint8_t *buf, size_t len, uint32_t *offset, const uint8_t **data, size_t *data_len)
{
    if (len <= OTA_CHUNK_HDR || len - OTA_CHUNK_HDR > OTA_CHUNK_MAX) {
        return false;
    }
    *offset = get_u32(buf);
    *data = buf + OTA_CHUNK_HDR;
    *data_len = len - OTA_CHUNK_HDR;
    return true;
}

void ota_encode_notify(uint8_t code, uint8_t status, uint32_t value, uint8_t out[OTA_NOTIFY_LEN])
{
    out[0] = code;
    out[1] = status;
    out[2] = value & 0xFF;
    out[3] = (value >> 8) & 0xFF;
    out[4] = (value >> 16) & 0xFF;
    out[5] = (value >> 24) & 0xFF;
}

int ota_check_image(const uint8_t *img, size_t len, uint16_t chip_id, const char *project_name)
{
    if (len >= 1 && img[0] != IMG_MAGIC) {
        return -1;
    }
    if (len < OTA_IMAGE_CHECK_LEN) {
        return 0;
    }
    uint16_t chip = (uint16_t)(img[IMG_CHIP_ID_OFF] | (img[IMG_CHIP_ID_OFF + 1] << 8));
    if (chip != chip_id || get_u32(&img[APP_DESC_OFF]) != APP_DESC_MAGIC) {
        return -1;
    }
    char name[APP_STR_LEN + 1];
    memcpy(name, &img[APP_PROJECT_OFF], APP_STR_LEN);
    name[APP_STR_LEN] = '\0';
    return strcmp(name, project_name) == 0 ? 1 : -1;
}

bool ota_image_version(const uint8_t *img, size_t len, char *out, size_t out_size)
{
    if (out_size == 0 || len < APP_VERSION_OFF + APP_STR_LEN || img[0] != IMG_MAGIC ||
        get_u32(&img[APP_DESC_OFF]) != APP_DESC_MAGIC) {
        return false;
    }
    size_t n = 0;
    while (n < APP_STR_LEN && n + 1 < out_size && img[APP_VERSION_OFF + n] != '\0') {
        out[n] = (char)img[APP_VERSION_OFF + n];
        n++;
    }
    out[n] = '\0';
    return true;
}
