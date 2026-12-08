/*
 * ota_proto.c（藍牙更新韌體的封包格式）的單元測試：sh test/host/run.sh
 */
#include <stdio.h>
#include <string.h>

#include "ota_proto.h"

static int s_fail, s_checks;

#define CHECK(cond) do { \
    s_checks++; \
    if (!(cond)) { printf("    失敗：%s（第 %d 行）\n", #cond, __LINE__); s_fail++; } \
} while (0)

#define CHIP_C6 13

// 做一個假的映像檔開頭：標頭、段標頭、app_desc（magic、版本、專案名稱）
static void make_image(uint8_t *img, size_t len, uint16_t chip, uint32_t magic, const char *ver, const char *proj)
{
    memset(img, 0, len);
    img[0] = 0xE9;
    img[12] = chip & 0xFF;
    img[13] = chip >> 8;
    img[32] = magic & 0xFF;
    img[33] = (magic >> 8) & 0xFF;
    img[34] = (magic >> 16) & 0xFF;
    img[35] = (magic >> 24) & 0xFF;
    strncpy((char *)&img[48], ver, 32);
    strncpy((char *)&img[80], proj, 32);
}

static void t_begin(void)
{
    printf("BEGIN：37 bytes、大小 LE、SHA-256\n");
    uint8_t b[OTA_BEGIN_LEN] = { OTA_CMD_BEGIN, 0x00, 0x7C, 0x0B, 0x00 };   // 0x000B7C00 = 752640
    for (int i = 0; i < 32; i++) b[5 + i] = (uint8_t)i;
    ota_begin_t o;
    CHECK(ota_parse_begin(b, sizeof(b), &o));
    CHECK(o.size == 752640);
    CHECK(o.sha256[0] == 0 && o.sha256[31] == 31);
    CHECK(!ota_parse_begin(b, sizeof(b) - 1, &o));       // 長度不對
    b[0] = OTA_CMD_END;
    CHECK(!ota_parse_begin(b, sizeof(b), &o));           // 不是 BEGIN
}

static void t_chunk(void)
{
    printf("資料：位置 + 內容，長度限制\n");
    uint8_t c[OTA_CHUNK_HDR + OTA_CHUNK_MAX + 1] = { 0x10, 0x27, 0x00, 0x00, 0xAA, 0xBB };   // 位置 10000
    uint32_t off;
    const uint8_t *d;
    size_t n;
    CHECK(ota_parse_chunk(c, 6, &off, &d, &n));
    CHECK(off == 10000 && n == 2 && d[0] == 0xAA && d[1] == 0xBB);
    CHECK(!ota_parse_chunk(c, OTA_CHUNK_HDR, &off, &d, &n));                       // 沒有內容
    CHECK(ota_parse_chunk(c, OTA_CHUNK_HDR + OTA_CHUNK_MAX, &off, &d, &n));        // 剛好最大
    CHECK(!ota_parse_chunk(c, OTA_CHUNK_HDR + OTA_CHUNK_MAX + 1, &off, &d, &n));   // 超過
}

static void t_notify(void)
{
    printf("Notify：6 bytes [代碼, 狀態, u32 LE]\n");
    uint8_t n[OTA_NOTIFY_LEN];
    ota_encode_notify(OTA_EVT_DATA_ERROR, OTA_ERR_OFFSET, 0x00012345, n);
    CHECK(n[0] == 0x91 && n[1] == 4 && n[2] == 0x45 && n[3] == 0x23 && n[4] == 0x01 && n[5] == 0x00);
}

static void t_image(void)
{
    printf("映像檔檢查：晶片、app_desc magic、專案名稱、長度不夠時等更多資料\n");
    uint8_t img[200];
    make_image(img, sizeof(img), CHIP_C6, 0xABCD5432u, "0.7.0", "smart_cup_test");
    CHECK(ota_check_image(img, sizeof(img), CHIP_C6, "smart_cup_test") == 1);
    CHECK(ota_check_image(img, OTA_IMAGE_CHECK_LEN, CHIP_C6, "smart_cup_test") == 1);
    CHECK(ota_check_image(img, OTA_IMAGE_CHECK_LEN - 1, CHIP_C6, "smart_cup_test") == 0);   // 還不夠
    CHECK(ota_check_image(img, 0, CHIP_C6, "smart_cup_test") == 0);
    CHECK(ota_check_image(img, sizeof(img), CHIP_C6, "other_project") == -1);
    CHECK(ota_check_image(img, sizeof(img), 5, "smart_cup_test") == -1);                  // 別的晶片（C3 = 5）
    char ver[16];
    CHECK(ota_image_version(img, sizeof(img), ver, sizeof(ver)) && strcmp(ver, "0.7.0") == 0);
    CHECK(!ota_image_version(img, 60, ver, sizeof(ver)));

    make_image(img, sizeof(img), CHIP_C6, 0x12345678u, "0.7.0", "smart_cup_test");
    CHECK(ota_check_image(img, sizeof(img), CHIP_C6, "smart_cup_test") == -1);            // magic 不對
    img[0] = 0x00;
    CHECK(ota_check_image(img, 1, CHIP_C6, "smart_cup_test") == -1);                      // 第一個 byte 就不對
    // 專案名稱剛好 32 字、沒有結尾 0：不會讀過頭
    make_image(img, sizeof(img), CHIP_C6, 0xABCD5432u, "0.7.0", "");
    memset(&img[80], 'x', 32);
    CHECK(ota_check_image(img, sizeof(img), CHIP_C6, "smart_cup_test") == -1);
}

int main(void)
{
    t_begin();
    t_chunk();
    t_notify();
    t_image();
    if (s_fail) {
        printf("\n%d 項失敗（共 %d 項檢查）\n", s_fail, s_checks);
        return 1;
    }
    printf("\n全部通過（%d 項檢查）\n", s_checks);
    return 0;
}
