#include "ble_ota.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <inttypes.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_err.h"
#include "esp_ota_ops.h"
#include "esp_app_desc.h"
#include "esp_partition.h"
#include "esp_system.h"
#include "esp_pm.h"
#include "psa/crypto.h"
#include "driver/usb_serial_jtag.h"
#include "sdkconfig.h"

#include "ble_gatt_svr.h"
#include "ota_proto.h"

/* ========================================================================== */
/*  可調參數                                                                    */
/* ========================================================================== */
#define OTA_MIN_BATTERY         30      // 只靠電池時電量低於 30% 不更新（接著 USB 有外部供電、電量未知 0xFF 都照樣更新）
#define OTA_QUEUE_LEN           64      // 收到還沒寫進 flash 的資料最多幾筆（每筆約 520 bytes RAM，共約 33 KB）：
                                        // 要能裝下電腦端領先的 16 KB（約 66 筆 × 249），擦 flash 時 host task 才不會被卡住
#define OTA_QUEUE_WAIT_MS       2000    // queue 滿了 host task 最多等多久（等不到就丟掉，電腦端從回報的位置續傳）
#define OTA_TASK_STACK          4096
#define OTA_TASK_PRIO           3
#define OTA_REBOOT_DELAY_MS     1500    // END 成功後等多久重開機（讓 Notify 送出去）

/* ========================================================================== */
/*  UUID：3c8b00NN-efc1-4061-946c-e5916790df93（little-endian，NN 在第 12 個 byte）  */
/* ========================================================================== */
#define CUP_UUID(nn) BLE_UUID128_INIT(0x93, 0xdf, 0x90, 0x67, 0x91, 0xe5, 0x6c, 0x94, \
                                      0x61, 0x40, 0xc1, 0xef, (nn), 0x00, 0x8b, 0x3c)
static const ble_uuid128_t k_ota_svc_uuid  = CUP_UUID(0x10);
static const ble_uuid128_t k_ota_ctrl_uuid = CUP_UUID(0x11);
static const ble_uuid128_t k_ota_data_uuid = CUP_UUID(0x12);

/* ========================================================================== */
/*  host task → OTA task 的訊息                                                */
/* ========================================================================== */
enum { MSG_CTRL = 1, MSG_DATA, MSG_DISCONNECT };

typedef struct {
    uint8_t kind;
    uint16_t conn;
    uint16_t len;
    uint32_t off;
    uint8_t data[OTA_CHUNK_MAX];
} ota_msg_t;

static QueueHandle_t s_q;
static uint16_t s_ctrl_handle;
static volatile bool s_active;
#if CONFIG_PM_ENABLE
static esp_pm_lock_handle_t s_pm_lock;
#endif

// 以下只在 OTA task 裡用
static uint16_t s_conn = BLE_HS_CONN_HANDLE_NONE;
static const esp_partition_t *s_part;
static esp_ota_handle_t s_handle;
static uint32_t s_size, s_expected, s_last_progress;
static uint8_t s_sha_expect[32];
static psa_hash_operation_t s_hash;
static uint8_t s_hdr[OTA_IMAGE_CHECK_LEN];
static size_t s_hdr_n;
static bool s_img_ok;
static bool s_offset_reported;          // 位置不對已經回報過（等到對的位置才再回報下一次）
static uint32_t s_start_ms;

static uint32_t now_ms(void)
{
    return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

/* ========================================================================== */
/*  回報                                                                        */
/* ========================================================================== */
static void notify(uint8_t code, uint8_t status, uint32_t value)
{
    if (s_conn == BLE_HS_CONN_HANDLE_NONE) {
        return;
    }
    uint8_t buf[OTA_NOTIFY_LEN];
    ota_encode_notify(code, status, value, buf);
    struct os_mbuf *om = ble_hs_mbuf_from_flat(buf, sizeof(buf));
    if (om != NULL) {
        ble_gatts_notify_custom(s_conn, s_ctrl_handle, om);   // om 由 NimBLE 釋放
    }
}

static void set_active(bool on)
{
    if (s_active == on) {
        return;
    }
    s_active = on;
#if CONFIG_PM_ENABLE
    if (s_pm_lock) {
        if (on) {
            esp_pm_lock_acquire(s_pm_lock);   // 寫 flash、收資料時 CPU 全速、不淺眠
        } else {
            esp_pm_lock_release(s_pm_lock);
        }
    }
#endif
    ble_cup_set_ota_mode(on);
}

// 取消進行中的更新（舊韌體不受影響，ota 分割區寫到一半的內容下次 BEGIN 會覆蓋）
static void cancel(const char *why)
{
    if (!s_active) {
        return;
    }
    esp_ota_abort(s_handle);
    psa_hash_abort(&s_hash);
    set_active(false);
    printf("[OTA] 取消更新（%s），已收到 %" PRIu32 "／%" PRIu32 " bytes，舊韌體不受影響\n", why, s_expected, s_size);
}

/* ========================================================================== */
/*  指令                                                                        */
/* ========================================================================== */
static void on_begin(const ota_msg_t *m)
{
    if (s_active) {
        cancel("收到新的 BEGIN");
    }
    ota_begin_t b;
    if (!ota_parse_begin(m->data, m->len, &b)) {
        notify(OTA_RSP_BEGIN, OTA_ERR_BAD_CMD, 0);
        return;
    }
    const esp_partition_t *next = esp_ota_get_next_update_partition(NULL);
    if (next == NULL) {
        printf("[OTA] 找不到可以寫的分割區（分割表不是 OTA 版？要先用 USB 燒一次 0.7.0 以上）\n");
        notify(OTA_RSP_BEGIN, OTA_ERR_FLASH, 0);
        return;
    }
    if (b.size == 0 || b.size > next->size) {
        printf("[OTA] 大小不對：%" PRIu32 " bytes（分割區最大 %" PRIu32 "）\n", b.size, (uint32_t)next->size);
        notify(OTA_RSP_BEGIN, OTA_ERR_SIZE, (uint32_t)next->size);
        return;
    }
    uint8_t bat = ble_cup_battery();
    if (bat != 0xFF && bat < OTA_MIN_BATTERY && !usb_serial_jtag_is_connected()) {
        printf("[OTA] 電量 %u%% 太低（至少 %d%%），不更新\n", bat, OTA_MIN_BATTERY);
        notify(OTA_RSP_BEGIN, OTA_ERR_BATTERY, bat);
        return;
    }
    // SEQUENTIAL_WRITES：邊寫邊擦，不會一開始就花好幾秒擦整個分割區
    esp_err_t err = esp_ota_begin(next, OTA_WITH_SEQUENTIAL_WRITES, &s_handle);
    if (err != ESP_OK) {
        printf("[OTA] esp_ota_begin 失敗：%s\n", esp_err_to_name(err));
        notify(OTA_RSP_BEGIN, OTA_ERR_FLASH, 0);
        return;
    }
    s_hash = psa_hash_operation_init();
    if (psa_crypto_init() != PSA_SUCCESS || psa_hash_setup(&s_hash, PSA_ALG_SHA_256) != PSA_SUCCESS) {
        esp_ota_abort(s_handle);
        notify(OTA_RSP_BEGIN, OTA_ERR_FLASH, 0);
        return;
    }
    s_part = next;
    s_size = b.size;
    memcpy(s_sha_expect, b.sha256, sizeof(s_sha_expect));
    s_expected = 0;
    s_last_progress = 0;
    s_hdr_n = 0;
    s_img_ok = false;
    s_offset_reported = false;
    s_start_ms = now_ms();
    set_active(true);
    // 傳得快一點：2M PHY、長封包（對方不支援就維持原樣，不影響更新）
    ble_gap_set_prefered_le_phy(s_conn, BLE_GAP_LE_PHY_2M_MASK, BLE_GAP_LE_PHY_2M_MASK, BLE_GAP_LE_PHY_CODED_ANY);
    ble_gap_set_data_len(s_conn, 251, 2120);
    printf("[OTA] 開始接收新韌體：%" PRIu32 " bytes → %s（目前在 %s）\n", s_size, next->label,
           esp_ota_get_running_partition()->label);
    notify(OTA_RSP_BEGIN, OTA_OK, 0);
}

static void on_data(const ota_msg_t *m)
{
    if (!s_active) {
        return;   // 取消後還在路上的資料：不理
    }
    if (m->off != s_expected) {
        if (!s_offset_reported) {
            printf("[OTA] 資料位置 %" PRIu32 " 不對，要 %" PRIu32 "（請從這裡續傳）\n", m->off, s_expected);
            notify(OTA_EVT_DATA_ERROR, OTA_ERR_OFFSET, s_expected);
            s_offset_reported = true;
        }
        return;
    }
    s_offset_reported = false;
    if (s_expected + m->len > s_size) {
        notify(OTA_EVT_DATA_ERROR, OTA_ERR_SIZE, s_expected);
        cancel("資料超過 BEGIN 說的大小");
        return;
    }
    // 收到開頭就確認是不是給這個水杯的韌體（晶片、專案名稱和目前執行的一樣）
    if (!s_img_ok) {
        size_t n = m->len;
        if (n > sizeof(s_hdr) - s_hdr_n) {
            n = sizeof(s_hdr) - s_hdr_n;
        }
        memcpy(&s_hdr[s_hdr_n], m->data, n);
        s_hdr_n += n;
        int r = ota_check_image(s_hdr, s_hdr_n, CONFIG_IDF_FIRMWARE_CHIP_ID, esp_app_get_description()->project_name);
        if (r < 0) {
            notify(OTA_EVT_DATA_ERROR, OTA_ERR_IMAGE, s_expected);
            cancel("不是給這個水杯的韌體（晶片或專案名稱不對）");
            return;
        }
        if (r > 0) {
            s_img_ok = true;
            char ver[33];
            if (ota_image_version(s_hdr, s_hdr_n, ver, sizeof(ver))) {
                printf("[OTA] 新韌體版本 %s（目前 %s）\n", ver, esp_app_get_description()->version);
            }
        }
    }
    esp_err_t err = esp_ota_write(s_handle, m->data, m->len);
    if (err != ESP_OK) {
        printf("[OTA] 寫 flash 失敗：%s\n", esp_err_to_name(err));
        notify(OTA_EVT_DATA_ERROR, OTA_ERR_FLASH, s_expected);
        cancel("寫 flash 失敗");
        return;
    }
    psa_hash_update(&s_hash, m->data, m->len);
    s_expected += m->len;
    if (s_expected - s_last_progress >= OTA_PROGRESS_EVERY || s_expected == s_size) {
        s_last_progress = s_expected;
        notify(OTA_EVT_PROGRESS, OTA_OK, s_expected);
    }
}

static void on_end(void)
{
    if (!s_active) {
        notify(OTA_RSP_END, OTA_ERR_STATE, 0);
        return;
    }
    if (s_expected != s_size) {
        // 還沒收完：保持更新中，電腦端可以從 s_expected 續傳後再送 END
        notify(OTA_RSP_END, OTA_ERR_INCOMPLETE, s_expected);
        return;
    }
    if (!s_img_ok) {
        notify(OTA_RSP_END, OTA_ERR_IMAGE, s_expected);
        cancel("映像檔太短");
        return;
    }
    uint8_t sha[32];
    size_t n = 0;
    if (psa_hash_finish(&s_hash, sha, sizeof(sha), &n) != PSA_SUCCESS || n != sizeof(sha) ||
        memcmp(sha, s_sha_expect, sizeof(sha)) != 0) {
        esp_ota_abort(s_handle);
        set_active(false);
        printf("[OTA] SHA-256 不符，不更新\n");
        notify(OTA_RSP_END, OTA_ERR_HASH, s_expected);
        return;
    }
    esp_err_t err = esp_ota_end(s_handle);   // 不論成功失敗，handle 都釋放了
    if (err != ESP_OK) {
        set_active(false);
        printf("[OTA] 映像檔驗證失敗：%s，不更新\n", esp_err_to_name(err));
        notify(OTA_RSP_END, OTA_ERR_VERIFY, s_expected);
        return;
    }
    err = esp_ota_set_boot_partition(s_part);
    if (err != ESP_OK) {
        set_active(false);
        printf("[OTA] 設定開機分割區失敗：%s\n", esp_err_to_name(err));
        notify(OTA_RSP_END, OTA_ERR_FLASH, s_expected);
        return;
    }
    uint32_t secs = (now_ms() - s_start_ms) / 1000;
    printf("[OTA] 新韌體寫入完成（%" PRIu32 " bytes，%" PRIu32 " 秒），%d 秒後從 %s 重新開機\n",
           s_expected, secs, OTA_REBOOT_DELAY_MS / 1000 + 1, s_part->label);
    notify(OTA_RSP_END, OTA_OK, s_expected);
    vTaskDelay(pdMS_TO_TICKS(OTA_REBOOT_DELAY_MS));
    fflush(stdout);
    esp_restart();
}

static void on_ctrl(const ota_msg_t *m)
{
    if (m->len < 1) {
        notify(OTA_RSP_BEGIN, OTA_ERR_BAD_CMD, 0);
        return;
    }
    switch (m->data[0]) {
    case OTA_CMD_BEGIN:
        on_begin(m);
        break;
    case OTA_CMD_END:
        on_end();
        break;
    case OTA_CMD_ABORT:
        cancel("電腦端取消");
        notify(OTA_RSP_ABORT, OTA_OK, 0);
        break;
    default:
        notify(m->data[0] | 0x80, OTA_ERR_BAD_CMD, 0);
        break;
    }
}

static void ota_task(void *arg)
{
    static ota_msg_t m;   // 只有這個 task 用
    for (;;) {
        if (xQueueReceive(s_q, &m, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        // 水杯可以同時被兩個裝置連著（0.9.0 起）：更新中只認開始更新的那條連線，
        // 另一條連線的 BEGIN 才會接手（並取消原本的），斷線也只看那條
        if (m.kind == MSG_CTRL || (m.kind == MSG_DATA && !s_active)) {
            s_conn = m.conn;
        } else if (m.kind == MSG_DATA && m.conn != s_conn) {
            continue;
        }
        switch (m.kind) {
        case MSG_CTRL:
            on_ctrl(&m);
            break;
        case MSG_DATA:
            on_data(&m);
            break;
        case MSG_DISCONNECT:
            if (m.conn == s_conn) {
                cancel("藍牙斷線");
                s_conn = BLE_HS_CONN_HANDLE_NONE;
            }
            break;
        default:
            break;
        }
    }
}

/* ========================================================================== */
/*  GATT（NimBLE host task）                                                   */
/* ========================================================================== */
enum { CHR_CTRL = 1, CHR_DATA };

static int ota_access(uint16_t conn_handle, uint16_t attr_handle, struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    if (ctxt->op != BLE_GATT_ACCESS_OP_WRITE_CHR) {
        return BLE_ATT_ERR_UNLIKELY;
    }
    static ota_msg_t m;   // 只在 host task 裡用（一次一個 callback）
    uint16_t pkt = OS_MBUF_PKTLEN(ctxt->om);
    uint16_t len = 0;
    if (pkt > OTA_CHUNK_HDR + OTA_CHUNK_MAX) {
        return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
    }
    uint8_t buf[OTA_CHUNK_HDR + OTA_CHUNK_MAX];
    if (ble_hs_mbuf_to_flat(ctxt->om, buf, sizeof(buf), &len) != 0) {
        return BLE_ATT_ERR_UNLIKELY;
    }
    m.conn = conn_handle;
    if ((int)(intptr_t)arg == CHR_CTRL) {
        m.kind = MSG_CTRL;
        m.len = len;
        m.off = 0;
        memcpy(m.data, buf, len < sizeof(m.data) ? len : sizeof(m.data));
    } else {
        uint32_t off;
        const uint8_t *d;
        size_t n;
        if (!ota_parse_chunk(buf, len, &off, &d, &n)) {
            return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
        }
        m.kind = MSG_DATA;
        m.off = off;
        m.len = (uint16_t)n;
        memcpy(m.data, d, n);
    }
    // queue 滿了就等（藍牙這邊會跟著放慢）；等太久就丟掉，OTA task 會回報位置讓電腦端續傳
    xQueueSend(s_q, &m, pdMS_TO_TICKS(OTA_QUEUE_WAIT_MS));
    return 0;
}

static const struct ble_gatt_svc_def k_ota_svcs[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &k_ota_svc_uuid.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                .uuid = &k_ota_ctrl_uuid.u,
                .access_cb = ota_access,
                .arg = (void *)CHR_CTRL,
                .flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_NOTIFY,
                .val_handle = &s_ctrl_handle,
            },
            {
                .uuid = &k_ota_data_uuid.u,
                .access_cb = ota_access,
                .arg = (void *)CHR_DATA,
                .flags = BLE_GATT_CHR_F_WRITE_NO_RSP | BLE_GATT_CHR_F_WRITE,
            },
            { 0 },
        },
    },
    { 0 },
};

/* ========================================================================== */
/*  對外                                                                        */
/* ========================================================================== */
void ble_ota_init(void)
{
    s_q = xQueueCreate(OTA_QUEUE_LEN, sizeof(ota_msg_t));
    if (s_q == NULL || xTaskCreate(ota_task, "ble_ota", OTA_TASK_STACK, NULL, OTA_TASK_PRIO, NULL) != pdPASS) {
        printf("[OTA] 記憶體不足，藍牙更新韌體不能用\n");
        return;
    }
#if CONFIG_PM_ENABLE
    if (esp_pm_lock_create(ESP_PM_CPU_FREQ_MAX, 0, "ble_ota", &s_pm_lock) != ESP_OK) {
        s_pm_lock = NULL;
    }
#endif
}

const struct ble_gatt_svc_def *ble_ota_services(void)
{
    return k_ota_svcs;
}

void ble_ota_on_disconnect(uint16_t conn)
{
    if (s_q == NULL) {
        return;
    }
    ota_msg_t *m = calloc(1, sizeof(ota_msg_t));   // host task 的 stack 不大，不放在 stack 上
    if (m == NULL) {
        return;
    }
    m->kind = MSG_DISCONNECT;
    m->conn = conn;
    xQueueSend(s_q, m, pdMS_TO_TICKS(OTA_QUEUE_WAIT_MS));
    free(m);
}

bool ble_ota_active(void)
{
    return s_active;
}

void ble_ota_print_boot_info(void)
{
    const esp_partition_t *run = esp_ota_get_running_partition();
    esp_ota_img_states_t st;
    bool pending = esp_ota_get_state_partition(run, &st) == ESP_OK && st == ESP_OTA_IMG_PENDING_VERIFY;
    printf("[OTA] 從 %s 開機（韌體 %s）%s\n", run->label, esp_app_get_description()->version,
           pending ? "：藍牙更新的新韌體試用中，正常運作 15 秒後確認，確認前當機會自動退回舊版" : "");
}

void ble_ota_mark_valid_if_pending(void)
{
    const esp_partition_t *run = esp_ota_get_running_partition();
    esp_ota_img_states_t st;
    if (esp_ota_get_state_partition(run, &st) != ESP_OK || st != ESP_OTA_IMG_PENDING_VERIFY) {
        return;
    }
    esp_err_t err = esp_ota_mark_app_valid_cancel_rollback();
    if (err == ESP_OK) {
        printf("[OTA] 新韌體 %s 運作正常，確認更新成功（不會再退回舊版）\n", esp_app_get_description()->version);
    } else {
        printf("[OTA] 確認新韌體失敗：%s\n", esp_err_to_name(err));
    }
}
