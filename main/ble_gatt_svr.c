#include "ble_gatt_svr.h"

#include <stdio.h>
#include <string.h>
#include <inttypes.h>
#include <math.h>
#include <time.h>
#include <sys/time.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_log.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"
#include "nvs.h"

#include "ble_ota.h"
#include "tool_cmd.h"

#include "cup_state.h"   // cup_status_encode：Device Status 的內容

/* ========================================================================== */
/*  UUID                                                                        */
/* ========================================================================== */
// 3c8b00NN-efc1-4061-946c-e5916790df93，NimBLE 的 128-bit UUID 是 little-endian（倒過來寫），
// NN 在第 12 個 byte
#define CUP_UUID(nn) BLE_UUID128_INIT(0x93, 0xdf, 0x90, 0x67, 0x91, 0xe5, 0x6c, 0x94, \
                                      0x61, 0x40, 0xc1, 0xef, (nn), 0x00, 0x8b, 0x3c)

static const ble_uuid128_t k_svc_uuid    = CUP_UUID(0x01);
static const ble_uuid128_t k_time_uuid   = CUP_UUID(0x02);
static const ble_uuid128_t k_data_uuid   = CUP_UUID(0x03);
static const ble_uuid128_t k_ack_uuid    = CUP_UUID(0x04);
static const ble_uuid128_t k_status_uuid = CUP_UUID(0x05);
static const ble_uuid128_t k_goal_uuid = CUP_UUID(0x06);   // 喝水目標（0.9.1 起）
// 藍牙校正（0.8.0 起）：獨立的 Service，指令和 USB 序列埠一樣（tool_cmd.c），App 不用
static const ble_uuid128_t k_tool_svc_uuid = CUP_UUID(0x20);
static const ble_uuid128_t k_tool_chr_uuid = CUP_UUID(0x21);

#define MSG_WATER     0x02
#define MSG_RAW       0x03
#define MSG_POSE      0x04
#define MSG_ATTITUDE  0x05
#define MSG_STATE     0x06
#define MSG_DRINK_EVT 0x07
#define MSG_WATER_LIVE 0x08   // 0.9.9：即時水位（只給 App 顯示，App 不回 ACK）
#define MSG_DETECT    0x09    // 0.9.10：偵測進度（只給 App 顯示，不需要 ACK）
#define DATA_LEN      9
#define FILL25_MAX    ((1u << 25) - 1)

// access callback 用 arg 分辨是哪個 characteristic
enum { CHR_TIME = 1, CHR_DATA, CHR_ACK, CHR_STATUS, CHR_TOOL, CHR_GOAL };

/* ========================================================================== */
/*  狀態                                                                        */
/* ========================================================================== */
static uint16_t s_data_handle, s_status_handle, s_tool_handle;

// 連線（0.9.0 起最多 2 條）：手機 App 連著時，電腦的校正工具也能連上來（不用先關 App）。
// 每條連線各自記錄訂閱了哪些 Notify。只在 NimBLE host task 裡新增／清除，主迴圈只讀（讀到剛斷的也只是送失敗）
#define MAX_LINKS               CONFIG_BT_NIMBLE_MAX_CONNECTIONS
typedef struct {
    volatile uint16_t handle;           // BLE_HS_CONN_HANDLE_NONE = 空的
    volatile bool data_sub;             // 訂閱 Data Notify（手機 App）
    volatile bool status_sub;           // 訂閱 Device Status
    volatile bool tool_sub;             // 訂閱藍牙校正（電腦的校正工具）
    volatile uint32_t last_activity_ms; // 最後一次讀寫／訂閱（閒置連線判斷）
} link_t;
static link_t s_links[MAX_LINKS];
static volatile bool s_started;
static uint8_t s_own_addr_type;
static char s_name[20];
// BLE 位址（NimBLE 的順序：最低位元組在前）。on_sync 取得後才設 s_addr_valid；
// 在那之前不會廣播、也不會有連線，Device Status 理論上讀不到，真的讀到就只回前 4 bytes
static uint8_t s_addr_le[6];
static volatile bool s_addr_valid;
static volatile uint8_t s_battery = 0xFF;
static volatile uint8_t s_status_flags;   // Device Status byte 10（0.9.0 起）：CUP_STATUS_FLAG_*（充電狀態）
static volatile uint32_t s_notify_count, s_ack_count;
static volatile uint32_t s_subscribe_count;
static volatile bool s_low_power;
static volatile uint32_t s_time_sync_count;
// 0x07 的 ACK：在 NimBLE host task 收到，用 queue 交給主迴圈（drink_log.c）處理，不必加鎖
#define EVT_ACK_QUEUE_LEN 16
static QueueHandle_t s_evt_ack_q;

// 連線參數（間隔單位 1.25 ms、逾時單位 10 ms）
static const struct ble_gap_upd_params k_conn_fast = {
    .itvl_min = 24, .itvl_max = 40,          // 30～50 ms：ATTITUDE 每秒 5 次夠用
    .latency = 0, .supervision_timeout = 400, // 4 秒
    .min_ce_len = 0, .max_ce_len = 0,
};
static const struct ble_gap_upd_params k_conn_doze = {
    .itvl_min = 400, .itvl_max = 800,        // 0.5～1 秒：休眠時大部分時間都在睡
    .latency = 0, .supervision_timeout = 600, // 6 秒
    .min_ce_len = 0, .max_ce_len = 0,
};
static const struct ble_gap_upd_params k_conn_ota = {
    .itvl_min = 12, .itvl_max = 24,          // 15～30 ms：藍牙更新韌體時傳快一點（macOS 不接受 15 ms 以下）
    .latency = 0, .supervision_timeout = 400, // 4 秒
    .min_ce_len = 0, .max_ce_len = 0,
};
static volatile bool s_ota_mode;

// 休眠時的廣播間隔（單位 0.625 ms）。2026-12-09 實測 Mac 掃描大約只有 10% 的時間在聽：
//   1 秒（原本）→ 約每 10～12 秒才被聽到一次，校正工具掃 6 秒常常找不到；318.75 ms → 第一次被聽到要約 5 秒
// 改成 Apple 建議「容易被找到」範圍裡最快的 152.5 ms，每秒約 6.5 次廣播（比 1 秒多耗電，粗估 0.1～0.2 mA）
#define ADV_DOZE_ITVL           244

// 已經有一條連線（通常是手機 App）、水杯醒著時，繼續廣播讓電腦的校正工具連得上（100 ms）。
// 休眠中有連線就不廣播（不為了偶爾才開的工具多耗電）：要用工具時拿起水杯晃一下叫醒它
#define ADV_CONNECTED_ITVL      160

// 閒置連線：連著、但沒訂閱 Data Notify（不是 App）、校正工具和藍牙更新都沒在用，超過這麼久就斷開，水杯恢復廣播。
// 實測 Mac 在工具關掉後留著一條沒人用的連線，水杯一直不廣播、手機和電腦都找不到（2026-12-09）
#define BLE_IDLE_LINK_MS        120000

static uint32_t ble_now_ms(void)
{
    return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

static void request_conn_params(uint16_t conn)
{
    // 藍牙更新中優先；其次看是不是休眠中
    const struct ble_gap_upd_params *p = s_ota_mode ? &k_conn_ota : s_low_power ? &k_conn_doze : &k_conn_fast;
    int rc = ble_gap_update_params(conn, p);
    if (rc != 0) {
        printf("[BLE] 要求更新連線參數失敗 rc=%d\n", rc);
    }
}

static void advertise(void);
static void adv_update(void);

static link_t *link_find(uint16_t handle)
{
    for (int i = 0; i < MAX_LINKS; i++) {
        if (s_links[i].handle == handle && handle != BLE_HS_CONN_HANDLE_NONE) {
            return &s_links[i];
        }
    }
    return NULL;
}

static int link_count(void)
{
    int n = 0;
    for (int i = 0; i < MAX_LINKS; i++) {
        if (s_links[i].handle != BLE_HS_CONN_HANDLE_NONE) {
            n++;
        }
    }
    return n;
}

static void link_touch(uint16_t handle)
{
    link_t *l = link_find(handle);
    if (l != NULL) {
        l->last_activity_ms = ble_now_ms();
    }
}

// Device Status 的內容：[電量, major, minor, patch, 位址 6 bytes（最高位元組在前）, 旗標, 滿杯 mL（uint16 LE）]，
// 回傳長度（13；沒有位址時 4）。滿杯 mL 讀 cup_state.c 的電子秤對照表（另一個 task 改表時最多讀到一次舊值，只是顯示用）
static size_t status_fill(uint8_t battery, uint8_t st[CUP_STATUS_LEN])
{
    return cup_status_encode(battery, CUP_FW_MAJOR, CUP_FW_MINOR, CUP_FW_PATCH,
                             s_addr_valid ? s_addr_le : NULL, s_status_flags, cup_water_full_ml(), st);
}

static void put_u32(uint8_t *p, uint32_t v)
{
    p[0] = v & 0xFF;
    p[1] = (v >> 8) & 0xFF;
    p[2] = (v >> 16) & 0xFF;
    p[3] = (v >> 24) & 0xFF;
}

/* ========================================================================== */
/*  喝水目標（0.9.1 起）：App 從 server 拿到每日目標，連線後寫進 …0006，水杯存在 flash，                       */
/*  沒再寫就一直用上次的值                                                       */
/* ========================================================================== */
#define GOAL_NVS_NS         "cupgoal"
static volatile uint32_t s_goal;   // packed（見 cup_state.h）：低 16 bits = 每日目標 ml、高 16 bits = 杯子容量 ml；
                                   // 0 = App 從沒寫過；每日目標 0、容量 ≠ 0 = 目標已清除

static void goal_load(void)
{
    nvs_handle_t h;
    uint32_t v = 0;
    if (nvs_open(GOAL_NVS_NS, NVS_READONLY, &h) == ESP_OK) {
        if (nvs_get_u32(h, "goal", &v) != ESP_OK) {
            v = 0;
        }
        nvs_close(h);
    }
    s_goal = v;
    if (cup_goal_daily_ml(v)) {
        printf("[目標] 每日目標 %u ml、杯子容量 %u ml（flash）\n", (unsigned)cup_goal_daily_ml(v), (unsigned)cup_goal_cup_ml(v));
    } else if (v) {
        printf("[目標] 目標已清除（不做喝水提醒），杯子容量 %u ml（flash）\n", (unsigned)cup_goal_cup_ml(v));
    } else {
        printf("[目標] App 還沒設定喝水目標（不做喝水提醒）\n");
    }
}

static void goal_save(uint32_t v)
{
    nvs_handle_t h;
    if (nvs_open(GOAL_NVS_NS, NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u32(h, "goal", v);
        nvs_commit(h);
        nvs_close(h);
    }
}

void ble_cup_goal(uint16_t *daily_ml, uint16_t *cup_ml)
{
    uint32_t v = s_goal;
    *daily_ml = cup_goal_daily_ml(v);
    *cup_ml = cup_goal_cup_ml(v);
}

/* ========================================================================== */
/*  GATT                                                                        */
/* ========================================================================== */
static int chr_access(uint16_t conn_handle, uint16_t attr_handle,
                      struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    int which = (int)(intptr_t)arg;
    link_touch(conn_handle);   // 有讀寫就不是閒置連線

    if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR) {
        if (which == CHR_STATUS) {
            uint8_t st[CUP_STATUS_LEN];
            size_t st_len = status_fill(s_battery, st);
            return os_mbuf_append(ctxt->om, st, (uint16_t)st_len) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
        }
        if (which == CHR_GOAL) {
            uint8_t g[4];
            cup_goal_encode(s_goal, g);   // 清除後 = 00 00 + 容量；從沒寫過 = 00 00 00 00
            return os_mbuf_append(ctxt->om, g, sizeof(g)) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
        }
        return BLE_ATT_ERR_READ_NOT_PERMITTED;
    }

    if (ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR && which == CHR_TOOL) {
        // 藍牙校正的指令：一行文字（最多 63 bytes），交給 tool_cmd 的 task 處理
        uint8_t line[64];
        uint16_t len = 0;
        if (OS_MBUF_PKTLEN(ctxt->om) == 0 || OS_MBUF_PKTLEN(ctxt->om) > sizeof(line) - 1) {
            return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
        }
        if (ble_hs_mbuf_to_flat(ctxt->om, line, sizeof(line), &len) != 0) {
            return BLE_ATT_ERR_UNLIKELY;
        }
        tool_cmd_ble_line(line, len);
        return 0;
    }

    if (ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR) {
        uint8_t buf[8];
        uint16_t len = 0;
        if (OS_MBUF_PKTLEN(ctxt->om) > sizeof(buf)) {
            return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
        }
        if (ble_hs_mbuf_to_flat(ctxt->om, buf, sizeof(buf), &len) != 0) {
            return BLE_ATT_ERR_UNLIKELY;
        }
        if (which == CHR_TIME) {
            if (len != 4) {
                return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
            }
            uint32_t ts = (uint32_t)buf[0] | ((uint32_t)buf[1] << 8) |
                          ((uint32_t)buf[2] << 16) | ((uint32_t)buf[3] << 24);
            struct timeval tv = { .tv_sec = (time_t)ts, .tv_usec = 0 };
            settimeofday(&tv, NULL);
            time_t t = (time_t)ts;
            struct tm tm_local;
            localtime_r(&t, &tm_local);
            printf("[BLE] 對時完成：Unix %" PRIu32 "（UTC %04d-%02d-%02d %02d:%02d:%02d）\n", ts,
                   tm_local.tm_year + 1900, tm_local.tm_mon + 1, tm_local.tm_mday,
                   tm_local.tm_hour, tm_local.tm_min, tm_local.tm_sec);
            s_time_sync_count++;   // 主迴圈看到計數變了，就幫對時前的事件換算時間
            return 0;
        }
        if (which == CHR_GOAL) {
            // 4 bytes：每日目標 ml（uint16 LE）+ 杯子容量 ml（uint16 LE）。每日目標 0 = 清除目標（0.9.2 起）。
            // 錯誤碼（App 靠這個分辨）：長度不對 → 0x0D Invalid Attribute Value Length；
            // 數值超出範圍 → 0x0E Unlikely Error（和 0.9.1 一樣；0.9.1 收到目標 0 也是回 0x0E）
            uint32_t v = 0;
            cup_goal_result_t r = cup_goal_decode(buf, len, &v);
            if (r == CUP_GOAL_BAD_LEN) {
                return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
            }
            uint16_t goal = (uint16_t)(buf[0] | (buf[1] << 8));
            uint16_t cup = (uint16_t)(buf[2] | (buf[3] << 8));
            if (r != CUP_GOAL_OK) {
                printf("[目標] App 寫的值不合理（每日 %u ml、杯子 %u ml），不採用\n", (unsigned)goal, (unsigned)cup);
                return BLE_ATT_ERR_UNLIKELY;
            }
            if (v != s_goal) {
                s_goal = v;     // 主迴圈下一輪（≤ 250 ms）就會看到：清除 → 黃燈馬上停
                goal_save(v);   // 只有變了才寫 flash（App 每次連線都會寫）
                if (goal) {
                    printf("[目標] App 設定：每日目標 %u ml、杯子容量 %u ml（已存 flash）\n", (unsigned)goal, (unsigned)cup);
                } else {
                    printf("[目標] App 清除目標（不做喝水提醒），杯子容量 %u ml（已存 flash）\n", (unsigned)cup);
                }
            }
            return 0;
        }
        if (which == CHR_ACK) {
            if (len < 1) {
                return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
            }
            s_ack_count++;
            // 3 bytes [0x07, seq 低 8 bits, seq 高 3 bits] = 確認收到某一筆 DRINK_EVENT；
            // 其他（舊 App 的 1 byte [0x01]）只計數
            if (len == 3 && buf[0] == MSG_DRINK_EVT && s_evt_ack_q != NULL) {
                uint16_t seq = (uint16_t)(buf[1] | ((buf[2] & 0x07) << 8));
                if (xQueueSend(s_evt_ack_q, &seq, 0) != pdTRUE) {
                    printf("[BLE] 事件 ACK 佇列滿了，seq %u 的 ACK 丟掉（之後會重送）\n", (unsigned)seq);
                }
            }
            return 0;
        }
        return BLE_ATT_ERR_WRITE_NOT_PERMITTED;
    }

    return BLE_ATT_ERR_UNLIKELY;
}

static const struct ble_gatt_svc_def k_svcs[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &k_svc_uuid.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                .uuid = &k_time_uuid.u,
                .access_cb = chr_access,
                .arg = (void *)CHR_TIME,
                .flags = BLE_GATT_CHR_F_WRITE,
            },
            {
                .uuid = &k_data_uuid.u,
                .access_cb = chr_access,
                .arg = (void *)CHR_DATA,
                .flags = BLE_GATT_CHR_F_NOTIFY,
                .val_handle = &s_data_handle,
            },
            {
                .uuid = &k_ack_uuid.u,
                .access_cb = chr_access,
                .arg = (void *)CHR_ACK,
                .flags = BLE_GATT_CHR_F_WRITE,
            },
            {
                .uuid = &k_status_uuid.u,
                .access_cb = chr_access,
                .arg = (void *)CHR_STATUS,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY,
                .val_handle = &s_status_handle,
            },
            {
                .uuid = &k_goal_uuid.u,
                .access_cb = chr_access,
                .arg = (void *)CHR_GOAL,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_WRITE,
            },
            { 0 },
        },
    },
    {
        // 藍牙校正（0.8.0 起）：Write 一行指令、Notify 一行 @ 回覆
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &k_tool_svc_uuid.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                .uuid = &k_tool_chr_uuid.u,
                .access_cb = chr_access,
                .arg = (void *)CHR_TOOL,
                .flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_NOTIFY,
                .val_handle = &s_tool_handle,
            },
            { 0 },
        },
    },
    { 0 },
};

/* ========================================================================== */
/*  GAP                                                                         */
/* ========================================================================== */
static int gap_event(struct ble_gap_event *event, void *arg)
{
    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status == 0) {
            uint16_t h = event->connect.conn_handle;
            for (int i = 0; i < MAX_LINKS; i++) {
                if (s_links[i].handle == BLE_HS_CONN_HANDLE_NONE) {
                    s_links[i] = (link_t){ .handle = h, .last_activity_ms = ble_now_ms() };
                    break;
                }
            }
            printf("[BLE] 裝置已連線（目前 %d 條連線）\n", link_count());
            if (s_low_power) {
                request_conn_params(h);   // 休眠中連上：直接用省電參數
            }
        }
        adv_update();   // 還能再連一條、而且醒著 → 繼續廣播給電腦的校正工具
        return 0;

    case BLE_GAP_EVENT_DISCONNECT: {
        uint16_t h = event->disconnect.conn.conn_handle;
        link_t *l = link_find(h);
        bool was_tool = l != NULL && l->tool_sub;
        if (l != NULL) {
            l->handle = BLE_HS_CONN_HANDLE_NONE;
            l->data_sub = l->status_sub = l->tool_sub = false;
        }
        printf("[BLE] 裝置已斷線（原因 0x%x），剩 %d 條連線\n", event->disconnect.reason, link_count());
        ble_ota_on_disconnect(h);   // 正在藍牙更新的那條斷了：取消，舊韌體不受影響
        if (was_tool) {
            tool_cmd_ble_disconnected();   // 藍牙校正：停止送 @LIVE
        }
        adv_update();
        return 0;
    }

    case BLE_GAP_EVENT_ADV_COMPLETE:
        adv_update();
        return 0;

    case BLE_GAP_EVENT_SUBSCRIBE: {
        link_t *l = link_find(event->subscribe.conn_handle);
        if (l == NULL) {
            return 0;
        }
        l->last_activity_ms = ble_now_ms();
        bool on = event->subscribe.cur_notify;
        if (event->subscribe.attr_handle == s_data_handle) {
            l->data_sub = on;
            if (on) {
                s_subscribe_count++;
            }
            printf("[BLE] Data Notify %s\n", on ? "已訂閱，開始送資料" : "取消訂閱");
        } else if (event->subscribe.attr_handle == s_status_handle) {
            l->status_sub = on;
        } else if (event->subscribe.attr_handle == s_tool_handle) {
            l->tool_sub = on;
            printf("[BLE] 校正工具%s\n", on ? "用藍牙連上了" : "取消訂閱");
            if (!on) {
                tool_cmd_ble_disconnected();
            }
        }
        return 0;
    }

    case BLE_GAP_EVENT_CONN_UPDATE:
        if (event->conn_update.status == 0) {
            struct ble_gap_conn_desc desc;
            if (ble_gap_conn_find(event->conn_update.conn_handle, &desc) == 0) {
                printf("[BLE] 連線間隔 %.1f ms\n", desc.conn_itvl * 1.25);
            }
        }
        return 0;

    case BLE_GAP_EVENT_MTU:
        printf("[BLE] MTU = %d\n", event->mtu.value);
        return 0;

    default:
        return 0;
    }
}

static void advertise(void)
{
    // 廣播封包：flags(3) + 128-bit Service UUID(18) = 21 bytes；名稱放 scan response
    struct ble_hs_adv_fields fields;
    memset(&fields, 0, sizeof(fields));
    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    fields.uuids128 = &k_svc_uuid;
    fields.num_uuids128 = 1;
    fields.uuids128_is_complete = 1;
    int rc = ble_gap_adv_set_fields(&fields);
    if (rc != 0) {
        printf("[BLE] 設定廣播資料失敗 rc=%d\n", rc);
        return;
    }

    struct ble_hs_adv_fields rsp;
    memset(&rsp, 0, sizeof(rsp));
    rsp.name = (uint8_t *)s_name;
    rsp.name_len = strlen(s_name);
    rsp.name_is_complete = 1;
    rc = ble_gap_adv_rsp_set_fields(&rsp);
    if (rc != 0) {
        printf("[BLE] 設定 scan response 失敗 rc=%d\n", rc);
        return;
    }

    struct ble_gap_adv_params params;
    memset(&params, 0, sizeof(params));
    params.conn_mode = BLE_GAP_CONN_MODE_UND;
    params.disc_mode = BLE_GAP_DISC_MODE_GEN;
    if (link_count() > 0) {
        params.itvl_min = ADV_CONNECTED_ITVL;   // 已經有連線（醒著才會廣播）：給電腦的校正工具連
        params.itvl_max = ADV_CONNECTED_ITVL;
    } else if (s_low_power) {
        params.itvl_min = ADV_DOZE_ITVL;        // 休眠時放慢廣播省電，但不能慢到找不到（見 ADV_DOZE_ITVL）
        params.itvl_max = ADV_DOZE_ITVL;
    }                                           // 0 = NimBLE 預設的快速廣播
    rc = ble_gap_adv_start(s_own_addr_type, NULL, BLE_HS_FOREVER, &params, gap_event, NULL);
    if (rc != 0 && rc != BLE_HS_EALREADY) {
        printf("[BLE] 開始廣播失敗 rc=%d\n", rc);
    }
}

// 要不要廣播（0.9.0 起）：
//   沒有連線            → 廣播（醒著快速、休眠 152.5 ms）
//   1 條連線、醒著      → 廣播（100 ms），電腦的校正工具連得上，手機 App 不用斷
//   1 條連線、休眠中    → 不廣播（不為了偶爾才開的工具多耗電；拿起水杯晃一下就會醒來廣播）
//   2 條連線（滿了）    → 不廣播
static void adv_update(void)
{
    if (!s_started) {
        return;
    }
    int n = link_count();
    ble_gap_adv_stop();   // 間隔可能變了：先停再用新的參數開始
    if (n == 0 || (n < MAX_LINKS && !s_low_power)) {
        advertise();
    }
}

static void on_sync(void)
{
    if (ble_hs_util_ensure_addr(0) != 0 || ble_hs_id_infer_auto(0, &s_own_addr_type) != 0) {
        printf("[BLE] 取得 BLE 位址失敗\n");
        return;
    }
    uint8_t addr[6] = { 0 };
    int rc = ble_hs_id_copy_addr(s_own_addr_type, addr, NULL);   // addr[0] 是最低位元組
    if (rc == 0) {
        memcpy(s_addr_le, addr, sizeof(s_addr_le));
        s_addr_valid = true;   // Device Status 從這裡開始帶位址（10 bytes）
    } else {
        printf("[BLE] 讀不到 BLE 位址 rc=%d，Device Status 不帶位址（只有 4 bytes）\n", rc);
    }
    snprintf(s_name, sizeof(s_name), "SmartCup-%02X%02X", addr[1], addr[0]);
    ble_svc_gap_device_name_set(s_name);
    s_started = true;
    printf("[BLE] 開始廣播：%s（位址 %02X:%02X:%02X:%02X:%02X:%02X）\n", s_name,
           addr[5], addr[4], addr[3], addr[2], addr[1], addr[0]);
    advertise();
}

static void on_reset(int reason)
{
    printf("[BLE] NimBLE 重置，原因 %d\n", reason);
}

static void host_task(void *param)
{
    nimble_port_run();   // nimble_port_stop() 之前不會返回
    nimble_port_freertos_deinit();
}

esp_err_t ble_cup_init(void)
{
    // NVS（BLE 控制器存 PHY 校正資料要用）已經在 app_main 一開始初始化過
    // 連線表全部設成「空的」（static 變數初始是 0，但 0 也可能是一條有效連線的編號）
    for (int i = 0; i < MAX_LINKS; i++) {
        s_links[i].handle = BLE_HS_CONN_HANDLE_NONE;
    }
    s_evt_ack_q = xQueueCreate(EVT_ACK_QUEUE_LEN, sizeof(uint16_t));
    if (s_evt_ack_q == NULL) {
        return ESP_ERR_NO_MEM;
    }
    goal_load();

    esp_err_t err = nimble_port_init();
    if (err != ESP_OK) {
        return err;
    }
    // NimBLE 自己的 log 很多，會把序列埠表格打亂，只留警告以上
    esp_log_level_set("NimBLE", ESP_LOG_WARN);

    ble_hs_cfg.sync_cb = on_sync;
    ble_hs_cfg.reset_cb = on_reset;

    ble_svc_gap_init();
    ble_svc_gatt_init();
    ble_ota_init();
    int rc = ble_gatts_count_cfg(k_svcs);
    if (rc == 0) {
        rc = ble_gatts_add_svcs(k_svcs);
    }
    // 藍牙更新韌體（0.7.0 起，獨立的 service，手機 App 不受影響）
    if (rc == 0) {
        rc = ble_gatts_count_cfg(ble_ota_services());
    }
    if (rc == 0) {
        rc = ble_gatts_add_svcs(ble_ota_services());
    }
    if (rc != 0) {
        printf("[BLE] 註冊 GATT 服務失敗 rc=%d\n", rc);
        return ESP_FAIL;
    }
    ble_svc_gap_device_name_set("SmartCup");   // sync 後會換成 SmartCup-XXXX

    nimble_port_freertos_init(host_task);
    return ESP_OK;
}

/* ========================================================================== */
/*  送資料                                                                      */
/* ========================================================================== */
// 送出成功（交給 NimBLE）回傳 true；沒連線、沒訂閱或記憶體不足回傳 false
// 送給每一條有訂閱的連線（通常只有手機 App）。至少送出一條就回傳 true
static bool notify_data_ts(uint8_t type, uint32_t value, uint32_t timestamp)
{
    uint8_t buf[DATA_LEN];
    buf[0] = type;
    put_u32(&buf[1], value);
    put_u32(&buf[5], timestamp);
    bool sent = false;
    for (int i = 0; i < MAX_LINKS; i++) {
        uint16_t conn = s_links[i].handle;
        if (conn == BLE_HS_CONN_HANDLE_NONE || !s_links[i].data_sub) {
            continue;
        }
        struct os_mbuf *om = ble_hs_mbuf_from_flat(buf, sizeof(buf));
        if (om != NULL && ble_gatts_notify_custom(conn, s_data_handle, om) == 0) {   // om 由 NimBLE 釋放
            s_notify_count++;
            sent = true;
        }
    }
    return sent;
}

static void notify_data(uint8_t type, uint32_t value)
{
    (void)notify_data_ts(type, value, (uint32_t)time(NULL));   // 對時前是開機後的秒數
}

static int16_t to_deci(float deg, float limit)
{
    if (deg > limit) deg = limit;
    if (deg < -limit) deg = -limit;
    return (int16_t)lroundf(deg * 10.0f);
}

// 水位 % → WATER（0x02）、WATER_LIVE（0x08）共用的 value：bits 24..0 = 25-bit 分數，bits 28..25 = 刻度 0～10
static uint32_t water_value(float pct)
{
    if (pct < 0.0f) pct = 0.0f;
    if (pct > 100.0f) pct = 100.0f;
    uint32_t fill25 = (uint32_t)lroundf(pct / 100.0f * (float)FILL25_MAX);
    if (fill25 > FILL25_MAX) fill25 = FILL25_MAX;
    uint32_t level = (uint32_t)lroundf(pct / 10.0f);
    return fill25 | (level << 25);
}

void ble_cup_send_water(float pct)
{
    notify_data(MSG_WATER, water_value(pct));
}

void ble_cup_send_water_live(float pct)
{
    notify_data(MSG_WATER_LIVE, water_value(pct));
}

void ble_cup_send_detect(uint32_t value)
{
    notify_data(MSG_DETECT, value);
}

void ble_cup_send_raw(uint16_t count)
{
    notify_data(MSG_RAW, count);
}

void ble_cup_send_pose(float tilt_deg, uint8_t pose, bool moving)
{
    uint32_t tilt = (uint32_t)to_deci(tilt_deg < 0 ? 0 : tilt_deg, 180.0f);
    notify_data(MSG_POSE, (tilt & 0xFFFF) | ((uint32_t)pose << 16) | ((uint32_t)(moving ? 1 : 0) << 24));
}

void ble_cup_send_attitude(float pitch_deg, float roll_deg)
{
    uint16_t p = (uint16_t)to_deci(pitch_deg, 180.0f);
    uint16_t r = (uint16_t)to_deci(roll_deg, 180.0f);
    notify_data(MSG_ATTITUDE, (uint32_t)p | ((uint32_t)r << 16));
}

void ble_cup_set_battery(uint8_t pct)
{
    ble_cup_set_status(pct, s_status_flags);
}

void ble_cup_set_status(uint8_t pct, uint8_t flags)
{
    if (pct == s_battery && flags == s_status_flags) {
        return;
    }
    s_battery = pct;
    s_status_flags = flags;   // 電量或充電狀態一變就 Notify（不等下一次量測週期）
    ble_cup_refresh_status();
}

void ble_cup_refresh_status(void)
{
    uint8_t st[CUP_STATUS_LEN];
    size_t st_len = status_fill(s_battery, st);
    for (int i = 0; i < MAX_LINKS; i++) {
        uint16_t conn = s_links[i].handle;
        if (conn == BLE_HS_CONN_HANDLE_NONE || !s_links[i].status_sub) {
            continue;
        }
        struct os_mbuf *om = ble_hs_mbuf_from_flat(st, (uint16_t)st_len);
        if (om != NULL) {
            ble_gatts_notify_custom(conn, s_status_handle, om);
        }
    }
}

void ble_cup_send_state(uint8_t state, uint32_t seconds_in_state)
{
    if (seconds_in_state > 0xFFFFFF) {
        seconds_in_state = 0xFFFFFF;
    }
    notify_data(MSG_STATE, (uint32_t)state | (seconds_in_state << 8));
}

bool ble_cup_send_drink_event(uint32_t value, uint32_t timestamp)
{
    return notify_data_ts(MSG_DRINK_EVT, value, timestamp);
}

bool ble_cup_take_event_ack(uint16_t *seq)
{
    return s_evt_ack_q != NULL && xQueueReceive(s_evt_ack_q, seq, 0) == pdTRUE;
}

uint32_t ble_cup_time_sync_count(void)
{
    return s_time_sync_count;
}

bool ble_cup_tool_notify(const char *line)
{
    bool sent = false;
    for (int i = 0; i < MAX_LINKS; i++) {   // 訂閱藍牙校正的連線（電腦的校正工具）
        uint16_t conn = s_links[i].handle;
        if (conn == BLE_HS_CONN_HANDLE_NONE || !s_links[i].tool_sub) {
            continue;
        }
        size_t len = strlen(line);
        uint16_t mtu = ble_att_mtu(conn);
        if (mtu > 3 && len > (size_t)(mtu - 3)) {
            len = mtu - 3;   // 一個 Notify 放不下就截掉（@ 回覆最長約 130 bytes，MTU 通常 ≥ 185）
        }
        struct os_mbuf *om = ble_hs_mbuf_from_flat(line, (uint16_t)len);
        if (om != NULL && ble_gatts_notify_custom(conn, s_tool_handle, om) == 0) {   // om 由 NimBLE 釋放
            sent = true;
        }
    }
    return sent;
}

static void request_all_conn_params(void)
{
    for (int i = 0; i < MAX_LINKS; i++) {
        uint16_t conn = s_links[i].handle;
        if (conn != BLE_HS_CONN_HANDLE_NONE) {
            request_conn_params(conn);
        }
    }
}

void ble_cup_set_ota_mode(bool on)
{
    if (s_ota_mode == on) {
        return;
    }
    s_ota_mode = on;
    if (s_started) {
        request_all_conn_params();
    }
}

uint8_t ble_cup_battery(void)
{
    return s_battery;
}

bool ble_cup_external_power(void)
{
    uint8_t f = s_status_flags;
    return (f & CUP_STATUS_FLAG_CHARGING_KNOWN) && (f & CUP_STATUS_FLAG_CHARGING);
}

void ble_cup_set_low_power(bool on)
{
    if (s_low_power == on) {
        return;
    }
    s_low_power = on;
    if (!s_started) {
        return;
    }
    request_all_conn_params();
    adv_update();   // 休眠：有連線就停止廣播、沒連線改用休眠的間隔；醒來：恢復
}

uint32_t ble_cup_subscribe_count(void)
{
    return s_subscribe_count;
}

void ble_cup_check_idle(void)
{
    if (!s_started || ble_ota_active() || tool_cmd_active()) {
        return;
    }
    uint32_t now = ble_now_ms();
    for (int i = 0; i < MAX_LINKS; i++) {
        link_t *l = &s_links[i];
        uint16_t conn = l->handle;
        if (conn == BLE_HS_CONN_HANDLE_NONE || l->data_sub || now - l->last_activity_ms < BLE_IDLE_LINK_MS) {
            continue;
        }
        l->last_activity_ms = now;   // 斷線事件來之前不要重複送
        printf("[BLE] 連線閒置超過 %d 秒（沒有訂閱 App 資料、校正工具和藍牙更新都沒在用），斷開\n",
               BLE_IDLE_LINK_MS / 1000);
        ble_gap_terminate(conn, BLE_ERR_REM_USER_CONN_TERM);
    }
}

void ble_cup_shutdown(void)
{
    if (!s_started) {
        return;
    }
    s_started = false;   // 之後不再自動重新廣播
    for (int i = 0; i < MAX_LINKS; i++) {
        uint16_t conn = s_links[i].handle;
        if (conn != BLE_HS_CONN_HANDLE_NONE) {
            ble_gap_terminate(conn, BLE_ERR_REM_USER_CONN_TERM);
        }
    }
    // 等斷線事件送出去（最多 300 ms）
    for (int i = 0; i < 30 && link_count() > 0; i++) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    ble_gap_adv_stop();
}

ble_cup_state_t ble_cup_state(void)
{
    if (!s_started) return BLE_CUP_OFF;
    if (link_count() == 0) return BLE_CUP_ADVERTISING;
    for (int i = 0; i < MAX_LINKS; i++) {
        if (s_links[i].handle != BLE_HS_CONN_HANDLE_NONE && s_links[i].data_sub) {
            return BLE_CUP_SUBSCRIBED;   // 手機 App 連著（有訂閱資料）
        }
    }
    return BLE_CUP_CONNECTED;
}

const char *ble_cup_name(void)
{
    return s_name;
}

uint32_t ble_cup_notify_count(void)
{
    return s_notify_count;
}

uint32_t ble_cup_ack_count(void)
{
    return s_ack_count;
}
