/*
 * Charybdis BLE-to-USB HID Dongle
 *
 * Connects to a ZMK keyboard over BLE, forwards as a composite USB HID device
 * (keyboard + consumer + mouse for trackball).
 *
 * See README.md for architecture overview.
 */

#include <zephyr/kernel.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/uuid.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/usb/usb_device.h>
#include <zephyr/usb/class/usb_hid.h>
#include <zephyr/settings/settings.h>

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(dongle, LOG_LEVEL_INF);

/* ================================================================
 * Configuration
 * ================================================================ */

#ifndef DONGLE_TARGET_NAME
#define DONGLE_TARGET_NAME "Charybdis"
#endif

/* HID report IDs for USB output (must match descriptor below) */
#define REPORT_ID_KEYBOARD 0x01
#define REPORT_ID_CONSUMER 0x02
#define REPORT_ID_MOUSE    0x03

#define KEYBOARD_REPORT_SIZE 8
#define CONSUMER_REPORT_SIZE 12
#define MOUSE_REPORT_SIZE    9
#define MAX_REPORT_SIZE      13

#define CONN_PARAM_FAST BT_LE_CONN_PARAM(6, 6, 0, 400)
#define CONNECT_TIMEOUT_S 10

/* HID report descriptor — keyboard (HKRO) + consumer (FULL) + mouse (hi-res scroll) */
static const uint8_t hid_report_desc[] = {
    /* Keyboard (Report ID 1) */
    0x05, 0x01, 0x09, 0x06, 0xA1, 0x01, 0x85, 0x01,
    0x05, 0x07, 0x19, 0xE0, 0x29, 0xE7, 0x15, 0x00,
    0x25, 0x01, 0x75, 0x01, 0x95, 0x08, 0x81, 0x02,
    0x05, 0x07, 0x75, 0x08, 0x95, 0x01, 0x81, 0x03,
    0x05, 0x07, 0x15, 0x00, 0x26, 0xFF, 0x00, 0x19,
    0x00, 0x29, 0xFF, 0x75, 0x08, 0x95, 0x06, 0x81,
    0x00, 0xC0,
    /* Consumer (Report ID 2) */
    0x05, 0x0C, 0x09, 0x01, 0xA1, 0x01, 0x85, 0x02,
    0x05, 0x0C, 0x15, 0x00, 0x26, 0xFF, 0x0F, 0x19,
    0x00, 0x2A, 0xFF, 0x0F, 0x75, 0x10, 0x95, 0x06,
    0x81, 0x00, 0xC0,
    /* Mouse (Report ID 3) — with Resolution Multiplier for hi-res scroll */
    0x05, 0x01,                   /* Usage Page (Generic Desktop) */
    0x09, 0x02,                   /* Usage (Mouse) */
    0xA1, 0x01,                   /* Collection (Application) */
    0x85, 0x03,                   /*   Report ID (3) */
    0x09, 0x01,                   /*   Usage (Pointer) */
    0xA1, 0x00,                   /*   Collection (Physical) */
    /* Buttons (5 + 3 pad) */
    0x05, 0x09,                   /*     Usage Page (Button) */
    0x19, 0x01,                   /*     Usage Minimum (1) */
    0x29, 0x05,                   /*     Usage Maximum (5) */
    0x15, 0x00,                   /*     Logical Minimum (0) */
    0x25, 0x01,                   /*     Logical Maximum (1) */
    0x75, 0x01,                   /*     Report Size (1) */
    0x95, 0x05,                   /*     Report Count (5) */
    0x81, 0x02,                   /*     Input (Data,Var,Abs) */
    0x75, 0x03,                   /*     Report Size (3) */
    0x95, 0x01,                   /*     Report Count (1) */
    0x81, 0x03,                   /*     Input (Const) */
    /* X, Y — 16-bit signed */
    0x05, 0x01,                   /*     Usage Page (Generic Desktop) */
    0x09, 0x30,                   /*     Usage (X) */
    0x09, 0x31,                   /*     Usage (Y) */
    0x16, 0x00, 0x80,             /*     Logical Minimum (-32768) */
    0x26, 0xFF, 0x7F,             /*     Logical Maximum (32767) */
    0x75, 0x10,                   /*     Report Size (16) */
    0x95, 0x02,                   /*     Report Count (2) */
    0x81, 0x06,                   /*     Input (Data,Var,Rel) */
    /* Vertical scroll + Resolution Multiplier */
    0xA1, 0x02,                   /*     Collection (Logical) */
    0x09, 0x48,                   /*       Usage (Resolution Multiplier) */
    0x15, 0x00,                   /*       Logical Minimum (0) */
    0x25, 0x01,                   /*       Logical Maximum (1) */
    0x35, 0x01,                   /*       Physical Minimum (1) */
    0x45, 0x78,                   /*       Physical Maximum (120) */
    0x75, 0x02,                   /*       Report Size (2) */
    0x95, 0x01,                   /*       Report Count (1) */
    0xB1, 0x02,                   /*       Feature (Data,Var,Abs) */
    0x09, 0x38,                   /*       Usage (Wheel) */
    0x16, 0x00, 0x80,             /*       Logical Minimum (-32768) */
    0x26, 0xFF, 0x7F,             /*       Logical Maximum (32767) */
    0x35, 0x00,                   /*       Physical Minimum (0) */
    0x45, 0x00,                   /*       Physical Maximum (0) */
    0x75, 0x10,                   /*       Report Size (16) */
    0x95, 0x01,                   /*       Report Count (1) */
    0x81, 0x06,                   /*       Input (Data,Var,Rel) */
    0xC0,                         /*     End Collection */
    /* Horizontal scroll + Resolution Multiplier */
    0xA1, 0x02,                   /*     Collection (Logical) */
    0x09, 0x48,                   /*       Usage (Resolution Multiplier) */
    0x15, 0x00,                   /*       Logical Minimum (0) */
    0x25, 0x01,                   /*       Logical Maximum (1) */
    0x35, 0x01,                   /*       Physical Minimum (1) */
    0x45, 0x78,                   /*       Physical Maximum (120) */
    0x75, 0x02,                   /*       Report Size (2) */
    0x95, 0x01,                   /*       Report Count (1) */
    0xB1, 0x02,                   /*       Feature (Data,Var,Abs) */
    0x05, 0x0C,                   /*       Usage Page (Consumer) */
    0x0A, 0x38, 0x02,             /*       Usage (AC Pan) */
    0x16, 0x00, 0x80,             /*       Logical Minimum (-32768) */
    0x26, 0xFF, 0x7F,             /*       Logical Maximum (32767) */
    0x35, 0x00,                   /*       Physical Minimum (0) */
    0x45, 0x00,                   /*       Physical Maximum (0) */
    0x75, 0x10,                   /*       Report Size (16) */
    0x95, 0x01,                   /*       Report Count (1) */
    0x81, 0x06,                   /*       Input (Data,Var,Rel) */
    0xC0,                         /*     End Collection */
    /* Feature report padding (4 bits to complete the byte) */
    0x75, 0x04,                   /*     Report Size (4) */
    0x95, 0x01,                   /*     Report Count (1) */
    0xB1, 0x03,                   /*     Feature (Const) */
    0xC0,                         /*   End Collection (Physical) */
    0xC0,                         /*  End Collection (Application) */
};

/* Hi-res scroll: Resolution Multiplier = 120 when enabled */
#define HIRES_MULTIPLIER 120

/* ================================================================
 * USB HID — report accumulation and output
 * ================================================================ */

static const struct device *hid_dev;
static volatile bool usb_ready;

/* Feature report for mouse Report ID 3: v_mult(2) + h_mult(2) + pad(4) = 1 byte */
static uint8_t mouse_feature_report;

static inline bool hires_scroll_v(void) { return (mouse_feature_report & 0x03) != 0; }
static inline bool hires_scroll_h(void) { return (mouse_feature_report & 0x0C) != 0; }

static uint8_t pending_kb[KEYBOARD_REPORT_SIZE];
static uint8_t pending_consumer[CONSUMER_REPORT_SIZE];

struct mouse_accum {
    uint8_t buttons;
    int32_t d_x, d_y, d_scroll_y, d_scroll_x;
};
static struct mouse_accum pending_mouse;

static bool dirty_kb, dirty_consumer, dirty_mouse;

static void flush_next_report(void);

static void usb_hid_ready(const struct device *dev)
{
    usb_ready = true;
    flush_next_report();
}

static int on_get_report(const struct device *dev, struct usb_setup_packet *setup,
                         int32_t *len, uint8_t **data)
{
    uint8_t report_type = (setup->wValue >> 8) & 0xFF;
    uint8_t report_id = setup->wValue & 0xFF;

    /* Feature report (type 3) for mouse report ID */
    if (report_type == 3 && report_id == REPORT_ID_MOUSE) {
        *data = &mouse_feature_report;
        *len = 1;
        return 0;
    }
    return -ENOTSUP;
}

static int on_set_report(const struct device *dev, struct usb_setup_packet *setup,
                         int32_t *len, uint8_t **data)
{
    uint8_t report_type = (setup->wValue >> 8) & 0xFF;
    uint8_t report_id = setup->wValue & 0xFF;

    if (report_type == 3 && report_id == REPORT_ID_MOUSE && *len >= 1) {
        mouse_feature_report = (*data)[0];
        LOG_INF("Hi-res scroll: v=%d h=%d", hires_scroll_v(), hires_scroll_h());
        return 0;
    }
    return -ENOTSUP;
}

static const struct hid_ops usb_hid_ops = {
    .int_in_ready = usb_hid_ready,
    .get_report = on_get_report,
    .set_report = on_set_report,
};

static void hid_write_report(uint8_t report_id, const uint8_t *body, uint16_t len)
{
    uint8_t buf[MAX_REPORT_SIZE];
    buf[0] = report_id;
    memcpy(buf + 1, body, len);
    uint32_t wrote;
    usb_ready = false;
    hid_int_ep_write(hid_dev, buf, len + 1, &wrote);
}

static int16_t clamp16(int32_t v)
{
    if (v > 32767) return 32767;
    if (v < -32768) return -32768;
    return (int16_t)v;
}

static void flush_next_report(void)
{
    if (!usb_ready) return;
    if (dirty_kb) {
        dirty_kb = false;
        hid_write_report(REPORT_ID_KEYBOARD, pending_kb, KEYBOARD_REPORT_SIZE);
        return;
    }
    if (dirty_consumer) {
        dirty_consumer = false;
        hid_write_report(REPORT_ID_CONSUMER, pending_consumer, CONSUMER_REPORT_SIZE);
        return;
    }
    if (dirty_mouse) {
        dirty_mouse = false;
        uint8_t body[MOUSE_REPORT_SIZE];
        body[0] = pending_mouse.buttons;
        int16_t x = clamp16(pending_mouse.d_x);
        int16_t y = clamp16(pending_mouse.d_y);
        int32_t raw_sy = pending_mouse.d_scroll_y;
        int32_t raw_sx = pending_mouse.d_scroll_x;
        if (hires_scroll_v()) raw_sy *= HIRES_MULTIPLIER;
        if (hires_scroll_h()) raw_sx *= HIRES_MULTIPLIER;
        int16_t sy = clamp16(raw_sy);
        int16_t sx = clamp16(raw_sx);
        memcpy(&body[1], &x, 2);
        memcpy(&body[3], &y, 2);
        memcpy(&body[5], &sy, 2);
        memcpy(&body[7], &sx, 2);
        pending_mouse.d_x = 0;
        pending_mouse.d_y = 0;
        pending_mouse.d_scroll_y = 0;
        pending_mouse.d_scroll_x = 0;
        hid_write_report(REPORT_ID_MOUSE, body, MOUSE_REPORT_SIZE);
    }
}

static void queue_keyboard(const uint8_t *data, uint16_t len)
{
    if (len > KEYBOARD_REPORT_SIZE) len = KEYBOARD_REPORT_SIZE;
    memcpy(pending_kb, data, len);
    dirty_kb = true;
    flush_next_report();
}

static void queue_consumer(const uint8_t *data, uint16_t len)
{
    if (len > CONSUMER_REPORT_SIZE) len = CONSUMER_REPORT_SIZE;
    memcpy(pending_consumer, data, len);
    dirty_consumer = true;
    flush_next_report();
}

/* Queue mouse data in ZMK format (9 bytes: btn + 16-bit X/Y/scroll_y/scroll_x) */
static void queue_mouse_zmk(const uint8_t *data, uint16_t len)
{
    if (len < MOUSE_REPORT_SIZE) return;
    pending_mouse.buttons = data[0];
    int16_t x, y, sy, sx;
    memcpy(&x, &data[1], 2);
    memcpy(&y, &data[3], 2);
    memcpy(&sy, &data[5], 2);
    memcpy(&sx, &data[7], 2);
    pending_mouse.d_x += x;
    pending_mouse.d_y += y;
    pending_mouse.d_scroll_y += sy;
    pending_mouse.d_scroll_x += sx;
    dirty_mouse = true;
    flush_next_report();
}

static void release_all_keys(void)
{
    static const uint8_t z_kb[KEYBOARD_REPORT_SIZE] = {0};
    static const uint8_t z_con[CONSUMER_REPORT_SIZE] = {0};
    static const uint8_t z_ms[MOUSE_REPORT_SIZE] = {0};
    queue_keyboard(z_kb, sizeof(z_kb));
    queue_consumer(z_con, sizeof(z_con));
    queue_mouse_zmk(z_ms, sizeof(z_ms));
}

/* ================================================================
 * BLE device state
 * ================================================================ */

#define MAX_REPORTS 8
#define MAX_CHARS   8

struct report_info {
    uint16_t value_handle;
    uint8_t report_id;
    uint8_t report_type; /* 1=input */
};

struct ble_device {
    struct bt_conn *conn;
    bool secure;
    bt_addr_le_t peer_addr;

    /* GATT discovery state */
    struct bt_gatt_discover_params disc;
    struct bt_gatt_read_params read;
    uint16_t hid_start, hid_end;

    struct { uint16_t value_handle, end_handle; } chars[MAX_CHARS];
    int num_chars, char_idx;

    struct report_info reports[MAX_REPORTS];
    int num_reports;

    struct bt_gatt_subscribe_params subs[MAX_REPORTS];
};

static struct ble_device dev_kb;

static volatile bool connecting;
static struct bt_conn *pending_conn;
static int reconnect_attempts;

/* Forward declarations */
static void start_scan(void);

/* Work items */
static void retry_work_handler(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(retry_work, retry_work_handler);

static void reconnect_work_handler(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(reconnect_work, reconnect_work_handler);

static void connect_timeout_handler(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(connect_timeout_work, connect_timeout_handler);

static void request_security(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(security_work, request_security);

static bt_addr_le_t found_addr;
static void connect_work_handler(struct k_work *work);
static K_WORK_DEFINE(connect_work, connect_work_handler);

/* ================================================================
 * GATT notification handler
 * ================================================================ */

static uint8_t hid_notify_cb(struct bt_conn *conn,
                               struct bt_gatt_subscribe_params *params,
                               const void *data, uint16_t length)
{
    if (!data) return BT_GATT_ITER_STOP;
    if (conn != dev_kb.conn) return BT_GATT_ITER_STOP;

    /* Find report ID by matching subscription params */
    uint8_t report_id = 0;
    for (int i = 0; i < dev_kb.num_reports; i++) {
        if (&dev_kb.subs[i] == params) {
            report_id = dev_kb.reports[i].report_id;
            break;
        }
    }

    switch (report_id) {
    case REPORT_ID_KEYBOARD: queue_keyboard(data, length); break;
    case REPORT_ID_CONSUMER: queue_consumer(data, length); break;
    case REPORT_ID_MOUSE:    queue_mouse_zmk(data, length); break;
    }

    return BT_GATT_ITER_CONTINUE;
}

/* ================================================================
 * GATT discovery chain
 *
 * subscribe_reports ← report_ref_read ← char_discover ← svc_discover
 * ================================================================ */

static struct bt_uuid_16 hid_svc_uuid = BT_UUID_INIT_16(0x1812);
static struct bt_uuid_16 report_char_uuid = BT_UUID_INIT_16(0x2A4D);
static struct bt_uuid_16 report_ref_uuid = BT_UUID_INIT_16(0x2908);

static void read_next_report_ref(struct ble_device *dev);

/* Step 4: Subscribe to discovered input reports */
static void subscribe_reports(struct ble_device *dev)
{
    int sub_idx = 0;
    LOG_INF("KB: subscribing to %d report(s)", dev->num_reports);

    for (int i = 0; i < dev->num_reports; i++) {
        if (dev->reports[i].report_type != 1) continue; /* input only */
        if (sub_idx >= MAX_REPORTS) break;

        uint8_t rid = dev->reports[i].report_id;
        if (rid != REPORT_ID_KEYBOARD && rid != REPORT_ID_CONSUMER &&
            rid != REPORT_ID_MOUSE) {
            LOG_INF("KB: skipping report id=%d", rid);
            continue;
        }

        struct bt_gatt_subscribe_params *sub = &dev->subs[sub_idx];
        memset(sub, 0, sizeof(*sub));
        sub->notify = hid_notify_cb;
        sub->value_handle = dev->reports[i].value_handle;
        sub->ccc_handle = dev->reports[i].value_handle + 1;
        sub->value = BT_GATT_CCC_NOTIFY;

        /* Copy report info to match subscription index */
        if (sub_idx != i) dev->reports[sub_idx] = dev->reports[i];

        int err = bt_gatt_subscribe(dev->conn, sub);
        if (err && err != -EALREADY) {
            LOG_ERR("KB: subscribe report %d failed (err %d)", rid, err);
        } else {
            LOG_INF("KB: subscribed report id=%d handle=0x%04x", rid,
                    dev->reports[i].value_handle);
            sub_idx++;
        }
    }
    dev->num_reports = sub_idx;
}

/* Step 3: Read Report Reference descriptor for each characteristic */
static uint8_t report_ref_read_cb(struct bt_conn *conn, uint8_t err,
                                   struct bt_gatt_read_params *params,
                                   const void *data, uint16_t length)
{
    if (conn != dev_kb.conn) return BT_GATT_ITER_STOP;
    struct ble_device *dev = &dev_kb;

    if (err || !data || length < 2) {
        LOG_WRN("KB: report ref read failed (err %d, len %d)", err, length);
    } else {
        const uint8_t *ref = data;
        int n = dev->num_reports;
        dev->reports[n].value_handle = dev->chars[dev->char_idx].value_handle;
        dev->reports[n].report_id = ref[0];
        dev->reports[n].report_type = ref[1];
        LOG_INF("KB: report handle=0x%04x id=%d type=%d",
                dev->reports[n].value_handle, ref[0], ref[1]);
        dev->num_reports++;
    }

    dev->char_idx++;
    if (dev->char_idx < dev->num_chars)
        read_next_report_ref(dev);
    else
        subscribe_reports(dev);
    return BT_GATT_ITER_STOP;
}

static void read_next_report_ref(struct ble_device *dev)
{
    memset(&dev->read, 0, sizeof(dev->read));
    dev->read.func = report_ref_read_cb;
    dev->read.handle_count = 0;
    dev->read.by_uuid.uuid = &report_ref_uuid.uuid;
    dev->read.by_uuid.start_handle = dev->chars[dev->char_idx].value_handle;
    dev->read.by_uuid.end_handle = dev->chars[dev->char_idx].end_handle;

    int err = bt_gatt_read(dev->conn, &dev->read);
    if (err) {
        LOG_ERR("KB: report ref read failed (err %d)", err);
        dev->char_idx++;
        if (dev->char_idx < dev->num_chars)
            read_next_report_ref(dev);
        else
            subscribe_reports(dev);
    }
}

/* Step 2: Discover HID Report characteristics */
static uint8_t char_discover_cb(struct bt_conn *conn,
                                 const struct bt_gatt_attr *attr,
                                 struct bt_gatt_discover_params *params)
{
    if (conn != dev_kb.conn) return BT_GATT_ITER_STOP;
    struct ble_device *dev = &dev_kb;

    if (!attr) {
        LOG_INF("KB: found %d report char(s)", dev->num_chars);
        if (dev->num_chars > 0) {
            dev->char_idx = 0;
            dev->num_reports = 0;
            read_next_report_ref(dev);
        }
        return BT_GATT_ITER_STOP;
    }

    const struct bt_gatt_chrc *chrc = attr->user_data;
    if (dev->num_chars < MAX_CHARS) {
        dev->chars[dev->num_chars].value_handle = chrc->value_handle;
        dev->chars[dev->num_chars].end_handle = chrc->value_handle + 3;
        dev->num_chars++;
    }
    return BT_GATT_ITER_CONTINUE;
}

static void discover_report_chars(struct ble_device *dev)
{
    dev->num_chars = 0;
    memset(&dev->disc, 0, sizeof(dev->disc));
    dev->disc.uuid = &report_char_uuid.uuid;
    dev->disc.func = char_discover_cb;
    dev->disc.start_handle = dev->hid_start;
    dev->disc.end_handle = dev->hid_end;
    dev->disc.type = BT_GATT_DISCOVER_CHARACTERISTIC;

    int err = bt_gatt_discover(dev->conn, &dev->disc);
    if (err) LOG_ERR("KB: char discovery failed (err %d)", err);
}

/* Step 1: Find the HID service (UUID 0x1812) */
static uint8_t svc_discover_cb(struct bt_conn *conn,
                                const struct bt_gatt_attr *attr,
                                struct bt_gatt_discover_params *params)
{
    if (conn != dev_kb.conn) return BT_GATT_ITER_STOP;

    if (!attr) {
        LOG_ERR("KB: HID service not found");
        return BT_GATT_ITER_STOP;
    }

    const struct bt_gatt_service_val *svc = attr->user_data;
    dev_kb.hid_start = attr->handle;
    dev_kb.hid_end = svc->end_handle;
    LOG_INF("KB: HID service 0x%04x–0x%04x", dev_kb.hid_start, dev_kb.hid_end);

    discover_report_chars(&dev_kb);
    return BT_GATT_ITER_STOP;
}

static void discover_retry_handler(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(discover_retry_work, discover_retry_handler);

static void discover_hid_service(struct ble_device *dev)
{
    memset(&dev->disc, 0, sizeof(dev->disc));
    dev->disc.uuid = &hid_svc_uuid.uuid;
    dev->disc.func = svc_discover_cb;
    dev->disc.start_handle = BT_ATT_FIRST_ATTRIBUTE_HANDLE;
    dev->disc.end_handle = BT_ATT_LAST_ATTRIBUTE_HANDLE;
    dev->disc.type = BT_GATT_DISCOVER_PRIMARY;

    int err = bt_gatt_discover(dev->conn, &dev->disc);
    if (err) {
        LOG_WRN("KB: discovery failed (err %d), retrying in 500ms", err);
        k_work_reschedule(&discover_retry_work, K_MSEC(500));
    }
}

static void discover_retry_handler(struct k_work *work)
{
    if (!dev_kb.conn || !dev_kb.secure) return;
    LOG_INF("KB: retrying discovery");
    discover_hid_service(&dev_kb);
}

/* ================================================================
 * BLE connection lifecycle
 * ================================================================ */

static int security_retries;
#define MAX_SECURITY_RETRIES 3

static void security_changed(struct bt_conn *conn, bt_security_t level,
                              enum bt_security_err err)
{
    if (conn != dev_kb.conn) return;

    if (err) {
        security_retries++;
        LOG_WRN("KB: security failed (err %d, attempt %d/%d)",
                err, security_retries, MAX_SECURITY_RETRIES);

        if (security_retries >= MAX_SECURITY_RETRIES) {
            LOG_WRN("KB: unpairing stale bond");
            bt_unpair(BT_ID_DEFAULT, bt_conn_get_dst(conn));
        }

        bt_conn_disconnect(conn, BT_HCI_ERR_AUTH_FAIL);
        return;
    }

    security_retries = 0;
    dev_kb.secure = true;
    LOG_INF("KB: secured (level %d) — discovering HID", level);

    static const struct bt_conn_le_phy_param phy = {
        .options = BT_CONN_LE_PHY_OPT_NONE,
        .pref_tx_phy = BT_GAP_LE_PHY_2M,
        .pref_rx_phy = BT_GAP_LE_PHY_2M,
    };
    bt_conn_le_phy_update(conn, &phy);
    bt_conn_le_param_update(conn, CONN_PARAM_FAST);

    discover_hid_service(&dev_kb);
}

static void request_security(struct k_work *work)
{
    if (!dev_kb.conn) return;
    int err = bt_conn_set_security(dev_kb.conn, BT_SECURITY_L2);
    LOG_INF("KB: set security returned %d", err);
}

static void schedule_reconnect(void)
{
    LOG_INF("Reconnecting in 1 s (attempt %d)", reconnect_attempts);
    k_work_reschedule(&reconnect_work, K_SECONDS(1));
}

static void reconnect_work_handler(struct k_work *work) { start_scan(); }

static void connected(struct bt_conn *conn, uint8_t err)
{
    k_work_cancel_delayable(&connect_timeout_work);
    connecting = false;
    if (pending_conn) {
        bt_conn_unref(pending_conn);
        pending_conn = NULL;
    }

    if (err) {
        LOG_ERR("KB: connection failed (err %d)", err);
        reconnect_attempts++;
        schedule_reconnect();
        return;
    }

    LOG_INF("KB (%s): connected", DONGLE_TARGET_NAME);
    dev_kb.conn = bt_conn_ref(conn);
    bt_addr_le_copy(&dev_kb.peer_addr, bt_conn_get_dst(conn));
    k_work_cancel_delayable(&retry_work);
    k_work_cancel_delayable(&reconnect_work);
    reconnect_attempts = 0;

    k_work_reschedule(&security_work, K_MSEC(500));
}

static void disconnected(struct bt_conn *conn, uint8_t reason)
{
    if (conn != dev_kb.conn) return;
    LOG_INF("KB: disconnected (reason %d)", reason);

    connecting = false;
    k_work_cancel_delayable(&security_work);

    for (int i = 0; i < dev_kb.num_reports; i++) {
        bt_gatt_unsubscribe(dev_kb.conn, &dev_kb.subs[i]);
    }

    bt_conn_unref(dev_kb.conn);
    dev_kb.conn = NULL;
    dev_kb.secure = false;
    dev_kb.num_reports = 0;
    dev_kb.num_chars = 0;

    release_all_keys();

    reconnect_attempts++;
    schedule_reconnect();
}

static void connect_timeout_handler(struct k_work *work)
{
    if (!connecting) return;
    LOG_WRN("Connection attempt timed out, cancelling");
    if (pending_conn) {
        bt_conn_disconnect(pending_conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN);
    } else {
        connecting = false;
        reconnect_attempts++;
        schedule_reconnect();
    }
}

BT_CONN_CB_DEFINE(conn_cbs) = {
    .connected = connected,
    .disconnected = disconnected,
    .security_changed = security_changed,
};

/* ================================================================
 * BLE scanning
 * ================================================================ */

#define MAX_BONDS 4
static bt_addr_le_t bonded_addrs[MAX_BONDS];
static int num_bonded;

static void bond_collect_cb(const struct bt_bond_info *info, void *user_data)
{
    if (num_bonded < MAX_BONDS) {
        bt_addr_le_copy(&bonded_addrs[num_bonded], &info->addr);
        num_bonded++;
    }
}

static bool is_bonded_peer(const bt_addr_le_t *addr)
{
    for (int i = 0; i < num_bonded; i++) {
        if (bt_addr_le_cmp(addr, &bonded_addrs[i]) == 0) return true;
    }
    return false;
}

static bool match_name;
static bool parse_ad_name(struct bt_data *data, void *user_data)
{
    if (data->type != BT_DATA_NAME_COMPLETE && data->type != BT_DATA_NAME_SHORTENED)
        return true;

    int name_len = strlen(DONGLE_TARGET_NAME);
    if (data->data_len == name_len &&
        memcmp(data->data, DONGLE_TARGET_NAME, name_len) == 0) {
        match_name = true;
        return false;
    }
    return true;
}

static void connect_work_handler(struct k_work *work)
{
    if (dev_kb.conn) {
        connecting = false;
        return;
    }

    bt_le_scan_stop();
    k_work_cancel_delayable(&retry_work);

    char addr_str[BT_ADDR_LE_STR_LEN];
    bt_addr_le_to_str(&found_addr, addr_str, sizeof(addr_str));
    LOG_INF("Connecting to %s (%s)", DONGLE_TARGET_NAME, addr_str);

    struct bt_conn *conn = NULL;
    int err = bt_conn_le_create(&found_addr, BT_CONN_LE_CREATE_CONN,
                                 CONN_PARAM_FAST, &conn);
    if (err) {
        LOG_ERR("Create conn failed (err %d)", err);
        connecting = false;
        reconnect_attempts++;
        schedule_reconnect();
        return;
    }
    pending_conn = conn;
    k_work_reschedule(&connect_timeout_work, K_SECONDS(CONNECT_TIMEOUT_S));
}

static void scan_cb(const bt_addr_le_t *addr, int8_t rssi,
                     uint8_t adv_type, struct net_buf_simple *buf)
{
    if (connecting || dev_kb.conn) return;

    match_name = false;
    bt_data_parse(buf, parse_ad_name, NULL);

    bool target = match_name;

    if (!target && bt_addr_le_cmp(addr, &dev_kb.peer_addr) == 0)
        target = true;

    if (!target && is_bonded_peer(addr))
        target = true;

    if (!target) return;

    connecting = true;
    bt_addr_le_copy(&found_addr, addr);
    k_work_submit(&connect_work);
}

static void retry_work_handler(struct k_work *work)
{
    if (connecting || dev_kb.conn) return;
    bt_le_scan_stop();
    start_scan();
}

static void start_scan(void)
{
    if (connecting || dev_kb.conn) return;

    num_bonded = 0;
    bt_foreach_bond(BT_ID_DEFAULT, bond_collect_cb, NULL);

    static const struct bt_le_scan_param scan_param = {
        .type = BT_LE_SCAN_TYPE_ACTIVE,
        .options = BT_LE_SCAN_OPT_FILTER_DUPLICATE,
        .interval = BT_GAP_SCAN_FAST_INTERVAL,
        .window = BT_GAP_SCAN_FAST_WINDOW,
    };
    int err = bt_le_scan_start(&scan_param, scan_cb);
    if (err)
        LOG_WRN("Scan start failed (err %d)", err);
    else
        LOG_INF("Scanning (bonds: %d)...", num_bonded);

    k_work_reschedule(&retry_work, K_SECONDS(3));
}

/* ================================================================
 * USB init
 * ================================================================ */

static void usb_status_cb(enum usb_dc_status_code status, const uint8_t *param)
{
    switch (status) {
    case USB_DC_CONFIGURED:
        usb_ready = true;
        flush_next_report();
        break;
    case USB_DC_RESET:
    case USB_DC_SUSPEND:
        usb_ready = false;
        dirty_kb = dirty_consumer = dirty_mouse = false;
        mouse_feature_report = 0;
        break;
    default:
        break;
    }
}

static int usb_hid_early_init(void)
{
    hid_dev = device_get_binding("HID_0");
    if (!hid_dev) return -ENODEV;
    usb_hid_register_device(hid_dev, hid_report_desc, sizeof(hid_report_desc),
                            &usb_hid_ops);
    usb_hid_init(hid_dev);
    return 0;
}
SYS_INIT(usb_hid_early_init, APPLICATION, CONFIG_APPLICATION_INIT_PRIORITY);

/* ================================================================
 * Main
 * ================================================================ */

int main(void)
{
    LOG_INF("Dongle starting (kb: %s)", DONGLE_TARGET_NAME);

    if (!hid_dev) {
        LOG_ERR("HID device not found");
        return -1;
    }

    int err = usb_enable(usb_status_cb);
    if (err && err != -EALREADY)
        LOG_WRN("USB enable returned %d", err);

    err = bt_enable(NULL);
    if (err) {
        LOG_ERR("BLE enable failed (err %d)", err);
        return -1;
    }

    settings_load();
    start_scan();
    return 0;
}
