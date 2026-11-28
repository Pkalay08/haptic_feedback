#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/ring_buffer.h>
#include <zephyr/sys/util.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gap.h>
#include <bluetooth/services/nus.h>
#include <string.h>
#include "feather_nus.h"

LOG_MODULE_REGISTER(transport, LOG_LEVEL_INF);

/* ── Connection state ───────────────────────────────────────────────────── */
static struct bt_conn   *current_conn;      /* holds a reference while connected */
static struct k_spinlock conn_lock;
static atomic_t          connected;

/* Take a reference to the current connection (or NULL). Caller must unref. */
static struct bt_conn *conn_get(void)
{
    struct bt_conn *conn = NULL;
    k_spinlock_key_t key = k_spin_lock(&conn_lock);
    if (current_conn) {
        conn = bt_conn_ref(current_conn);
    }
    k_spin_unlock(&conn_lock, key);
    return conn;
}

/* ── TX path: any context -> ring buffer -> work item -> bt_nus_send ────── */
#define TX_RB_SIZE      512
#define TX_CHUNK_MAX    244                 /* 247-byte ATT MTU minus 3-byte header */

RING_BUF_DECLARE(tx_rb, TX_RB_SIZE);
static struct k_spinlock tx_lock;           /* serialises multiple producers */
static void tx_work_handler(struct k_work *work);
static K_WORK_DEFINE(tx_work, tx_work_handler);

static void tx_work_handler(struct k_work *work)
{
    static uint8_t chunk[TX_CHUNK_MAX];     /* static: keep it off the workqueue stack */
    struct bt_conn *conn = conn_get();

    if (!conn) {
        ring_buf_get(&tx_rb, NULL, TX_RB_SIZE);   /* link gone: discard */
        return;
    }

    uint16_t max = MIN(bt_nus_get_mtu(conn), sizeof(chunk));
    uint32_t n;

    while ((n = ring_buf_get(&tx_rb, chunk, max)) > 0) {
        int err = bt_nus_send(conn, chunk, n);
        if (err) {
            printk("bt_nus_send failed (%d), dropped %u bytes\n", err, n);
            break;
        }
    }
    bt_conn_unref(conn);
}

int transport_send(const uint8_t *data, uint16_t len)
{
    if (!atomic_get(&connected)) {
        return -ENOTCONN;
    }

    k_spinlock_key_t key = k_spin_lock(&tx_lock);
    uint32_t put = ring_buf_put(&tx_rb, data, len);
    k_spin_unlock(&tx_lock, key);

    k_work_submit(&tx_work);
    return (put == len) ? 0 : -ENOMEM;
}

int transport_send_frame(uint8_t type, const void *payload, uint16_t payload_len)
{
    static atomic_t seq;

    if (payload_len > PROTO_MAX_PAYLOAD_SIZE) {
        return -EINVAL;
    }

    protocol_frame_t frame = {0};
    frame.start_byte     = PROTO_START_BYTE;
    frame.type           = type;
    frame.sequence       = (uint16_t)atomic_inc(&seq);
    frame.payload_length = payload_len;
    memcpy(frame.payload, payload, payload_len);
    frame.crc            = compute_frame_crc(&frame);

    /* Fixed-size frames, matching what the parser below expects. */
    return transport_send((const uint8_t *)&frame, sizeof(frame));
}

bool transport_is_connected(void)
{
    return atomic_get(&connected) != 0;
}

/* ── RX path: NUS chunks -> reassembly -> frame callback ────────────────── */
static uint8_t nus_rx_buf[2 * sizeof(protocol_frame_t)];
static size_t  nus_rx_len;

static void drop_front(size_t n)
{
    memmove(nus_rx_buf, nus_rx_buf + n, nus_rx_len - n);
    nus_rx_len -= n;
}

static nus_frame_cb_t frame_cb;

static void nus_receive_cb(struct bt_conn *conn, const uint8_t *data, uint16_t len)
{
    if (nus_rx_len + len > sizeof(nus_rx_buf)) {
        printk("RX overflow, dropping buffer\n");
        nus_rx_len = 0;
        return;
    }
    memcpy(nus_rx_buf + nus_rx_len, data, len);
    nus_rx_len += len;

    /* Fixed-size frames: CM3 always sends the full sizeof(protocol_frame_t). */
    const size_t total = sizeof(protocol_frame_t);

    while (nus_rx_len >= offsetof(protocol_frame_t, payload)) {
        if (nus_rx_buf[0] != PROTO_START_BYTE) {
            size_t i = 1;
            while (i < nus_rx_len && nus_rx_buf[i] != PROTO_START_BYTE) {
                ++i;
            }
            drop_front(i);
            continue;
        }

        uint16_t payload_len;
        memcpy(&payload_len, nus_rx_buf + offsetof(protocol_frame_t, payload_length),
               sizeof(payload_len));
        if (payload_len > PROTO_MAX_PAYLOAD_SIZE) {
            drop_front(1);
            continue;
        }

        if (nus_rx_len < total) {
            break;
        }

        protocol_frame_t frame;
        memcpy(&frame, nus_rx_buf, total);

        if (!frame_verify_crc(&frame)) {
            printk("CRC mismatch, resyncing\n");
            drop_front(1);
            continue;
        }

        uint8_t *pkt = (uint8_t *)&frame;
        printk("Reconstructed Frame: [ ");
        for (uint8_t i =0; i < sizeof(protocol_frame_t); i++){
            printk("%02X", pkt[i]);
        }
        printk(" ]\n");

        drop_front(total);

        if(frame_cb){
            frame_cb(&frame);
        }
    }
}

static struct bt_nus_cb nus_cbs = {
    .received = nus_receive_cb,
};

/* ── Connection callbacks ───────────────────────────────────────────────── */
static void connected_cb(struct bt_conn *conn, uint8_t err)
{
    if (err) {
        printk("Connection failed (err %u)\n", err);
        return;
    }

    k_spinlock_key_t key = k_spin_lock(&conn_lock);
    current_conn = bt_conn_ref(conn);
    k_spin_unlock(&conn_lock, key);

    nus_rx_len = 0;
    atomic_set(&connected, 1);
    printk("BLE connected\n");

    /* Request 7.5-15 ms interval; the central decides. */
    static const struct bt_le_conn_param fast = BT_LE_CONN_PARAM_INIT(6, 12, 0, 400);
    int e = bt_conn_le_param_update(conn, &fast);
    if (e) {
        printk("conn param update request failed (%d)\n", e);
    }
}

static void disconnected_cb(struct bt_conn *conn, uint8_t reason)
{
    atomic_set(&connected, 0);

    k_spinlock_key_t key = k_spin_lock(&conn_lock);
    struct bt_conn *old = current_conn;
    current_conn = NULL;
    k_spin_unlock(&conn_lock, key);

    if (old) {
        bt_conn_unref(old);
    }
    nus_rx_len = 0;
    printk("BLE disconnected (reason %u)\n", reason);
    /* Connectable advertising restarts automatically in recent NCS. If it
     * does not on your version, restart it here via a work item. */
}

static void le_param_updated_cb(struct bt_conn *conn, uint16_t interval,
                                uint16_t latency, uint16_t timeout)
{
    printk("conn interval %u.%02u ms, latency %u\n",
            (interval * 125) / 100, (interval * 125) % 100, latency);
}

BT_CONN_CB_DEFINE(conn_callbacks) = {
    .connected        = connected_cb,
    .disconnected     = disconnected_cb,
    .le_param_updated = le_param_updated_cb,
};

/* ── Advertising ────────────────────────────────────────────────────────── */
static const struct bt_data ad[] = {
    BT_DATA_BYTES(BT_DATA_FLAGS, (BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR)),
    BT_DATA(BT_DATA_NAME_COMPLETE, CONFIG_BT_DEVICE_NAME, sizeof(CONFIG_BT_DEVICE_NAME) - 1),
};

static const struct bt_data sd[] = {
    BT_DATA_BYTES(BT_DATA_UUID128_ALL, BT_UUID_NUS_VAL),
};

static const struct bt_le_adv_param adv_param =
    BT_LE_ADV_PARAM_INIT(BT_LE_ADV_OPT_CONN,
                         BT_GAP_ADV_FAST_INT_MIN_2,
                         BT_GAP_ADV_FAST_INT_MAX_2,
                         NULL);

/* ── Init ───────────────────────────────────────────────────────────────── */
int transport_init(nus_frame_cb_t on_frame)
{
    frame_cb = on_frame;
    int err = bt_enable(NULL);              /* synchronous */
    if (err) {
        printk("bt_enable failed (%d)\n", err);
        return err;
    }

    err = bt_nus_init(&nus_cbs);
    if (err) {
        printk("NUS init failed (%d)\n", err);
        return err;
    }

    err = bt_le_adv_start(&adv_param, ad, ARRAY_SIZE(ad), sd, ARRAY_SIZE(sd));
    if (err) {
        printk("Advertising failed (%d)\n", err);
        return err;
    }

    printk("Advertising as \"%s\"\n", CONFIG_BT_DEVICE_NAME);
    return 0;
}