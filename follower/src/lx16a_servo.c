#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gap.h>
#include <bluetooth/services/nus.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>
#include "lx16a_servo.h"
#include "feather_nus.h"

LOG_MODULE_REGISTER(lx16a, LOG_LEVEL_INF);

/* ── Constants (private to this module) ─────────────────────────────────── */
#define LX_CMD_MOVE_TIME_WRITE      1       /* move immediately */
#define LX_CMD_MOVE_TIME_WAIT_WRITE 7       /* load target, wait for START */
#define LX_CMD_MOVE_START           11      /* all loaded servos move together */
#define LX_BROADCAST_ID             0xFE
#define NUM_SERVOS                  MIN(PROTO_MAX_SERVOS, 5)
#define LX_FRAME_MAX                5
#define SERVO_RX_BUF_SIZE           32
#define SERVO_RX_IDLE_US            1000

/* ── Module state: static here = one shared copy, private to this file ─── */
#define UART_DEVICE_NODE DT_CHOSEN(zephyr_console)
static const struct device *uart_dev = DEVICE_DT_GET(DT_ALIAS(servo_uart));

/* TX: one burst = NUM_SERVOS move frames + 1 START frame */
static uint8_t servo_tx_buf[(NUM_SERVOS*2) * LX_FRAME_MAX];
static K_SEM_DEFINE(servo_tx_done, 1, 1);

/* RX: two buffers, the driver fills one while the other is handed back */
static uint8_t servo_rx_buf[2][SERVO_RX_BUF_SIZE];
static uint8_t servo_rx_idx;

K_MSGQ_DEFINE(servo_msgq, sizeof(servo_command_payload_t), 1, 4);

/* ── Frame builder ──────────────────────────────────────────────────────── */
/* LEN is derived from nparams (LEN = nparams + 3); frame size = nparams + 6. */
static size_t lx16a_packet_build(uint8_t *out, uint8_t id, uint8_t cmd,
                                 const uint8_t *params, uint8_t nparams)
{
    uint8_t len = nparams + 3;
    uint8_t sum = id + len + cmd;

    out[0] = 0x55;
    out[1] = 0x55;
    out[2] = id;
    out[3] = len;
    out[4] = cmd;
    for (uint8_t i = 0; i < nparams; i++) {
        out[5 + i] = params[i];
        sum += params[i];
    }
    out[5 + nparams] = (uint8_t)~sum;

    return 6 + nparams;
}

static int servo_tx(size_t n)
{
    int err = uart_tx(uart_dev, servo_tx_buf, n, SYS_FOREVER_US);
    if (err) {
        LOG_WRN("uart_tx failed (%d)", err);
        k_sem_give(&servo_tx_done);
    }
    return err;
}

static int servo_rx_start(void)
{
    servo_rx_idx = 0;
    return uart_rx_enable(uart_dev, servo_rx_buf[0], SERVO_RX_BUF_SIZE, SERVO_RX_IDLE_US);
}

/* ── UART callback (owned by this module) ───────────────────────────────── */
static void uart_cb(const struct device *dev, struct uart_event *evt, void *user_data)
{
    switch (evt->type) {
    /* TX side */
    case UART_TX_DONE:
        k_sem_give(&servo_tx_done);
        break;
    case UART_TX_ABORTED:
        LOG_WRN("UART TX aborted");
        k_sem_give(&servo_tx_done);
        break;

    /* RX side */
    case UART_RX_RDY:
        const uint8_t *p = &evt->data.rx.buf[evt->data.rx.offset];
        size_t n = evt->data.rx.len;

        printk("servo rx (%u): ", n);
        for (size_t i = 0; i < n; i++) {
            printk("%02X ", p[i]);
        }
        printk("\n");
        break;
    case UART_RX_BUF_REQUEST:
        servo_rx_idx ^= 1;
        uart_rx_buf_rsp(dev, servo_rx_buf[servo_rx_idx], SERVO_RX_BUF_SIZE);
        break;
    case UART_RX_BUF_RELEASED:
        break;
    case UART_RX_STOPPED:
        LOG_WRN("UART RX stopped (reason %d)", evt->data.rx_stop.reason);
        break;
    case UART_RX_DISABLED:
        servo_rx_start();   /* restart after an error */
        break;
    default:
        break;
    }
}

/* ── Servo thread ───────────────────────────────────────────────────────── */
static void servo_thread(void *a, void *b, void *c)
{
    servo_command_payload_t cmd;

    for (;;) {
        k_msgq_get(&servo_msgq, &cmd, K_FOREVER);

        uint8_t  n   = MIN(cmd.num_servos, NUM_SERVOS);
        uint16_t dur = cmd.duration_ms;

        k_sem_take(&servo_tx_done, K_FOREVER);

        size_t off = 0;
        for (uint8_t i = 0; i < n; i++) {
            uint16_t pos = cmd.positions[i];
            uint8_t p[4] = { pos & 0xFF, (pos >> 8) & 0xFF, dur & 0xFF, (dur >> 8) & 0xFF };
            off += lx16a_packet_build(&servo_tx_buf[off], i + 1,
                                      LX_CMD_MOVE_TIME_WAIT_WRITE, p, sizeof(p));
        }
        off += lx16a_packet_build(&servo_tx_buf[off], LX_BROADCAST_ID,
                                  LX_CMD_MOVE_START, NULL, 0);

        printk("Total pkt: [ ");
        for (uint8_t i =0; i < off; i++){
            printk("%02X", servo_tx_buf[i]);
        }
        printk(" ]\n");

        servo_tx(off);
    }
}

K_THREAD_DEFINE(servo_tid, 1024, servo_thread, NULL, NULL, NULL, 4, 0, 0);

/* ── Public API ─────────────────────────────────────────────────────────── */
int lx16a_init(void)
{
    if (!device_is_ready(uart_dev)) {
        printk("servo UART not ready\n");
        return -ENODEV;
    }
    int err = uart_callback_set(uart_dev, uart_cb, NULL);
    if (err) {
        printk("uart_callback_set failed (%d)\n", err);
    }

    servo_rx_idx = 0;
    err = uart_rx_enable(uart_dev, servo_tx_buf, SERVO_RX_BUF_SIZE, 1000); /* 1 ms idle timeout */
    if (err) {
        printk("uart_rx_enable failed (%d)\n", err);
    }
    return err;
}

void lx16a_home(void)
{
    static const uint16_t steps[][2] = { {0, 1000}, {100, 1000}, {0, 2000} };

    for (size_t s = 0; s < ARRAY_SIZE(steps); s++) {
        uint8_t p[4] = { steps[s][0] & 0xFF, steps[s][0] >> 8,
                         steps[s][1] & 0xFF, steps[s][1] >> 8 };
        k_sem_take(&servo_tx_done, K_FOREVER);
        servo_tx(lx16a_packet_build(servo_tx_buf, LX_BROADCAST_ID,
                                    LX_CMD_MOVE_TIME_WRITE, p, sizeof(p)));
        k_msleep(steps[s][1]);
    }
}

void lx16a_submit(const servo_command_payload_t *cmd)
{
    if (k_msgq_put(&servo_msgq, cmd, K_NO_WAIT) != 0) {
        k_msgq_purge(&servo_msgq);
        k_msgq_put(&servo_msgq, cmd, K_NO_WAIT);
    }
}

/* temporary diagnostic in lx16a_servo.c */
void lx16a_probe(void)
{
/* temporary: move each ID alone, one at a time, with pauses */
    for (uint8_t id = 1; id <= 5; id++) {
        uint8_t p[4] = { 0xF4, 0x01, 0xF4, 0x01 };          /* pos 500, 500 ms */
        k_sem_take(&servo_tx_done, K_FOREVER);
        servo_tx(lx16a_packet_build(servo_tx_buf, id, LX_CMD_MOVE_TIME_WRITE, p, 4));
        printk("moved ID %u\n", id);
        k_msleep(1500);
}
}