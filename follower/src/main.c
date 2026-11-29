#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gap.h>
#include <bluetooth/services/nus.h>
#include <stdio.h>
#include <string.h>
#include "i2c_devices.h"
#include "math.h"
#include "controller_follower_protocol.h"
#include "follower_transport.h"
#include "lx16a_servo.h"
#include "feather_nus.h"
#include "stopwatch.h"

#define UART_DEVICE_NODE DT_CHOSEN(zephyr_console)

LOG_MODULE_REGISTER(main, LOG_LEVEL_INF); 
SW_DEFINE(main_sw, "Main function sw");

/* ---------------- QT1070 CHANGE PIN ---------------- */
static const struct gpio_dt_spec qt_change = GPIO_DT_SPEC_GET(DT_ALIAS(qt1070_change), gpios);

static struct gpio_callback qt_cb;

static void qt_change_handler(const struct device *port,
                              struct gpio_callback *cb, uint32_t pins)
{
    uint8_t detection = 0;
    qt1070_read_status(&detection, NULL);
    printk("Touch interrupt: 0x%02X\n", detection);
}

static void sensor_thread(void *a, void *b, void *c)
{
    printk("Sensor Thread started\n");
    uint8_t detection = 0;
    uint16_t angle = 0;

    k_sleep(K_MSEC(200));
    for (;;) {
        if (qt1070_read_status(&detection, NULL) == 0 && detection) {
            printk("Touch: 0x%02X\n", detection);
        }
        if (as5600_read_angle(AS5600_I2C_ADDR, &angle) == 0) {
            /* use angle */
        }
        k_sleep(K_MSEC(20));
    }
}

K_THREAD_STACK_DEFINE(sensor_stack, 4096);
static struct k_thread sensor_thread_data;

/* main.c */
static void handle_frame(const protocol_frame_t *frame)
{
    switch (frame->type) {
    case MSG_COMMAND_SERVO: {

        sw_start(&main_sw);
        if (frame->payload_length < sizeof(servo_command_payload_t)) {
            printk("short servo payload (%u)", frame->payload_length);
            return;
        }
        servo_command_payload_t cmd;
        memcpy(&cmd, frame->payload, sizeof(cmd));

        printk("seq=%u n=%u pos=%u,%u,%u,%u,%u dur=%u\n",
                frame->sequence, cmd.num_servos,
                cmd.positions[0], cmd.positions[1], cmd.positions[2],
                cmd.positions[3], cmd.positions[4], cmd.duration_ms);

        lx16a_submit(&cmd);          /* -> servo thread -> UART */
        sw_lap(&main_sw, "time queue frame");
        break;
    }

    case MSG_FEEDBACK_HAPTIC:
    case MSG_FEEDBACK_STATE:
        /* Feedback only goes follower -> controller; it should never arrive here */
        printk("unexpected type 0x%02X on follower", frame->type);
        break;

    default:
        printk("unknown type 0x%02X (seq=%u)", frame->type, frame->sequence);
        break;
    }
}
static void app_connected(struct bt_conn *conn, uint8_t err)
{
    if (!err) {
        lx16a_link_up();
    }
}

static void app_disconnected(struct bt_conn *conn, uint8_t reason)
{
    lx16a_link_down();
}

BT_CONN_CB_DEFINE(app_conn_cbs) = {
    .connected    = app_connected,
    .disconnected = app_disconnected,
};

/* ---------------- main() ---------------- */
int main(void)
{
    printk("printk: main() reached\n");

    int err;

    printk("STEP 1: i2c readiness check\n");
    /* 1. Check peripherals are ready */
    if (!device_is_ready(DEVICE_DT_GET(DT_NODELABEL(i2c0)))) {
        LOG_ERR("I2C not ready");
        return -1;
    }
    
    printk("STEP 2: uart readiness check\n");
    if (!device_is_ready(DEVICE_DT_GET(DT_ALIAS(servo_uart)))) {
        LOG_ERR("UART not ready");
        return -1;
    }

    /* 2. Initialize I2C devices */
    printk("STEP 3: qt1070_init\n");
    err = qt1070_init();
    if (err) {
        LOG_ERR("QT1070 init failed (%d)", err);
        /* keep going — other devices may work */
    }
    printk("STEP 3 done: err=%d\n", err);

    printk("STEP 4: as5600_init\n");
    err = as5600_init(AS5600_I2C_ADDR);
    if (err) {
        printk("AS5600 not found (%d)", err);
    }
    printk("STEP 4 done: err=%d\n", err);

    printk("STEP 5: uart_callback_set\n");
    err = lx16a_init();
    if (err){
        printk("UART and servos not initialized: err=%d\n", err);
    }

    printk("STEP 6: uart_rx_enable\n");
    uart_irq_rx_enable(DEVICE_DT_GET(DT_ALIAS(servo_uart)));

    printk("STEP 7: bt_enable\n");
    /* 4. Bring up Bluetooth */
    err = transport_init(handle_frame);
    if (err) {
        LOG_ERR("bt_enable failed (err %d)", err);
        return -1;
    }

    printk("Ready. UART<->BLE bridge running.\n");

    printk("STEP 8: home servos\n");
    lx16a_home();
    k_sleep(K_MSEC(5));

    printk("STEP 9: create sensor thread\n");

    /* sensor thread*/
    k_thread_create(&sensor_thread_data, sensor_stack,
        K_THREAD_STACK_SIZEOF(sensor_stack),
        sensor_thread, NULL, NULL, NULL,
        5, 0, K_FOREVER);

    for (;;) {
        k_sleep(K_FOREVER);
    }
}