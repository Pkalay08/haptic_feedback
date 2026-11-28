#ifndef FEATHER_NUS_H
#define FEATHER_NUS_H

#include <stdbool.h>
#include <stdint.h>
#include "controller_follower_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Called once for every complete frame with a valid CRC received from the controller.
 * Runs in the BT RX thread: keep it short (copy and hand off, never sleep). */
typedef void (*nus_frame_cb_t)(const protocol_frame_t *frame);

/* Enable BT, register NUS, start advertising. Blocking, so call it from main(). */
int transport_init(nus_frame_cb_t on_frame);

/* True while the controller is connected. Safe from any context, ISRs included. */
bool transport_is_connected(void);

/* Queue raw bytes to the controller. Safe from any context, ISRs included
 * (e.g. the UART callback). Data is sent from a work item, split to the
 * connection's MTU. Returns -ENOTCONN if no link, -ENOMEM if the queue is full
 * (partial data is still queued in that case). */
int  transport_send(const uint8_t *data, uint16_t len);

/* Build a full protocol frame (start byte, sequence, CRC) and queue it. */
int  transport_send_frame(uint8_t type, const void *payload, uint16_t payload_len);

#ifdef __cplusplus
}
#endif

#endif /* FEATHER_NUS_H */