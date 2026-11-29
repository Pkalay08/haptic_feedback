#ifndef LX16A_SERVO_H
#define LX16A_SERVO_H

#include <stdint.h>
#include <stddef.h>
#include "controller_follower_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

void lx16a_link_up(void);
void lx16a_link_down(void);

/* UART callback */
int  lx16a_init(void);

/* Blocking startup homing sequence (about 4 s). */
void lx16a_home(void);

void lx16a_probe(void);

/* Hand a command to the servo thread. Safe to call from the BLE callback.
 * Latest wins: replaces any older command that has not been sent yet. */
void lx16a_submit(const servo_command_payload_t *cmd);

#ifdef __cplusplus
}
#endif

#endif /* LX16A_SERVO_H */