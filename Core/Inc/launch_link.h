#ifndef LAUNCH_LINK_H
#define LAUNCH_LINK_H
#include "launch_exchange.h"

/* This board's side of the launch confirmation with the Actuator Board: the decisions
 * of launch_exchange.h applied under the state owner of thread_comm.c.
 * All times are the board's ms tick since start. */
void launch_link_init(void);
/* A message for this board. False: the state owner is busy and nothing was done; call again. */
bool launch_link_receive(const lx_message_t *m, uint32_t now, lx_message_t *answer);
/* Every pass of the telemetry thread: a message for the Actuator Board, or out->kind 0. */
bool launch_link_service(uint32_t boot, uint32_t now, lx_message_t *out);

/* Called under the state owner. */
/* A Launch is accepted and Pilot has not opened or been given up yet: Pilot open by hand is refused. */
bool launch_link_running_locked(void);
bool launch_link_pilot_due_locked(uint32_t now);
void launch_link_pilot_opened_locked(void);
#endif
