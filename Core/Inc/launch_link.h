#ifndef LAUNCH_LINK_H
#define LAUNCH_LINK_H
#include "launch_exchange.h"

/* This board's side of the launch confirmation with the Valve Board: the decisions
 * of launch_exchange.h applied under the state owner of thread_comm.c.
 * All times are the board's ms tick since start. */
#define LAUNCH_LINK_AGE_UNKNOWN INT64_MIN

void launch_link_init(void);
/* A message for this board. age: of the press in m->stamp, or LAUNCH_LINK_AGE_UNKNOWN.
 * False: the state owner is busy and nothing was done; call again. */
bool launch_link_receive(const lx_message_t *m, int64_t age, uint32_t boot, uint32_t now, lx_message_t *answer);
/* Every pass of the telemetry thread: a message for the Valve Board, or out->kind 0. */
/* delivering: SEDSnet still delivers this board's last exchange message (no repeat of "fired" meanwhile). */
bool launch_link_service(uint32_t now, bool delivering, lx_message_t *out);

/* Called under the state owner. */
bool launch_link_igniter_on_locked(uint64_t stamp);
/* A Launch is accepted and its igniter time is not over: igniter on by hand is refused. */
bool launch_link_running_locked(void);
void launch_link_by_hand_locked(bool on);
#endif
