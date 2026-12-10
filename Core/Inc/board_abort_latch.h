#ifndef BOARD_ABORT_LATCH_H
#define BOARD_ABORT_LATCH_H
#include <stdint.h>
/* Board-owned safety latch, independent of ThreadX and SEDSnet.
 * Explicit control-owner recovery can clear it after safe output verification. */
void board_abort_latch_init(void);
void board_abort_latch_set(void);
/* Verified persistent Abort barrier before manual recovery writes any flash. */
uint8_t board_abort_latch_prepare_recovery(void);
uint8_t board_abort_latch_is_set(void);
/* Set by a 0->1 latch (never by recovery preparation or a retained boot);
 * the telemetry thread pushes one BOARD_STATE_STATUS, then clears it. */
uint8_t board_abort_latch_push_pending(void);
void board_abort_latch_push_sent(void);

void board_launch_latch_set(void);
/* Return true only after current backup marker write and exact readback. */
uint8_t board_launch_latch_set_verified(void);
uint8_t board_launch_latch_is_set(void);
/* Which launch the mark belongs to, also after a reset. Note it before the mark is set. 0: no mark, or not known. */
void board_launch_latch_note(uint64_t stamp);
uint64_t board_launch_latch_stamp(void);
/* Monotonic RAM evidence of a full verified marker this lifecycle/retained boot.
 * Metadata only: this never replaces fresh physical admission verification. */
uint8_t board_launch_latch_was_verified(void);

/* Only for a launch that did not go through. False: the registers still hold the mark. */
uint8_t board_launch_latch_clear(void);

uint8_t board_abort_latch_clear_for_recovery(void);

#endif
