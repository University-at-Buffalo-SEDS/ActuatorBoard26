# Planned link outage hold

Before the station takes the fill link down on purpose (today a Pico-Fi
Install, which restarts the bridge for an estimated 20 to 60 s), it asks this
board to confirm that it is at rest and to hold its link-loss abort.

What the hold really is: with today's rules a board at rest in Startup or Idle
does not trip on a link loss in the first place (`safety-abort-reporting.md`),
and the hold is only accepted at rest. So the hold changes no output and no
abort rule. It is the board's own "I am at rest" confirmation, which the
station requires from every connected board before it restarts the bridge, plus
a defined end and its reports. Code: `Core/Inc/link_outage_hold.h`, the
state owner in `Core/Src/thread_comm.c`, tests in `tests/test_link_hold.py`.

## Request and answer

| Byte in `ACTUATOR_COMMAND` | Meaning |
| --- | --- |
| 18 `CMD_LINK_HOLD` | Hold the link-loss abort for at most 20 minutes |
| 19 `CMD_LINK_HOLD_CANCEL` | End the hold now |

After the handler's usual stale-command check, network admission
(`thread_comm_admit_network`) answers it under the state owner, also in Abort
(refusal 17); it never enters the command queue and moves nothing. A HOLD
passes the same command stamp check as every other command and must be newer
than the last CANCEL: a stale one (a late retransmission) is refused without an
answer and holds nothing. CANCEL is always taken. Every request is
answered once with `UMBILICAL_STATUS` `[18, code]`, and every end of a hold is
reported the same way:

| Code | Meaning |
| --- | --- |
| 0 | No hold (cancelled) |
| 1 | Held |
| 2 | Ended: the station link returned |
| 3 | Ended: the 20 minute limit passed |
| 4 | Ended: the board left rest (state, outputs, Abort, Launch...) |
| 16 | Refused: not in Startup or Idle |
| 17 | Refused: Abort latched (the command handler passes only 18 and 19 to admission in Abort; every other command keeps its Abort refusal) |
| 18 | Refused: igniter, nitrogen, nitrous, an H-bridge enable or a fill motion on |
| 19 | Refused: Launch (also the latch it leaves), a close from the last link loss not yet settled, a recovery or fill configuration pending, or a command admitted but not yet taken by the control task |

A repeated request while held answers 1 and keeps the first 20 minute limit.

## At rest

The board accepts only when its own state says it is at rest: flight state Startup or Idle, no Abort, no Launch or launch latch, no
close from the last link loss still standing, no recovery, and igniter,
nitrogen, nitrous, the H-bridge enables and fill motion off. The quick
disconnect enable and the stepper's holding output may stay on: they keep a
position and link loss never touches them.
The station's view is not trusted. A command already in the control queue
makes the request busy (19). The telemetry thread checks the at-rest
conditions on every pass and ends a hold
whose board left rest (code 4); it also publishes the answer and every end,
once each (again only if the router refused it).

## While held

The 10 s Abort does not latch: at Startup and Idle it needs a drive turned off
by this loss, and a held board has every drive off (a drive found on is no
longer at rest, which ends the hold first). So the existing rule is the hold;
no abort code changes. The 1.5 s close has nothing to close, and the
opening-command hold after a loss (opens refused until the link has settled)
starts as before.

Never held: a received ABORT acts at once, the overpressure abort and the thermal
power-down work as before; the hold only changes the link-loss rule above.

## End

- The station link returns: the first heartbeat after a gap of at least
  1.5 s (`THREAD_COMM_LINK_CLOSE_MS`) ends it (code 2). Link-loss supervision counts from that heartbeat,
  so it never trips on the time the link was away.
- 20 minutes after the last heartbeat before it was accepted, so never later
  than 20 minutes after the request (code 3). The normal rules then apply at
  once, measured from the last heartbeat.
- Any reset or power cycle: the hold lives only in RAM (`thread_comm_init`
  clears it too) and is never stored.
- `CMD_LINK_HOLD_CANCEL` (code 0).

A station link gap of 1.5 s or more between the answer and the station's
Install ends the hold (code 2), and the station then refuses the Install: a
flaky link fails safe.

Time base: the board's millisecond clock comes from the 32-bit ThreadX tick
and wraps after 2^32 ticks (49.7 days of uptime at 1 kHz). A hold across that
wrap no longer ends by time or by the link-back check (both compare with
pre-wrap times); it still ends when the board leaves rest, on cancel or on any
reset. Since a held board is at rest, where the link-loss rule does not trip,
this changes no output. The link-loss rule itself shares that time base.
