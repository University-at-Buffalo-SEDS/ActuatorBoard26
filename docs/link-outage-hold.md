# Planned link outage hold

Before the station takes the fill link down on purpose (today a Pico-Fi
Install, which restarts the bridge for an estimated 20 to 60 s), it asks this
board to hold its link-loss abort. Code: `Core/Inc/link_outage_hold.h`, the
state owner in `Core/Src/thread_comm.c`, tests in `tests/test_link_hold.py`.

## Request and answer

| Byte in `ACTUATOR_COMMAND` | Meaning |
| --- | --- |
| 18 `CMD_LINK_HOLD` | Hold the link-loss abort for at most 20 minutes |
| 19 `CMD_LINK_HOLD_CANCEL` | End the hold now |

After the handler's usual stale-command check, network admission
(`thread_comm_admit_network`) answers it under the state owner; it never enters
the command queue and moves nothing. Every request is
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
| 17 | Refused: Abort latched (in Abort the command handler refuses every command first, with its usual Abort refusal; the station's OTA gate already refuses while a board reports Abort) |
| 18 | Refused: igniter, nitrogen, nitrous, an H-bridge enable or a fill motion on |
| 19 | Refused: Launch (also the latch it leaves), a close from the last link loss not yet settled, or a recovery |

A repeated request while held answers 1 and keeps the first 20 minute limit.

## At rest

The board accepts only when its own state says it is at rest: flight state Startup or Idle, no Abort, no Launch or launch latch, no
close from the last link loss still standing, no recovery, and igniter,
nitrogen, nitrous, the H-bridge enables and fill motion off. The quick
disconnect enable and the stepper's holding output may stay on: they keep a
position and link loss never touches them.
The station's view is not trusted. The link-loss rule asks the same
conditions every time it runs, so the hold covers it only while the board is
still at rest. The telemetry thread checks them on every pass and ends a hold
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

With today's rules a board at rest in Startup or Idle does not trip on a link
loss in the first place (see `safety-abort-reporting.md`), so at rest the hold
changes no output. What it adds is the board's own at-rest check before the
station restarts the bridge (the station refuses the Install unless every
connected board holds) and a defined end.
