# Safety timeouts and abort reporting

Heartbeat freshness uses local ThreadX uptime, not network time or UTC.
The heartbeat is sampled before the current time; a newer receive timestamp
cannot underflow into an apparent timeout.

Before Launch, once the station has been heard:

1. 1.5 s without its heartbeat (three missed beats): the igniter, nitrogen and
   nitrous drives go off, in every flight state. Nothing is latched. A running
   plumbing motion keeps its own time limit.
2. 10 s without it: Abort is latched and every output goes off. At Startup and
   Idle only if step 1 turned a drive off in this loss, so a station restart does
   not latch an idle bay. Test Fire fills at Idle.

A link that returns before 10 s leaves no Abort. The drives stay off until a new
command. From step 1 on, also when no drive was on, opening and igniter-on
commands are refused (`BOARD_REFUSAL_STALE`)
until heartbeats have arrived for 1 s, and afterwards unless the station stamped
them after the newest of those heartbeats. That stops commands queued or
retransmitted from before. Late heartbeats with an older stamp do not lower that
limit. If only older ones arrive for 1.5 s (the station's clock was set back), the
1 s starts again in the new time, so opens pass about 3 s after the change.
Heartbeats and commands without a stamp do not count as new. Closes, igniter-off,
Abort and the Aborted state always pass. Launch keeps its own freshness and deadline rules.

The same hold applies from boot until heartbeats have arrived for 1 s, so nothing
can be opened before the station is heard.

Above Idle, 5 s in an active state without ever hearing the station latches Abort.

A planned outage hold (`link-outage-hold.md`) is accepted only at rest, where
step 2 cannot latch anyway: it is the board's at-rest confirmation before the
station restarts the link, and changes none of these rules.

None of these link-loss causes submits an ABORT to the other boards, at the trip
or later: the Valve Board would open Dump and Vent at once instead of waiting its
own 10 s. The station sees the latch in the board status, which the board pushes
once and repeats in every status reply. Reset all boards clears it.

No automatic Abort is latched once the launch latch is set. Only a Launch confirmed
with the Valve Board sets it (below). The flight state Launch alone switches nothing
off, and a Launch that did not go through leaves no latch. A flight state past
Launch (InFlight or Landed) also switches every automatic Abort off, in RAM only:
after a full power loss in flight the launch latch reads clear, and the station's
InFlight or Landed keeps the heartbeat, Hall, overpressure and received
`SEDS_AUTO_ABORT_V1` aborts off. It does not set the launch latch, and a manual
Abort still acts in every state (`tests/test_thread_comm.c`). While the board's
own flight state is past Launch (InFlight or Landed) it also refuses a network
Aborted flight state, in RAM only and also with the launch latch clear. With the
launch latch set, the latch rule refuses Aborted first. Either refusal is final:
the handler answers `SEDS_PERMISSION_DENIED`, which SEDSnet's automatic delivery
acknowledges (`board_recovery_acked_refusal`), so the station does not keep
resending it. A refusal while configuration or recovery is pending stays
retryable. Before Launch (Startup, Idle, Fill, Armed and Launch
itself) Aborted latches as before, and again once the station has set the state
back to Startup or Idle. The refusal therefore does not cover two cases: after a
reset or power loss post-launch the board starts in Startup, so a station Aborted
latches it; and a station that steps the state back to Launch while the launch
latch is clear, then sends Aborted, latches it too. A manual ABORT packet acts in
every state (`tests/test_aborted_state_post_launch.py`).
Step 1 stops only for a confirmed Launch, until its igniter sequence is complete. A latch left by a reset
after a Launch does not stop it.

After a full power loss in flight (VBAT included) the board starts in Startup and stays there until
the station sends InFlight again (it re-sends its flight state); until then
neither the launch latch nor a post-Launch flight state switches anything off.
In that window the Startup state itself keeps the other automatic aborts from
latching: the heartbeat abort needs a state above Idle or an earlier link-loss
close, which the power cycle cleared, and the Hall and received automatic
aborts need a state above Startup (`thread_comm_request_local_abort`,
`thread_comm_request_automatic_abort`). Of the automatic aborts, only the
overpressure clause bypasses the state check and can still latch Abort. Its two sources are the station's tagged overpressure
command (`ACTUATOR_COMMAND` 16 | 0x80), which the station refuses to send after
Launch, and the Valve Board's `SEDS_AUTO_ABORT_V1:tank overpressure` report.
Once InFlight arrives that clause is off as well. A manual Abort acts throughout,
and a network Aborted flight state also latches in this Startup window (the gap
noted in the paragraph above). With VBAT held the launch latch survives the
power cycle, so the overpressure clause is off too.

## Launch confirmation between the two boards

The Valve Board and the Actuator Board agree on a Launch before anything fires
(`LAUNCH_EXCHANGE`, 24 bytes, `launch_exchange.h`; the same file on both boards).
Messages repeat every 100 ms with fresh times.
Messages from any sender other than the Valve Board are dropped. The sender is matched by
station identity (`seds_router_sender_matches_station`): the name "VB", or on a compact
(CAN) link its wire identity "@addr:<n>" ("@addr:3852079518" for "VB"). A learned
address decides alone; an identity another known name also has matches nothing, so the
exchange stops and the Launch is denied (`tests/test_launch_sender_identity.py`).

| Message | From | Content |
|---|---|---|
| COMMAND | Valve Board | this Launch, igniter in x ms |
| ACCEPTED | Actuator Board | accepted and igniter in y ms, or refused with a reason |
| CONFIRM | Valve Board | repeated until Pilot is due |
| CONFIRMED | Actuator Board | its state: armed, or why not |
| CONFIRMED with FIRED | Actuator Board | its sequence switched the igniter on for this Launch; sent at once with how late the igniter came, again only after SEDSnet gave up delivering it, until Pilot's latest time |
| REPORT with FIRED_SEEN | Valve Board | it has "fired"; also in every later CONFIRM. The Actuator Board stops telling |
| CANCEL, CANCELLED | either | repeated until the other board answers |

- The igniter comes on only after a CONFIRM that arrived before it was due. It counts
  from the Valve Board's "igniter in x ms", so the boards need no equal clocks. That
  time is fixed once the sequence goes to the control task; later copies of COMMAND
  do not move it, so the times this board reports are the times it fires. The Valve
  Board opens Pilot 5 s after the latest igniter time these reports allow, and only
  after this board said "fired".
- "Fired": when the sequence switches the igniter on, this board tells the Valve Board
  at once (CONFIRMED with flag FIRED and how many ms after its time the igniter went on;
  the igniter by hand never counts). SEDSnet's reliable delivery carries it; this board
  sends it again only when SEDSnet gave up delivering its last exchange message (it left
  the pending list after its last retry), never after one that was delivered, and stops
  at the Valve Board's word (FIRED_SEEN, in a REPORT or in every later CONFIRM) or at
  Pilot's latest time (5.65 s after its igniter time). Without "fired" by 10.5 s after
  the press the Valve Board keeps Pilot closed and cancels, which switches the igniter off.
- 10 s after its igniter time a launch is over for good on this board: igniter on and off
  by hand work as normal again and a new Launch is taken, however long the board runs.
- Taking the CONFIRM sets the launch latch. A cancel before the igniter time removes
  it again, and every automatic Abort works.
- The latch carries the Launch stamp (backup registers 24 and 25). After a restart of
  this board a CANCEL for that stamp still removes it, unless Pilot has opened. If the
  Valve Board restarted as well, the latch stays until `Reset all boards`.
- Refused: a Launch older than 5 s, pressed before this board's start, not newer than
  one that is over, or in Abort.
- "Armed" means that the control task runs this Launch's igniter sequence. A sequence
  that did not start ends the Launch; so does a CANCEL that comes after the igniter
  went off, also during the 1.5 s before the next sequence may start.
- Any stop on this board (Abort, igniter off by hand) ends the Launch and is sent to
  the Valve Board, which then keeps Pilot closed. Silence after "armed" stops nothing.
- CANCELLED says whether Pilot opened. If it stayed closed the latch is removed. Once
  Pilot opened, a CANCEL only switches the igniter off; the latch stays until
  `Reset all boards`.
- Igniter on by hand is refused from the accepted Launch until the igniter's time is
  over (10 s after it) or the Launch has ended; the refusal is reported with reason
  `INTERLOCK`. Igniter off by hand always passes.
- A late igniter stays off: more than 250 ms after its time (at most 5.5 s after the
  press), for example after the control task stood still, the igniter is not switched
  on and the Launch ends for both boards (reason `TOO_LATE`); the Valve Board keeps
  Pilot closed if it hears it before Pilot's time.
- Igniter off by hand close to or after Pilot's time switches the igniter off but
  leaves the automatic aborts off: from 0.15 s before Pilot's earliest time the latch
  stays, and once Pilot's latest time (0.5 s late, plus 0.15 s) has passed nothing is
  sent to the Valve Board.
- "The igniter was never on" is said only for a Launch that can no longer fire, only if
  this board has run since the press, and not if the igniter was switched on by hand
  from 20 s before the press on. The igniter current sense is not used.
- `ACTUATOR_COMMAND` 14 alone starts nothing: it is refused as interlock.

The first local safety cause is retained in `g_safety_first_abort`.
For every other cause the telemetry thread submits it as the existing reliable
ABORT data type. Failed local submissions retry once per second; successful submissions
use SEDSNet's reliability handling. This is not proof of remote receipt during
a disconnected link. GroundStation's ABORT handler latches its abort indicator
and emits the reason as an error. Received aborts do not originate new broadcasts.

Run `./build.py test` for the production-function regression tests. They cover
newer heartbeat timestamps, the real timeout boundary, ten minutes of modeled
heartbeat checks, rejected notification submissions, retry tick wrap, and
suppression of duplicate/echo notifications. These are host tests, not a
hardware or full-network endurance qualification. A real abort stays latched;
restoring traffic does not automatically re-arm outputs.
