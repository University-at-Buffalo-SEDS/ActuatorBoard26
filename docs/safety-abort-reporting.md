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

None of these link-loss causes submits an ABORT to the other boards, at the trip
or later: the Valve Board would open Dump and Vent at once instead of waiting its
own 10 s. The station sees the latch in the board status, which the board pushes
once and repeats in every status reply. Reset all boards clears it.

No link-loss Abort is latched once the launch latch is set. Step 1 stops only for
an accepted Launch, until its igniter sequence is complete, and from the Launch
state on. A latch left by a refused Launch or by a reset after a Launch does not
stop it.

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
