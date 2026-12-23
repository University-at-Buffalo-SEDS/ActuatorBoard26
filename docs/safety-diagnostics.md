# Safety-abort diagnostics

These diagnostics do not alter fail-safe behavior. Inspect the ELF symbols with
ST-Link/GDB after reproducing the problem.

- `g_safety_first_abort`: first local safety trigger per boot. Reason 0 means
  none recorded; 1 established-heartbeat timeout; 2 initial-heartbeat timeout
  (Actuator); 3 continuity loss (Valve); 4 launch continuity timeout (Valve);
  5 ADC startup failure (Actuator).
- `at_ms` and `last_heartbeat_ms` are local monotonic milliseconds, not network
  timestamps. `flight_state` captures the phase at the trigger.
- `detail` contains the continuity GPIO level on Valve or ADC startup step on
  Actuator. Later checks cannot replace the first snapshot.
- `g_sim_last_valve_command` and `g_sim_last_valve_command_ms` identify the last
  command dispatched after the abort guard; they do not prove physical movement.

An externally latched abort is not recorded as a local safety trigger. Reason 0
does not rule out an external abort. These diagnostics reset at reboot.

Valve fail-safe opens Dump and the normally-open valve and closes Pilot.
Actuator fail-safe turns outputs off. Therefore a command can execute correctly
and then be superseded by fail-safe action. Compare the command timestamp, first
abort timestamp, and reported output state before diagnosing an ACK mapping bug.

Both boards supervise loss of an established GroundStation link before Launch.
Actuator turns its igniter, nitrogen and nitrous drives off after 1.5 s without
an Abort and latches its Abort at 10 s; Valve aborts at 10 s. At Startup and Idle a board that has nothing to close does not
latch. The rules are in `safety-abort-reporting.md` of each board. Before a
planned outage the station asks every board to confirm it is at rest, where the
link-loss abort does not trip anyway (`link-outage-hold.md`); no rule changes. Actuator keeps
its 5 s initial-heartbeat timeout above Idle. Valve sends a reason-specific abort
message on its existing transport;
the RAM snapshot remains available if that message cannot reach GroundStation.

Run `./build.py test` for compiled, mocked production safety-check regressions.
Hardware reproduction is still needed to establish Actuator's actual cause.

