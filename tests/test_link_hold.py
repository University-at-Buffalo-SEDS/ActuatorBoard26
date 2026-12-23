"""Planned link outage hold (link_outage_hold.h, docs/link-outage-hold.md).

Same production parts and host stubs as test_link_loss.py (heartbeat check,
state owner, command handling, output register readback); its scenarios run
there unchanged. These scenarios add the hold request through network
admission, its answer, what ends it (the network owner's pass is run after
every 50 ms safety check), and what it never holds."""
import re
import subprocess
import unittest

import test_link_loss
from test_link_loss import ROOT

CASES = r"""
#define LIMIT UINT64_C(1200000)
static int answer(void) { /* The report the network owner would publish next, then sent. */
    const uint8_t report = thread_comm_outage_hold_report();
    if (!report) return -1;
    thread_comm_outage_hold_report_sent(report);
    assert(thread_comm_outage_hold_report() == 0U);
    return report & 0x7F;
}
static UINT request_at(uint8_t cmd, uint64_t stamp) {
    const thread_comm_msg_t msg = {.cmd = cmd, .timestamp_ms = stamp};
    return thread_comm_admit_network(msg, stamp);
}
static void request(uint8_t cmd) { assert(request_at(cmd, 0U) == TX_SUCCESS); }
static void hold(void) { request(CMD_LINK_HOLD); }
static uint8_t held(void) { return thread_comm_outage_hold(now_ms); }
static void step(uint64_t t) { check_at(t); (void)held(); }
static void run_to(uint64_t ms) { for (uint64_t t = now_ms + 50; t <= ms; t += 50) step(t); }
int main(int argc, char **argv) {
    assert(argc == 3);
#define CASE(name) (!strcmp(argv[1], name))
    const uint8_t state = (uint8_t)atoi(argv[2]);
    const uint64_t T = UINT64_C(1000000);
    TX_BYTE_POOL pool = {0};
    assert(thread_comm_init(&pool) == 0);
    board_recovery_bind_owner(recovery_read_outputs, prepare, finish);
    assert(thread_comm_bind_link_close_apply(link_close_apply_locked) == 0);
    launch_link_init(); assert(thread_comm_bind_launch_stop(launch_stop) == 0);
    assert(thread_comm_set_flight_state(state) == 0);
    beat(1, T - 1000); beat(501, T - 500); beat(1001, T); now_ms = 100; /* Settled link. */
    assert(!g_link_hold); beat(100, T + 100);
    if (CASE("not_in_startup_or_idle")) { hold(); assert(answer() == LINK_HOLD_REFUSED_STATE && !held()); return 0; }
    if (CASE("abort")) {
        assert(thread_comm_request_manual_abort() == 0); hold();
        assert(answer() == LINK_HOLD_REFUSED_ABORT && !held());
        /* Still 17 once the flight state says Aborted. */
        assert(thread_comm_set_flight_state(ACTUATOR_FLIGHT_STATE_ABORTED) == 0);
        hold(); assert(answer() == LINK_HOLD_REFUSED_ABORT && !held()); return 0;
    }
    if (CASE("drive_on")) { /* Igniter (a test), nitrogen or nitrous (a fill). */
        for (int i = 0; i < 3; i++) {
            accepted(opens[i], T + 100 + i); hold(); assert(answer() == LINK_HOLD_REFUSED_OUTPUTS && !held());
            queue(closes[i], T + 110 + i); drain(); assert(!gas());
        }
        for (int i = 5; i < 9; i++) { /* H-bridge drive enables. */
            ports[i].ODR = 1; hold(); assert(answer() == LINK_HOLD_REFUSED_OUTPUTS && !held()); ports[i].ODR = 0;
        }
        g_fill_motion.active = true; hold(); assert(answer() == LINK_HOLD_REFUSED_OUTPUTS && !held()); return 0;
    }
    if (CASE("queued")) { /* A command admitted but not yet taken by the control owner. */
        queue(closes[1], T + 200); hold(); assert(answer() == LINK_HOLD_REFUSED_BUSY && !held());
        drain(); hold(); assert(answer() == LINK_HOLD_HELD && held()); return 0;
    }
    if (CASE("stale")) { /* Older than the last CANCEL or the reset cutoff: no answer, no hold. */
        assert(request_at(CMD_LINK_HOLD_CANCEL, 500U) == TX_SUCCESS && answer() == LINK_HOLD_NONE);
        assert(request_at(CMD_LINK_HOLD, 400U) == THREAD_COMM_STALE_TIMESTAMP && answer() == -1 && !held());
        assert(request_at(CMD_LINK_HOLD, 500U) == THREAD_COMM_STALE_TIMESTAMP && answer() == -1);
        assert(thread_comm_publish_command_cutoff(800U) == TX_SUCCESS);
        assert(request_at(CMD_LINK_HOLD, 700U) == THREAD_COMM_STALE_TIMESTAMP && answer() == -1);
        assert(request_at(CMD_LINK_HOLD, 900U) == TX_SUCCESS && answer() == LINK_HOLD_HELD && held());
        return 0;
    }
    if (CASE("holding_outputs")) { /* Quick disconnect enable and stepper awake keep a position. */
        ports[3].ODR = ports[4].ODR = 1; hold(); assert(answer() == LINK_HOLD_HELD && held()); return 0;
    }
    if (CASE("launch")) {
        thread_comm_msg_t msg = {.cmd = CMD_IGNITER_SEQUENCE, .timestamp_ms = T + 100};
        assert(thread_comm_admit_network_launch_original_at(msg, "GS", 2U, T + 100, tick(), tick) == TX_SUCCESS);
        hold(); assert(answer() == LINK_HOLD_REFUSED_BUSY && !held()); return 0;
    }
    if (CASE("closed_by_the_last_loss")) { /* Until the link has settled again. */
        accepted(opens[2], T + 100); check_at(1600); assert(!gas() && thread_comm_link_closed());
        beat(2000, T + 2000); hold(); assert(answer() == LINK_HOLD_REFUSED_BUSY && !held()); return 0;
    }
    hold(); assert(answer() == LINK_HOLD_HELD && held() && answer() == -1);
    if (CASE("drop")) { /* Away almost the whole limit: no close, no Abort, no network ABORT. */
        run_to(100 + LIMIT - 50);
        assert(held() && answer() == -1 && !gas() && !thread_comm_get_abort() && !board_abort_latch_is_set());
        assert(!thread_comm_link_closed() && !thread_comm_take_link_close_report());
        report_for_a_minute(); assert(!abort_packets);
        refused(opens[1], T + 1000); /* The opening-command hold of a loss still applies. */
        return 0;
    }
    if (CASE("link_back")) { /* Back after 60 s: ended, and the rules count from the new heartbeat. */
        run_to(60000); assert(held()); beat(60000, T + 60000);
        assert(answer() == LINK_HOLD_ENDED_LINK_BACK && !held());
        beat(60500, T + 60500); beat(61000, T + 61000); accepted(opens[2], T + 61001);
        check_at(62499); assert(gas()); check_at(62500); assert(!gas() && thread_comm_link_closed());
        run_to(70950); assert(!thread_comm_get_abort());
        check_at(71000); assert(thread_comm_get_abort() && g_safety_first_abort.reason == SAFETY_ABORT_HEARTBEAT);
        assert(!abort_packets); return 0;
    }
    if (CASE("heartbeats_keep_it")) {
        for (uint64_t t = 600; t < 30000; t += 500) { beat(t, T + t); check_at(t); }
        assert(held() && answer() == -1); return 0;
    }
    if (CASE("expiry")) { /* At 20 min the normal rules apply at once. */
        run_to(100 + LIMIT - 50); assert(held());
        check_at(100 + LIMIT); assert(!held() && answer() == LINK_HOLD_ENDED_EXPIRED);
        assert(!thread_comm_get_abort()); /* Startup/Idle with nothing on: no trip, as without a hold. */
        /* Above Idle the 20 min old heartbeat trips at the next check. */
        assert(thread_comm_set_flight_state(ACTUATOR_FLIGHT_STATE_FILL) == 0);
        check_at(100 + LIMIT + 50); assert(thread_comm_get_abort() && g_safety_first_abort.reason == SAFETY_ABORT_HEARTBEAT);
        return 0;
    }
    if (CASE("left_rest")) { /* A drive found on ends it, and the loss closes it at once. */
        run_to(5000); ports[1].ODR = 1; check_at(5050);
        assert(!held() && answer() == LINK_HOLD_ENDED_LEFT_REST && !gas() && thread_comm_link_closed());
        run_to(10050); assert(!thread_comm_get_abort()); check_at(10100); assert(thread_comm_get_abort()); return 0;
    }
    if (CASE("state_change")) {
        run_to(5000); assert(thread_comm_set_flight_state(ACTUATOR_FLIGHT_STATE_ARMED) == 0); check_at(5050);
        assert(!held() && answer() == LINK_HOLD_ENDED_LEFT_REST); return 0;
    }
    if (CASE("cancel")) {
        request(CMD_LINK_HOLD_CANCEL); assert(answer() == LINK_HOLD_NONE && !held()); return 0;
    }
    if (CASE("repeat_keeps_limit")) {
        run_to(600000); hold(); assert(answer() == LINK_HOLD_HELD);
        run_to(100 + LIMIT); assert(!held() && answer() == LINK_HOLD_ENDED_EXPIRED); return 0;
    }
    if (CASE("reset")) { /* A reset starts without a hold, even with RAM kept. */
        g_thread_comm_initialized = 0U; assert(thread_comm_init(&pool) == 0);
        assert(!held() && thread_comm_outage_hold_report() == 0U); return 0;
    }
    if (CASE("abort_acts") || CASE("overpressure_abort")) { /* Never held; ends the hold. */
        run_to(5000);
        if (CASE("abort_acts")) assert(thread_comm_request_manual_abort() == 0);
        else assert(thread_comm_request_automatic_abort(1U));
        assert(thread_comm_get_abort()); check_at(5050);
        assert(!held() && answer() == LINK_HOLD_ENDED_LEFT_REST); return 0;
    }
    return 2;
#undef CASE
}
"""


class LinkHoldTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        harness = test_link_loss.HARNESS
        test_link_loss.HARNESS = harness.replace('int main(', CASES + 'int link_loss_main(', 1)
        try:
            test_link_loss.LinkLossTests.setUpClass.__func__(cls)
        finally:
            test_link_loss.HARNESS = harness

    def each(self, *scenarios, states=(0, 1)):
        for scenario in scenarios:
            for state in states:
                with self.subTest(scenario=scenario, state=state):
                    subprocess.run([str(self.exe), scenario, str(state)], check=True)

    def test_refused_away_from_rest_with_the_reason(self):
        self.each('not_in_startup_or_idle', states=(2, 6, 7))
        self.each('abort', 'drive_on', 'launch', 'closed_by_the_last_loss', 'queued')

    def test_a_late_hold_after_a_cancel_or_before_the_cutoff_is_stale(self):
        self.each('stale')

    def test_accepted_at_rest_and_a_drop_does_not_trip(self):
        self.each('holding_outputs', 'drop', 'heartbeats_keep_it')

    def test_link_return_ends_it_with_fresh_link_time(self):
        self.each('link_back')

    def test_twenty_minutes_end_it_and_the_normal_rules_apply(self):
        self.each('expiry', 'repeat_keeps_limit')

    def test_leaving_rest_cancel_and_reset_end_it(self):
        self.each('left_rest', 'state_change', 'cancel', 'reset')

    def test_abort_and_overpressure_are_never_held(self):
        self.each('abort_acts', 'overpressure_abort')

    def test_the_hold_is_never_stored(self):
        owner = (ROOT / 'Core/Src/thread_comm.c').read_text()
        uses = [line for line in owner.splitlines() if 'g_outage_hold_until' in line]
        self.assertTrue(uses)
        self.assertFalse([u for u in uses if re.search(r'store|backup|persist|flash', u, re.I)])
        self.assertIn('static uint64_t g_outage_hold_until;', owner)

    def test_the_command_is_answered_by_admission_never_queued(self):
        owner = (ROOT / 'Core/Src/thread_comm.c').read_text()
        admit = owner[owner.index('UINT thread_comm_admit_network(thread_comm_msg_t msg'):]
        admit = admit[:admit.index('\n}\n')]
        hold = admit.index('outage_hold_request_locked(msg.cmd, timestamp_ms)')
        self.assertLess(hold, admit.index('g_thread_comm_abort'))
        self.assertLess(hold, admit.index('thread_comm_send_owned_nowait'))
        telemetry = (ROOT / 'Core/Src/telemetry.c').read_text()
        handler = telemetry[telemetry.index('SedsResult Valve_Command_handler'):]
        handler = handler[:handler.index('\n}\n')]
        answered = handler.index('pkt->payload[0] == CMD_LINK_HOLD_CANCEL')
        self.assertLess(handler.index('board_recovery_command_is_stale(pkt)'), answered)
        self.assertLess(answered, handler.index('thread_comm_get_abort()'))
        timesync = telemetry[telemetry.index('SedsResult telemetry_poll_timesync(void)'):]
        self.assertIn('telemetry_service_link_hold();', timesync[:timesync.index('\n}\n')])


if __name__ == '__main__':
    unittest.main()
