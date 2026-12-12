"""Station link lost before Launch: drives off at 1.5 s, Abort at 10 s.

Runs the production heartbeat check, state owner, command handling, output
register readback and ABORT reporter; GPIO, time and the SDK are host stubs."""
import ast
import pathlib
import re
import subprocess
import tempfile
import unittest

from test_launch_abort_policy import function

ROOT = pathlib.Path(__file__).resolve().parents[1]
PINS = ['IGNITER_PIN', 'NITROGEN_PIN', 'NITROUS_PIN', 'BACKUP_VALVE_EN', 'STEPPER_SLEEP',
        'N_FWD_EN', 'N_BCKWD_EN', 'P_FWD_EN', 'P_BCKWD_EN']

HARNESS = r"""
#include <string.h>
#include "safety_diagnostics.h"
#include "board_commands.h"
#include "board_refusal.h"
typedef struct { uint32_t ODR; } Port;
static Port ports[9];
typedef struct { Port *port; } solenoid_t;
typedef struct { Port *port; } igniter_t;
static igniter_t igniter = {&ports[0]};
static solenoid_t n2_solenoid = {&ports[1]}, n20_solenoid = {&ports[2]};
static int igniterOn(igniter_t *h) { h->port->ODR = 1; return 0; }
static void igniterOff(igniter_t *h) { h->port->ODR = 0; }
static int solenoidOn(solenoid_t *h) { h->port->ODR = 1; return 0; }
static void solenoidOff(solenoid_t *h) { h->port->ODR = 0; }
static struct { bool active; } g_fill_motion;
static uint8_t g_aborted, g_launch_sequence_active, g_launch_sequence_igniter_started, g_launch_sequence_holdoff_active;
static uint8_t g_igniter_on, g_nitrogen_open, g_nitrous_open;
static thread_comm_launch_owner_t g_launch_owner;
static uint8_t g_manual_refused;
static uint32_t g_sim_last_valve_command;
static uint64_t g_sim_last_valve_command_ms;
static uint64_t now_ms, safety_heartbeat_missing_since_ms;
static uint32_t safety_heartbeat_timeout_count;
static uint64_t safety_now_ms(void) { return now_ms; }
static uint64_t telemetry_event_clock_snapshot(void) { return 9000; }
static unsigned abort_packets;
static ULONG ticks;
ULONG tx_time_get(void) { return ticks; }
static void publish_expected_outputs(void) {}
static int publish_umbilical_status(unsigned c, unsigned v) { (void)c; (void)v; return 0; }
static void main_task_force_outputs_safe_off(void) { ports[0].ODR = ports[1].ODR = ports[2].ODR = 0; }
static void start_launch_sequence(uint64_t s, uint32_t e) { (void)s; (void)e; }
static uint8_t start_selected_plumbing_retract(uint64_t s, uint32_t e) { (void)s; (void)e; return 0; }
static void invalidate_motion_provenance_locked(bool b, void *c) { (void)b; (void)c; }
#define SEDS_OK 0
#define SEDS_DT_ABORT 1
static int log_telemetry_string_asynchronous_at(int type, const char *text, uint64_t utc) {
    assert(type == SEDS_DT_ABORT && utc == 9000 && strstr(text, "SEDS_AUTO_ABORT_V1:") == text);
    abort_packets++; return SEDS_OK;
}
PRODUCTION_PARTS
static void report_for_a_minute(void) {
    for (unsigned n = 0; n < 120; ++n) { ticks += TX_TIMER_TICKS_PER_SECOND / 2U; telemetry_report_safety_abort(); }
}
static void check_at(uint64_t ms) { now_ms = ms; safety_check_heartbeat(); }
static void beat(uint64_t ms, uint64_t stamp) {
    now_ms = ms;
    for (int endpoint = 0; endpoint < 2; endpoint++) { /* HEART_BEAT and the board's own. */
        assert(thread_comm_note_groundstation_heartbeat(ms) == 0);
        thread_comm_note_link_heartbeat(ms, stamp);
    }
}
static void drain(void) {
    thread_comm_msg_t msg; uint32_t epoch = 0;
    while (thread_comm_receive_owned(&msg, &epoch) == TX_SUCCESS) handle_command(msg, epoch);
}
static void queue(uint8_t command, uint64_t stamp) {
    thread_comm_msg_t msg = {.cmd = command, .timestamp_ms = stamp};
    assert(thread_comm_admit_network(msg, stamp) == TX_SUCCESS);
}
static void queue_automatic(uint8_t command, uint64_t stamp) {
    thread_comm_msg_t msg = {.cmd = command, .timestamp_ms = stamp};
    assert(thread_comm_admit_network_automatic(msg, stamp) == TX_SUCCESS);
}
static uint32_t tick(void) { return (uint32_t)now_ms; }
static void no_effect(void *c) { (void)c; }
static void launch_stop(void) { ports[0].ODR = 0; }
#define PASS() ((void)0)
VALVE_BOARD
static void fire(void *c) { (void)c; (void)igniter_on(); }
static unsigned gas(void) { return ports[0].ODR | ports[1].ODR << 1 | ports[2].ODR << 2; }
static const uint8_t opens[3] = {CMD_IGNITER_ON, CMD_NITROGEN_OPEN, CMD_NITROUS_OPEN};
static const uint8_t closes[3] = {CMD_IGNITER_OFF, CMD_NITROGEN_CLOSE, CMD_NITROUS_CLOSE};
/* An open that must be refused, with a reason the station can read. */
static void refused(uint8_t command, uint64_t stamp) {
    const uint32_t before = board_refusal_current();
    queue(command, stamp); drain(); assert(!gas());
    assert(board_refusal_current() != before && (board_refusal_current() & 0xFFFFU) == ((uint32_t)command << 8 | BOARD_REFUSAL_STALE));
    if (command == CMD_IGNITER_ON) return;
    const uint32_t manual = board_refusal_current();
    queue_automatic(command, stamp); drain(); assert(!gas());
    assert(board_refusal_current() != manual && (board_refusal_current() & 0xFFFFU) == ((uint32_t)command << 8 | BOARD_REFUSAL_STALE));
}
static void accepted(uint8_t command, uint64_t stamp) { queue(command, stamp); drain(); assert(gas()); }
int main(int argc, char **argv) {
    assert(argc == 4);
    const char *scenario = argv[1];
#define CASE(name) (!strcmp(scenario, name))
    const uint8_t state = (uint8_t)atoi(argv[2]);
    const int port = atoi(argv[3]);
    const uint64_t T = UINT64_C(1000000); /* Station clock at board time 0. */
    TX_BYTE_POOL pool = {0};
    assert(thread_comm_init(&pool) == 0);
    (void)read_outputs;
    board_recovery_bind_owner(recovery_read_outputs, prepare, finish);
    assert(thread_comm_bind_link_close_apply(link_close_apply_locked) == 0);
    launch_link_init(); assert(thread_comm_bind_launch_stop(launch_stop) == 0); (void)launch_link_service;
    assert(thread_comm_set_flight_state(state) == 0);
    if (CASE("never_heard")) { /* Held from boot; a first link settles like a returning one. */
        refused(opens[port], T + 1);
        /* Other commands are not held, so their refusals keep their own reason. */
        assert(thread_comm_refusal_reason(T + 1, thread_comm_manual_epoch()) == BOARD_REFUSAL_NONE);
        ports[port].ODR = 1; queue(closes[port], 1); drain(); assert(!gas());
        for (uint64_t t = 50; t < 600000 && state <= 1; t += 50) check_at(t);
        assert(!thread_comm_get_abort() && !thread_comm_take_link_close_report());
        const uint64_t at = now_ms + 50;
        beat(at, T + at); refused(opens[port], T + at + 1);
        beat(at + 500, T + at + 500); beat(at + 1000, T + at + 1000);
        refused(opens[port], T + at); accepted(opens[port], T + at + 1001);
        return 0;
    }
    beat(1, T - 1000); beat(501, T - 500); beat(1001, T); now_ms = 100; /* Settled link. */
    assert(!g_link_hold); beat(100, T + 100);
    if (port >= 0 && port < 3) accepted(opens[port], T + 100);
    else if (port >= 3) ports[port].ODR = 1;
    const unsigned before = gas();

    /* A latch without a Launch after a reset, and a Launch that a full queue kept out. */
    if (CASE("launch_latched") || CASE("launch_refused")) {
        if (CASE("launch_latched")) board_launch_latch_set();
        else {
            for (unsigned n = 0; n < THREAD_COMM_QUEUE_DEPTH; n++) queue(closes[(port + 1) % 3], T + 100);
            assert(!exchange_launch(T + 100, 0, tick() + 2000U)); /* On for more than the press. */
            drain();
        }
        assert(board_launch_latch_is_set() == CASE("launch_latched") && gas() == before);
        check_at(1599); assert(gas() == before); check_at(1600); assert(!gas());
        for (uint64_t t = 1650; t < 600000; t += 50) check_at(t);
        /* Only the mark of a confirmed launch holds the Abort back. */
        assert(thread_comm_get_abort() == (CASE("launch_refused") && before != 0)); return 0;
    }
    if (CASE("quiet")) {
        for (uint64_t t = 1600; t < 600000; t += 50) check_at(t);
        report_for_a_minute();
        assert(gas() == before && !thread_comm_get_abort() && !board_abort_latch_is_set());
        assert(!g_safety_first_abort.reason && !abort_packets && !thread_comm_link_closed());
        return 0;
    }
    if (CASE("other_cause")) {
        assert(thread_comm_request_local_abort(SAFETY_ABORT_CURRENT_MISMATCH, 200, 100, state, 0, 9000, 0));
        report_for_a_minute(); assert(abort_packets == 1); return 0;
    }
    /* Accepted while the 1.5 s, or after a close the 10 s, are running. */
    if (CASE("launch") || CASE("launch_after_close")) {
        const uint64_t at = CASE("launch") ? 1599 : 10099;
        if (at > 1600) { check_at(1600); assert(!gas() && thread_comm_link_closed()); }
        check_at(at); assert(!thread_comm_get_abort());
        thread_comm_msg_t msg = {.cmd = CMD_IGNITER_SEQUENCE, .timestamp_ms = T + at};
        uint32_t epoch = 0, start = (uint32_t)at; thread_comm_launch_owner_t o = {0};
        assert(thread_comm_admit_network_launch_original_at(msg, "GS", 2U, T + at, tick(), tick) == TX_SUCCESS);
        assert(board_launch_latch_is_set() && !thread_comm_link_loss_close(100));
        assert(!thread_comm_request_local_abort(SAFETY_ABORT_HEARTBEAT, at, 100, state, 0, 9000, 1));
        assert(thread_comm_receive_owned(&msg, &epoch) == TX_SUCCESS && thread_comm_launch_claim(msg.timestamp_ms, epoch, &o));
        assert(thread_comm_launch_begin_owned_deadline(&o, no_effect, 0, &start));
        ports[0].ODR = 0; assert(thread_comm_launch_effect_owned(&o, fire, 0) && ports[0].ODR);
        for (uint64_t t = at + 1; t < 200000; t += 50) check_at(t);
        assert(ports[0].ODR && g_igniter_on && !thread_comm_get_abort() && !board_abort_latch_is_set());
        /* An older flight state arriving late does not take the igniter either. */
        g_thread_comm_flight_state = state;
        for (uint64_t t = 200000; t < 220000; t += 50) check_at(t);
        assert(ports[0].ODR && g_igniter_on && !thread_comm_get_abort());
        /* The finished sequence no longer protects a drive. */
        thread_comm_launch_complete_owned(&o); check_at(220000); assert(!gas() && !thread_comm_get_abort());
        return 0;
    }
    check_at(1599);
    assert(gas() == before && !thread_comm_link_closed() && !thread_comm_take_link_close_report());
    if (CASE("late_open")) { /* Nothing was on at the loss. */
        ports[0].ODR = ports[1].ODR = ports[2].ODR = 0;
        for (uint64_t t = 1600; t < 9000; t += 50) check_at(t);
        assert(!thread_comm_link_closed() && !thread_comm_take_link_close_report());
        queue(opens[port], T + 4500); drain(); assert(!gas()); /* Arrives before the heartbeat. */
        beat(9000, T + 9000); refused(opens[port], T + 4500);
        beat(9500, T + 9500); beat(10000, T + 10000); refused(opens[port], T + 4500);
        accepted(opens[port], T + 10001); assert(!thread_comm_get_abort()); return 0;
    }
    if (CASE("back_in_time")) {
        beat(1599, T + 1599); check_at(1600); check_at(3098); assert(gas() == before);
        check_at(3099); assert(!gas()); return 0;
    }
    if (CASE("latch")) { /* Also with every drive off above Idle. */
        check_at(1600); assert(!gas() && !thread_comm_get_abort() && !board_abort_latch_is_set());
        assert(thread_comm_link_closed() == (before != 0));
        assert(thread_comm_take_link_close_report() == (before != 0) && !thread_comm_take_link_close_report());
        assert(!g_igniter_on && !g_nitrogen_open && !g_nitrous_open);
        for (uint64_t t = 1650; t < 10100; t += 50) check_at(t);
        check_at(10099); assert(!thread_comm_get_abort());
        check_at(10100); assert(thread_comm_get_abort() && board_abort_latch_is_set());
        assert(g_safety_first_abort.reason == SAFETY_ABORT_HEARTBEAT && g_safety_first_abort.at_ms == 10100);
        report_for_a_minute(); assert(!abort_packets);
        beat(70000, T + 70000); check_at(70001); report_for_a_minute();
        assert(thread_comm_get_abort() && !abort_packets);
        return 0;
    }
    /* Everything below: closed at 1.6 s, the link returns before 10 s. */
    queue(opens[2], T + 1000);  /* Waiting in the board's own queue. */
    check_at(1600); assert(thread_comm_link_closed() && !gas());
    drain(); assert(!gas());
    if (CASE("reconnect")) {
        refused(opens[port], T + 3000);
        beat(5000, T + 5000); check_at(5001); assert(!gas());
        for (int i = 0; i < 3; i++) refused(opens[i], T + 5001); /* First second. */
        beat(5500, T + 5500); beat(6000, T + 6000); assert(!g_link_hold);
        for (int i = 0; i < 3; i++) { refused(opens[i], T + 3000); refused(opens[i], T + 6000); }
        for (uint64_t t = 6050; t < 30000; t += 50) {
            if (t % 500 == 0) beat(t, T + t);
            check_at(t); drain(); assert(!gas());  /* Never by itself. */
        }
        assert(!thread_comm_get_abort() && !board_abort_latch_is_set() && !abort_packets);
        refused(opens[port], T + 3000); /* Late retransmission. */
        accepted(opens[port], T + 30000); assert(gas() == before);
        queue(closes[port], T + 30001); drain(); assert(!gas());
        if (port) { queue_automatic(opens[port], T + 30002); drain(); assert(gas() == before); }
        return 0;
    }
    if (CASE("closes_pass")) { /* A drive found on during the hold or after it. */
        for (int after = 0; after < 2; after++) {
            for (int i = 0; i < 3; i++) {
                ports[i].ODR = 1; queue(closes[i], 1); drain(); assert(!gas());
                if (!i) continue;
                const uint32_t refusal = board_refusal_current();
                ports[i].ODR = 1; queue_automatic(closes[i], 1); drain(); assert(!gas() && board_refusal_current() == refusal);
            }
            beat(5000, T + 5000); beat(6000, T + 6000); assert(!g_link_hold);
        }
        return 0;
    }
    if (CASE("abort_passes")) { assert(thread_comm_request_manual_abort() == 0 && thread_comm_get_abort()); return 0; }
    if (CASE("auto_abort_passes")) { assert(thread_comm_request_automatic_abort(1U) && thread_comm_get_abort()); return 0; }
    if (CASE("aborted_state_passes")) {
        assert(thread_comm_apply_managed_flight_state(ACTUATOR_FLIGHT_STATE_ABORTED) == TX_SUCCESS);
        assert(thread_comm_get_abort()); return 0;
    }
    if (CASE("old_heartbeat")) { /* A heartbeat queued at the loss arrives first. */
        beat(5000, T + 1100); beat(5001, T + 1600); refused(opens[port], T + 4000);
        beat(5500, T + 5500); beat(6000, T + 6000); refused(opens[port], T + 4000);
        accepted(opens[port], T + 6001); return 0;
    }
    if (CASE("flapping")) { /* Single heartbeats never end the hold. */
        for (uint64_t t = 3000; t < 60000; t += 3000) { beat(t, T + t); check_at(t + 1600); refused(opens[port], T + t + 1); }
        assert(g_link_hold && !thread_comm_get_abort()); return 0;
    }
    /* Station clock after the loss: restarted far behind, set forward, then
     * set back once the hold is over. Opens pass as soon as the hold ends. */
    const uint64_t S = CASE("clock_back") ? 500 : CASE("clock_forward") ? T * 1000 : T;
    if (CASE("no_clock")) { /* Unstamped heartbeats never end the hold or change the cutoff; closes pass. */
        for (uint64_t t = 5000; t < 30000; t += 500) { beat(t, 0); refused(opens[port], 0); refused(opens[port], T + 3000); }
        ports[port].ODR = 1; queue(closes[port], 0); drain(); assert(!gas());
        beat(30000, T + 30000); beat(30500, T + 30500); beat(30600, 0); beat(31000, T + 31000);
        refused(opens[port], T + 30900); beat(31500, 0); beat(33500, 0);
        refused(opens[port], 0); refused(opens[port], T + 30900); accepted(opens[port], T + 31001); return 0;
    }
    if (CASE("same_stamp")) { /* One old heartbeat again and again is not a link. */
        for (uint64_t t = 5000; t < 30000; t += 500) { beat(t, T + 2000); refused(opens[port], T + 3000); }
        return 0;
    }
    if (CASE("back_while_settling")) {
        beat(5000, T + 5000); beat(5500, T + 5500); beat(5600, 400);
        for (uint64_t t = 6000; t < 8000; t += 500) { beat(t, t - 5200); refused(opens[port], t - 5199); }
        beat(8000, 2800); accepted(opens[port], 2801); return 0;
    }
    beat(5000, S + 5000); beat(5500, S + 5500); beat(6000, S + 6000);
    assert(!g_link_hold);
    if (CASE("later_back")) {
        /* 7500 starts the 1 s again, 8500 ends it. */
        for (uint64_t t = 6500; t < 8500; t += 500) { beat(t, t - 5500); refused(opens[port], t - 5499); }
        beat(8500, 3000); accepted(opens[port], 3001);
    } else if (CASE("two_late_heartbeats")) { /* Different and advancing, between and right after new ones. */
        beat(6400, T + 2000); beat(6450, T + 2500); refused(opens[port], T + 3000);
        for (uint64_t t = 6500; t < 12000; t += 500) {
            beat(t, T + t); beat(t + 100, T + 2000 + t / 100); beat(t + 400, T + 2001 + t / 100); refused(opens[port], T + 3000);
        }
        /* Two new ones lost on top. */
        beat(12400, T + 2600); beat(12900, T + 2700); refused(opens[port], T + 3000); beat(12950, T + 12950);
        refused(opens[port], T + 3000); accepted(opens[port], T + 12951);
    } else if (CASE("late_heartbeat")) { /* Single late ones from the loss, between new ones. */
        for (uint64_t t = 6500; t < 9000; t += 500) {
            beat(t, T + 2000); refused(opens[port], T + 3000); beat(t + 10, T + t);
        }
        accepted(opens[port], T + 9000);
        /* One before a second loss and one after it are not two in a row. */
        beat(9500, T + 2000); check_at(11000); assert(!gas() && g_link_hold);
        beat(12000, T + 12000); beat(12500, T + 12500); beat(13000, T + 13000);
        beat(13100, T + 2000); refused(opens[port], T + 11500);
    } else {
        assert(CASE("clock_back") || CASE("clock_forward"));
        accepted(opens[port], S + 6001);
        /* A second loss in the new time base does the same. */
        check_at(7600); assert(!gas() && thread_comm_link_closed());
        beat(9000, 300); beat(9500, 800); beat(10000, 1300); accepted(opens[port], 1301);
    }
    return 0;
}
"""


class LinkLossTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        owner = (ROOT / 'Core/Src/thread_comm.c').read_text()
        main = (ROOT / 'Core/Src/main_task.c').read_text()
        safety = (ROOT / 'Core/Src/safety_task.c').read_text()
        reporter = (ROOT / 'Core/Src/telemetry_thread.c').read_text()
        fixture = ast.parse((ROOT / 'tests/test_board_recovery_owner.py').read_text())
        strings = [n.value for n in ast.walk(fixture)
                   if isinstance(n, ast.Constant) and isinstance(n.value, str)]
        tx = next(s for s in strings if 'typedef unsigned UINT;' in s)
        code = next(s for s in strings if 'PRODUCTION' in s and 'int main(void)' in s)
        code = code[:code.index('int main(void)')].replace('PRODUCTION', owner + '\n' + (ROOT / 'Core/Src/launch_link.c').read_text())
        parts = ''.join(f'#define {name}_GPIO_Port (&ports[{i}])\n#define {name}_Pin 1U\n'
                        for i, name in enumerate(PINS))
        parts += '\n'.join(re.findall(r'#define SAFETY_(?:LINK_ABORT|INITIAL_HEARTBEAT)_MS .*', safety)) + '\n'
        parts += '\n'.join(function(main, name) for name in (
            'recovery_read_outputs', 'igniter_on', 'igniter_off', 'link_close_apply_locked',
            'apply_automatic_valve', 'apply_manual_valve_locked', 'handle_command')) + '\n'
        parts += function(safety, 'safety_check_heartbeat') + '\n' + function(reporter, 'telemetry_report_safety_abort')
        cls.tmp = tempfile.TemporaryDirectory(prefix='link-loss-')
        cls.addClassCleanup(cls.tmp.cleanup)
        p = pathlib.Path(cls.tmp.name)
        (p / 'tx_api.h').write_text(tx)
        (p / 'test.c').write_text('#include <stdlib.h>\n#include <stdbool.h>\n' + code +
                                  HARNESS.replace('PRODUCTION_PARTS', parts, 1).replace('VALVE_BOARD', (ROOT / 'tests/fixtures/launch_exchange/valve_board.inc').read_text()))
        cls.exe = p / 'test'
        subprocess.run(['cc', '-std=c11', '-Wall', '-Wextra', '-Werror', '-fsanitize=address,undefined',
                        '-I' + str(p), '-I' + str(ROOT / 'Core/Inc'), str(p / 'test.c'),
                        str(ROOT / 'Core/Src/launch_exchange.c'), '-o', str(cls.exe)], check=True)

    def run_case(self, scenario, state, port):
        with self.subTest(scenario=scenario, state=state, output=PINS[port] if port >= 0 else 'none'):
            subprocess.run([str(self.exe), scenario, str(state), str(port)], check=True)

    def each(self, *scenarios, states=(0, 1, 2, 6), ports=(0, 1, 2)):
        for scenario in scenarios:
            for state in states:
                for port in ports:
                    self.run_case(scenario, state, port)

    def test_drive_on_closes_at_1500_ms_and_latches_at_10_s_without_a_network_abort(self):
        self.each('latch', 'back_in_time')

    def test_active_phase_with_every_drive_off_latches_at_10_s(self):
        self.each('latch', states=(2, 6), ports=(-1, 3, 4))

    def test_idle_never_latches_with_the_drives_off(self):
        # Quick disconnect and stepper holding outputs do not count.
        self.each('quiet', states=(0, 1), ports=(-1, 3, 4))

    def test_without_a_running_launch_the_close_works_and_only_the_mark_stops_the_abort(self):
        self.each('launch_latched', 'launch_refused')

    def test_no_open_before_the_station_was_heard(self):
        self.each('never_heard')

    def test_accepting_launch_cancels_both_steps_and_the_igniter_stays_on(self):
        self.each('launch', 'launch_after_close')

    def test_reconnect_keeps_the_drives_off_until_a_new_command(self):
        self.each('reconnect', 'old_heartbeat', 'flapping')

    def test_an_open_sent_in_a_loss_with_the_drives_off_is_refused(self):
        self.each('late_open')

    def test_late_heartbeats_do_not_admit_an_old_open(self):
        self.each('late_heartbeat', 'two_late_heartbeats', 'same_stamp', 'no_clock')

    def test_closes_and_aborts_are_never_held(self):
        self.each('closes_pass', 'abort_passes', 'auto_abort_passes', 'aborted_state_passes')

    def test_station_clock_changes_do_not_extend_the_hold(self):
        self.each('clock_back', 'clock_forward', 'later_back', 'back_while_settling')

    def test_other_causes_still_send_the_network_abort(self):
        self.each('other_cause', states=(1, 2, 6), ports=(-1, 2))


if __name__ == '__main__':
    unittest.main()
