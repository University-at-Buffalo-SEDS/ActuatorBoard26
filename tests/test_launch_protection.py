"""A Launch that did not go through leaves every automatic protection on, also while
the station stays in flight state Launch. A Launch confirmed by the Valve Board
switches them off, also after a reset.

Runs the production state owner, link supervision, igniter sequence and launch_link.c; the Valve Board
is the same exchange module in its other role. Outputs and time are host stubs."""
import ast
import pathlib
import re
import subprocess
import tempfile
import unittest

from test_launch_abort_policy import function

ROOT = pathlib.Path(__file__).resolve().parents[1]

HARNESS = r"""
#include <string.h>
#include <stdlib.h>
#include "safety_diagnostics.h"
#include "board_commands.h"
#include "launch_exchange.h"
static uint64_t now_ms, safety_heartbeat_missing_since_ms;
static uint32_t safety_heartbeat_timeout_count;
static uint64_t safety_now_ms(void) { return now_ms; }
static uint64_t telemetry_event_clock_snapshot(void) { return 9000; }
ULONG tx_time_get(void) { return (ULONG)now_ms; }
@CHECK@
static uint32_t out; /* 1 igniter, 2 nitrogen, 4 nitrous */
static uint8_t read_out(uint32_t *mask) { *mask = out; return BOARD_RECOVERY_OUTPUTS_VALID | (out ? 0U : BOARD_RECOVERY_SAFE_OUTPUTS); }
static int fired, fault_low;
typedef struct { uint32_t *out; } igniter_t;
static igniter_t igniter = {&out};
static int igniterOn(igniter_t *h) { if (fault_low) return -1; *h->out |= 1U; return 0; }
static void igniterOnLaunch(igniter_t *h) { *h->out |= 1U; fired++; }
static void igniterOff(igniter_t *h) { *h->out &= ~1U; }
static uint8_t g_igniter_on, g_launch_sequence_active, g_launch_sequence_igniter_started, g_launch_sequence_holdoff_active;
static ULONG g_launch_sequence_igniter_start_ticks, g_launch_sequence_igniter_stop_ticks, g_launch_sequence_holdoff_start_ticks;
static uint32_t g_launch_manual_epoch;
static thread_comm_launch_owner_t g_launch_owner;
static uint8_t g_manual_refused;
static void publish_expected_outputs(void) {}
static int publish_umbilical_status(unsigned c, unsigned v) { (void)c; (void)v; return 0; }
static void apply_automatic_valve(uint8_t c) { (void)c; }
@LINK@
@SEQUENCE@
static void by_hand(uint8_t command) { /* as handle_command does, under the state owner */
    assert(tx_mutex_get(&g_thread_comm_state_mutex, TX_WAIT_FOREVER) == TX_SUCCESS); apply_manual_valve_locked(&command); assert(tx_mutex_put(&g_thread_comm_state_mutex) == TX_SUCCESS);
}
static void control(void) {
    thread_comm_msg_t m; uint32_t e = 0;
    while (thread_comm_receive_owned(&m, &e) == TX_SUCCESS)
        if (m.cmd == CMD_IGNITER_SEQUENCE) start_launch_sequence(m.timestamp_ms, e);
    service_launch_sequence();
}
static lx_vb_t vb = {.boot = 5};
static int silent, deaf, still; /* silent: nothing from the Valve Board arrives; deaf: nothing reaches it; still: the control task stands still */
static uint64_t next_beat;
static void to_vb(const lx_message_t *m);
static void to_ab(const lx_message_t *m) {
    lx_message_t answer;
    if (!m->kind || silent) return;
    assert(launch_link_receive(m, (int64_t)now_ms - (int64_t)m->stamp, 7, (uint32_t)now_ms, &answer)); to_vb(&answer);
}
static void to_vb(const lx_message_t *m) { lx_message_t answer; if (!m->kind || deaf) return; lx_vb_receive(&vb, m, (uint32_t)now_ms, &answer); to_ab(&answer); }
static void go(uint64_t ms) {
    while (now_ms < ms) {
        lx_message_t m;
        now_ms += 10;
        if (next_beat && now_ms >= next_beat) { assert(thread_comm_note_groundstation_heartbeat(now_ms) == 0); @NOTE@ next_beat += 500; }
        lx_vb_service(&vb, (uint32_t)now_ms, &m); to_ab(&m);
        if (lx_vb_pilot_due(&vb, (uint32_t)now_ms)) lx_vb_pilot_opened(&vb);
        assert(launch_link_service((uint32_t)now_ms, false, &m)); to_vb(&m);
        if (!still) control();
        safety_check_heartbeat();
    }
}
static void press(uint64_t stamp) { lx_vb_start(&vb, stamp, (uint32_t)stamp + 5000U, (uint32_t)stamp + 10000U, (uint32_t)now_ms); }
static void state_launch(uint64_t stamp) { assert(thread_comm_apply_network_flight_state(ACTUATOR_FLIGHT_STATE_LAUNCH, stamp) == TX_SUCCESS); }
static uint8_t aborted(void) { return thread_comm_get_abort(); }
int main(int argc, char **argv) {
    assert(argc == 4);
#define CASE(name) (!strcmp(argv[1], name))
    const uint8_t state = (uint8_t)atoi(argv[2]);
    const int reset = CASE("reset_waiting") ? 1 : CASE("reset_confirmed") ? 2 : 0;
    TX_BYTE_POOL pool = {0};
    (void)read_outputs; (void)prepare;
    assert(thread_comm_init(&pool) == 0); board_recovery_bind_owner(read_out, prepare, finish); @BIND@
    assert(thread_comm_set_flight_state(state) == 0);
    assert(thread_comm_note_groundstation_heartbeat(1) == 0); next_beat = 500; go(10000);
    int live = 0; /* the Launch went through */
    if (CASE("no_launch")) (void)0;
    else if (CASE("state_only")) state_launch(10001);
    else if (CASE("too_old")) { press(4000); vb.igniter_at = vb.pilot_at = (uint32_t)now_ms + 3000U; state_launch(10001); }
    else if (CASE("not_confirmed")) { press(10000); state_launch(10001); deaf = 1; }             /* AB's answer is lost */
    else if (CASE("vb_gone")) { press(10000); state_launch(10001); deaf = 1; go(10050); silent = 1; }
    else if (CASE("vb_cancels")) { press(10000); state_launch(10001); go(12000); lx_vb_cancel(&vb, LX_ABORT_CONTINUITY, (uint32_t)now_ms); }
    else if (CASE("vb_cancels_late")) { press(10000); state_launch(10001); go(12000); deaf = silent = 1; go(17000); deaf = silent = 0; lx_vb_cancel(&vb, LX_ABORT_CONTINUITY, (uint32_t)now_ms); }
    else if (CASE("hand_on") || CASE("hand_on_fault")) { /* refused during the launch (msg219 item 2), with or without the fault pin */
        press(10000); state_launch(10001); go(12000); fault_low = CASE("hand_on_fault"); by_hand(CMD_IGNITER_ON); assert(!(out & 1U) && g_launch_sequence_active); live = 1; }
    else if (CASE("hand_off_before")) { press(10000); state_launch(10001); go(12000); by_hand(CMD_IGNITER_OFF); }
    else if (CASE("hand_off_early")) { press(10000); state_launch(10001); go(17000); assert(fired); by_hand(CMD_IGNITER_OFF); assert(!launch_latch); }
    else if (CASE("hand_off_late")) { press(10000); state_launch(10001); go(22000); by_hand(CMD_IGNITER_OFF); assert(!(out & 1U)); go(23000); assert(g_ab.state == LX_AB_ARMED); live = 1; }
    else if (CASE("hand_off_at_pilot")) { press(10000); state_launch(10001); go(20100); assert(vb.outcome == LX_PILOT_OPENED); by_hand(CMD_IGNITER_OFF); assert(!(out & 1U)); live = 1; }
    else if (CASE("vb_abort_late")) { press(10000); state_launch(10001); go(22000); lx_vb_cancel(&vb, LX_ABORT_OPERATOR, (uint32_t)now_ms); go(22100); assert(!(out & 1U)); live = 1; }
    else if (CASE("ab_abort")) { press(10000); state_launch(10001); go(12000); assert(thread_comm_request_manual_abort() == TX_SUCCESS); go(13000); assert(!launch_latch); return 0; }
    else if (CASE("igniter_late")) { /* the control task stands still over the igniter's time: igniter stays off, Pilot closed */
        press(10000); state_launch(10001); go(14900); still = 1; go(15000 + LX_IGNITER_LATE_MS + 20); still = 0; go(16000); assert(!fired && vb.outcome == LX_DENIED && vb.reason == (LX_BY_AB | LX_TOO_LATE)); }
    else if (CASE("igniter_in_time")) { press(10000); state_launch(10001); go(14900); still = 1; go(15000 + LX_IGNITER_LATE_MS - 30); still = 0; go(16000); assert(fired); live = 1; }
    else if (CASE("holdoff")) { /* AB's "armed" is lost; VB's cancel comes just after the igniter went off; the next Launch fires. */
        press(10000); state_launch(10001); while (!g_launch_sequence_active) go(now_ms + 10); deaf = silent = 1; go(25500); assert(fired == 1 && g_launch_sequence_holdoff_active); deaf = silent = 0;
        go(40000); assert(!launch_latch && vb.outcome == LX_ENDED); press(40000); go(52000); assert(fired == 2 && vb.outcome == LX_PILOT_OPENED); return 0; }
    else if (CASE("not_started")) { /* A sequence that the control task does not start is never "armed". */
        g_launch_sequence_holdoff_active = 1; g_launch_sequence_holdoff_start_ticks = (ULONG)now_ms; press(10000); go(26000); assert(!fired && vb.outcome != LX_PILOT_OPENED && !launch_latch); return 0; }
    else if (CASE("fired_lost")) { /* armed; everything from AB lost from just before its igniter: VB never hears "fired", Pilot stays closed, the igniter is stopped */
        press(10000); state_launch(10001); go(14990); deaf = 1; go(21000); assert(fired && !(out & 1U) && vb.outcome == LX_ENDED && vb.reason == (LX_BY_VB | LX_IGNITER_OFF)); deaf = 0; }
    else if (CASE("confirmed") || reset) { if (reset == 1) deaf = 1; press(10000); state_launch(10001); live = reset != 1; }
    else return 2;
    go(26000);
    if (live) assert(fired && (reset || vb.outcome == LX_PILOT_OPENED));
    else assert(vb.outcome != LX_PILOT_OPENED);
    if (reset) { /* Only the backup registers stay. */
        const uint8_t mark = launch_latch;
        @RESET@
        launch_latch = mark; assert(thread_comm_init(&pool) == 0); board_recovery_bind_owner(read_out, prepare, finish); @BIND@
        silent = deaf = 1; assert(thread_comm_note_groundstation_heartbeat(now_ms) == 0); state_launch(10002);
    }
    assert(!aborted());
    if (!strcmp(argv[3], "pressure")) assert(thread_comm_request_automatic_abort(1U) == !live && aborted() == !live);
    else if (!strcmp(argv[3], "station")) assert(thread_comm_request_automatic_abort(0U) == !live && aborted() == !live);
    else if (!strcmp(argv[3], "link")) {
        next_beat = 0; out |= 2U; go(now_ms + 10600); assert(aborted() == !live); go(now_ms + 120000); assert(aborted() == !live);
    } else if (!strcmp(argv[3], "close")) { /* The Valve Board's overpressure close is taken, an automatic open is not. */
        thread_comm_msg_t m; uint32_t e = 0;
        assert(thread_comm_admit_network_automatic((thread_comm_msg_t){.cmd = CMD_NITROUS_CLOSE, .timestamp_ms = 90000}, 90000) == TX_SUCCESS);
        assert((thread_comm_receive_owned(&m, &e) == TX_SUCCESS) == !live);
        if (!CASE("no_launch")) {
            assert(thread_comm_admit_network_automatic((thread_comm_msg_t){.cmd = CMD_NITROUS_OPEN, .timestamp_ms = 90001}, 90001) == TX_SUCCESS);
            assert(thread_comm_receive_owned(&m, &e) != TX_SUCCESS);
        }
    } else return 2;
    return 0;
}
"""
SEQUENCE = ('ms_to_ticks', 'igniter_on', 'igniter_off', 'launch_stop_locked', 'start_launch_sequence_locked', 'start_launch_sequence',
            'service_launch_sequence_locked', 'service_launch_sequence', 'apply_manual_valve_locked')
RESET = ('g_thread_comm_initialized = 0; g_thread_comm_abort = 0; memset(&g_accepted_launch, 0, sizeof g_accepted_launch); '
         'g_launch_continuity = 0; g_safety_report_closing = 0; g_launch_sequence_active = g_launch_sequence_igniter_started = g_launch_sequence_holdoff_active = 0; out = 0; '
         'g_thread_comm_flight_state = ACTUATOR_FLIGHT_STATE_STARTUP; ')


def build(cls, root=ROOT, link=None, note='thread_comm_note_link_heartbeat(now_ms, now_ms);',
          bind='launch_link_init(); assert(thread_comm_bind_launch_stop(launch_stop_locked) == 0);',
          reset='g_launch_mark_owned = 0; memset(&g_ab, 0, sizeof g_ab); memset(&g_confirm, 0, sizeof g_confirm);'):
    owner = (root / 'Core/Src/thread_comm.c').read_text()
    safety = (root / 'Core/Src/safety_task.c').read_text()
    fixture = ast.parse((root / 'tests/test_board_recovery_owner.py').read_text())
    strings = [n.value for n in ast.walk(fixture) if isinstance(n, ast.Constant) and isinstance(n.value, str)]
    tx = next(s for s in strings if 'typedef unsigned UINT;' in s)
    code = next(s for s in strings if 'PRODUCTION' in s and 'int main(void)' in s)
    code = code[:code.index('int main(void)')].replace('PRODUCTION', owner)
    limits = '\n'.join(re.findall(r'#define SAFETY_(?:LINK_ABORT|INITIAL_HEARTBEAT|HEARTBEAT_TIMEOUT)_MS .*', safety))
    link = link or (root / 'Core/Src/launch_link.c').read_text()
    main = (root / 'Core/Src/main_task.c').read_text()
    sequence = '\n'.join([*re.findall(r'(?m)^#define LAUNCH_SEQUENCE_\w+ +\w+', main), next(l for l in main.splitlines() if l.endswith('LaunchStart;')),
                          *(function(main, n) for n in SEQUENCE)])
    harness = HARNESS.replace('@CHECK@', limits + '\n' + function(safety, 'safety_check_heartbeat')).replace('@LINK@', link).replace('@SEQUENCE@', sequence)
    harness = harness.replace('@NOTE@', note).replace('@BIND@', bind).replace('@RESET@', RESET + reset)
    cls.tmp = tempfile.TemporaryDirectory(prefix='launch-protection-')
    cls.addClassCleanup(cls.tmp.cleanup)
    p = pathlib.Path(cls.tmp.name)
    (p / 'tx_api.h').write_text(tx)
    (p / 'test.c').write_text('#include <stdbool.h>\n' + code + harness)
    cls.exe = p / 'test'
    subprocess.run(['cc', '-std=gnu11', '-Wall', '-Wextra', '-Werror', '-fsanitize=address,undefined', '-I' + str(p),
                    '-I' + str(root / 'Core/Inc'), '-I' + str(ROOT / 'Core/Inc'), str(p / 'test.c'),
                    str(ROOT / 'Core/Src/launch_exchange.c'), '-o', str(cls.exe)], check=True)


class LaunchProtectionTests(unittest.TestCase):
    FAILED = ('state_only', 'too_old', 'not_confirmed', 'vb_gone', 'vb_cancels', 'vb_cancels_late', 'reset_waiting', 'fired_lost',
              'hand_off_before', 'hand_off_early', 'igniter_late')
    THROUGH = ('confirmed', 'reset_confirmed', 'hand_off_late', 'hand_off_at_pilot', 'vb_abort_late', 'igniter_in_time', 'hand_on', 'hand_on_fault')
    CAUSES = ('pressure', 'station', 'link', 'close')

    @classmethod
    def setUpClass(cls):
        build(cls)

    def each(self, cases):
        failed = []
        for case in cases:
            for cause in self.CAUSES:
                for state in ('2', '6'):
                    r = subprocess.run([str(self.exe), case, state, cause], capture_output=True, text=True)
                    if r.returncode:
                        failed.append((case, cause, state, r.stderr.strip().splitlines()[:1]))
        self.assertEqual(failed, [])

    def test_without_a_launch_every_protection_works(self):
        self.each(('no_launch',))

    def test_a_failed_launch_leaves_every_protection_on(self):
        self.each(self.FAILED)

    def test_armed_means_that_the_sequence_runs(self):
        for case in ('holdoff', 'not_started'):
            with self.subTest(case):
                subprocess.run([str(self.exe), case, '6', 'pressure'], check=True)

    def test_an_abort_before_pilot_removes_the_latch(self):
        subprocess.run([str(self.exe), 'ab_abort', '6', 'pressure'], check=True)

    def test_a_confirmed_launch_never_aborts_by_itself(self):
        self.each(self.THROUGH)


if __name__ == '__main__':
    unittest.main()
