"""Once the board has an ABORT, a Launch from before it never starts or continues.

Production packet handlers, launch exchange, state owner and igniter sequence; the SDK, time and backup
registers are host stubs. A recovery installs its cutoff as the recovery transport does."""
import ast
import pathlib
import re
import subprocess
import tempfile
import unittest

import test_link_loss
from test_launch_abort_policy import function

ROOT = pathlib.Path(__file__).resolve().parents[1]

SDK = r"""
typedef int SedsResult;
typedef void SedsRouter;
enum { SEDS_OK = 0, SEDS_BAD_ARG = -1, SEDS_ERR = -2, SEDS_IO = -9, SEDS_PERMISSION_DENIED = -20 };
enum { SEDS_DT_ABORT = 1, SEDS_DT_ACTUATOR_COMMAND = 9 };
typedef struct {
    uint32_t ty; const char *sender; size_t sender_len; const uint8_t *payload; size_t payload_len;
    uint64_t timestamp; uint16_t time_epoch;
} SedsPacketView;
"""

STUBS = r"""
#include "board_stamp.h"
#define igniterOnLaunch igniterOn
static struct { void *r; } g_router = {(void *)1};
static SedsRouter *recovery_router = (void *)1;
static uint64_t station_ms; /* The station's clock now. */
static SedsResult seds_router_network_stamp_age_ms(void *r, uint16_t e, uint64_t t, uint8_t *k, int64_t *a) {
    (void)r; (void)e; *k = 0; *a = (int64_t)station_ms - (int64_t)t; return SEDS_OK;
}
static int32_t seds_pkt_get_u8(const SedsPacketView *p, uint8_t *v, size_t n) { (void)n; *v = p->payload[0]; return 1; }
static SedsResult board_recovery_sync_command_cutoff(void) { return SEDS_OK; }
static uint8_t board_recovery_command_is_stale(const SedsPacketView *p) { (void)p; return 0; }
static uint8_t board_recovery_automatic_is_stale(const SedsPacketView *p) { (void)p; return 0; }
static uint8_t board_recovery_command_stale_reason(const SedsPacketView *p) { (void)p; return 0; }
static uint8_t board_recovery_manual_stop_source_allowed(void *r, const SedsPacketView *p) { (void)r; return p->sender_len == 2; }
static uint32_t g_command_queue_drop_count, g_launch_manual_epoch;
static ULONG g_launch_sequence_igniter_start_ticks, g_launch_sequence_igniter_stop_ticks, g_launch_sequence_holdoff_start_ticks;
static thread_comm_launch_owner_t g_launch_owner;
static ULONG ms_to_ticks(uint32_t ms) { return ms; }
"""

MAIN = r"""
#define T UINT64_C(1794183589988)
#define BASE 30000U /* The board has run since before the press. */
#define IS(name) (!strcmp(argv[1], name))
static uint16_t epoch = 3;
static void control(void) {
    if (thread_comm_get_abort()) { /* The control loop's Abort branch. */
        main_task_force_outputs_safe_off(); g_igniter_on = 0;
        g_launch_sequence_active = g_launch_sequence_igniter_started = g_launch_sequence_holdoff_active = 0;
    }
    drain(); service_launch_sequence();
}
/* The Valve Board's exchange for the Launch of this press; the command without it starts nothing. */
#define PASS() control()
VALVE_BOARD
static void igniter_command(uint64_t at, uint64_t stamp) {
    static const uint8_t cmd = CMD_IGNITER_SEQUENCE;
    const SedsPacketView p = {.ty = SEDS_DT_ACTUATOR_COMMAND, .sender = "VB", .sender_len = 2, .payload = &cmd,
                              .payload_len = 1, .timestamp = stamp, .time_epoch = epoch};
    station_ms = at; assert(Valve_Command_handler(&p, 0) != SEDS_OK); control();
    int64_t age; assert(board_recovery_stamp_age(0, board_stamp_pack(epoch, stamp), &age));
    if (age <= 5000) (void)exchange_launch(board_stamp_pack(epoch, stamp), age, (uint32_t)now_ms);
    lx_message_t out; assert(launch_link_service((uint32_t)now_ms, false, &out)); control();
}
static void abort_from(const char *text, size_t n, uint64_t stamp) {
    const SedsPacketView p = {.ty = SEDS_DT_ABORT, .sender = "GS", .sender_len = 2, .payload = (const uint8_t *)text,
                              .payload_len = n, .timestamp = stamp, .time_epoch = epoch};
    assert(Abort_handler(&p, 0) == SEDS_OK); control(); assert(thread_comm_get_abort() && !ports[0].ODR);
}
/* FLIGHT_STATE Launch is refused in Abort. */
static void late_state(uint64_t stamp) {
    assert(thread_comm_apply_network_flight_state(ACTUATOR_FLIGHT_STATE_LAUNCH, board_stamp_pack(epoch, stamp)) != TX_SUCCESS);
}
static void nothing_starts(uint64_t stamp) {
    for (const uint64_t end = now_ms + 16000; now_ms < end; now_ms += 10) {
        if (now_ms % 500 == 0) { late_state(stamp); igniter_command(T + now_ms, stamp); late_state(stamp); }
        control(); assert(!ports[0].ODR);
    }
}
static void recover(uint64_t stamp) {
    BoardRecoverySnapshot s;
    assert(thread_comm_publish_command_cutoff(board_stamp_pack(epoch, stamp)) == TX_SUCCESS);
    assert(board_recovery_snapshot(&s) == 0 && board_recovery_begin_prepare(1, s.abort_epoch) == 0);
    (void)board_recovery_apply_safe(1, s.abort_epoch, &s); board_recovery_execute_owned();
    assert(!thread_comm_get_abort());
}
static void new_launch_works(void) {
    const uint64_t t = now_ms; igniter_command(T + t, T + t);
    while (now_ms < t + 4990) { now_ms += 10; control(); assert(!ports[0].ODR); }
    now_ms += 20; control(); assert(ports[0].ODR);
}
int main(int argc, char **argv) {
    assert(argc == 3);
    TX_BYTE_POOL pool = {0};
    assert(thread_comm_init(&pool) == 0);
    (void)read_outputs; (void)recovery_read_outputs;
    board_recovery_bind_owner(recovery_read_outputs, prepare, finish);
    launch_link_init(); assert(thread_comm_bind_launch_stop(launch_stop_locked) == 0);
    assert(thread_comm_set_flight_state((uint8_t)atoi(argv[2])) == 0);
    now_ms = BASE;
    const uint64_t pressed = T + BASE;
    if (IS("plain")) { new_launch_works(); return 0; }
    if (!strncmp(argv[1], "running", 7) || IS("burning")) igniter_command(pressed, pressed);
    for (const uint64_t at = BASE + (IS("burning") ? 6000 : strncmp(argv[1], "near", 4) ? 1000 : 5); now_ms < at; now_ms += 10) control();
    assert(ports[0].ODR == IS("burning"));
    static const char manual[] = "SEDS_MANUAL_ABORT_V1:K";
    if (IS("equal_stamp")) abort_from(manual, sizeof manual - 1, pressed);
    else if (IS("no_time")) abort_from("stop", 4, 0);
    else abort_from(manual, sizeof manual - 1, T + now_ms);
    if (!strncmp(argv[1], "restart", 7)) { assert(thread_comm_init(&pool) == 0); assert(thread_comm_get_abort()); }
    if (strstr(argv[1], "recovered")) {
        if (IS("epoch_recovered")) { epoch++; recover(500); epoch--; nothing_starts(pressed); return 0; }
        now_ms += 500; recover(T + now_ms);
        nothing_starts(pressed); new_launch_works(); return 0;
    }
    nothing_starts(pressed); nothing_starts(T + now_ms); assert(thread_comm_get_abort());
    return 0;
}
"""


class OldLaunchAfterAbortTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        def read(name):
            return (ROOT / 'Core/Src' / name).read_text()
        main, telemetry = read('main_task.c'), read('telemetry.c')
        strings = [n.value for n in ast.walk(ast.parse((ROOT / 'tests/test_board_recovery_owner.py').read_text()))
                   if isinstance(n, ast.Constant) and isinstance(n.value, str)]
        tx = next(s for s in strings if 'typedef unsigned UINT;' in s)
        owner = next(s for s in strings if 'PRODUCTION' in s and 'int main(void)' in s)
        owner = owner[:owner.index('int main(void)')].replace('PRODUCTION', read('thread_comm.c') + '\n' + read('launch_link.c'))
        pins = ''.join(f'#define {name}_GPIO_Port (&ports[{i}])\n#define {name}_Pin 1U\n'
                       for i, name in enumerate(test_link_loss.PINS))
        parts = [pins, 'static void start_launch_sequence(uint64_t s, uint32_t e);']
        parts += [function(main, n) for n in ('recovery_read_outputs', 'igniter_on', 'igniter_off',
                                              'apply_automatic_valve', 'apply_manual_valve_locked', 'handle_command')]
        parts += [STUBS, *re.findall(r'#define LAUNCH_SEQUENCE_\w+ +\w+', main),
                  next(line for line in main.splitlines() if line.endswith('LaunchStart;')),
                  function(read('board_recovery_transport.c'), 'board_recovery_stamp_age')]
        parts += [function(telemetry, n) for n in ('Valve_Command_handler', 'Abort_handler')]
        parts += [function(main, n) for n in ('start_launch_sequence_locked', 'start_launch_sequence',
                                              'service_launch_sequence_locked', 'service_launch_sequence',
                                              'launch_stop_locked')]
        harness = test_link_loss.HARNESS
        drain = harness[harness.index('static void drain(void)'):]
        drain = drain[:drain.index('\n}\n') + 3]
        harness = harness[:harness.index('PRODUCTION_PARTS')]
        for old, new in (('static void start_launch_sequence(uint64_t s, uint32_t e) { (void)s; (void)e; }\n', ''),
                         ('#define SEDS_OK 0\n#define SEDS_DT_ABORT 1\n', SDK),
                         ('return ticks; }', 'return (ULONG)now_ms; }')):
            assert harness.count(old) == 1, old
            harness = harness.replace(old, new)
        cls.tmp = tempfile.TemporaryDirectory(prefix='old-launch-')
        cls.addClassCleanup(cls.tmp.cleanup)
        p = pathlib.Path(cls.tmp.name)
        (p / 'tx_api.h').write_text(tx)
        (p / 'test.c').write_text('#include <stdlib.h>\n#include <stdbool.h>\n' + owner + harness +
                                  '\n'.join(parts) + '\n' + drain +
                                  MAIN.replace('VALVE_BOARD', (ROOT / 'tests/fixtures/launch_exchange/valve_board.inc').read_text()))
        cls.exe = p / 'test'
        subprocess.run(['cc', '-std=c11', '-Wall', '-Wextra', '-Werror', '-Wno-unused', '-fsanitize=address,undefined',
                        '-I' + str(p), '-I' + str(ROOT / 'Core/Inc'), str(p / 'test.c'),
                        str(ROOT / 'Core/Src/launch_exchange.c'), '-o', str(cls.exe)], check=True)

    def each(self, *scenarios):
        for scenario in scenarios:
            for state in (2, 6):
                with self.subTest(scenario=scenario, state=state):
                    subprocess.run([str(self.exe), scenario, str(state)], check=True)

    def test_while_aborted(self):
        self.each('late', 'near', 'running', 'burning', 'equal_stamp', 'no_time', 'restart')

    def test_after_a_recovery_only_a_new_launch_starts(self):
        self.each('recovered', 'near_recovered', 'running_recovered', 'restart_recovered', 'epoch_recovered')

    def test_a_launch_without_an_abort(self):
        self.each('plain')


if __name__ == '__main__':
    unittest.main()
