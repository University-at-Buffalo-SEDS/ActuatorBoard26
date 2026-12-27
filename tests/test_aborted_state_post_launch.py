"""A network Aborted flight state past Launch never latches the Actuator Board.

Past Launch (InFlight, Landed and the retired post-launch values 8..12 and 14)
the board refuses a network Aborted FLIGHT_STATE, also when the backup-register
launch latch reads clear (full power loss in flight). The check is RAM only
(flight_state_past_launch on the current flight state) and touches neither the
launch latch nor the Launch path. Before that (Startup, Idle, Fill, Armed and
Launch itself, which may not have gone through) Aborted latches as before, and
it does again once the station has set the state back to Startup or Idle. A
manual ABORT packet acts in every state.

With the verified launch latch set, the latch rule refuses a network Aborted
first. That refusal is final too: thread_comm answers
THREAD_COMM_STALE_TIMESTAMP, Flight_State_handler turns it into
SEDS_PERMISSION_DENIED and board_recovery_acked_refusal hands SEDSnet SEDS_OK,
so SEDSnet's own reliable delivery acknowledges it and the station stops
resending. Managed writes and rank regressions keep TX_QUEUE_ERROR.

Actual thread_comm.c; storage, backup registers and ThreadX are host fixtures
as in test_thread_comm.c. Each case runs in a fresh process. Actuator Board
only: the Valve Board keeps admitting Aborted after Launch.
"""
from pathlib import Path
import os
import subprocess
import tempfile
import unittest

from board_identity import BOARD_REPOSITORY
import test_aborted_flight_state_in_abort as handler

ROOT = Path(__file__).resolve().parents[1]

HARNESS = r'''
#include "thread_comm.h"
#include <assert.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
bool persistent_store_controls_ready(void) { return true; }
bool persistent_store_recovery_ready(void) { return true; }
bool persistent_store_bootstrap_pending(void) { return false; }
void persistent_store_hold_bootstrap(void) { assert(!"no storage hold"); }
bool persistent_store_publish_bootstrap_complete(void) { assert(!"no bootstrap publish"); return false; }
uint8_t board_recovery_manual_time_retired(uint64_t source) { (void)source; return 0U; }

/* RAM model of the backup registers; the launch latch reads clear throughout
 * (a full power loss in flight clears it). */
static uint8_t retained_abort, retained_launch;
static uint64_t retained_launch_stamp;
void board_launch_latch_set(void) { retained_launch = 1U; }
uint8_t board_launch_latch_set_verified(void) { board_launch_latch_set(); return 1U; }
uint8_t board_launch_latch_is_set(void) { return retained_launch; }
uint8_t board_launch_latch_was_verified(void) { return retained_launch; }
void board_launch_latch_note(uint64_t stamp) { retained_launch_stamp = stamp; }
uint64_t board_launch_latch_stamp(void) { return retained_launch ? retained_launch_stamp : 0U; }
uint8_t board_launch_latch_clear(void) { retained_launch = 0U; retained_launch_stamp = 0U; return 1U; }
void board_abort_latch_set(void) { retained_abort = 1U; }
uint8_t board_abort_latch_prepare_recovery(void) { retained_abort = 1U; return 1U; }
uint8_t board_abort_latch_clear_for_recovery(void) { retained_abort = retained_launch = 0U; return 1U; }
uint8_t board_abort_latch_is_set(void) { return retained_abort; }

UINT tx_mutex_create(TX_MUTEX *m, const char *n, UINT i) { (void)n; (void)i; m->locked = 0U; return TX_SUCCESS; }
UINT tx_mutex_get(TX_MUTEX *m, ULONG w) { (void)w; if (m->locked) return TX_MUTEX_ERROR; m->locked = 1U; return TX_SUCCESS; }
UINT tx_mutex_put(TX_MUTEX *m) { if (!m->locked) return TX_MUTEX_ERROR; m->locked = 0U; return TX_SUCCESS; }
UINT tx_semaphore_create(TX_SEMAPHORE *s, const char *n, ULONG c) { (void)n; s->count = c; return TX_SUCCESS; }
UINT tx_semaphore_get(TX_SEMAPHORE *s, ULONG w) { (void)w; if (!s->count) return TX_NO_INSTANCE; s->count--; return TX_SUCCESS; }
UINT tx_semaphore_put(TX_SEMAPHORE *s) { s->count++; return TX_SUCCESS; }

static uint64_t stamp = 9000ULL;
static UINT net(uint8_t state) { return thread_comm_apply_network_flight_state(state, ++stamp); }
static void unlatched(void) { assert(!thread_comm_get_abort() && !retained_abort && !retained_launch); }
static void latched(void) { assert(thread_comm_get_abort() && retained_abort && !retained_launch); }
/* Station Launch first (no Valve Board confirmation: no launch latch), then the state. */
static void reach(uint8_t state)
{
    if (state > ACTUATOR_FLIGHT_STATE_LAUNCH) assert(net(ACTUATOR_FLIGHT_STATE_LAUNCH) == TX_SUCCESS);
    assert(net(state) == TX_SUCCESS && thread_comm_get_flight_state() == state);
    unlatched();
}

int main(int argc, char **argv)
{
    assert(argc == 3);
    const char *scenario = argv[1];
    const uint8_t state = (uint8_t)atoi(argv[2]);
    TX_BYTE_POOL pool = {0};
    assert(thread_comm_init(&pool) == TX_SUCCESS);
    if (!strcmp(scenario, "latch_code") || !strcmp(scenario, "latch_set")) {
        /* A Launch confirmed with the Valve Board: the verified latch is set. */
        assert(net(ACTUATOR_FLIGHT_STATE_LAUNCH) == TX_SUCCESS);
        retained_launch = 1U;
        if (state != ACTUATOR_FLIGHT_STATE_LAUNCH) assert(net(state) == TX_SUCCESS);
        const UINT refused = net(ACTUATOR_FLIGHT_STATE_ABORTED);
        if (!strcmp(scenario, "latch_code")) { printf("%u\n", refused); return 0; }
        assert(refused == THREAD_COMM_STALE_TIMESTAMP);
        assert(thread_comm_get_flight_state() == state && !thread_comm_get_abort() && !retained_abort);
        /* Unchanged: managed Aborted and a rank regression stay TX_QUEUE_ERROR. */
        assert(thread_comm_apply_managed_flight_state(ACTUATOR_FLIGHT_STATE_ABORTED) == TX_QUEUE_ERROR);
        if (state != ACTUATOR_FLIGHT_STATE_LAUNCH) assert(net(ACTUATOR_FLIGHT_STATE_LAUNCH) == TX_QUEUE_ERROR);
        assert(thread_comm_get_flight_state() == state && !thread_comm_get_abort());
        /* The manual ABORT packet still acts. */
        assert(thread_comm_request_manual_abort_original_utc(stamp) == TX_SUCCESS);
        assert(thread_comm_get_abort() && retained_abort && retained_launch);
        return 0;
    }
    reach(state);
    if (!strcmp(scenario, "aborted_latches")) {
        assert(net(ACTUATOR_FLIGHT_STATE_ABORTED) == TX_SUCCESS);
        assert(thread_comm_get_flight_state() == ACTUATOR_FLIGHT_STATE_ABORTED);
        latched();
        return 0;
    }
    if (!strcmp(scenario, "aborted_refused")) {
        /* Final: Flight_State_handler acknowledges it (SEDS_PERMISSION_DENIED). */
        assert(net(ACTUATOR_FLIGHT_STATE_ABORTED) == THREAD_COMM_STALE_TIMESTAMP);
        assert(thread_comm_get_flight_state() == state);
        unlatched();
        assert(thread_comm_apply_managed_flight_state(ACTUATOR_FLIGHT_STATE_ABORTED) != TX_SUCCESS);
        assert(thread_comm_get_flight_state() == state);
        unlatched();
        return 0;
    }
    if (!strcmp(scenario, "manual_latches")) {
        /* The ABORT packet path (telemetry.c ABORT handler). */
        assert(net(ACTUATOR_FLIGHT_STATE_ABORTED) != TX_SUCCESS);
        unlatched();
        assert(thread_comm_request_manual_abort_original_utc(stamp) == TX_SUCCESS);
        latched();
        return 0;
    }
    if (!strcmp(scenario, "reset_then_latches")) {
        assert(net(ACTUATOR_FLIGHT_STATE_ABORTED) != TX_SUCCESS);
        unlatched();
        const uint8_t back = (uint8_t)atoi(getenv("RESET_STATE"));
        assert(net(back) == TX_SUCCESS && thread_comm_get_flight_state() == back);
        unlatched();
        assert(net(ACTUATOR_FLIGHT_STATE_ABORTED) == TX_SUCCESS);
        latched();
        return 0;
    }
    assert(!"unknown scenario");
    return 1;
}
'''

PRE_LAUNCH = (0, 1, 2, 6, 7)       # Startup, Idle, Fill, Armed, Launch
PAST_LAUNCH = (16, 13, 8, 9, 10, 11, 12, 14)  # InFlight, Landed, retired post-launch


@unittest.skipUnless(BOARD_REPOSITORY == 'ActuatorBoard26', 'Actuator Board admission rule')
class AbortedStatePastLaunchTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory(prefix='aborted-past-launch-')
        p = Path(cls.tmp.name)
        (p / 'harness.c').write_text(HARNESS)
        cls.exe = p / 'test'
        subprocess.run(['cc', '-std=c11', '-Wall', '-Wextra', '-Werror', '-fsanitize=address,undefined',
                        '-I' + str(ROOT / 'tests/mocks'), '-I' + str(ROOT / 'Core/Inc'),
                        str(ROOT / 'Core/Src/thread_comm.c'), str(p / 'harness.c'), '-o', str(cls.exe)],
                       check=True)

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def case(self, scenario, state, env=None):
        result = subprocess.run([str(self.exe), scenario, str(state)], capture_output=True, text=True,
                                env=env)
        self.assertEqual(result.returncode, 0, f'{scenario} {state}: {result.stdout}{result.stderr}')

    def test_network_aborted_past_launch_is_refused(self):
        for state in PAST_LAUNCH:
            with self.subTest(state=state):
                self.case('aborted_refused', state)

    def test_manual_abort_packet_past_launch_still_latches(self):
        for state in PAST_LAUNCH:
            with self.subTest(state=state):
                self.case('manual_latches', state)

    def test_network_aborted_before_and_at_launch_still_latches(self):
        for state in PRE_LAUNCH:
            with self.subTest(state=state):
                self.case('aborted_latches', state)

    def test_network_aborted_latches_again_after_reset_to_startup_or_idle(self):
        for past in (16, 13):
            for back in (0, 1):
                with self.subTest(past=past, back=back):
                    self.case('reset_then_latches', past, {**os.environ, 'RESET_STATE': str(back)})

    def test_launch_latch_refusal_is_final_for_the_network(self):
        for state in (7, 16, 13):
            with self.subTest(state=state):
                self.case('latch_set', state)

    def test_launch_latch_refusal_is_acknowledged_through_the_handler(self):
        """The code thread_comm returns, through the actual Flight_State_handler
        and board_recovery_acked_refusal: SEDS_OK (acknowledged) and counted."""
        code = subprocess.run([str(self.exe), 'latch_code', '16'], capture_output=True, text=True, check=True)
        result = int(code.stdout.strip())
        stub = ('static UINT thread_comm_apply_network_flight_state(uint8_t s,uint64_t t){(void)t;applies++;'
                'if(s==FLIGHT_STATE_NET_ABORTED)abort_latched=1;return TX_SUCCESS;}')
        assert stub in handler.HARNESS
        harness = handler.HARNESS.replace(stub, 'static UINT thread_comm_apply_network_flight_state(uint8_t s,uint64_t t)'
                                          '{(void)s;(void)t;applies++;return %uU;}' % result)
        telemetry = (ROOT / 'Core/Src/telemetry.c').read_text()
        transport = (ROOT / 'Core/Src/board_recovery_transport.c').read_text()
        code = (harness + handler.function(telemetry, 'Flight_State_handler') + '\n'
                + 'static volatile uint32_t g_reliable_refusal_count;\n'
                + handler.function(transport, 'board_recovery_acked_refusal') + '\n' + r'''
int main(void){
  uint8_t v=FLIGHT_STATE_NET_ABORTED;
  SedsPacketView p={.ty=SEDS_DT_FLIGHT_STATE,.payload=&v,.payload_len=1,.timestamp=1767225835790ULL};
  const SedsResult raw=Flight_State_handler(&p,0);
  assert(applies==1&&!abort_latched);
  assert(raw==SEDS_PERMISSION_DENIED);
  assert(board_recovery_acked_refusal(raw)==SEDS_OK&&g_reliable_refusal_count==1U);
  return 0;
}
''')
        with tempfile.TemporaryDirectory() as d:
            exe = str(Path(d) / 't')
            subprocess.run(['cc', '-std=c11', '-Wall', '-Wextra', '-Werror', '-Wno-unused-function',
                            '-fsanitize=address,undefined', '-I', str(ROOT / 'Core/Inc'), '-x', 'c', '-', '-o', exe],
                           input=code, text=True, check=True)
            run = subprocess.run([exe], capture_output=True, text=True)
            self.assertEqual(run.returncode, 0, f'thread_comm code {result}: {run.stdout}{run.stderr}')


if __name__ == '__main__':
    unittest.main()
