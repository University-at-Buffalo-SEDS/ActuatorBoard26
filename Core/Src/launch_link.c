#include "launch_link.h"
#include "thread_comm.h"
#include "board_refusal.h"
#include "tx_api.h"
#include <string.h>

_Static_assert(TX_TIMER_TICKS_PER_SECOND == 1000, "the exchange counts ms in ticks");
/* A press this close to the board's start does not prove that the board saw it all. */
#define START_MARGIN_MS 1000

static lx_ab_t g_ab;
static lx_message_t g_confirm; /* Waits until the control task holds the sequence. */
static bool g_own_change;      /* A drop that the exchange itself asked for. */

typedef struct {
    const lx_message_t *in;
    lx_message_t *out;
    int64_t age;
    uint32_t boot, now;
    bool delivering;
} Call;

static bool ran_since(const Call *c) { return c->age != LAUNCH_LINK_AGE_UNKNOWN && c->age < (int64_t)c->now - START_MARGIN_MS; }

static uint8_t admit(void *context, uint64_t stamp)
{
    const Call *c = context;
    switch (thread_comm_launch_refusal_locked(stamp)) {
    case BOARD_REFUSAL_NONE: break;
    case BOARD_REFUSAL_ABORT: return thread_comm_abort_cause_locked();
    case BOARD_REFUSAL_BELOW_FLOOR: return LX_NOT_NEWER;
    case BOARD_REFUSAL_NOT_COMMISSIONED:
    case BOARD_REFUSAL_STORE_NOT_READY: return LX_STORAGE;
    case BOARD_REFUSAL_OWNER_FAULT: return LX_WRONG_STATE;
    case BOARD_REFUSAL_INTERLOCK: return LX_WRONG_STATE; /* An earlier launch is not reset yet. */
    default: return LX_BUSY;
    }
    if (c->age == LAUNCH_LINK_AGE_UNKNOWN) return LX_BUSY; /* Passes once this board has the network's time. */
    if (c->age > (int64_t)THREAD_COMM_LAUNCH_MAX_AGE_MS) return LX_TOO_OLD;
    if (c->age < -(int64_t)THREAD_COMM_LAUNCH_MAX_FUTURE_MS) return LX_CLOCK;
    return ran_since(c) ? LX_OK : LX_RESTARTED;
}

static bool arm(void *context, uint64_t stamp, uint32_t igniter_at)
{
    (void)context;
    if (thread_comm_launch_held_locked(stamp)) return true;
    g_own_change = true;
    thread_comm_launch_stage_locked(stamp, igniter_at);
    g_own_change = false;
    return false;
}

static void disarm(void *context, uint64_t stamp)
{
    (void)context;
    g_own_change = true;
    thread_comm_launch_drop_locked(stamp);
    g_own_change = false;
}

static void end_sequence(void *context, uint64_t stamp)
{
    (void)context;
    g_own_change = true;
    (void)thread_comm_launch_stop_locked(stamp);
    g_own_change = false;
}

static uint8_t since(void *context, uint64_t stamp, uint32_t *age)
{
    const Call *c = context;
    (void)stamp;
    /* A press older than this start is not proven seen, so the age fits the tick. */
    if (ran_since(c) && c->age > 0) *age = (uint32_t)c->age;
    return !ran_since(c) ? LX_SINCE_NO : c->age > (int64_t)THREAD_COMM_LAUNCH_MAX_AGE_MS ? LX_SINCE_OVER : LX_SINCE_YES;
}

/* Every end of a launch on this board: ABORT, its own abort, a recovery. */
static void ended_locked(uint8_t cause)
{
    if (!g_own_change) lx_ab_cancel(&g_ab, cause, (uint32_t)tx_time_get());
}

static void receive_locked(void *context)
{
    Call *c = context;
    const lx_ab_board_t board = {.context = c, .admit = admit, .arm = arm, .disarm = disarm, .stop = end_sequence, .since = since};
    if (g_ab.boot == 0U) g_ab.boot = c->boot;
    if (c->in->kind == LX_QUERY) { lx_ab_query(&g_ab, &board, c->in->stamp, c->now, c->out); return; }
    lx_ab_receive(&g_ab, &board, c->in, c->now, c->out);
    if (c->in->kind == LX_CONFIRM) {
        g_confirm.kind = 0U;
        if (c->out->kind == 0U) g_confirm = *c->in;
    }
}

static void service_locked(void *context)
{
    Call *c = context;
    if (g_ab.hand_on && !thread_comm_igniter_output_locked()) lx_ab_by_hand(&g_ab, false, c->now);
    if (g_confirm.kind != 0U) {
        const lx_message_t confirm = g_confirm;
        c->in = &confirm;
        receive_locked(c);
        c->in = NULL;
        if (c->out->kind != 0U) return;
    }
    g_ab.delivering = c->delivering;
    lx_ab_service(&g_ab, c->now, c->out);
}

void launch_link_init(void) { thread_comm_bind_launch_ended(ended_locked); }

bool launch_link_receive(const lx_message_t *m, int64_t age, uint32_t boot, uint32_t now, lx_message_t *answer)
{
    Call c = {m, answer, age, boot, now, false};
    memset(answer, 0, sizeof *answer);
    return thread_comm_launch_visit(receive_locked, &c) != 0U;
}

bool launch_link_service(uint32_t now, bool delivering, lx_message_t *out)
{
    Call c = {NULL, out, LAUNCH_LINK_AGE_UNKNOWN, 0U, now, delivering};
    memset(out, 0, sizeof *out);
    return thread_comm_launch_visit(service_locked, &c) != 0U;
}

bool launch_link_running_locked(void)
{
    const uint32_t now = (uint32_t)tx_time_get();
    return (g_ab.state == LX_AB_NEVER_ARMED || g_ab.state == LX_AB_ARMED) && !g_ab.over && (int32_t)(now - (g_ab.igniter_at + LX_IGNITER_END_MS)) < 0;
}

bool launch_link_igniter_on_locked(uint64_t stamp)
{
    const uint32_t now = (uint32_t)tx_time_get();
    if (g_ab.state == LX_AB_ARMED && g_ab.stamp == stamp && !g_ab.over && lx_ab_igniter_late(&g_ab, now)) {
        /* Too late: the igniter stays off and the launch ends for both boards. */
        lx_ab_cancel(&g_ab, LX_TOO_LATE, now);
        disarm(NULL, stamp);
        return false;
    }
    return lx_ab_igniter_on(&g_ab, stamp);
}

void launch_link_by_hand_locked(bool on)
{
    const uint32_t now = (uint32_t)tx_time_get();
    lx_ab_by_hand(&g_ab, on, now);
    if (on || g_ab.state == LX_AB_UNKNOWN || g_ab.over) return;
    /* "Off" by hand ends the launch for both boards, but never switches the automatic Aborts on after Pilot opened. */
    const uint8_t pilot = lx_ab_pilot(&g_ab, now);
    if (pilot == LX_PILOT_PAST) return;
    lx_ab_cancel(&g_ab, LX_IGNITER_OFF, now);
    if (pilot == LX_PILOT_CLOSED) thread_comm_launch_drop_locked(g_ab.stamp);
}
