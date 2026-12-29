#include "persistent_store_health.h"
#include "launch_exchange.h"
#include "thread_comm.h"
#include "board_abort_latch.h"
#include "board_recovery.h"
#include "board_recovery_floor.h"
#include "board_refusal.h"
#include "board_stamp.h"
#include "bootstrap_owner.h"
#include <stdatomic.h>
#include <string.h>
#include "board_commands.h"
#include "safety_diagnostics.h"

static TX_MUTEX g_thread_comm_state_mutex;
static TX_MUTEX g_thread_comm_ring_mutex;
static TX_SEMAPHORE g_thread_comm_items_sem;
static TX_SEMAPHORE g_thread_comm_spaces_sem;
static thread_comm_msg_t g_thread_comm_ring[THREAD_COMM_QUEUE_DEPTH];
static uint32_t g_thread_comm_head = 0U;
static uint32_t g_thread_comm_tail = 0U;
static uint8_t g_thread_comm_initialized = 0U;
static void (*g_manual_stop_apply)(void);
static void (*g_link_close_apply)(void);
/* Link loss, and from boot: hold opening commands, then the station stamp they must exceed.
 * g_link_closed: this loss turned a drive off. */
static uint8_t g_link_hold;
static _Atomic uint8_t g_link_closed;
static _Atomic uint8_t g_link_close_report;
static uint64_t g_link_cutoff;
static uint64_t g_link_back_ms; /* Start of the settling time, 0 not heard since the loss. */
static uint64_t g_link_last_ms; /* Last heartbeat stamped after the cutoff. */
/* Published after validated storage access OUTSIDE this mutex. No flash IO in
 * queue/physical-owner admission. Never lowered by ordinary producers. Like
 * every network timestamp_ms here it is a packed (epoch, ms) stamp
 * (board_stamp.h): a request stamped after a backward network time step is in
 * a newer epoch and orders after a cutoff set before it. */
static uint64_t g_command_cutoff_ms;
static _Atomic uint8_t g_command_admission_fault;
/* A failed completion retirement release cannot reopen generic admission. */
static uint8_t g_completed_retirement_fault;
/* Ordinary work may not turn a failed shared-owner release into success.
 * No Stop, IO, rollback or accepted-Launch cancellation is introduced. */
static bool command_state_release(void) {
 if(tx_mutex_put(&g_thread_comm_state_mutex)==TX_SUCCESS)return true;
 g_command_admission_fault=1U;return false;
}

static uint8_t g_thread_comm_abort = 0U;
static uint32_t g_thread_comm_recovery_epoch = 1U;
static uint8_t g_recovery_pending;
/* Original stamp of the manual Stop that latched the current Abort epoch (0
 * none) and that epoch. A copy of that same press re-delivered while its latch
 * holds and no recovery is pending is acknowledged only (as in the Flight
 * Computer's fc_recovery_owner.c): it re-asserts the stop, nothing else. */
static uint64_t g_manual_latch_source;
static uint32_t g_manual_latch_epoch;
/* Reset request stamp of the last recovery this owner completed. A manual
 * press stamped before it is retired from the owner's completion on, before
 * the completed storage boundary lets the recovery floor retire it. Cleared
 * when that recovery's finalization fails (board_recovery_bootstrap_retain_stop). */
static uint64_t g_recovery_retire_below;
/* State-owner publication lease. First diagnostic is never the retry queue. */
volatile safety_abort_diagnostic_t g_safety_first_abort;
static thread_comm_safety_report_t g_safety_report;
static uint32_t g_safety_report_inflight_lease;
static uint32_t g_safety_report_last_lease;
static uint32_t g_safety_report_inflight_cause;
/* 0=open, 1=Launch closing, 2=recovery closing, 3=verified inhibition. */
static uint8_t g_safety_report_closing;

static uint8_t g_fill_configuration_pending;
static uint8_t g_recovery_desired;
static uint32_t g_recovery_expected_epoch;
static uint32_t g_recovery_completed_epoch;
static uint8_t (*g_recovery_read_outputs)(uint32_t *);
static uint8_t (*g_recovery_prepare)(uint8_t);
static void (*g_recovery_finish)(void);

typedef struct {uint64_t generation,issuer,source;uint32_t epoch;uint8_t desired,valid;} BootstrapBinding;
static BootstrapBinding g_bootstrap_binding;
static BootstrapOwnerComplete g_bootstrap_complete;
static uint8_t (*g_bootstrap_stop)(void);
static uint8_t g_bootstrap_finalizing;
static bool bootstrap_state_release(void);
static uint8_t safety_launch_inhibit_locked(void);
static uint8_t g_thread_comm_flight_state = ACTUATOR_FLIGHT_STATE_STARTUP;
/* No automatic Abort once the vehicle has launched: the verified launch latch
 * says so, or (RAM only) the flight state is past Launch, as after a full power
 * loss in flight with the station's InFlight or Landed. The verified latch is
 * not touched by this. Manual Abort never asks. Called under the state owner. */
static uint8_t automatic_abort_launched_locked(void)
{
    return (uint8_t)(board_launch_latch_is_set() != 0U || flight_state_past_launch(g_thread_comm_flight_state));
}
/* One original accepted operation. Completion preserves continuity; only an
 * explicit Stop/reset revokes it. No backup-marker-only/warm-boot replay. */
enum {LAUNCH_NONE,LAUNCH_PENDING,LAUNCH_TAKEN,LAUNCH_RUNNING,LAUNCH_COMPLETED};
static struct {
 thread_comm_launch_owner_t owner;
 char sender[THREAD_COMM_LAUNCH_SENDER_MAX];
 uint32_t sender_len,slot,deadline;
 uint8_t deadline_valid;
 uint8_t phase,initial_verified;
} g_accepted_launch;
static uint32_t g_launch_serial;
static _Atomic uint8_t g_launch_continuity;
static void (*g_launch_ended)(uint8_t);
static void (*g_launch_stop)(void);
static uint8_t g_launch_end_cause=LX_WRONG_STATE; /* Of the Abort being latched, else a recovery. */
static uint8_t g_abort_cause=LX_WRONG_STATE;      /* Of the latched Abort; not known after a reset. */
static uint8_t g_launch_mark_owned;               /* The launch latch was set by g_accepted_launch. */
static uint8_t g_launch_mark_clear_pending;
static void launch_revoke_locked(void) {
 if(g_launch_ended)g_launch_ended(g_launch_end_cause);
 g_accepted_launch.phase=LAUNCH_NONE;
 atomic_store_explicit(&g_launch_continuity,0U,memory_order_release);
}
static uint8_t launch_source_valid_locked(uint64_t source) {
 return source==0U || g_command_cutoff_ms==0U || source>g_command_cutoff_ms;
}
static uint8_t launch_identity_valid(const char*sender,uint32_t length) {
 return length<=THREAD_COMM_LAUNCH_SENDER_MAX && (length==0U || sender!=0);
}
/* Accepted continuity survives storage/cache/latch faults until explicit Stop.
 * Recovery must not infer absence from secondary metadata or a backup read. */
static bool launch_retained_for_recovery_locked(void) {
 return g_accepted_launch.initial_verified && g_accepted_launch.phase!=LAUNCH_NONE;
}
static uint8_t launch_record_live_locked(void) {
 return g_thread_comm_recovery_epoch!=0U && g_thread_comm_recovery_epoch!=UINT32_MAX &&
  g_accepted_launch.phase!=LAUNCH_NONE && g_accepted_launch.initial_verified &&
  g_accepted_launch.owner.epoch==g_thread_comm_recovery_epoch && !g_thread_comm_abort && !g_recovery_pending &&
  launch_source_valid_locked(g_accepted_launch.owner.source_utc);
}
static uint8_t launch_same_original_locked(uint64_t source,const char*sender,uint32_t length) {
 return launch_identity_valid(sender,length) && launch_record_live_locked() &&
  source==g_accepted_launch.owner.source_utc && length==g_accepted_launch.sender_len &&
  (length==0U || memcmp(sender,g_accepted_launch.sender,length)==0);
}
static uint8_t launch_token_current_locked(const thread_comm_launch_owner_t*owner) {
 return owner && owner->serial && owner->serial!=UINT32_MAX && launch_record_live_locked() &&
  owner->serial==g_accepted_launch.owner.serial && owner->epoch==g_accepted_launch.owner.epoch &&
  owner->source_utc==g_accepted_launch.owner.source_utc;
}
static void launch_accept_locked(uint64_t source,const char*sender,uint32_t length,uint32_t slot,uint32_t serial) {
 g_accepted_launch.owner=(thread_comm_launch_owner_t){source,g_thread_comm_recovery_epoch,serial};
 g_accepted_launch.sender_len=length;if(length)memcpy(g_accepted_launch.sender,sender,length);
 g_accepted_launch.slot=slot;g_accepted_launch.initial_verified=1U;g_accepted_launch.phase=LAUNCH_PENDING;
 g_launch_serial=serial;atomic_store_explicit(&g_launch_continuity,1U,memory_order_release);
}
uint8_t thread_comm_launch_continuity(void) {return atomic_load_explicit(&g_launch_continuity,memory_order_acquire);}
uint8_t thread_comm_launch_original_accepted(uint64_t source,const char*sender,uint32_t length) {
 if(!g_thread_comm_initialized||!launch_identity_valid(sender,length)||tx_mutex_get(&g_thread_comm_state_mutex,TX_NO_WAIT)!=TX_SUCCESS)return 0U;
 uint8_t accepted=launch_same_original_locked(source,sender,length);
 if(tx_mutex_put(&g_thread_comm_state_mutex)!=TX_SUCCESS)return 0U;
 return accepted;
}
uint8_t thread_comm_launch_claim(uint64_t source,uint32_t epoch,thread_comm_launch_owner_t*out) {
 if(!out||!g_thread_comm_initialized||tx_mutex_get(&g_thread_comm_state_mutex,TX_WAIT_FOREVER)!=TX_SUCCESS)return 0U;
 uint8_t current=launch_record_live_locked()&&g_accepted_launch.phase==LAUNCH_TAKEN&&
  source==g_accepted_launch.owner.source_utc&&epoch==g_accepted_launch.owner.epoch;
 if(current)*out=g_accepted_launch.owner;
 if(tx_mutex_put(&g_thread_comm_state_mutex)!=TX_SUCCESS)return 0U;
 return current;
}
uint8_t thread_comm_launch_begin_owned_deadline(const thread_comm_launch_owner_t*owner,void(*apply)(void*),void*context,uint32_t*deadline) {
 if(!apply||!g_thread_comm_initialized||tx_mutex_get(&g_thread_comm_state_mutex,TX_WAIT_FOREVER)!=TX_SUCCESS)return 0U;
 uint8_t current=launch_token_current_locked(owner)&&g_accepted_launch.phase==LAUNCH_TAKEN;
 if(current){if(deadline&&g_accepted_launch.deadline_valid)*deadline=g_accepted_launch.deadline;g_accepted_launch.phase=LAUNCH_RUNNING;g_thread_comm_flight_state=ACTUATOR_FLIGHT_STATE_LAUNCH;apply(context);}
 if(tx_mutex_put(&g_thread_comm_state_mutex)!=TX_SUCCESS)return 0U;
 return current;
}
uint8_t thread_comm_launch_begin_owned(const thread_comm_launch_owner_t*owner,void(*apply)(void*),void*context) {
 return thread_comm_launch_begin_owned_deadline(owner,apply,context,0);
}
uint8_t thread_comm_launch_effect_owned(const thread_comm_launch_owner_t*owner,void(*apply)(void*),void*context) {
 if(!apply||!g_thread_comm_initialized||tx_mutex_get(&g_thread_comm_state_mutex,TX_WAIT_FOREVER)!=TX_SUCCESS)return 0U;
 uint8_t current=launch_token_current_locked(owner)&&g_accepted_launch.phase==LAUNCH_RUNNING;
 if(current)apply(context);
 if(tx_mutex_put(&g_thread_comm_state_mutex)!=TX_SUCCESS)return 0U;
 return current;
}
void thread_comm_launch_complete_owned(const thread_comm_launch_owner_t*owner) {
 if(!g_thread_comm_initialized||tx_mutex_get(&g_thread_comm_state_mutex,TX_NO_WAIT)!=TX_SUCCESS)return;
 if(launch_token_current_locked(owner)&&g_accepted_launch.phase==LAUNCH_RUNNING)g_accepted_launch.phase=LAUNCH_COMPLETED;
 (void)tx_mutex_put(&g_thread_comm_state_mutex);
}
static void thread_comm_latch_abort_locked(uint8_t new_manual_intent, uint8_t cause)
{
    if (g_thread_comm_abort == 0U) g_abort_cause = cause;
    g_launch_end_cause = cause;
    launch_revoke_locked();
    g_launch_end_cause = LX_WRONG_STATE;
    const uint8_t new_owner = new_manual_intent != 0U || g_thread_comm_abort == 0U || g_recovery_pending != 0U;
    if (new_owner && g_thread_comm_recovery_epoch != 0U) g_thread_comm_recovery_epoch++;
    if (new_owner) g_manual_latch_source = 0U;
    g_recovery_pending = 0U;
    if (new_owner) {
        g_safety_report.reason = 0U;
        g_safety_report_closing = 0U;
    }
    board_abort_latch_set();
    g_thread_comm_abort = 1U;
}


static thread_comm_expected_outputs_t g_thread_comm_expected_outputs = {0U, 0U, 0U};
static uint64_t g_thread_comm_groundstation_heartbeat_ms = 0ULL;
static int32_t g_thread_comm_shared_value = 0;


static uint8_t safety_launch_inhibit_locked(void)
{
    g_safety_report_closing = 1U;
    g_safety_report.reason = 0U;
    if (g_safety_report_inflight_lease != 0U) return 0U;
    /* Backup-write failure keeps the RAM launch inhibit and closing==1, so
     * the safety service retries; it never latches Abort. */
    if (!board_launch_latch_set_verified()) return 0U;
    g_safety_report_closing = 3U;
    return 1U;
}
void thread_comm_service_safety_publication(void)
{
    if (!g_thread_comm_initialized ||
        tx_mutex_get(&g_thread_comm_state_mutex, TX_NO_WAIT) != TX_SUCCESS) return;
    /* Finish inhibition only: this service never queues Launch or actuates. */
    if (g_safety_report_closing == 1U && !g_safety_report_inflight_lease &&
        !g_thread_comm_abort && !g_recovery_pending && persistent_store_controls_ready()) {
        if (board_launch_latch_set_verified()) g_safety_report_closing = 3U;
    }
    if (g_launch_mark_clear_pending && !board_launch_latch_is_set()) g_launch_mark_clear_pending = !board_launch_latch_clear();
    if (tx_mutex_put(&g_thread_comm_state_mutex) != TX_SUCCESS)
        g_command_admission_fault = 1U;
}
/* Igniter, nitrogen or nitrous drive on, read from the pins' output register.
 * Called under the state owner. */
static uint8_t drive_outputs_on_locked(void)
{
    uint32_t mask = 0U;
    if (g_recovery_read_outputs == 0) return 0U;
    (void)g_recovery_read_outputs(&mask);
    return (mask & THREAD_COMM_DRIVE_OUTPUTS) != 0U;
}
/* Planned link outage hold (link_outage_hold.h), RAM only. Board ms it ends, 0 none. */
static uint64_t g_outage_hold_until;
/* Network stamp of the newest CANCEL: an older HOLD (a late retransmission) is stale. */
static uint64_t g_outage_cancel_stamp;
static uint8_t network_timestamp_allowed_locked(uint64_t timestamp_ms);
static _Atomic uint8_t g_outage_hold_report; /* Code | 0x80 while it is to be sent, else 0. */
/* Quick disconnect enable and the stepper's holding (awake) output keep a
 * position; link loss never touches them (test_link_loss.py "quiet"). */
#define OUTAGE_HOLD_STILL_OUTPUTS (8U | 16U)
/* At rest by this board's own state: Startup/Idle, no Abort, no Launch, no
 * close of the last loss still standing, no recovery; igniter, nitrogen,
 * nitrous, H-bridge and fill motion off. Called under the state owner. */
static uint8_t outage_hold_refusal_locked(void)
{
    uint32_t mask = UINT32_MAX;
    if (g_thread_comm_abort) return LINK_HOLD_REFUSED_ABORT; /* Also once the state says Aborted. */
    if (g_thread_comm_flight_state > ACTUATOR_FLIGHT_STATE_IDLE) return LINK_HOLD_REFUSED_STATE;
    if (g_safety_report_closing || board_launch_latch_is_set() || g_recovery_pending ||
        g_accepted_launch.phase != LAUNCH_NONE || g_link_closed || g_fill_configuration_pending)
        return LINK_HOLD_REFUSED_BUSY;
    if (g_recovery_read_outputs == 0 ||
        (g_recovery_read_outputs(&mask) & BOARD_RECOVERY_OUTPUTS_VALID) == 0U ||
        (mask & ~OUTAGE_HOLD_STILL_OUTPUTS) != 0U) return LINK_HOLD_REFUSED_OUTPUTS;
    return LINK_HOLD_NONE;
}
static void outage_hold_end_locked(uint8_t code)
{
    g_outage_hold_until = 0ULL;
    g_outage_hold_report = (uint8_t)(code | 0x80U);
}
/* CMD_LINK_HOLD or CMD_LINK_HOLD_CANCEL from network admission, answered also
 * in Abort. A HOLD passes the same stamp check as every command and must be
 * newer than the last CANCEL; a stale one is refused without an answer. A
 * command still in the control queue (admitted, not yet taken) is busy. The
 * limit counts from the last heartbeat (at most the request time); a repeat
 * keeps the first limit. */
static UINT outage_hold_request_locked(uint8_t cmd, uint64_t stamp)
{
    if (cmd != CMD_LINK_HOLD) {
        if (stamp > g_outage_cancel_stamp) g_outage_cancel_stamp = stamp;
        outage_hold_end_locked(LINK_HOLD_NONE);
        return TX_SUCCESS;
    }
    if (!network_timestamp_allowed_locked(stamp) ||
        (g_outage_cancel_stamp != 0ULL && stamp <= g_outage_cancel_stamp)) return THREAD_COMM_STALE_TIMESTAMP;
    uint8_t refusal = outage_hold_refusal_locked();
    if (!refusal && (g_thread_comm_groundstation_heartbeat_ms == 0ULL ||
                     g_thread_comm_head != g_thread_comm_tail)) refusal = LINK_HOLD_REFUSED_BUSY;
    if (refusal) outage_hold_end_locked(refusal);
    else {
        if (g_outage_hold_until == 0ULL)
            g_outage_hold_until = g_thread_comm_groundstation_heartbeat_ms + LINK_HOLD_LIMIT_MS;
        g_outage_hold_report = LINK_HOLD_HELD | 0x80U;
    }
    return TX_SUCCESS;
}
/* Network owner, every pass: ends the hold at its limit or once the board
 * left rest; 1 while it holds. */
uint8_t thread_comm_outage_hold(uint64_t now_ms)
{
    if (!g_thread_comm_initialized ||
        tx_mutex_get(&g_thread_comm_state_mutex, TX_WAIT_FOREVER) != TX_SUCCESS) return 0U;
    if (g_outage_hold_until != 0ULL) {
        if (now_ms >= g_outage_hold_until) outage_hold_end_locked(LINK_HOLD_ENDED_EXPIRED);
        else if (outage_hold_refusal_locked()) outage_hold_end_locked(LINK_HOLD_ENDED_LEFT_REST);
    }
    const uint8_t held = g_outage_hold_until != 0ULL;
    return command_state_release() ? held : 0U;
}
/* The report to send (code | 0x80), 0 none; cleared by _sent unless a newer one came. */
uint8_t thread_comm_outage_hold_report(void) { return g_outage_hold_report; }
void thread_comm_outage_hold_report_sent(uint8_t report)
{
    (void)atomic_compare_exchange_strong(&g_outage_hold_report, &report, 0U);
}
UINT thread_comm_bind_link_close_apply(void (*apply)(void))
{
    if (!apply || !g_thread_comm_initialized ||
        tx_mutex_get(&g_thread_comm_state_mutex, TX_WAIT_FOREVER) != TX_SUCCESS) return TX_MUTEX_ERROR;
    g_link_close_apply = apply;
    return tx_mutex_put(&g_thread_comm_state_mutex);
}
/* heartbeat_ms is the heartbeat the caller found too old; a newer one wins. An
 * accepted Launch keeps its igniter until its sequence is complete. The launch
 * latch alone is no Launch: it stays after a reset. */
uint8_t thread_comm_link_loss_close(uint64_t heartbeat_ms)
{
    if (!g_thread_comm_initialized ||
        tx_mutex_get(&g_thread_comm_state_mutex, TX_WAIT_FOREVER) != TX_SUCCESS) return 0U;
    uint8_t closed = 0U;
    if (g_link_close_apply && !g_thread_comm_abort &&
        (g_accepted_launch.phase == LAUNCH_NONE || g_accepted_launch.phase == LAUNCH_COMPLETED) &&
        heartbeat_ms == g_thread_comm_groundstation_heartbeat_ms) {
        g_link_hold = 1U;
        g_link_back_ms = 0ULL;
        if (drive_outputs_on_locked()) {
            g_link_close_apply();
            g_link_closed = g_link_close_report = closed = 1U;
        }
    }
    return command_state_release() ? closed : 0U;
}
uint8_t thread_comm_link_closed(void) { return g_link_closed; }
/* The control owner publishes the new output state after a close. */
uint8_t thread_comm_take_link_close_report(void)
{
    return atomic_exchange_explicit(&g_link_close_report, 0U, memory_order_acq_rel);
}
/* From boot and after a loss, opening commands are held until heartbeats with
 * advancing stamps have arrived for LINK_SETTLE_MS, so that an old queued heartbeat
 * cannot set the cutoff; then only commands stamped after the newest of them pass.
 * A heartbeat stamped no later than the cutoff is a late one, or the second
 * delivery of one packet (two endpoints), and changes nothing. Only when no newer
 * one has come for LINK_CLOSE_MS (station clock set back) does the hold start again in
 * the new time, so a clock change cannot lock the operator out. A heartbeat
 * without a stamp says nothing about the age of a command and is ignored. */
void thread_comm_note_link_heartbeat(uint64_t now_ms, uint64_t stamp)
{
    if (stamp == 0ULL || stamp == UINT64_MAX || !g_thread_comm_initialized ||
        tx_mutex_get(&g_thread_comm_state_mutex, TX_WAIT_FOREVER) != TX_SUCCESS) return;
    const uint8_t newer = stamp > g_link_cutoff;
    if (newer && !g_link_hold) g_link_last_ms = now_ms;
    else if (g_link_back_ms == 0ULL || now_ms - g_link_last_ms >= THREAD_COMM_LINK_CLOSE_MS) {
        g_link_hold = 1U;
        g_link_back_ms = g_link_last_ms = now_ms;
        g_link_cutoff = stamp;
    } else if (newer) {
        g_link_last_ms = now_ms;
        g_link_cutoff = stamp;
        if (now_ms - g_link_back_ms >= THREAD_COMM_LINK_SETTLE_MS) g_link_hold = g_link_closed = 0U;
    }
    (void)command_state_release();
}
/* Opening and igniter-on commands only. Closes always pass: the Valve Board's
 * overpressure closes carry its own clock. */
static uint8_t link_hold_refuses_locked(uint64_t stamp)
{
    return g_link_hold || stamp <= g_link_cutoff;
}
static uint8_t automatic_opens(uint8_t command)
{
    return command == CMD_NITROGEN_OPEN || command == CMD_NITROUS_OPEN;
}
uint8_t thread_comm_request_local_abort(uint32_t reason, uint64_t at_ms,
    uint64_t heartbeat_ms, uint32_t observed_state, uint32_t detail,
    uint64_t original_utc, uint8_t heartbeat_only)
{
    if (!reason || !g_thread_comm_initialized ||
        tx_mutex_get(&g_thread_comm_state_mutex, TX_WAIT_FOREVER) != TX_SUCCESS) return 0U;
    uint8_t claimed = 0U;
    /* Link loss: at Startup/Idle only after a link-loss close, and never when a
     * newer heartbeat arrived. No ABORT is sent for it: the Valve Board would
     * open Dump and Vent at once instead of waiting its own 10 s. */
    if (!g_safety_report_closing && !automatic_abort_launched_locked() && !g_thread_comm_abort &&
        (heartbeat_only ? (heartbeat_ms == g_thread_comm_groundstation_heartbeat_ms &&
                           (g_link_closed || g_thread_comm_flight_state > ACTUATOR_FLIGHT_STATE_IDLE))
                        : g_thread_comm_flight_state > ACTUATOR_FLIGHT_STATE_STARTUP)) {
        thread_comm_latch_abort_locked(0U, heartbeat_only ? LX_ABORT_LINK : LX_WRONG_STATE);
        safety_record_first_abort(reason, at_ms, heartbeat_ms, observed_state, detail, 0U, original_utc);
        if (!heartbeat_only)
            g_safety_report = (thread_comm_safety_report_t){.original_utc=original_utc, .reason=reason, .epoch=g_thread_comm_recovery_epoch};
        claimed = 1U;
    }
    if (tx_mutex_put(&g_thread_comm_state_mutex) != TX_SUCCESS) {
        g_command_admission_fault = 1U;return 0U;
    }
    return claimed;
}
uint8_t thread_comm_safety_report_claim(thread_comm_safety_report_t *out)
{
    if (!out || !g_thread_comm_initialized ||
        tx_mutex_get(&g_thread_comm_state_mutex, TX_NO_WAIT) != TX_SUCCESS) return 0U;
    uint8_t claimed = 0U;
    if (!g_safety_report_closing && !g_recovery_pending && !automatic_abort_launched_locked() &&
        g_thread_comm_abort && g_safety_report.reason && g_safety_report.epoch &&
        g_safety_report.epoch == g_thread_comm_recovery_epoch && !g_safety_report_inflight_lease &&
        g_safety_report_last_lease != UINT32_MAX) {
        *out = g_safety_report;
        out->lease = ++g_safety_report_last_lease;
        g_safety_report_inflight_lease = out->lease;
        g_safety_report_inflight_cause = out->epoch;
        claimed = 1U;
    }
    if (tx_mutex_put(&g_thread_comm_state_mutex) != TX_SUCCESS) {
        g_command_admission_fault = 1U;return 0U;
    }
    return claimed;
}
void thread_comm_safety_report_finish(uint32_t lease, uint8_t retained)
{
    if (!lease || !g_thread_comm_initialized ||
        tx_mutex_get(&g_thread_comm_state_mutex, TX_WAIT_FOREVER) != TX_SUCCESS) return;
    if (g_safety_report_inflight_lease == lease) {
        g_safety_report_inflight_lease = 0U;
        if (retained && g_safety_report.epoch == g_safety_report_inflight_cause) g_safety_report.reason = 0U;
    }
    if (tx_mutex_put(&g_thread_comm_state_mutex) != TX_SUCCESS) g_command_admission_fault = 1U;
}

static uint32_t thread_comm_ring_next(uint32_t index)
{
    index++;
    if (index >= THREAD_COMM_QUEUE_DEPTH)
    {
        index = 0U;
    }
    return index;
}

UINT thread_comm_init(TX_BYTE_POOL *byte_pool)
{
    UINT status;

    (void)byte_pool;

    if (g_thread_comm_initialized != 0U)
    {
        return TX_SUCCESS;
    }

    status = tx_mutex_create(&g_thread_comm_state_mutex,
                             "thread_comm_state_mutex",
                             TX_INHERIT);
    if (status != TX_SUCCESS)
    {
        return status;
    }

    status = tx_mutex_create(&g_thread_comm_ring_mutex,
                             "thread_comm_ring_mutex",
                             TX_INHERIT);
    if (status != TX_SUCCESS)
    {
        return status;
    }

    status = tx_semaphore_create(&g_thread_comm_items_sem,
                                 "thread_comm_items_sem",
                                 0U);
    if (status != TX_SUCCESS)
    {
        return status;
    }

    status = tx_semaphore_create(&g_thread_comm_spaces_sem,
                                 "thread_comm_spaces_sem",
                                 THREAD_COMM_QUEUE_DEPTH);
    if (status != TX_SUCCESS)
    {
        return status;
    }

    g_thread_comm_head = 0U;
    g_thread_comm_tail = 0U;
    g_thread_comm_abort = board_abort_latch_is_set();
    g_thread_comm_flight_state = ACTUATOR_FLIGHT_STATE_STARTUP;
    g_thread_comm_expected_outputs.n20_on = 0U;
    g_thread_comm_expected_outputs.n2_on = 0U;
    g_thread_comm_expected_outputs.igniter_on = 0U;
    g_thread_comm_groundstation_heartbeat_ms = 0ULL;
    g_thread_comm_shared_value = 0;
    g_safety_report = (thread_comm_safety_report_t){0};
    g_safety_report_inflight_lease = g_safety_report_inflight_cause = g_safety_report_last_lease = 0U;
    g_safety_report_closing = 0U;
    g_link_hold = 1U; /* Until the station has been heard. */
    g_outage_hold_until = g_outage_cancel_stamp = 0ULL; g_outage_hold_report = 0U; /* Never kept over a reset. */
    /* Queue initialization never reconstructs a physical operation from backup. */
    launch_revoke_locked();
    g_accepted_launch.initial_verified=0U;
    g_thread_comm_initialized = 1U;

    return TX_SUCCESS;
}



/* Caller already owns state and one spaces permit. No nested state lock. */
static UINT thread_comm_commit_reserved_locked(thread_comm_msg_t msg,uint8_t*committed)
{
 *committed=0U;UINT status;
 if(g_command_admission_fault){
  /* The caller's reserved permit was never a committed command. */
  (void)tx_semaphore_put(&g_thread_comm_spaces_sem);return THREAD_COMM_COMMIT_UNCERTAIN;
 }

 if(tx_mutex_get(&g_thread_comm_ring_mutex,TX_NO_WAIT)!=TX_SUCCESS)status=TX_MUTEX_ERROR;
 else{
  g_thread_comm_ring[g_thread_comm_head]=msg;g_thread_comm_head=thread_comm_ring_next(g_thread_comm_head);*committed=1U;
  status=tx_mutex_put(&g_thread_comm_ring_mutex);
  if(status==TX_SUCCESS)status=tx_semaphore_put(&g_thread_comm_items_sem);
 }
 if(!*committed)(void)tx_semaphore_put(&g_thread_comm_spaces_sem);
 if(status!=TX_SUCCESS&&*committed){g_command_admission_fault=1U;status=THREAD_COMM_COMMIT_UNCERTAIN;}
 return status;
}
static UINT thread_comm_send_owned_nowait(thread_comm_msg_t msg)
{
 if(!persistent_store_controls_ready())return TX_QUEUE_ERROR;
 UINT status=tx_semaphore_get(&g_thread_comm_spaces_sem,TX_NO_WAIT);
 if(status!=TX_SUCCESS)return status;
 uint8_t committed;return thread_comm_commit_reserved_locked(msg,&committed);
}
UINT thread_comm_send(thread_comm_msg_t msg,ULONG wait_option)
{
 if(!g_thread_comm_initialized||!persistent_store_controls_ready())return TX_QUEUE_ERROR;
 if(tx_mutex_get(&g_thread_comm_state_mutex,TX_NO_WAIT)!=TX_SUCCESS)return TX_MUTEX_ERROR;
 if(g_command_admission_fault){
  (void)command_state_release();return THREAD_COMM_COMMIT_UNCERTAIN;
 }
 const uint32_t original_epoch=g_thread_comm_recovery_epoch;
 if(!command_state_release())return THREAD_COMM_COMMIT_UNCERTAIN;
 /* A potentially waiting local producer owns no state/ring mutex here. */
 UINT status=tx_semaphore_get(&g_thread_comm_spaces_sem,wait_option);
 if(status!=TX_SUCCESS)return status;
 if(tx_mutex_get(&g_thread_comm_state_mutex,TX_NO_WAIT)!=TX_SUCCESS){(void)tx_semaphore_put(&g_thread_comm_spaces_sem);return TX_MUTEX_ERROR;}
 uint8_t committed=0U;
 if(g_command_admission_fault){
  (void)tx_semaphore_put(&g_thread_comm_spaces_sem);status=THREAD_COMM_COMMIT_UNCERTAIN;
 }else if(!original_epoch||original_epoch==UINT32_MAX||original_epoch!=g_thread_comm_recovery_epoch||!persistent_store_controls_ready()){
  (void)tx_semaphore_put(&g_thread_comm_spaces_sem);status=THREAD_COMM_STALE_TIMESTAMP;
 }else status=thread_comm_commit_reserved_locked(msg,&committed);
 if(!command_state_release())return THREAD_COMM_COMMIT_UNCERTAIN;
 return status;
}
static uint8_t network_timestamp_allowed_locked(uint64_t timestamp_ms)
{
    return persistent_store_controls_ready() &&
        (g_command_cutoff_ms == 0U || timestamp_ms > g_command_cutoff_ms);
}
UINT thread_comm_publish_command_cutoff(uint64_t cutoff_ms)
{
    if (cutoff_ms == 0U || g_thread_comm_initialized == 0U ||
        tx_mutex_get(&g_thread_comm_state_mutex, TX_NO_WAIT) != TX_SUCCESS)
        return TX_MUTEX_ERROR;
    UINT result = TX_SUCCESS;
    if (cutoff_ms < g_command_cutoff_ms) result = THREAD_COMM_STALE_TIMESTAMP;
    else g_command_cutoff_ms = cutoff_ms;
    (void)tx_mutex_put(&g_thread_comm_state_mutex);
    return result;
}
/* Why ordinary admission refuses a command with this stamp and owner epoch
 * now (board_refusal.h); NONE when it would pass. Diagnostics only. */
static uint8_t refusal_reason_locked(uint64_t timestamp_ms,uint32_t epoch)
{
    if (g_command_admission_fault) return BOARD_REFUSAL_OWNER_FAULT;
    if (g_thread_comm_abort) return BOARD_REFUSAL_ABORT;
    if (g_recovery_pending || (epoch != 0U && epoch != g_thread_comm_recovery_epoch)) return BOARD_REFUSAL_RECOVERY_PENDING;
    if (!persistent_store_controls_ready())
        return persistent_store_bootstrap_pending() ? BOARD_REFUSAL_NOT_COMMISSIONED : BOARD_REFUSAL_STORE_NOT_READY;
    if (g_fill_configuration_pending) return BOARD_REFUSAL_BUSY;
    if (timestamp_ms != 0U && !network_timestamp_allowed_locked(timestamp_ms)) return BOARD_REFUSAL_BELOW_FLOOR;
    return BOARD_REFUSAL_NONE;
}
uint8_t thread_comm_refusal_reason(uint64_t timestamp_ms,uint32_t epoch)
{
    if (g_thread_comm_initialized == 0U ||
        tx_mutex_get(&g_thread_comm_state_mutex, TX_WAIT_FOREVER) != TX_SUCCESS) return BOARD_REFUSAL_OWNER_FAULT;
    const uint8_t reason = refusal_reason_locked(timestamp_ms, epoch);
    (void)tx_mutex_put(&g_thread_comm_state_mutex);
    return reason;
}
UINT thread_comm_admit_network(thread_comm_msg_t msg, uint64_t timestamp_ms)
{
    if (g_thread_comm_initialized == 0U ||
        tx_mutex_get(&g_thread_comm_state_mutex, TX_NO_WAIT) != TX_SUCCESS)
        return TX_MUTEX_ERROR;
    UINT result;
    if (g_command_admission_fault) result = THREAD_COMM_COMMIT_UNCERTAIN;
    else if (msg.cmd == CMD_LINK_HOLD || msg.cmd == CMD_LINK_HOLD_CANCEL) {
        result = outage_hold_request_locked(msg.cmd, timestamp_ms); /* Never queued; moves nothing. */
    }
    else if (g_thread_comm_abort || g_recovery_pending || g_fill_configuration_pending || !network_timestamp_allowed_locked(timestamp_ms)) {
        result = THREAD_COMM_STALE_TIMESTAMP;
        board_refusal_note(msg.cmd, refusal_reason_locked(timestamp_ms, 0U));
    }
    else result = thread_comm_send_owned_nowait(msg);
    return command_state_release()?result:THREAD_COMM_COMMIT_UNCERTAIN;
}

uint8_t thread_comm_command_timestamp_current(uint64_t timestamp_ms)
{
    if (g_thread_comm_initialized == 0U ||
        tx_mutex_get(&g_thread_comm_state_mutex, TX_WAIT_FOREVER) != TX_SUCCESS) return 0U;
    /* Only the explicit local TELEMETRY_TESTING producers use zero here.
     * Network zero cannot pass admit_network after a floor was installed. */
    const uint8_t allowed = persistent_store_controls_ready() &&
        (timestamp_ms == 0U || network_timestamp_allowed_locked(timestamp_ms));
    (void)tx_mutex_put(&g_thread_comm_state_mutex);
    return allowed;
}

UINT thread_comm_receive(thread_comm_msg_t *msg, ULONG wait_option)
{
    UINT status;

    if ((g_thread_comm_initialized == 0U) || (msg == TX_NULL))
    {
        return TX_QUEUE_ERROR;
    }

    if(g_command_admission_fault){
        /* Only an actually latched Stop may retire old queue rows.
         * Ordinary dispatch uses receive_owned; AB's existing accepted receipt
         * is offered there without consuming the quarantined ring. */
        if(tx_mutex_get(&g_thread_comm_state_mutex,TX_NO_WAIT)!=TX_SUCCESS)return THREAD_COMM_COMMIT_UNCERTAIN;
        const uint8_t retire=g_thread_comm_abort;
        if(!command_state_release()||!retire)return THREAD_COMM_COMMIT_UNCERTAIN;
    }

    status = tx_semaphore_get(&g_thread_comm_items_sem, wait_option);
    if (status != TX_SUCCESS)
    {
        return status;
    }

    status = tx_mutex_get(&g_thread_comm_ring_mutex, wait_option);
    if (status != TX_SUCCESS)
    {
        if(tx_semaphore_put(&g_thread_comm_items_sem)!=TX_SUCCESS){g_command_admission_fault=1U;return THREAD_COMM_COMMIT_UNCERTAIN;}
        return status;
    }

    *msg = g_thread_comm_ring[g_thread_comm_tail];
    g_thread_comm_tail = thread_comm_ring_next(g_thread_comm_tail);

    status = tx_mutex_put(&g_thread_comm_ring_mutex);
    if(status==TX_SUCCESS)status=tx_semaphore_put(&g_thread_comm_spaces_sem);
    if(status!=TX_SUCCESS){g_command_admission_fault=1U;return THREAD_COMM_COMMIT_UNCERTAIN;}
    return TX_SUCCESS;
}

/* Only automatic producers use this atomic admission decision. Manual Abort
 * remains unconditional, and ordinary state rollback cannot clear launch. */
uint8_t thread_comm_request_automatic_abort(uint8_t overpressure)
{
    uint8_t claimed = 0U;
    if (g_thread_comm_initialized == 0U ||
        tx_mutex_get(&g_thread_comm_state_mutex, TX_WAIT_FOREVER) != TX_SUCCESS) {
        return 0U;
    }
    if (g_safety_report_closing == 0U && automatic_abort_launched_locked() == 0U && g_thread_comm_abort == 0U &&
        (overpressure || g_thread_comm_flight_state > ACTUATOR_FLIGHT_STATE_STARTUP)) {
        thread_comm_latch_abort_locked(0U, overpressure ? LX_ABORT_PRESSURE : LX_WRONG_STATE);
        claimed = 1U;
    }
    (void)tx_mutex_put(&g_thread_comm_state_mutex);
    return claimed;
}

/* Active phases only; safety_task.c uses thread_comm_request_local_abort.
 * Recheck current state and the retained launch latch atomically with the
 * existing Abort owner. */
uint8_t thread_comm_request_heartbeat_abort(void)
{
    uint8_t claimed = 0U;
    if (g_thread_comm_initialized == 0U ||
        tx_mutex_get(&g_thread_comm_state_mutex, TX_WAIT_FOREVER) != TX_SUCCESS) {
        return 0U;
    }
    if (g_safety_report_closing == 0U && automatic_abort_launched_locked() == 0U && g_thread_comm_abort == 0U &&
        g_thread_comm_flight_state > ACTUATOR_FLIGHT_STATE_IDLE) {
        thread_comm_latch_abort_locked(0U, LX_ABORT_LINK);
        claimed = 1U;
    }
    (void)tx_mutex_put(&g_thread_comm_state_mutex);
    return claimed;
}

/* Every new manual press invalidates an older query/ticket, even if abort is
 * already latched. Periodic setters and automatic repeats do not. A copy of
 * the press that latched this epoch (same original stamp, re-delivered) only
 * re-asserts the stop while no recovery is pending; during a pending recovery
 * it still starts a new epoch, so an ABORT always beats a recovery. A recovery
 * counts as pending from the moment a reset command of this epoch is staged
 * (board_recovery_stage_storage_hold) and from its storage barrier
 * (board_recovery_prepare_storage_only) on: both forget the latching stamp. A
 * routine recovery QUERY does not. A source of 0 (no stamp) always acts in full. */
UINT thread_comm_request_manual_abort_original_utc(uint64_t source)
{
    if (g_thread_comm_initialized == 0U) return TX_MUTEX_ERROR;
    UINT status = tx_mutex_get(&g_thread_comm_state_mutex, TX_WAIT_FOREVER);
    if (status != TX_SUCCESS) return status;
    if (!board_recovery_manual_time_retired(source) &&
        !(source != 0U && source != UINT64_MAX && source < g_recovery_retire_below)) {
        if (source != 0U && source != UINT64_MAX && g_thread_comm_abort != 0U && g_recovery_pending == 0U &&
            !persistent_store_bootstrap_pending() &&
            source == g_manual_latch_source && g_manual_latch_epoch == g_thread_comm_recovery_epoch) {
            if (g_manual_stop_apply) g_manual_stop_apply();
        } else {
            /* Existing epoch/latch retirement precedes every physical effect. */
            thread_comm_latch_abort_locked(1U, LX_ABORT_OPERATOR);
            g_manual_latch_source = source;
            g_manual_latch_epoch = g_thread_comm_recovery_epoch;
            if (g_manual_stop_apply) g_manual_stop_apply();
        }
    }
    return tx_mutex_put(&g_thread_comm_state_mutex);
}

UINT thread_comm_set_abort(uint8_t abort_requested)
{
    UINT status;

    if (g_thread_comm_initialized == 0U)
    {
        return TX_MUTEX_ERROR;
    }

    status = tx_mutex_get(&g_thread_comm_state_mutex, TX_WAIT_FOREVER);
    if (status != TX_SUCCESS)
    {
        return status;
    }

    if (abort_requested != 0U)
    {
        thread_comm_latch_abort_locked(0U, LX_WRONG_STATE);
    }

    status = tx_mutex_put(&g_thread_comm_state_mutex);
    return status;
}

uint8_t thread_comm_get_abort(void)
{
    UINT status;
    uint8_t abort_requested = 0U;

    if (g_thread_comm_initialized == 0U)
    {
        return 0U;
    }

    status = tx_mutex_get(&g_thread_comm_state_mutex, TX_WAIT_FOREVER);
    if (status == TX_SUCCESS)
    {
        abort_requested = g_thread_comm_abort;
        (void)tx_mutex_put(&g_thread_comm_state_mutex);
    }

    return abort_requested;
}

UINT thread_comm_set_shared_value(int32_t value)
{
    UINT status;

    if (g_thread_comm_initialized == 0U)
    {
        return TX_MUTEX_ERROR;
    }

    status = tx_mutex_get(&g_thread_comm_state_mutex, TX_WAIT_FOREVER);
    if (status != TX_SUCCESS)
    {
        return status;
    }

    g_thread_comm_shared_value = value;

    status = tx_mutex_put(&g_thread_comm_state_mutex);
    return status;
}

int32_t thread_comm_get_shared_value(void)
{
    UINT status;
    int32_t value = 0;

    if (g_thread_comm_initialized == 0U)
    {
        return 0;
    }

    status = tx_mutex_get(&g_thread_comm_state_mutex, TX_WAIT_FOREVER);
    if (status == TX_SUCCESS)
    {
        value = g_thread_comm_shared_value;
        (void)tx_mutex_put(&g_thread_comm_state_mutex);
    }

    return value;
}

UINT thread_comm_set_flight_state(uint8_t flight_state)
{
    UINT status;

    if (g_thread_comm_initialized == 0U)
    {
        return TX_MUTEX_ERROR;
    }

    status = tx_mutex_get(&g_thread_comm_state_mutex, TX_WAIT_FOREVER);
    if (status != TX_SUCCESS)
    {
        return status;
    }

    if (!persistent_store_controls_ready()) {
        (void)tx_mutex_put(&g_thread_comm_state_mutex);
        return TX_QUEUE_ERROR;
    }
    if (flight_state_launched(flight_state) && g_thread_comm_abort != 0U) {
        (void)tx_mutex_put(&g_thread_comm_state_mutex);
        return TX_QUEUE_ERROR;
    }
    g_thread_comm_flight_state = flight_state;

    return tx_mutex_put(&g_thread_comm_state_mutex);
}

static UINT thread_comm_apply_managed_flight_state_impl(uint8_t flight_state, uint64_t timestamp_ms, uint8_t network)
{
    if (g_thread_comm_initialized == 0U) return TX_MUTEX_ERROR;
    UINT status = tx_mutex_get(&g_thread_comm_state_mutex, TX_WAIT_FOREVER);
    if (status != TX_SUCCESS) return status;
    if (!persistent_store_controls_ready()) {
        (void)tx_mutex_put(&g_thread_comm_state_mutex);
        return TX_QUEUE_ERROR;
    }
    if (network && (g_command_admission_fault || !network_timestamp_allowed_locked(timestamp_ms))) {
        const UINT result = g_command_admission_fault ? THREAD_COMM_COMMIT_UNCERTAIN : THREAD_COMM_STALE_TIMESTAMP;
        (void)tx_mutex_put(&g_thread_comm_state_mutex);return result;
    }
    /* Launch and this decision share the same mutex. Delayed managed Aborted
     * has no manual-emergency provenance and cannot overwrite actual flight. */
    if (g_fill_configuration_pending != 0U || g_recovery_pending != 0U || g_thread_comm_abort != 0U ||
        (board_launch_latch_is_set() != 0U &&
         (flight_state == ACTUATOR_FLIGHT_STATE_ABORTED ||
          flight_state_rank(flight_state) < flight_state_rank(g_thread_comm_flight_state)))) {
        (void)tx_mutex_put(&g_thread_comm_state_mutex);
        /* A network Aborted refused only by the launch latch is final: the
         * handler answers SEDS_PERMISSION_DENIED and SEDSnet acknowledges it
         * (board_recovery_acked_refusal), so the station stops resending.
         * Pending configuration or recovery stays retryable. */
        return (network && flight_state == ACTUATOR_FLIGHT_STATE_ABORTED && g_fill_configuration_pending == 0U &&
                g_recovery_pending == 0U && g_thread_comm_abort == 0U)
                   ? THREAD_COMM_STALE_TIMESTAMP
                   : TX_QUEUE_ERROR;
    }
    /* While this board's own flight state is past Launch (InFlight, Landed;
     * the retired 8..12 and 14 count too, though the network maps them to
     * InFlight/Landed before they get here) the Aborted state is refused also
     * with the launch latch clear, in RAM only. This refusal is final for a
     * network write (acknowledged, not retransmitted), like the latch-set one
     * above. A manual ABORT packet still acts in every state. */
    if (flight_state == ACTUATOR_FLIGHT_STATE_ABORTED && flight_state_past_launch(g_thread_comm_flight_state)) {
        (void)tx_mutex_put(&g_thread_comm_state_mutex);
        return network ? THREAD_COMM_STALE_TIMESTAMP : TX_QUEUE_ERROR;
    }
    /* Launch from the network switches no automatic abort off (the launch may
     * not have gone through), and only a launch confirmed by the Valve Board
     * sets the verified latch (launch_link.c). InFlight or Landed switch them
     * off in RAM (automatic_abort_launched_locked). */
    g_thread_comm_flight_state = flight_state;
    if (flight_state == ACTUATOR_FLIGHT_STATE_ABORTED) thread_comm_latch_abort_locked(0U, LX_WRONG_STATE);
    return tx_mutex_put(&g_thread_comm_state_mutex);
}

uint8_t thread_comm_get_flight_state(void)
{
    UINT status;
    uint8_t flight_state = ACTUATOR_FLIGHT_STATE_STARTUP;

    if (g_thread_comm_initialized == 0U)
    {
        return ACTUATOR_FLIGHT_STATE_STARTUP;
    }

    status = tx_mutex_get(&g_thread_comm_state_mutex, TX_WAIT_FOREVER);
    if (status == TX_SUCCESS)
    {
        flight_state = g_thread_comm_flight_state;
        (void)tx_mutex_put(&g_thread_comm_state_mutex);
    }

    return flight_state;
}

uint8_t thread_comm_abort_allowed(void)
{
    const uint8_t flight_state = thread_comm_get_flight_state();
    return ((board_launch_latch_is_set() == 0U) && !flight_state_past_launch(flight_state) &&
            (flight_state > ACTUATOR_FLIGHT_STATE_STARTUP))
               ? 1U
               : 0U;
}

/* Advisory only; the heartbeat claim rechecks under the state owner. */
uint8_t thread_comm_heartbeat_abort_allowed(void)
{
    const uint8_t flight_state = thread_comm_get_flight_state();
    return ((board_launch_latch_is_set() == 0U) && !flight_state_past_launch(flight_state) &&
            (flight_state > ACTUATOR_FLIGHT_STATE_IDLE))
               ? 1U
               : 0U;
}

UINT thread_comm_apply_managed_flight_state(uint8_t state) { return thread_comm_apply_managed_flight_state_impl(state,0U,0U); }
UINT thread_comm_apply_network_flight_state(uint8_t state,uint64_t timestamp_ms) { return thread_comm_apply_managed_flight_state_impl(state,timestamp_ms,1U); }

UINT thread_comm_set_expected_outputs(uint8_t n20_on, uint8_t n2_on, uint8_t igniter_on)
{
    UINT status;

    if (g_thread_comm_initialized == 0U)
    {
        return TX_MUTEX_ERROR;
    }

    status = tx_mutex_get(&g_thread_comm_state_mutex, TX_WAIT_FOREVER);
    if (status != TX_SUCCESS)
    {
        return status;
    }

    g_thread_comm_expected_outputs.n20_on = (n20_on != 0U) ? 1U : 0U;
    g_thread_comm_expected_outputs.n2_on = (n2_on != 0U) ? 1U : 0U;
    g_thread_comm_expected_outputs.igniter_on = (igniter_on != 0U) ? 1U : 0U;

    return tx_mutex_put(&g_thread_comm_state_mutex);
}

thread_comm_expected_outputs_t thread_comm_get_expected_outputs(void)
{
    UINT status;
    thread_comm_expected_outputs_t outputs = {0U, 0U, 0U};

    if (g_thread_comm_initialized == 0U)
    {
        return outputs;
    }

    status = tx_mutex_get(&g_thread_comm_state_mutex, TX_WAIT_FOREVER);
    if (status == TX_SUCCESS)
    {
        outputs = g_thread_comm_expected_outputs;
        (void)tx_mutex_put(&g_thread_comm_state_mutex);
    }

    return outputs;
}

UINT thread_comm_note_groundstation_heartbeat(uint64_t timestamp_ms)
{
    UINT status;

    if (g_thread_comm_initialized == 0U)
    {
        return TX_MUTEX_ERROR;
    }

    status = tx_mutex_get(&g_thread_comm_state_mutex, TX_WAIT_FOREVER);
    if (status != TX_SUCCESS)
    {
        return status;
    }

    /* The first heartbeat after a loss: the link is back, so the hold ends and
     * link-loss supervision counts from this heartbeat. */
    if (g_outage_hold_until != 0ULL && g_thread_comm_groundstation_heartbeat_ms != 0ULL &&
        timestamp_ms >= g_thread_comm_groundstation_heartbeat_ms + THREAD_COMM_LINK_CLOSE_MS)
        outage_hold_end_locked(LINK_HOLD_ENDED_LINK_BACK);
    g_thread_comm_groundstation_heartbeat_ms = timestamp_ms;

    return tx_mutex_put(&g_thread_comm_state_mutex);
}

uint64_t thread_comm_get_groundstation_heartbeat_ms(void)
{
    UINT status;
    uint64_t timestamp_ms = 0ULL;

    if (g_thread_comm_initialized == 0U)
    {
        return 0ULL;
    }

    status = tx_mutex_get(&g_thread_comm_state_mutex, TX_WAIT_FOREVER);
    if (status == TX_SUCCESS)
    {
        timestamp_ms = g_thread_comm_groundstation_heartbeat_ms;
        (void)tx_mutex_put(&g_thread_comm_state_mutex);
    }

    return timestamp_ms;
}

/* Called only under the state owner. The supplied clock is the bounded
 * ThreadX RAM tick getter, never SDK/network/storage work. The pair was read
 * under the router owner with at most one tick between its two samples.
 * source is a packed (epoch, ms) stamp; observed_utc is the network time in
 * that stamp's own time base (its ms plus the age SEDSnet translated across
 * any step), so only the ms parts compare. */
static uint8_t launch_deadline_locked(uint64_t stamp,uint64_t observed_utc,
 uint32_t observed_tick,uint32_t(*monotonic_now)(void),uint32_t*out) {
 const uint64_t frequency=TX_TIMER_TICKS_PER_SECOND,source=board_stamp_ms(stamp);
 if(!source||!observed_utc||observed_utc==UINT64_MAX||!monotonic_now||!out||!frequency)return 0U;
 const uint32_t now=monotonic_now(),elapsed=now-observed_tick;
 if(elapsed>=UINT32_C(0x80000000))return 0U;
 const uint64_t elapsed_ms=((uint64_t)elapsed*1000U)/frequency;
 if(elapsed_ms>6000U||observed_utc>UINT64_MAX-elapsed_ms)return 0U;
 const uint64_t utc=observed_utc+elapsed_ms;
 int64_t remaining=THREAD_COMM_LAUNCH_EFFECT_DELAY_MS;
 if(utc>=source){uint64_t age=utc-source;if(age>THREAD_COMM_LAUNCH_MAX_AGE_MS)return 0U;remaining-=(int64_t)age;}
 else{uint64_t future=source-utc;if(future>THREAD_COMM_LAUNCH_MAX_FUTURE_MS)return 0U;remaining+=(int64_t)future;}
 /* Round a future deadline upward; a past deadline rounds toward now.
  * Both remain within the signed 32-bit monotonic comparison horizon. */
 const uint64_t magnitude=(uint64_t)(remaining<0?-remaining:remaining);
 if(magnitude&&frequency>UINT64_MAX/magnitude)return 0U;
 uint64_t ticks=magnitude*frequency;
 if(remaining>=0){if(ticks>UINT64_MAX-999U)return 0U;ticks=(ticks+999U)/1000U;}else ticks/=1000U;
 if(ticks>=UINT32_C(0x80000000))return 0U;
 *out=remaining<0?now-(uint32_t)ticks:now+(uint32_t)ticks;return 1U;
}

/* Why a new Launch was not admitted (board_refusal.h), so the refusal is
 * reported to the station instead of only withholding the receipt: a Launch
 * refused for good (stale stamp) was otherwise retransmitted until it aged out
 * with nothing on the board or the station saying why. */
volatile uint8_t g_launch_last_refusal __attribute__((used));
volatile uint32_t g_launch_refusal_count __attribute__((used));
uint8_t thread_comm_launch_last_refusal(void){return g_launch_last_refusal;}
uint32_t thread_comm_launch_refusal_count(void){return g_launch_refusal_count;}
static uint8_t launch_refusal_locked(uint8_t network,uint64_t stamp,uint8_t deadline_ok){
 if(g_command_admission_fault)return BOARD_REFUSAL_OWNER_FAULT;
 if(g_thread_comm_abort)return BOARD_REFUSAL_ABORT;
 if(g_recovery_pending||g_thread_comm_recovery_epoch==0U||g_thread_comm_recovery_epoch==UINT32_MAX)return BOARD_REFUSAL_RECOVERY_PENDING;
 if(!persistent_store_controls_ready())return persistent_store_bootstrap_pending()?BOARD_REFUSAL_NOT_COMMISSIONED:BOARD_REFUSAL_STORE_NOT_READY;
 if(g_fill_configuration_pending)return BOARD_REFUSAL_BUSY;
 if(network&&!network_timestamp_allowed_locked(stamp))return BOARD_REFUSAL_BELOW_FLOOR;
 if(network&&!deadline_ok)return BOARD_REFUSAL_STALE;
 return BOARD_REFUSAL_INTERLOCK;
}
static UINT thread_comm_admit_launch_impl(thread_comm_msg_t msg,uint8_t network,const char*sender,uint32_t length,uint64_t observed_utc,uint32_t observed_tick,uint32_t(*monotonic_now)(void))
{
 if(msg.cmd!=CMD_IGNITER_SEQUENCE||!launch_identity_valid(sender,length)||!g_thread_comm_initialized||
    tx_mutex_get(&g_thread_comm_state_mutex,TX_NO_WAIT)!=TX_SUCCESS)return TX_MUTEX_ERROR;
 UINT status=TX_QUEUE_ERROR;uint8_t newly_staged=0U;uint32_t deadline=0U;uint8_t refusal=BOARD_REFUSAL_NONE;
 if(g_accepted_launch.phase!=LAUNCH_NONE) {
  status=launch_same_original_locked(msg.timestamp_ms,sender,length)?TX_SUCCESS:TX_QUEUE_ERROR;
 } else {
  const uint8_t ready=g_thread_comm_recovery_epoch!=0U && g_thread_comm_recovery_epoch!=UINT32_MAX &&
    g_launch_serial<UINT32_MAX-1U && !g_thread_comm_abort && !g_recovery_pending && !g_fill_configuration_pending &&
    !g_command_admission_fault && persistent_store_controls_ready() &&
    (!network||network_timestamp_allowed_locked(msg.timestamp_ms));
  const uint8_t deadline_ok=ready&&(!network||launch_deadline_locked(msg.timestamp_ms,observed_utc,observed_tick,monotonic_now,&deadline));
  if(!deadline_ok) refusal=launch_refusal_locked(network,msg.timestamp_ms,0U);
  else if(!safety_launch_inhibit_locked()) refusal=BOARD_REFUSAL_INTERLOCK;
  else {
   const uint32_t slot=g_thread_comm_head,serial=g_launch_serial+1U;
   status=thread_comm_send_owned_nowait(msg);
   if(status==TX_SUCCESS){launch_accept_locked(msg.timestamp_ms,sender,length,slot,serial);g_accepted_launch.deadline=deadline;g_accepted_launch.deadline_valid=network;newly_staged=1U;}
   else refusal=BOARD_REFUSAL_BUSY;
  }
  if(refusal!=BOARD_REFUSAL_NONE){g_launch_last_refusal=refusal;g_launch_refusal_count++;}
 }
 if(tx_mutex_put(&g_thread_comm_state_mutex)!=TX_SUCCESS) {
  /* This call owns only its new candidate, never an earlier accepted one. */
  if(newly_staged){g_accepted_launch.initial_verified=0U;launch_revoke_locked();}
  g_command_admission_fault=1U;return THREAD_COMM_COMMIT_UNCERTAIN;
 }
 return status;
}
uint8_t thread_comm_launch_visit(void (*visit)(void *), void *context)
{
    if (!g_thread_comm_initialized || tx_mutex_get(&g_thread_comm_state_mutex, TX_NO_WAIT) != TX_SUCCESS) return 0U;
    visit(context);
    (void)command_state_release();
    return 1U;
}
void thread_comm_bind_launch_ended(void (*ended)(uint8_t)) { g_launch_ended = ended; }
UINT thread_comm_bind_launch_stop(void (*stop)(void))
{
    if (!g_thread_comm_initialized || tx_mutex_get(&g_thread_comm_state_mutex, TX_WAIT_FOREVER) != TX_SUCCESS) return TX_MUTEX_ERROR;
    g_launch_stop = stop;
    return tx_mutex_put(&g_thread_comm_state_mutex);
}
uint8_t thread_comm_abort_cause_locked(void) { return g_abort_cause; }
uint8_t thread_comm_launch_refusal_locked(uint64_t stamp)
{
    const uint8_t reason = launch_refusal_locked(1U, stamp, 1U);
    return reason == BOARD_REFUSAL_INTERLOCK && g_accepted_launch.phase == LAUNCH_NONE && g_launch_serial < UINT32_MAX - 1U
        ? BOARD_REFUSAL_NONE : reason;
}
void thread_comm_launch_stage_locked(uint64_t stamp, uint32_t igniter_at)
{
    /* Without the stop the sequence could not be taken back. */
    if (!g_launch_stop || thread_comm_launch_refusal_locked(stamp) != BOARD_REFUSAL_NONE) return;
    const uint32_t slot = g_thread_comm_head;
    if (thread_comm_send_owned_nowait((thread_comm_msg_t){.cmd = CMD_IGNITER_SEQUENCE, .timestamp_ms = stamp}) != TX_SUCCESS) return;
    launch_accept_locked(stamp, 0, 0U, slot, g_launch_serial + 1U);
    g_accepted_launch.deadline = igniter_at;
    g_accepted_launch.deadline_valid = 1U;
    if (!board_launch_latch_is_set()) {
        g_launch_mark_owned = 1U;
        board_launch_latch_note(stamp);
    }
    if (!safety_launch_inhibit_locked()) thread_comm_launch_drop_locked(stamp); /* Tried again with the next CONFIRM. */
}
uint8_t thread_comm_launch_held_locked(uint64_t stamp)
{
    return g_accepted_launch.phase == LAUNCH_RUNNING && g_accepted_launch.owner.source_utc == stamp && launch_record_live_locked();
}
uint8_t thread_comm_launch_stop_locked(uint64_t stamp)
{
    if (g_accepted_launch.phase == LAUNCH_NONE) return 1U;
    if (g_accepted_launch.owner.source_utc != stamp) return 0U;
    if (g_accepted_launch.phase != LAUNCH_COMPLETED) {
        g_launch_stop();
        atomic_store_explicit(&g_link_close_report, 1U, memory_order_release);
    }
    launch_revoke_locked();
    return 1U;
}
void thread_comm_launch_drop_locked(uint64_t stamp)
{
    if (!thread_comm_launch_stop_locked(stamp)) return;
    /* Never the mark of another launch. One from before a restart carries its stamp. */
    if (g_launch_mark_owned || (stamp != 0U && board_launch_latch_stamp() == stamp)) {
        g_launch_mark_owned = 0U;
        if (!g_thread_comm_abort) g_safety_report_closing = 0U;
        g_launch_mark_clear_pending = !board_launch_latch_clear();
    }
}
uint8_t thread_comm_igniter_output_locked(void)
{
    uint32_t mask = 0U;
    return g_recovery_read_outputs != 0 && (g_recovery_read_outputs(&mask) & BOARD_RECOVERY_OUTPUTS_VALID) != 0U && (mask & 1U) != 0U;
}
UINT thread_comm_admit_launch(thread_comm_msg_t msg){return thread_comm_admit_launch_impl(msg,0U,0,0U,0U,0U,0);}
UINT thread_comm_admit_network_launch(thread_comm_msg_t msg){return thread_comm_admit_launch_impl(msg,1U,0,0U,0U,0U,0);}
UINT thread_comm_admit_network_launch_original(thread_comm_msg_t msg,const char*sender,uint32_t length){return thread_comm_admit_launch_impl(msg,1U,sender,length,0U,0U,0);}

UINT thread_comm_admit_network_launch_original_at(thread_comm_msg_t msg,const char*sender,uint32_t length,uint64_t utc,uint32_t tick,uint32_t(*now)(void)){return thread_comm_admit_launch_impl(msg,1U,sender,length,utc,tick,now);}
/* Atomic against launch admission/state updates. A suppressed stale automatic
 * request is acknowledged without queueing or changing outputs. Genuine queue
 * refusal remains visible so reliable delivery may retry before launch. */
/* After a launch nothing automatic. A Launch that is only announced or not confirmed
 * yet refuses opens; closes pass, the Valve Board sends them on overpressure. */
static uint8_t automatic_refused_locked(uint8_t command)
{
    return board_launch_latch_is_set() ||
        (automatic_opens(command) && (flight_state_launched(g_thread_comm_flight_state) || g_accepted_launch.phase != LAUNCH_NONE));
}
static UINT thread_comm_admit_automatic_impl(thread_comm_msg_t msg, uint64_t timestamp_ms, uint8_t network)
{
    if (!(msg.cmd == CMD_NITROGEN_OPEN || msg.cmd == CMD_NITROUS_OPEN ||
        msg.cmd == CMD_NITROGEN_CLOSE || msg.cmd == CMD_NITROUS_CLOSE)) return TX_QUEUE_ERROR;
    if (g_thread_comm_initialized == 0U ||
        tx_mutex_get(&g_thread_comm_state_mutex, TX_WAIT_FOREVER) != TX_SUCCESS) {
        return TX_MUTEX_ERROR;
    }
    UINT status = TX_SUCCESS;
    if(g_command_admission_fault){
        (void)command_state_release();return THREAD_COMM_COMMIT_UNCERTAIN;
    }
    if (network && (g_command_admission_fault || g_recovery_pending || g_fill_configuration_pending ||
                    !network_timestamp_allowed_locked(timestamp_ms))) {
        status = g_command_admission_fault ? THREAD_COMM_COMMIT_UNCERTAIN : THREAD_COMM_STALE_TIMESTAMP;
        return command_state_release()?status:THREAD_COMM_COMMIT_UNCERTAIN;
    }
    if (g_fill_configuration_pending == 0U && persistent_store_controls_ready() && !automatic_refused_locked(msg.cmd) && g_thread_comm_abort == 0U) {
        msg.cmd |= THREAD_COMM_AUTOMATIC_TAG;
        status = thread_comm_send_owned_nowait(msg);
    }
    return command_state_release()?status:THREAD_COMM_COMMIT_UNCERTAIN;
}

UINT thread_comm_admit_automatic(thread_comm_msg_t msg) {
    return thread_comm_admit_automatic_impl(msg, 0U, 0U);
}
UINT thread_comm_admit_network_automatic(thread_comm_msg_t msg, uint64_t timestamp_ms) {
    return thread_comm_admit_automatic_impl(msg, timestamp_ms, 1U);
}

uint8_t thread_comm_apply_automatic(thread_comm_msg_t msg, void (*apply)(uint8_t))
{
    const uint8_t command = (uint8_t)(msg.cmd & ~THREAD_COMM_AUTOMATIC_TAG);
    if ((msg.cmd & THREAD_COMM_AUTOMATIC_TAG) == 0U || apply == 0 ||
        !(command == CMD_NITROGEN_OPEN || command == CMD_NITROUS_OPEN ||
          command == CMD_NITROGEN_CLOSE || command == CMD_NITROUS_CLOSE) || g_thread_comm_initialized == 0U ||
        tx_mutex_get(&g_thread_comm_state_mutex, TX_WAIT_FOREVER) != TX_SUCCESS) return 0U;
    uint8_t applied = 0U;
    if (!g_command_admission_fault && g_fill_configuration_pending == 0U && persistent_store_controls_ready() && !automatic_refused_locked(command) && g_thread_comm_abort == 0U &&
        !(automatic_opens(command) && link_hold_refuses_locked(msg.timestamp_ms)) && (msg.timestamp_ms == 0U || network_timestamp_allowed_locked(msg.timestamp_ms))) {
        apply(command);
        applied = 1U;
    }
    return command_state_release()?applied:0U;
}

/* These hooks deliberately do not register a network command. The authorized
 * wire handler must install its stale-command floor before submitting recovery. */
static void board_recovery_snapshot_locked(BoardRecoverySnapshot *out)
{
    out->actual_state = g_thread_comm_flight_state;
    out->flags = BOARD_RECOVERY_STATE_VALID;
    out->reserved = 0U;
    out->abort_epoch = g_thread_comm_recovery_epoch;
    out->actual_outputs_mask = 0U;
    if (g_thread_comm_abort != 0U) out->flags |= BOARD_RECOVERY_ABORT_LATCHED;
    if (g_recovery_read_outputs != 0 && g_recovery_prepare != 0 &&
        g_recovery_finish != 0 && g_thread_comm_recovery_epoch != 0U &&
        g_thread_comm_recovery_epoch != UINT32_MAX) {
        out->flags |= BOARD_RECOVERY_SUPPORTED;
        out->flags |= g_recovery_read_outputs(&out->actual_outputs_mask) &
            (BOARD_RECOVERY_OUTPUTS_VALID | BOARD_RECOVERY_SAFE_OUTPUTS);
    }
}
void board_recovery_bind_owner(uint8_t (*read_outputs)(uint32_t *),
                              uint8_t (*prepare)(uint8_t), void (*finish)(void))
{
    if (g_thread_comm_initialized == 0U ||
        tx_mutex_get(&g_thread_comm_state_mutex, TX_WAIT_FOREVER) != TX_SUCCESS) return;
    g_recovery_read_outputs = read_outputs;
    g_recovery_prepare = prepare;
    g_recovery_finish = finish;
    (void)tx_mutex_put(&g_thread_comm_state_mutex);
}
int32_t board_recovery_snapshot(BoardRecoverySnapshot *out)
{
    if (out == 0) return -10;
    if (g_thread_comm_initialized == 0U ||
        tx_mutex_get(&g_thread_comm_state_mutex, TX_WAIT_FOREVER) != TX_SUCCESS) return -14;
    board_recovery_snapshot_locked(out);
    if(!bootstrap_state_release())return -9;
    return (g_command_admission_fault || !persistent_store_controls_ready()) ? -9 : 0;
}
/* PREPARING is not executable by the control owner. It closes managed-state
 * application and lets a fresh abort invalidate the expected epoch during NVM. */
int32_t board_recovery_begin_prepare(uint8_t desired_state, uint32_t expected_epoch)
{
    if (desired_state > BOARD_RECOVERY_MAX_STATE || expected_epoch == 0U || expected_epoch == UINT32_MAX)
        return -10;
    if (g_thread_comm_initialized == 0U ||
        tx_mutex_get(&g_thread_comm_state_mutex, TX_WAIT_FOREVER) != TX_SUCCESS) return -14;
    if (launch_retained_for_recovery_locked() && !board_recovery_stop_launch)
        return command_state_release() ? -10 : -9;
    if (g_command_admission_fault || !persistent_store_recovery_ready()) {if(!bootstrap_state_release())return -9;return -9;}
    int32_t result = -10;
    if (g_thread_comm_recovery_epoch == expected_epoch && g_recovery_pending == 0U && !g_bootstrap_finalizing && g_fill_configuration_pending == 0U &&
        g_recovery_prepare != 0 && g_recovery_finish != 0 && g_recovery_read_outputs != 0) {
        /* Internal recovery barrier is not a NEW manual Stop: do not advance
         * epoch or broadcast ABORT. Failed backup verification keeps RAM safe
         * and returns before any floor/state flash can be attempted. */
        launch_revoke_locked();
        g_safety_report_closing = 2U;
        g_safety_report.reason = 0U;
        g_thread_comm_abort = 1U;
        if (board_abort_latch_prepare_recovery() != 0U) {
            uint8_t safe = 1U;
            if (!persistent_store_controls_ready()) {
                uint32_t outputs = 0U;
                const uint8_t required = BOARD_RECOVERY_OUTPUTS_VALID |
                    BOARD_RECOVERY_SAFE_OUTPUTS | BOARD_RECOVERY_OWNER_STOPPED;
                safe = (g_recovery_read_outputs(&outputs) & required) == required;
            }
            if (safe) {
                g_bootstrap_binding.valid=0U;
                g_recovery_desired = desired_state;
                g_recovery_expected_epoch = expected_epoch;
                g_recovery_pending = 2U;
                result = 0;
            } else result = -9;
        } else result = -9;
    }
    if(!bootstrap_state_release())return -9;
    return result;
}
void board_recovery_cancel_prepare(uint8_t desired_state, uint32_t expected_epoch)
{
    if (g_thread_comm_initialized == 0U ||
        tx_mutex_get(&g_thread_comm_state_mutex, TX_WAIT_FOREVER) != TX_SUCCESS) return;
    if (g_recovery_pending == 2U && g_recovery_expected_epoch == expected_epoch &&
        g_recovery_desired == desired_state) g_recovery_pending = 0U;
    (void)bootstrap_state_release();
}
int32_t board_recovery_apply_safe(uint8_t desired_state, uint32_t expected_abort_epoch,
                                BoardRecoverySnapshot *out)
{
    if (out == 0 || desired_state > BOARD_RECOVERY_MAX_STATE || expected_abort_epoch == 0U ||
        expected_abort_epoch == UINT32_MAX) return -10;
    if (g_thread_comm_initialized == 0U ||
        tx_mutex_get(&g_thread_comm_state_mutex, TX_WAIT_FOREVER) != TX_SUCCESS) return -14;
    if (!persistent_store_recovery_ready()) {
        board_recovery_snapshot_locked(out);
        if(!bootstrap_state_release())return -9;
        return -9;
    }
    int32_t result = -14;
    if (g_recovery_completed_epoch == expected_abort_epoch &&
        g_thread_comm_recovery_epoch == expected_abort_epoch + 1U &&
        g_thread_comm_abort == 0U && g_thread_comm_flight_state == desired_state) {
        result = persistent_store_controls_ready() ? 0 : -14;
    } else if (g_thread_comm_recovery_epoch == expected_abort_epoch &&
               g_recovery_prepare != 0 && g_recovery_finish != 0 &&
               g_recovery_read_outputs != 0 &&
               (g_recovery_pending != 0U &&
                g_recovery_expected_epoch == expected_abort_epoch &&
                g_recovery_desired == desired_state)) {
        g_recovery_desired = desired_state;
        g_recovery_expected_epoch = expected_abort_epoch;
        g_recovery_pending = 1U;
    } else {
        result = -10;
    }
    board_recovery_snapshot_locked(out);
    if(!bootstrap_state_release())return -9;
    return result;
}
static void service_board_recovery(bool explicit_fresh_owner)
{
    BootstrapBinding completed={0};BootstrapOwnerComplete finish_callback=0;
    if (g_thread_comm_initialized == 0U ||
        tx_mutex_get(&g_thread_comm_state_mutex, TX_WAIT_FOREVER) != TX_SUCCESS) return;
    if (explicit_fresh_owner && g_safety_report_inflight_lease == 0U && g_recovery_pending == 1U && !g_command_admission_fault && persistent_store_recovery_ready() &&
        (!persistent_store_bootstrap_pending() || (g_bootstrap_binding.valid && g_bootstrap_complete))) {
        g_recovery_pending = 0U;
        if (g_recovery_expected_epoch == g_thread_comm_recovery_epoch &&
            g_thread_comm_recovery_epoch != UINT32_MAX &&
            g_recovery_prepare != 0 && g_recovery_prepare(g_recovery_desired) != 0U) {
            thread_comm_msg_t discarded;uint8_t drained=0U;
            for(uint32_t n=0U;n<=THREAD_COMM_QUEUE_DEPTH;n++){
                UINT received=thread_comm_receive(&discarded,TX_NO_WAIT);
                if(received==TX_NO_INSTANCE){drained=1U;break;}
                if(received!=TX_SUCCESS)break; /* Busy/error is NOT empty. */
            }
            if(!drained){
                g_recovery_pending=1U;
                (void)bootstrap_state_release();return;
            }
            uint32_t outputs = 0U;
            uint8_t output_flags = g_recovery_read_outputs(&outputs);
            if ((output_flags & (BOARD_RECOVERY_OUTPUTS_VALID | BOARD_RECOVERY_SAFE_OUTPUTS)) ==
                (BOARD_RECOVERY_OUTPUTS_VALID | BOARD_RECOVERY_SAFE_OUTPUTS) &&
                board_abort_latch_clear_for_recovery() != 0U) {
                g_launch_mark_owned = g_launch_mark_clear_pending = 0U;
                g_thread_comm_expected_outputs.n20_on = 0U;
                g_thread_comm_expected_outputs.n2_on = 0U;
                g_thread_comm_expected_outputs.igniter_on = 0U;
                g_recovery_finish();
                g_safety_report.reason = 0U;
                g_safety_report_closing = 0U;
                g_thread_comm_abort = 0U;
                g_thread_comm_flight_state = g_recovery_desired;
                if(persistent_store_bootstrap_pending()) {
                    completed=g_bootstrap_binding;finish_callback=g_bootstrap_complete;
                    g_bootstrap_finalizing=1U;g_bootstrap_binding.valid=0U;
                    if (completed.source != UINT64_MAX && completed.source > g_recovery_retire_below)
                        g_recovery_retire_below = completed.source;
                }
                g_recovery_completed_epoch = g_thread_comm_recovery_epoch;
                launch_revoke_locked();g_thread_comm_recovery_epoch++;
            }
        }
    }
    if(tx_mutex_put(&g_thread_comm_state_mutex)!=TX_SUCCESS) {
        g_command_admission_fault=1U;persistent_store_hold_bootstrap();return;
    }
    if(finish_callback && !finish_callback(completed.generation,completed.epoch,
            completed.epoch+1U,completed.desired,completed.issuer,completed.source))
        board_recovery_bootstrap_retain_stop();
}

/* Only the main storage service may cross the fresh original-time gate and
 * invoke owner apply. Ordinary task-loop service cannot apply queued tickets. */
void thread_comm_service_board_recovery(void){thread_comm_service_safety_publication();service_board_recovery(false);}
void board_recovery_execute_owned(void){service_board_recovery(true);}

/* Only register/RAM checks while locked; storage retry occurs after unlock. */
uint8_t board_recovery_boot_retry_is_safe(void)
{
    if (g_thread_comm_initialized == 0U ||
        tx_mutex_get(&g_thread_comm_state_mutex, TX_NO_WAIT) != TX_SUCCESS) return 0U;
    uint8_t safe = 0U;
    if (g_thread_comm_abort != 0U && g_recovery_pending == 0U && g_recovery_read_outputs != 0) {
        uint32_t outputs = 0U;
        const uint8_t required = BOARD_RECOVERY_OWNER_STOPPED | BOARD_RECOVERY_OUTPUTS_VALID | BOARD_RECOVERY_SAFE_OUTPUTS;
        safe = (g_recovery_read_outputs(&outputs) & required) == required;
    }
    (void)tx_mutex_put(&g_thread_comm_state_mutex);
    return safe;
}

/* Private fill-drive mutation exclusion. Stop always enters its independent
 * existing latch path; configuration never sets or clears that latch. */
#include "fill_owner_gate.h"
static bool fill_unlock(void) {
 return command_state_release();
}
bool thread_comm_fill_visit(void(*visit)(bool,void*),void*context) {
 if(!visit||!g_thread_comm_initialized||tx_mutex_get(&g_thread_comm_state_mutex,TX_WAIT_FOREVER)!=TX_SUCCESS)return false;
 bool blocked=g_command_admission_fault||g_fill_configuration_pending||g_thread_comm_abort||g_recovery_pending||!persistent_store_controls_ready();
 visit(blocked,context);return fill_unlock();
}
bool thread_comm_fill_visit_epoch(uint64_t source,void(*visit)(bool,uint32_t,void*),void*context) {
 if(!visit||!g_thread_comm_initialized||tx_mutex_get(&g_thread_comm_state_mutex,TX_WAIT_FOREVER)!=TX_SUCCESS)return false;
 bool blocked=g_command_admission_fault||g_fill_configuration_pending||g_thread_comm_abort||g_recovery_pending||!persistent_store_controls_ready()||(source!=0U&&!network_timestamp_allowed_locked(source));
 visit(blocked,g_thread_comm_recovery_epoch,context);return fill_unlock();
}
bool thread_comm_fill_config_begin(uint32_t epoch,uint8_t(*prepare)(void*),void*context) {
 if(!prepare||!g_thread_comm_initialized||tx_mutex_get(&g_thread_comm_state_mutex,TX_WAIT_FOREVER)!=TX_SUCCESS)return false;
 bool allowed=epoch&&epoch!=UINT32_MAX&&epoch==g_thread_comm_recovery_epoch&&
  !g_command_admission_fault&&!g_fill_configuration_pending&&!g_recovery_pending&&
  persistent_store_controls_ready()&&!g_thread_comm_abort&&
  (g_thread_comm_flight_state==ACTUATOR_FLIGHT_STATE_STARTUP||g_thread_comm_flight_state==ACTUATOR_FLIGHT_STATE_IDLE)&&board_launch_latch_is_set()==0U;
 if(allowed){g_fill_configuration_pending=1U;allowed=prepare(context)!=0U;if(!allowed)g_fill_configuration_pending=0U;}
 bool released=fill_unlock();return allowed&&released;
}
bool thread_comm_fill_config_end(uint32_t epoch,void(*publish)(void*),void*context) {
 if(!g_thread_comm_initialized||tx_mutex_get(&g_thread_comm_state_mutex,TX_WAIT_FOREVER)!=TX_SUCCESS)return false;
 uint32_t mask=UINT32_MAX;
 bool safe=g_recovery_read_outputs&&(g_recovery_read_outputs(&mask)&(BOARD_RECOVERY_OUTPUTS_VALID|BOARD_RECOVERY_SAFE_OUTPUTS))==(BOARD_RECOVERY_OUTPUTS_VALID|BOARD_RECOVERY_SAFE_OUTPUTS);
 bool allowed=g_fill_configuration_pending&&epoch==g_thread_comm_recovery_epoch&&
  !g_command_admission_fault&&!g_recovery_pending&&persistent_store_controls_ready()&&
  !g_thread_comm_abort&&(g_thread_comm_flight_state==ACTUATOR_FLIGHT_STATE_STARTUP||g_thread_comm_flight_state==ACTUATOR_FLIGHT_STATE_IDLE)&&board_launch_latch_is_set()==0U&&safe;
 if(allowed&&publish)publish(context);
 g_fill_configuration_pending=0U;bool released=fill_unlock();return allowed&&released;
}

static bool bootstrap_state_release(void) {
 if(command_state_release())return true;
 persistent_store_hold_bootstrap();return false;
}
/* Called with jobs_mutex held. This lock order is jobs -> state; the hold
 * changes only RAM atomics. Launch admission uses this same state owner and
 * rejects held controls, so exactly one side of the boundary may win. */
volatile uint8_t board_recovery_stop_launch;
int32_t board_recovery_stage_storage_hold(uint32_t expected_epoch) {
 if(!expected_epoch||expected_epoch==UINT32_MAX||!g_thread_comm_initialized)
  return -10;
 if(tx_mutex_get(&g_thread_comm_state_mutex,TX_NO_WAIT)!=TX_SUCCESS)return -14;
 int32_t result=-10;
 if(g_completed_retirement_fault)result=-9;
 else if(expected_epoch==g_thread_comm_recovery_epoch&&(!launch_retained_for_recovery_locked()||board_recovery_stop_launch)) {
  persistent_store_hold_bootstrap();result=0;
  g_manual_latch_source=0U; /* a reset is under way: a copy from here on beats it */
 }
 return command_state_release()?result:-9;
}
/* Completion has no remaining scheduled effects. Only a post-completion QUERY
 * can create this proof; an old query cannot authorize a later Launch owner. */
static bool completed_recovery_owner_locked(uint32_t epoch,uint64_t query_source) {
 return epoch&&epoch!=UINT32_MAX&&epoch==g_thread_comm_recovery_epoch&&
  g_accepted_launch.phase==LAUNCH_COMPLETED&&g_accepted_launch.initial_verified&&
  g_accepted_launch.owner.epoch==epoch&&g_accepted_launch.owner.serial&&
  g_accepted_launch.owner.source_utc&&query_source>g_accepted_launch.owner.source_utc&&
  !g_thread_comm_abort&&!g_recovery_pending&&!g_bootstrap_finalizing&&
  !g_fill_configuration_pending&&!g_command_admission_fault&&persistent_store_controls_ready();
}
uint8_t board_recovery_completed_query(uint32_t epoch,uint64_t query_source,
                                      BoardRecoveryCompletedLaunch*out) {
 if(!out||!g_thread_comm_initialized||tx_mutex_get(&g_thread_comm_state_mutex,TX_NO_WAIT)!=TX_SUCCESS)return 0U;
 bool valid=completed_recovery_owner_locked(epoch,query_source);
 if(valid)*out=(BoardRecoveryCompletedLaunch){g_accepted_launch.owner.source_utc,g_accepted_launch.owner.serial};
 return command_state_release()&&valid;
}
int32_t board_recovery_stage_completed_hold(uint32_t epoch,uint64_t source,uint64_t query_source,
                                          const BoardRecoveryCompletedLaunch*proof) {
 if(!proof||!source||source<=query_source||!g_thread_comm_initialized)return -10;
 if(tx_mutex_get(&g_thread_comm_state_mutex,TX_NO_WAIT)!=TX_SUCCESS)return -14;
 int32_t result=-10;
 if(completed_recovery_owner_locked(epoch,query_source)&&
    proof->source_utc==g_accepted_launch.owner.source_utc&&proof->serial==g_accepted_launch.owner.serial) {
  /* Claim exactly this completed owner before mutating the query/job. The RAM
   * hold prevents any new Launch until the existing durable recovery finishes.
   * A release/storage fault keeps controls inhibited; no rollback/replay. */
  persistent_store_hold_bootstrap();launch_revoke_locked();result=0;
  g_manual_latch_source=0U;
 }
 if(!command_state_release()){g_completed_retirement_fault=1U;return -9;}
 return result;
}
bool board_recovery_bind_bootstrap_owner(BootstrapOwnerComplete complete,uint8_t(*stop)(void)) {
 if(!complete||!stop||!g_thread_comm_initialized||tx_mutex_get(&g_thread_comm_state_mutex,TX_WAIT_FOREVER)!=TX_SUCCESS)return false;
 g_bootstrap_complete=complete;g_bootstrap_stop=stop;return bootstrap_state_release();
}
int32_t board_recovery_prepare_storage_only(uint32_t epoch) {
 if(!epoch||epoch==UINT32_MAX)return -10;
 if(!g_thread_comm_initialized||tx_mutex_get(&g_thread_comm_state_mutex,TX_WAIT_FOREVER)!=TX_SUCCESS)return -14;
 /* A RESYNC to Startup/Idle may stop a live launch owner itself (see
  * board_recovery_stop_launch); it is revoked only once this barrier is taken. */
 bool live_launch=launch_retained_for_recovery_locked();
 if(live_launch&&!board_recovery_stop_launch)return command_state_release()?-10:-9;
 int32_t result=-10;
 if(!g_command_admission_fault&&!g_fill_configuration_pending&&!g_bootstrap_finalizing&&!g_recovery_pending&&epoch==g_thread_comm_recovery_epoch&&g_bootstrap_stop&&g_recovery_read_outputs) {
  if(live_launch)launch_revoke_locked();
  g_thread_comm_abort=1U;g_manual_latch_source=0U; /* a copy from here on beats this reset */
  if(board_abort_latch_prepare_recovery()&&g_bootstrap_stop()) {
   thread_comm_msg_t discarded;
   for(uint32_t n=0;n<THREAD_COMM_QUEUE_DEPTH;n++)if(thread_comm_receive(&discarded,TX_NO_WAIT)!=TX_SUCCESS)break;
   uint32_t outputs=0;uint8_t required=BOARD_RECOVERY_OUTPUTS_VALID|BOARD_RECOVERY_SAFE_OUTPUTS|BOARD_RECOVERY_OWNER_STOPPED;
   result=(g_recovery_read_outputs(&outputs)&required)==required?0:-9;
  } else result=-9;
 }
 bool released=bootstrap_state_release();return released?result:-14;
}
bool board_recovery_bind_bootstrap_request(uint64_t generation,uint32_t epoch,uint8_t desired,uint64_t issuer,uint64_t source) {
 if(!generation||generation==UINT64_MAX||!issuer||!source||source==UINT64_MAX||desired>BOARD_RECOVERY_MAX_STATE||!epoch||epoch==UINT32_MAX)return false;
 if(!g_thread_comm_initialized||tx_mutex_get(&g_thread_comm_state_mutex,TX_WAIT_FOREVER)!=TX_SUCCESS)return false;
 bool valid=persistent_store_bootstrap_pending()&&persistent_store_recovery_ready()&&g_bootstrap_complete&&
  !g_command_admission_fault&&!g_bootstrap_finalizing&&g_recovery_pending==2U&&g_recovery_expected_epoch==epoch&&g_recovery_desired==desired&&g_thread_comm_recovery_epoch==epoch;
 if(valid)g_bootstrap_binding=(BootstrapBinding){generation,issuer,source,epoch,desired,1U};
 bool released=bootstrap_state_release();return valid&&released;
}
static bool bootstrap_applied_locked(uint32_t old_epoch,uint32_t new_epoch,uint8_t desired) {
 uint32_t outputs=0;uint8_t flags=g_recovery_read_outputs?g_recovery_read_outputs(&outputs):0U;
 return g_bootstrap_finalizing&&!g_command_admission_fault&&!g_recovery_pending&&g_recovery_completed_epoch==old_epoch&&
  new_epoch==old_epoch+1U&&g_thread_comm_recovery_epoch==new_epoch&&!g_thread_comm_abort&&g_thread_comm_flight_state==desired&&
  (flags&(BOARD_RECOVERY_OUTPUTS_VALID|BOARD_RECOVERY_SAFE_OUTPUTS))==(BOARD_RECOVERY_OUTPUTS_VALID|BOARD_RECOVERY_SAFE_OUTPUTS);
}
bool board_recovery_bootstrap_verify_applied(uint32_t old_epoch,uint32_t new_epoch,uint8_t desired) {
 if(!g_thread_comm_initialized||tx_mutex_get(&g_thread_comm_state_mutex,TX_WAIT_FOREVER)!=TX_SUCCESS)return false;
 bool valid=bootstrap_applied_locked(old_epoch,new_epoch,desired);bool released=bootstrap_state_release();return valid&&released;
}
bool board_recovery_bootstrap_publish_complete(uint32_t old_epoch,uint32_t new_epoch,uint8_t desired) {
 if(!g_thread_comm_initialized||tx_mutex_get(&g_thread_comm_state_mutex,TX_WAIT_FOREVER)!=TX_SUCCESS)return false;
 bool valid=bootstrap_applied_locked(old_epoch,new_epoch,desired);
 g_bootstrap_finalizing=0U;bool released=bootstrap_state_release();
 /* Metadata publication clears no Stop; a Stop after unlock still wins through
  * its independent state-owned latch and a fresh response epoch check. */
 return valid&&released&&persistent_store_publish_bootstrap_complete();
}
void board_recovery_bootstrap_retain_stop(void) {
 if(!g_thread_comm_initialized||tx_mutex_get(&g_thread_comm_state_mutex,TX_WAIT_FOREVER)!=TX_SUCCESS){g_command_admission_fault=1U;return;}
 /* The recovery did not finish: its request stamp must not retire a manual
  * Stop (only a completed boundary may, through the recovery floor). */
 g_recovery_retire_below=0U;
 /* An old job's terminal cleanup is not a fresh manual Stop. */
 if(launch_retained_for_recovery_locked()){(void)command_state_release();return;}
 persistent_store_hold_bootstrap();
 g_bootstrap_finalizing=0U;g_bootstrap_binding.valid=0U;thread_comm_latch_abort_locked(0U, LX_WRONG_STATE);
 (void)board_abort_latch_prepare_recovery();(void)bootstrap_state_release();
}

UINT thread_comm_request_manual_abort(void){return thread_comm_request_manual_abort_original_utc(0U);}

/* Registration replays only an already latched Stop, never grants authority. */
UINT thread_comm_bind_manual_stop_apply(void (*apply)(void))
{
    if (!apply || !g_thread_comm_initialized) return TX_MUTEX_ERROR;
    UINT status=tx_mutex_get(&g_thread_comm_state_mutex,TX_WAIT_FOREVER);
    if(status!=TX_SUCCESS)return status;
    g_manual_stop_apply=apply;
    if(g_thread_comm_abort)apply();
    return tx_mutex_put(&g_thread_comm_state_mutex);
}
uint8_t thread_comm_manual_effect(uint64_t source,void(*apply)(void*),void*context)
{
    if(!apply||!g_thread_comm_initialized||tx_mutex_get(&g_thread_comm_state_mutex,TX_WAIT_FOREVER)!=TX_SUCCESS)return 0U;
    /* Only ordinary work: accepted Launch uses its separate exact owner. */
    uint8_t allowed=!g_command_admission_fault&&!g_thread_comm_abort&&(source==0U||network_timestamp_allowed_locked(source));
    if(allowed)apply(context);
    return command_state_release()?allowed:0U;
}

UINT thread_comm_receive_owned(thread_comm_msg_t*message,uint32_t*epoch)
{
 if(!epoch||!message||!g_thread_comm_initialized||tx_mutex_get(&g_thread_comm_state_mutex,TX_NO_WAIT)!=TX_SUCCESS)return TX_MUTEX_ERROR;
 if(g_command_admission_fault){
  UINT status=THREAD_COMM_COMMIT_UNCERTAIN;
  /* This is the SAME already accepted receipt, not an ordinary queue pop or
   * a new command. Freeze every row/credit, including an uncertain popped row.
   * Commit/urgent admission is closed; explicit Stop revokes before retiring.
   * TAKEN may be reoffered after uncertain handoff; begin remains one-shot. */
  if((g_accepted_launch.phase==LAUNCH_PENDING||g_accepted_launch.phase==LAUNCH_TAKEN)&&
     g_accepted_launch.slot<THREAD_COMM_QUEUE_DEPTH&&launch_token_current_locked(&g_accepted_launch.owner)&&
     tx_mutex_get(&g_thread_comm_ring_mutex,TX_NO_WAIT)==TX_SUCCESS){
   const thread_comm_msg_t*original=&g_thread_comm_ring[g_accepted_launch.slot];
   if(original->cmd==CMD_IGNITER_SEQUENCE&&original->timestamp_ms==g_accepted_launch.owner.source_utc){
    *message=*original;*epoch=g_accepted_launch.owner.epoch;g_accepted_launch.phase=LAUNCH_TAKEN;status=TX_SUCCESS;
   }
   if(tx_mutex_put(&g_thread_comm_ring_mutex)!=TX_SUCCESS)status=THREAD_COMM_COMMIT_UNCERTAIN;
  }
  return command_state_release()?status:THREAD_COMM_COMMIT_UNCERTAIN;
 }
 const uint32_t slot=g_thread_comm_tail;
 UINT status=thread_comm_receive(message,TX_NO_WAIT);
 if(status==TX_SUCCESS) {
  *epoch=g_thread_comm_recovery_epoch;
  if(g_accepted_launch.phase==LAUNCH_PENDING&&slot==g_accepted_launch.slot&&
    message->cmd==CMD_IGNITER_SEQUENCE&&message->timestamp_ms==g_accepted_launch.owner.source_utc&&launch_record_live_locked()) {
   *epoch=g_accepted_launch.owner.epoch;g_accepted_launch.phase=LAUNCH_TAKEN;
  }
 }
 return command_state_release()?status:THREAD_COMM_COMMIT_UNCERTAIN;
}

uint32_t thread_comm_manual_epoch(void)
{
 if(!g_thread_comm_initialized||tx_mutex_get(&g_thread_comm_state_mutex,TX_WAIT_FOREVER)!=TX_SUCCESS)return 0U;
 uint32_t epoch=g_thread_comm_recovery_epoch;
 (void)tx_mutex_put(&g_thread_comm_state_mutex);return epoch;
}
static uint8_t manual_effect_owned(uint64_t source,uint32_t epoch,uint8_t opens,void(*apply)(void*),void*context)
{
 if(!apply||!epoch||epoch==UINT32_MAX||!g_thread_comm_initialized||tx_mutex_get(&g_thread_comm_state_mutex,TX_WAIT_FOREVER)!=TX_SUCCESS)return 0U;
 uint8_t allowed=!g_command_admission_fault&&epoch==g_thread_comm_recovery_epoch&&!g_thread_comm_abort&&!(opens&&link_hold_refuses_locked(source))&&(source==0U||network_timestamp_allowed_locked(source));
 if(allowed)apply(context);
 return command_state_release()?allowed:0U;
}
uint8_t thread_comm_manual_effect_owned(uint64_t source,uint32_t epoch,void(*apply)(void*),void*context)
{
 return manual_effect_owned(source,epoch,0U,apply,context);
}
uint8_t thread_comm_manual_open_owned(uint64_t source,uint32_t epoch,void(*apply)(void*),void*context)
{
 return manual_effect_owned(source,epoch,1U,apply,context);
}

uint8_t thread_comm_apply_automatic_owned(thread_comm_msg_t msg,uint32_t epoch,void (*apply)(uint8_t))
{
    if(!epoch||epoch==UINT32_MAX)return 0U;
    const uint8_t command = (uint8_t)(msg.cmd & ~THREAD_COMM_AUTOMATIC_TAG);
    if ((msg.cmd & THREAD_COMM_AUTOMATIC_TAG) == 0U || apply == 0 ||
        !(command == CMD_NITROGEN_OPEN || command == CMD_NITROUS_OPEN ||
          command == CMD_NITROGEN_CLOSE || command == CMD_NITROUS_CLOSE) || g_thread_comm_initialized == 0U ||
        tx_mutex_get(&g_thread_comm_state_mutex, TX_WAIT_FOREVER) != TX_SUCCESS) return 0U;
    uint8_t applied = 0U;
    if (!g_command_admission_fault && epoch==g_thread_comm_recovery_epoch && g_fill_configuration_pending == 0U && persistent_store_controls_ready() && !automatic_refused_locked(command) && g_thread_comm_abort == 0U &&
        (msg.timestamp_ms == 0U || network_timestamp_allowed_locked(msg.timestamp_ms))) {
        if (automatic_opens(command) && link_hold_refuses_locked(msg.timestamp_ms)) {
            board_refusal_note(command, BOARD_REFUSAL_STALE);
        } else {
            apply(command);
            applied = 1U;
        }
    }
    return command_state_release()?applied:0U;
}

int thread_comm_ota_reset_original(uint32_t epoch,void(*apply)(void*),void*context) {
 if(!g_thread_comm_initialized||tx_mutex_get(&g_thread_comm_state_mutex,TX_NO_WAIT)!=TX_SUCCESS)return -1;
 int allowed=epoch&&epoch!=UINT32_MAX&&epoch==g_thread_comm_recovery_epoch&&!g_thread_comm_abort&&!board_launch_latch_is_set()&&
  (g_thread_comm_flight_state==ACTUATOR_FLIGHT_STATE_STARTUP||g_thread_comm_flight_state==ACTUATOR_FLIGHT_STATE_IDLE||g_thread_comm_flight_state==ACTUATOR_FLIGHT_STATE_LANDED);
 if(allowed&&apply)apply(context);
 return tx_mutex_put(&g_thread_comm_state_mutex)==TX_SUCCESS?allowed:0;
}
