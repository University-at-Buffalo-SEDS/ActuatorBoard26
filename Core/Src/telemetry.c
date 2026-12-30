#include "board_clock_us.h"
#include "sedsnet_link_estimate.h"
/* CAN nominal bit rate: PCLK1 170 MHz / prescaler 2 / (1 + 19 + 4) tq: the fill CAN-FD bus,
 * frames without bit-rate switch (main.c MX_FDCAN2_Init). */
#define BOARD_CAN_NOMINAL_BIT_RATE 3541666U
#include "can_tx_queue.h"
#include "telemetry_event_clock.h"

#ifdef TELEMETRY_ENABLED
extern int telemetry_router_enter(void);
extern int telemetry_router_leave(void);
#endif
#include "ground_heartbeat_owner.h"
#include "can_tx_queue.h"
#include "board_health.h"
#include "igniter_sense.h"
// telemetry.c
#include "telemetry.h"
#include "flight_state_cache.h"
#include "sim_network_probe.h"
#include "board_can_priority.h"
#include "ota_stream.h"

#include "AB-Threads.h"
#include "app_threadx.h"
#include "can_bus.h"
#include "main.h"
#include "sedsnet_config.h"
#ifdef TELEMETRY_ENABLED
#include <seds/corelib.h> /* LOG, SAFETY (docs/corelib.md) */
#endif
#include "board_packet_store.h"
#ifdef TELEMETRY_USE_TLSF
#include "telemetry_tlsf.h"
#endif
#include "stm32g4xx_hal.h"

#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "stm32g4xx_hal_gpio.h"
#include "thread_comm.h"
#include "launch_network.h"
#include "board_recovery_transport.h"
#include "board_abort_latch.h"
#include "fill_settings.h"
#include "board_recovery_floor.h"
#include "board_stamp.h"
#include "board_refusal.h"
#include "link_outage_hold.h"

#ifndef TELEMETRY_ENABLED
static void print_data_no_telem(void *data, size_t len)
{
  (void)data;
  (void)len;
}
#endif

#if defined(__GNUC__) || defined(__clang__)
#define UNUSED_FUNCTION __attribute__((unused))
#else
#define UNUSED_FUNCTION
#endif

#ifndef TELEMETRY_TIMESYNC_MASTER_PRIO
#define TELEMETRY_TIMESYNC_MASTER_PRIO (-1)
#endif

#ifndef TELEMETRY_TIMESYNC_SOURCE_TIMEOUT_MS
#define TELEMETRY_TIMESYNC_SOURCE_TIMEOUT_MS 5000U
#endif

#ifndef TELEMETRY_TIMESYNC_ANNOUNCE_INTERVAL_MS
#define TELEMETRY_TIMESYNC_ANNOUNCE_INTERVAL_MS 2000U
#endif

#ifndef TELEMETRY_TIMESYNC_REQUEST_INTERVAL_MS
#define TELEMETRY_TIMESYNC_REQUEST_INTERVAL_MS 2000U
#endif

#ifndef TX_TIMER_TICKS_PER_SECOND
#error "TX_TIMER_TICKS_PER_SECOND must be defined by ThreadX."
#endif

#define TELEMETRY_TIMESYNC_ROLE_CONSUMER 0U
#define TELEMETRY_TIMESYNC_ROLE_SOURCE 1U


static UNUSED_FUNCTION uint8_t g_can_rx_subscribed = 0U;
static UNUSED_FUNCTION int32_t g_can_side_id = -1;
#define BOARD_CAN_MAX_FRAME_BYTES CAN_TX_ALIGNED_FRAME_BYTES
/* Shared CAN needs room for quiet peers alongside DAQ channel templates. */
#define BOARD_SIDE_TRANSPORT_TEMPLATES 32U
static uint8_t g_local_unix_valid = 0U;
static uint64_t g_local_unix_ms = 0ULL;
volatile int32_t g_telemetry_init_error_code = TELEMETRY_INIT_OK;
static volatile uint32_t g_flight_state_handler_count = 0U;
static volatile uint32_t g_flight_state_handler_error_count = 0U;
static volatile uint8_t g_last_flight_state_packet = 0U;
static volatile uint32_t g_heartbeat_handler_count = 0U;
static volatile uint32_t g_heartbeat_handler_error_count = 0U;
static volatile uint32_t g_command_queue_drop_count = 0U;

static uint8_t g_discovery_schema_announced = 0U;
static uint64_t g_discovery_schema_retry_ms = 0ULL;

#define TELEMETRY_ROUTER_RETRY_MS 500U
#ifdef TELEMETRY_ENABLED
static uint32_t g_router_retry_after_ms;
#endif
RouterState g_router = {.r = NULL, .created = 0U, .start_time = 0ULL};

/* Exported simulator/HIL health signals. A linked-bay test requires both a
 * remote discovery topology change and a valid SEDSNet network clock. */
volatile uint32_t g_telemetry_discovery_seen = 0U;
volatile uint32_t g_telemetry_timesync_valid = 0U;
volatile uint32_t g_telemetry_network_ready = 0U;
volatile uint32_t g_telemetry_peer_mask = 0U;
volatile uint32_t g_sim_heartbeat_attempts = 0U;
volatile uint32_t g_sim_heartbeat_ok = 0U;
volatile uint32_t g_sim_heartbeat_fail = 0U;
volatile uint32_t g_sim_heartbeat_wire_tx = 0U;
volatile uint32_t g_telemetry_rx_packets = 0U;
volatile uint32_t g_telemetry_rx_errors = 0U;
volatile int32_t g_telemetry_rx_last_error = SEDS_OK;
#ifdef SEDS_FIRMWARE_SIM_TEST
/* Simulator-only split of router ingress refusals. SEDS_IO after a local
 * handler accepted a reliable frame means its receipt was not queued. */
volatile uint32_t g_sim_rx_err_io __attribute__((used));
volatile uint32_t g_sim_rx_err_deserialize __attribute__((used));
volatile uint32_t g_sim_rx_err_other __attribute__((used));
#endif
volatile uint32_t g_telemetry_timesync_poll_errors = 0U;
/* Read-only ST-Link probes distinguish command execution, enqueue rejection,
 * and queue service errors without adding traffic to a failing return path. */
volatile uint32_t g_umbilical_status_attempts = 0U;
volatile uint32_t g_umbilical_status_enqueue_failures = 0U;
volatile uint32_t g_umbilical_status_last_payload = 0U;
volatile int32_t g_umbilical_status_last_result = 0;
/* Valve-state self-recovery. If every valve-state submission has failed for
 * this long (no route, full ordered window, or CAN refusal) the network thread
 * drops queued TX (retained reliable entries stay and retry), re-announces
 * discovery/schema and restarts the CAN controller. Outputs are untouched. */
#define TELEMETRY_STATUS_STALL_MS 5000U
static volatile uint32_t g_umbilical_status_ok_ms;
volatile uint32_t g_network_self_recovery_count = 0U;
volatile uint32_t g_telemetry_queue_service_errors = 0U;
volatile int32_t g_telemetry_queue_service_last_result = 0;

int32_t telemetry_get_init_error_code(void) { return g_telemetry_init_error_code; }

static uint64_t tx_raw_now_ms_locked(void)
{
  const uint32_t ticks32 = (uint32_t)tx_time_get();
  return ((uint64_t)ticks32 * 1000ULL) / (uint64_t)TX_TIMER_TICKS_PER_SECOND;
}

static UNUSED_FUNCTION uint64_t tx_raw_now_ms(void *user)
{
  (void)user;
  return tx_raw_now_ms_locked();
}

static uint8_t telemetry_timesync_is_source(void)
{
  return (TELEMETRY_TIMESYNC_MASTER_PRIO >= 0) ? 1U : 0U;
}

static uint64_t telemetry_timesync_priority(void)
{
  // Holdover consumers must yield when RF (1) or GroundStation (50) returns.
  return telemetry_timesync_is_source() ? (uint64_t)TELEMETRY_TIMESYNC_MASTER_PRIO : 100ULL;
}

static uint32_t telemetry_timesync_role(void)
{
  return telemetry_timesync_is_source() ? TELEMETRY_TIMESYNC_ROLE_SOURCE
                                        : TELEMETRY_TIMESYNC_ROLE_CONSUMER;
}

static bool telemetry_unix_ms_to_utc(uint64_t unix_ms, int32_t *year, uint8_t *month,
                                     uint8_t *day, uint8_t *hour, uint8_t *minute,
                                     uint8_t *second, uint16_t *millisecond)
{
  static const uint16_t days_before_month[12] = {0U, 31U, 59U, 90U, 120U, 151U,
                                                 181U, 212U, 243U, 273U, 304U, 334U};
  uint64_t whole_seconds = unix_ms / 1000ULL;
  const uint64_t days_since_epoch = whole_seconds / 86400ULL;
  uint32_t seconds_of_day = (uint32_t)(whole_seconds % 86400ULL);
  int32_t y = 1970;
  uint64_t days = days_since_epoch;

  if (!year || !month || !day || !hour || !minute || !second || !millisecond)
  {
    return false;
  }

  while (1)
  {
    const uint32_t y_u32 = (uint32_t)y;
    const uint8_t leap =
        ((y_u32 % 4U) == 0U && ((y_u32 % 100U) != 0U || (y_u32 % 400U) == 0U)) ? 1U : 0U;
    const uint32_t days_in_year = leap ? 366U : 365U;
    if (days < days_in_year)
    {
      uint8_t m = 1U;
      uint32_t day_of_year = (uint32_t)days;
      for (; m <= 12U; ++m)
      {
        uint32_t month_start = days_before_month[m - 1U];
        uint32_t month_end =
            (m < 12U) ? days_before_month[m] : (uint32_t)(leap ? 366U : 365U);
        /* In a leap year February ends a day later and every later month starts a
         * day later (adding the day from March on only made 29 February "March 0"). */
        if (leap && m > 2U) month_start += 1U;
        if (leap && m >= 2U && m < 12U) month_end += 1U;
        if (day_of_year < month_end)
        {
          *year = y;
          *month = m;
          *day = (uint8_t)(day_of_year - month_start + 1U);
          *hour = (uint8_t)(seconds_of_day / 3600U);
          *minute = (uint8_t)((seconds_of_day % 3600U) / 60U);
          *second = (uint8_t)(seconds_of_day % 60U);
          *millisecond = (uint16_t)(unix_ms % 1000ULL);
          return true;
        }
      }
      return false;
    }
    days -= days_in_year;
    ++y;
  }
}

SedsResult Valve_Command_handler(const SedsPacketView *pkt, void *user)
{
  /* The igniter sequence starts only through the exchange with the Valve Board
   * (launch_link.c), never from this command alone. */
  if(pkt&&pkt->payload&&pkt->payload_len==1U&&pkt->payload[0]==CMD_IGNITER_SEQUENCE){
    BOARD_REFUSAL_NOTE_PACKET(pkt, BOARD_REFUSAL_INTERLOCK);
    return SEDS_PERMISSION_DENIED;
  }

  /* Publish storage-validated cutoff before state-lock admission; no NVM
   * getter runs under that lock. Refusal/IO is not a stale-command receipt. */
  if (pkt != NULL && board_recovery_sync_command_cutoff()!=SEDS_OK) return SEDS_IO;
  /* An operator command refused for good tells the station why (board_refusal.h). */
  if (pkt != NULL && board_recovery_command_is_stale(pkt)) {
    BOARD_REFUSAL_NOTE_PACKET(pkt, board_recovery_command_stale_reason(pkt));
    return SEDS_OK;
  }

  (void)user;

  /* Planned link outage hold (link_outage_hold.h): admission answers it, also
   * in Abort (refusal 17), and moves nothing; every other command is refused
   * in Abort below. */
  if (pkt != NULL && pkt->payload != NULL && pkt->payload_len == 1U &&
      (pkt->payload[0] == CMD_LINK_HOLD || pkt->payload[0] == CMD_LINK_HOLD_CANCEL)) {
    const thread_comm_msg_t hold = {.cmd = pkt->payload[0], .timestamp_ms = board_stamp_of(pkt)};
    const UINT admitted = thread_comm_admit_network(hold, hold.timestamp_ms);
    return admitted == TX_SUCCESS || admitted == THREAD_COMM_STALE_TIMESTAMP ? SEDS_OK : SEDS_ERR;
  }

  if (thread_comm_get_abort() != 0U)
  {
    BOARD_REFUSAL_NOTE_PACKET(pkt, BOARD_REFUSAL_ABORT);
    return SEDS_OK;
  }

  if (pkt == NULL)
  {
    return SEDS_BAD_ARG;
  }
  if (pkt->payload == NULL || pkt->payload_len == 0U)
  {
    return SEDS_BAD_ARG;
  }
  // get the current command and push into the tx queue for the main task to handle
  uint8_t cmd_u8;
  int32_t got = seds_pkt_get_u8(pkt, &cmd_u8, 1U);
  if (got != 1)
  {
    return (got < 0) ? (SedsResult)got : SEDS_BAD_ARG;
  }

  /* Origin fits the existing fixed U8 schema. The high bit is reserved for
   * automatic ordinary valves; manual/launch/abort/pyro commands stay untagged. */
  if (pkt->payload_len != 1U) return SEDS_BAD_ARG;
  if ((cmd_u8 & THREAD_COMM_AUTOMATIC_TAG) != 0U) {
    const uint8_t command = cmd_u8 & (uint8_t)~THREAD_COMM_AUTOMATIC_TAG;
    /* Tank overpressure: the existing Abort safe state, before Launch only. */
    if (command == CMD_OVERPRESSURE_ABORT) {
      (void)thread_comm_request_automatic_abort(1U);
      return SEDS_OK;
    }
    if (!(command == CMD_NITROGEN_OPEN || command == CMD_NITROUS_OPEN ||
          command == CMD_NITROGEN_CLOSE || command == CMD_NITROUS_CLOSE)) return SEDS_BAD_ARG;
    const thread_comm_msg_t automatic_msg = {.cmd = command, .timestamp_ms = board_stamp_of(pkt)};
    const UINT admitted=thread_comm_admit_network_automatic(automatic_msg,automatic_msg.timestamp_ms);
    return admitted==TX_SUCCESS || admitted==THREAD_COMM_STALE_TIMESTAMP ? SEDS_OK : SEDS_ERR;
  }

  /* Ordered by the packed (epoch, ms) stamp across network time steps. */
  const thread_comm_msg_t msg = {
      .cmd = cmd_u8,
      .timestamp_ms = board_stamp_of(pkt),
  };

  /* A full command queue must not block the telemetry worker indefinitely.
   * Blocking here prevents CAN draining, discovery, time sync, and all future
   * commands, which presents as the board becoming unresponsive over time. */
  const UINT admitted=thread_comm_admit_network(msg,msg.timestamp_ms);
  if (admitted==THREAD_COMM_STALE_TIMESTAMP) return SEDS_OK;
  if (admitted != TX_SUCCESS)
  {
    g_command_queue_drop_count++;
    return SEDS_ERR;
  }

  return SEDS_OK;
}

SedsResult Abort_handler(const SedsPacketView *pkt, void *user)
{
  /* Endpoint fanout may also deliver SDK diagnostics or other data types.
   * Only this handler's actual command contract can mutate board state. */
  if (pkt != NULL && pkt->ty != SEDS_DT_ABORT) return SEDS_OK;
  /* Preserve operator Abort, but identify delayed automatic requests so an
   * old prelaunch retry cannot terminate a subsequently admitted launch. */
  /* The VB's tank overpressure report also aborts in Startup. */
  static const char automatic_prefix[] = "SEDS_AUTO_ABORT_V1:tank overpressure";
  enum { PREFIX = sizeof "SEDS_AUTO_ABORT_V1:" - 1U };
  if (pkt != NULL && pkt->payload != NULL &&
      pkt->payload_len >= PREFIX &&
      memcmp(pkt->payload, automatic_prefix, PREFIX) == 0) {
    if (board_recovery_automatic_is_stale(pkt)) return SEDS_OK;
    (void)thread_comm_request_automatic_abort(
        pkt->payload_len >= sizeof(automatic_prefix) - 1U &&
        memcmp(pkt->payload, automatic_prefix, sizeof(automatic_prefix) - 1U) == 0);
    return SEDS_OK;
  }

  /* Exact application marker only. Unrecognized/unauthorized inputs retain
   * the existing conservative manual Stop behavior. No SDK/clock under owner. */
  static const char manual[]="SEDS_MANUAL_ABORT_V1:";
  if(pkt&&pkt->payload&&pkt->payload_len==sizeof manual&&
     !memcmp(pkt->payload,manual,sizeof manual-1U)&&pkt->payload[sizeof manual-1U]=='K'&&
     board_recovery_manual_stop_source_allowed(g_router.r,pkt)){
    (void)thread_comm_request_manual_abort_original_utc(board_stamp_of(pkt));return SEDS_OK;
  }
  (void)pkt;
  (void)user;
  /* An untimed ABORT (secondary-origin Stop, no or invalid original stamp,
   * plain text) is keyed on its frame header stamp, so a re-delivered copy is
   * matched and a copy stamped before a completed Reset is retired. A header
   * stamp below SEDSnet's UTC floor is an uptime and keys nothing: such an
   * ABORT, like one without a stamp, acts in full as before. */
  static const uint64_t network_utc_floor_ms = UINT64_C(1577836800000);
  (void)thread_comm_request_manual_abort_original_utc(
      pkt != NULL && pkt->timestamp >= network_utc_floor_ms ? board_stamp_of(pkt) : 0U);
  return SEDS_OK;
}

/* Simulator-only FLIGHT_STATE admission probe (FLIGHT_STATE_PROBE, never in
 * release images): packets reaching the handler, applied, refused, and the
 * last refusal's reason, value and station stamp (ms). Reasons: 1 command
 * cutoff, 2 stale (recovery floor), 3 managed authority, 4 Abort latched,
 * 5 malformed, 6 older than the applied state, 7 apply failed. */
#if FLIGHT_STATE_PROBE
volatile uint32_t g_dbg_fstate_rx __attribute__((used));
volatile uint32_t g_dbg_fstate_applied __attribute__((used));
volatile uint32_t g_dbg_fstate_refused __attribute__((used));
volatile uint32_t g_dbg_fstate_reason __attribute__((used));
volatile uint32_t g_dbg_fstate_refused_value __attribute__((used));
volatile uint32_t g_dbg_fstate_refused_stamp_lo __attribute__((used));
volatile uint32_t g_dbg_fstate_refused_stamp_hi __attribute__((used));
static SedsResult fstate_probe(const SedsPacketView *pkt, SedsResult result, uint32_t reason)
{
  if (reason == 0U) { ++g_dbg_fstate_applied; return result; }
  ++g_dbg_fstate_refused;
  g_dbg_fstate_reason = reason;
  g_dbg_fstate_refused_value = (pkt && pkt->payload && pkt->payload_len) ? pkt->payload[0] : 0xFFU;
  g_dbg_fstate_refused_stamp_lo = pkt ? (uint32_t)pkt->timestamp : 0U;
  g_dbg_fstate_refused_stamp_hi = pkt ? (uint32_t)(pkt->timestamp >> 32U) : 0U;
  return result;
}
#define FSTATE_RX() (++g_dbg_fstate_rx)
#define FSTATE_OUT(pkt, result, reason) fstate_probe((pkt), (result), (reason))
#else
#define FSTATE_RX() ((void)0)
#define FSTATE_OUT(pkt, result, reason) (result)
#endif

/* SEDS_PERMISSION_DENIED/SEDS_BAD_ARG: refused for good (never applied, but
 * acknowledged by board_recovery_acked_refusal); other errors are retried. */
SedsResult Flight_State_handler(const SedsPacketView *pkt, void *user)
{
  /* Endpoint fanout may also deliver SDK diagnostics or other data types.
   * Only this handler's actual command contract can mutate board state. */
  if (pkt != NULL && pkt->ty != SEDS_DT_FLIGHT_STATE) return SEDS_OK;
  FSTATE_RX();
  /* The managed owner's authority also binds this endpoint: once its refusal
   * is acknowledged, the SDK goes on to deliver the same packet here. */
  if (pkt != NULL && !board_recovery_managed_update_allowed(pkt)) return FSTATE_OUT(pkt, SEDS_PERMISSION_DENIED, 3U);
  if (pkt != NULL && board_recovery_sync_command_cutoff()!=SEDS_OK) return FSTATE_OUT(pkt, SEDS_IO, 1U);
  /* Explicit recovery installs a persisted replay floor before clearing abort.
   * A stale or in-Abort write never becomes applicable on a retransmit. */
  if (pkt != NULL && board_recovery_command_is_stale(pkt)) return FSTATE_OUT(pkt, SEDS_PERMISSION_DENIED, 2U);

  (void)user;

  if (thread_comm_get_abort() != 0U)
  {
    /* The station sends ABORT and the Aborted FLIGHT_STATE together; when
     * the ABORT latched first, the matching value agrees with the latch.
     * Accept it (the flight-state cache records Aborted) without applying
     * it again. Every other value stays refused in Abort. */
    uint8_t aborted_value = 0U;
    if (pkt != NULL && pkt->payload != NULL && pkt->payload_len == 1U &&
        seds_pkt_get_u8(pkt, &aborted_value, 1U) == 1 &&
        flight_state_from_wire(aborted_value, NULL) == FLIGHT_STATE_NET_ABORTED)
      return FSTATE_OUT(pkt, SEDS_OK, 0U);
    return FSTATE_OUT(pkt, SEDS_PERMISSION_DENIED, 4U);
  }

  if (pkt == NULL || pkt->payload == NULL || pkt->payload_len == 0U)
  {
    g_flight_state_handler_error_count++;
    return FSTATE_OUT(pkt, SEDS_BAD_ARG, 5U);
  }

  uint8_t flight_state;
  int32_t got = seds_pkt_get_u8(pkt, &flight_state, 1U);
  if (got != 1)
  {
    g_flight_state_handler_error_count++;
    return (got < 0) ? (SedsResult)got : SEDS_BAD_ARG;
  }

  /* Contract set (a) only: a retired value (older firmware) maps to the
   * nearest network value; the cache callback counts and logs it once. */
  flight_state = flight_state_from_wire(flight_state, NULL);
  if (flight_state == FLIGHT_STATE_NET_INVALID)
  {
    g_flight_state_handler_error_count++;
    return SEDS_BAD_ARG;
  }

  g_flight_state_handler_count++;
  g_last_flight_state_packet = flight_state;

  const UINT applied = thread_comm_apply_network_flight_state(flight_state,board_stamp_of(pkt));
  if (applied != TX_SUCCESS)
  {
    g_flight_state_handler_error_count++;
    return applied == THREAD_COMM_STALE_TIMESTAMP ? FSTATE_OUT(pkt, SEDS_PERMISSION_DENIED, 6U)
                                                  : FSTATE_OUT(pkt, SEDS_HANDLER_ERROR, 7U);
  }
  return FSTATE_OUT(pkt, SEDS_OK, 0U);
}

SedsResult flight_state_cache_apply_network_update(const SedsPacketView *packet)
{
  return Flight_State_handler(packet, NULL);
}

SedsResult Heartbeat_handler(const SedsPacketView *pkt, void *user)
{
  (void)sim_probe_heartbeat_handler(pkt, user);
  (void)user;
  if (thread_comm_get_abort() != 0U)
  {
    return SEDS_OK;
  }

  if (pkt == NULL || pkt->ty != SEDS_DT_HEARTBEAT)
  {
    g_heartbeat_handler_error_count++;
    return SEDS_BAD_ARG;
  }

  /* Other board health must not refresh the ground-controller watchdog. */
  if (!ground_heartbeat_owner_matches(pkt->sender, pkt->sender_len))
    return SEDS_OK;

  g_heartbeat_handler_count++;
  if (thread_comm_note_groundstation_heartbeat(telemetry_now_ms()) != TX_SUCCESS)
  {
    g_heartbeat_handler_error_count++;
  }
  thread_comm_note_link_heartbeat(telemetry_now_ms(), board_stamp_of(pkt));

  return SEDS_OK;
}

/* Shared HEART_BEAT routing can converge on another physical branch. The
 * ground controller also addresses this board's unique endpoint; only an
 * actual HEARTBEAT uses the existing strict logical-GS watchdog handler. */
static SedsResult Board_Recovery_handler(const SedsPacketView *packet, void *user)
{
  (void)user;
  return board_recovery_acked_refusal(board_recovery_handle(g_router.r, packet, SEDS_EP_BOARD_RECOVERY,
      (uint32_t)(((uint64_t)tx_time_get() * 1000U) / TX_TIMER_TICKS_PER_SECOND)));
}

static SedsResult control_packet_handler(const SedsPacketView *packet, void *user)
{

  if(packet!=NULL&&packet->ty==SEDS_DT_AB_FILL_DRIVE_SETTINGS)
    return fill_settings_handle(g_router.r,packet);
  if (packet != NULL && packet->ty == SEDS_DT_HEARTBEAT)
    return Heartbeat_handler(packet, user);
  if (packet != NULL && packet->ty == SEDS_DT_LAUNCH_EXCHANGE) {
    launch_network_handle(packet);
    return SEDS_OK;
  }
  if (packet != NULL && packet->ty != SEDS_DT_ACTUATOR_COMMAND) return SEDS_OK;
  return Valve_Command_handler(packet, user);
}

/* A delivered reliable packet that is refused for good (stale, in Abort,
 * foreign, malformed) is counted and acknowledged, never applied. A handler
 * error withholds the SDK receipt, so the station would retransmit it for its
 * whole retry budget; transient failures still do exactly that. */
static SedsResult control_endpoint(const SedsPacketView *packet, void *user)
{
  return board_recovery_acked_refusal(control_packet_handler(packet, user));
}

static SedsResult flight_state_endpoint(const SedsPacketView *packet, void *user)
{
  return board_recovery_acked_refusal(Flight_State_handler(packet, user));
}


static SedsResult telemetry_apply_local_unix_time_locked(SedsRouter *router)
{
  int32_t year = 0;
  uint8_t month = 0;
  uint8_t day = 0;
  uint8_t hour = 0;
  uint8_t minute = 0;
  uint8_t second = 0;
  uint16_t millisecond = 0;

  if (!router || !telemetry_timesync_is_source() || !g_local_unix_valid)
  {
    return SEDS_OK;
  }

  if (!telemetry_unix_ms_to_utc(g_local_unix_ms, &year, &month, &day, &hour, &minute,
                                &second, &millisecond))
  {
    return SEDS_BAD_ARG;
  }

  return seds_router_set_local_network_datetime_millis(router, year, month, day, hour, minute,
                                                       second, millisecond);
}

#ifdef TELEMETRY_ENABLED
/* Safety traffic outranks SEDSnet network control (time sync); data stays
 * below. SEDSnet's urgent table, through CoreLib SAFETY (docs/corelib.md):
 * ABORT and FLIGHT_COMMAND, the two types this board declared before.
 * ACTUATOR_COMMAND and VALVE_COMMAND are not declared (docs/corelib.md). */
SEDS_CORE_SAFETY_TABLE(k_telemetry_safety, SEDS_DT_ABORT, SEDS_DT_FLIGHT_COMMAND);

/* Optional services that failed, sent in BOARD_HEALTH word 6 bits 16..23
 * (board_health.c), the bits PowerBoard26 uses: 0x10 = the safety types were
 * not declared urgent. */
#define TELEMETRY_SERVICE_SAFETY 0x10U
#define TELEMETRY_SERVICE_RETRY_MS 5000U
volatile uint32_t g_telemetry_service_faults;
volatile int32_t g_telemetry_service_last_error;
static uint32_t g_telemetry_safety_retry_ms;

/* Every type is checked before any is declared (an unknown type declares
 * none; a full urgent table keeps the ones declared before it). A refusal
 * never stops the board: the router, CAN, discovery, the outputs and
 * BOARD_HEALTH
 * keep running; it is printed ("failed services 0x10"), reported in
 * BOARD_HEALTH word 6 bit 20 and retried every TELEMETRY_SERVICE_RETRY_MS
 * from the time-sync poll. The type it stopped at is
 * seds_core_safety_failed_type(). */
static void telemetry_declare_safety_locked(void)
{
  const seds_core_status_t status = seds_core_declare_safety_types(&k_telemetry_safety);
  if (status == SEDS_CORE_OK)
  {
    g_telemetry_service_faults &= ~TELEMETRY_SERVICE_SAFETY;
    g_telemetry_safety_retry_ms = 0U;
    return;
  }
  g_telemetry_service_faults |= TELEMETRY_SERVICE_SAFETY;
  g_telemetry_service_last_error = (int32_t)status;
  printf("Error: failed services 0x%lx (%d)\r\n", (unsigned long)TELEMETRY_SERVICE_SAFETY, (int)status);
  g_telemetry_safety_retry_ms = (uint32_t)tx_raw_now_ms_locked() + TELEMETRY_SERVICE_RETRY_MS;
  if (g_telemetry_safety_retry_ms == 0U) g_telemetry_safety_retry_ms = 1U;
}

static void telemetry_retry_safety_locked(void)
{
  if ((g_telemetry_service_faults & TELEMETRY_SERVICE_SAFETY) == 0U) return;
  if ((int32_t)((uint32_t)tx_raw_now_ms_locked() - g_telemetry_safety_retry_ms) < 0) return;
  telemetry_declare_safety_locked();
}
#endif

static UNUSED_FUNCTION SedsResult telemetry_configure_timesync_locked(SedsRouter *router)
{
  SedsResult result;

  if (!router)
  {
    return SEDS_BAD_ARG;
  }

#ifdef TELEMETRY_ENABLED
  /* The safety types first, before time sync, as they always were. A
   * refusal does not fail the router (see telemetry_declare_safety_locked). */
  telemetry_declare_safety_locked();
#endif
  result = seds_router_configure_timesync(
      router, true, telemetry_timesync_role(), telemetry_timesync_priority(),
      (uint64_t)TELEMETRY_TIMESYNC_SOURCE_TIMEOUT_MS,
      (uint64_t)TELEMETRY_TIMESYNC_ANNOUNCE_INTERVAL_MS,
      (uint64_t)TELEMETRY_TIMESYNC_REQUEST_INTERVAL_MS);
  if (result != SEDS_OK)
  {
    return result;
  }

  return telemetry_apply_local_unix_time_locked(router);
}

uint64_t telemetry_now_ms(void) { return tx_raw_now_ms_locked(); }

static uint64_t telemetry_unix_ms_locked(void)
{
#ifndef TELEMETRY_ENABLED
  return g_local_unix_valid ? g_local_unix_ms : 0ULL;
#else
  uint64_t unix_ms = 0ULL;

  if (g_router.r && seds_router_get_network_time_ms(g_router.r, &unix_ms) == SEDS_OK)
  {
    return unix_ms;
  }

  if (telemetry_timesync_is_source() && g_local_unix_valid)
  {
    return g_local_unix_ms;
  }

  return 0ULL;
#endif
}

uint64_t telemetry_unix_ms(void)
{
#ifdef TELEMETRY_ENABLED
  if (!telemetry_router_enter()) return 0;
#endif
  uint64_t result = telemetry_unix_ms_locked();
#ifdef TELEMETRY_ENABLED
  if (!telemetry_router_leave()) return 0;
#endif
  return result;
}


uint64_t telemetry_unix_s(void) { return telemetry_unix_ms() / 1000ULL; }

uint8_t telemetry_unix_is_valid(void) { return telemetry_unix_ms() != 0ULL ? 1U : 0U; }

static void telemetry_set_unix_time_ms_locked(uint64_t unix_ms)
{
  g_local_unix_ms = unix_ms;
  g_local_unix_valid = (unix_ms != 0ULL) ? 1U : 0U;

#ifdef TELEMETRY_ENABLED
  if (g_router.r != NULL)
  {
    (void)telemetry_apply_local_unix_time_locked(g_router.r);
  }
#endif
}

/* Telemetry thread: push one status for a fresh Abort latch, retried on the
 * next pass only if the router refused it. */
void telemetry_push_abort_status(void)
{
#ifdef TELEMETRY_ENABLED
  if (!board_abort_latch_push_pending() || !telemetry_router_enter()) return;
  const SedsResult result = g_router.r == NULL ? SEDS_ERR :
      board_recovery_push_abort_status(g_router.r,
          (uint32_t)(((uint64_t)tx_time_get() * 1000U) / TX_TIMER_TICKS_PER_SECOND));
  (void)telemetry_router_leave();
  if (result == SEDS_OK) board_abort_latch_push_sent();
#endif
}

void telemetry_set_unix_time_ms(uint64_t unix_ms)
{
#ifdef TELEMETRY_ENABLED
  if (!telemetry_router_enter()) return;
#endif
  telemetry_set_unix_time_ms_locked(unix_ms);
#ifdef TELEMETRY_ENABLED
  (void)telemetry_router_leave();
#endif
}


/* Router microseconds: board_now_us() in node_now_since_ms's epoch. */
static uint64_t node_now_since_us(void) {
  return board_now_us() - g_router.start_time * 1000ULL;
}

/* A board_now_us() stamp on the router clock (us). */
static uint64_t telemetry_router_us(uint64_t board_us) {
  return board_us - g_router.start_time * 1000ULL;
}

static UNUSED_FUNCTION uint64_t node_now_since_ms(void *user)
{
  (void)user;
  const RouterState s = g_router;
  const uint64_t now = tx_raw_now_ms_locked();
  /* Construction and initial maintenance also need an advancing clock. */
  return now - s.start_time;
}

static SedsResult tx_send_with_priority(const uint8_t *bytes, size_t len,
                                        uint8_t priority, void *user)
{
  (void)user;

  if (!bytes || len == 0U)
  {
    return SEDS_BAD_ARG;
  }
  HAL_GPIO_TogglePin(GREEN_LED_GPIO_Port, GREEN_LED_Pin);
  const uint32_t can_id =
      board_can_arbitration_id(bytes, len, priority,
          sim_probe_packed_data_type(bytes, len), (uint32_t)SEDS_DT_HEARTBEAT, 0x005U);
  if (priority == 254U) can_tx_queue_watch_next();
  const HAL_StatusTypeDef status = can_bus_send_large(bytes, len, can_id);
  /* A send refused before the queue (recovery) must not leave the watch
   * armed for the next unrelated packet. */
  if (priority == 254U) can_tx_queue_watch_disarm();
  if (status == HAL_OK)
  {
    sim_probe_observe_can_tx(bytes, len);
    return SEDS_OK;
  }
  return SEDS_IO;
}

SedsResult tx_send(const uint8_t *bytes, size_t len, void *user) {
  return tx_send_with_priority(bytes, len, 0U, user);
}


static UNUSED_FUNCTION void telemetry_can_rx(const uint8_t *data, size_t len, void *user)
{
  (void)user;
  sim_probe_observe_packed(data, len);
  rx_asynchronous(data, len);
}

static void rx_asynchronous_locked(const uint8_t *bytes, size_t len)
{
#ifndef TELEMETRY_ENABLED
  (void)bytes;
  (void)len;
  return;
#else
  SedsResult result = SEDS_OK;

  if (!bytes || len == 0U)
  {
    return;
  }

  if (!g_router.r && init_telemetry_router() != SEDS_OK)
  {
    return;
  }

  if (g_can_side_id >= 0)
  {
    result = (can_bus_current_rx_us() != 0U
        ? seds_router_receive_packed_from_side_at(g_router.r, (uint32_t)g_can_side_id, bytes, len,
                                                  telemetry_router_us(can_bus_current_rx_us()))
        : seds_router_receive_packed_from_side(g_router.r, (uint32_t)g_can_side_id, bytes, len));
  }
  else
  {
    result = seds_router_receive_packed(g_router.r, bytes, len);
  }

  g_telemetry_rx_packets++;
  if (result != SEDS_OK)
  {
    g_telemetry_rx_errors++;
    g_telemetry_rx_last_error = result;
#ifdef SEDS_FIRMWARE_SIM_TEST
    if (result == SEDS_IO) ++g_sim_rx_err_io;
    else if (result == SEDS_DESERIALIZE) ++g_sim_rx_err_deserialize;
    else ++g_sim_rx_err_other;
#endif
  }
  else
  {
    /* A successfully decoded packet from the CAN side proves that another
     * network participant is reachable.  Do not serialize the entire
     * topology in this periodic path merely to detect that fact: the JSON
     * export requires a topology-sized transient allocation and can exhaust
     * the embedded allocator as the discovered bay grows. */
    g_telemetry_discovery_seen = 1U;
  }
#endif
}

void rx_asynchronous(const uint8_t *bytes, size_t len)
{
#ifdef TELEMETRY_ENABLED
  if (!telemetry_router_enter()) return;
#endif
  rx_asynchronous_locked(bytes, len);
#ifdef TELEMETRY_ENABLED
  (void)telemetry_router_leave();
#endif
}


static UNUSED_FUNCTION void rx_synchronous_locked(const uint8_t *bytes, size_t len)
{
#ifndef TELEMETRY_ENABLED
  (void)bytes;
  (void)len;
  return;
#else
  if (!bytes || len == 0U)
  {
    return;
  }

  if (!g_router.r && init_telemetry_router() != SEDS_OK)
  {
    return;
  }

  if (g_can_side_id >= 0)
  {
    (void)(can_bus_current_rx_us() != 0U
        ? seds_router_receive_packed_from_side_at(g_router.r, (uint32_t)g_can_side_id, bytes, len,
                                                  telemetry_router_us(can_bus_current_rx_us()))
        : seds_router_receive_packed_from_side(g_router.r, (uint32_t)g_can_side_id, bytes, len));
  }
  else
  {
    (void)seds_router_receive_packed(g_router.r, bytes, len);
  }
#endif
}

static UNUSED_FUNCTION void rx_synchronous(const uint8_t *bytes, size_t len)
{
#ifdef TELEMETRY_ENABLED
  if (!telemetry_router_enter()) return;
#endif
  rx_synchronous_locked(bytes, len);
#ifdef TELEMETRY_ENABLED
  (void)telemetry_router_leave();
#endif
}


static void telemetry_raise_mark_epoch_locked(SedsRouter *router, uint64_t mark)
{
  if (mark != 0U && mark != UINT64_MAX && board_stamp_epoch(mark) != 0U)
    (void)seds_router_raise_time_epoch(router, board_stamp_epoch(mark), NULL);
}

static void telemetry_update_network_health(SedsRouter *router)
{
  uint64_t network_time_ms = 0ULL;
  const ULONG now_ticks = tx_time_get();
  const bool timed = seds_router_get_network_time_ms(router, &network_time_ms) == SEDS_OK;
  if (timed) g_telemetry_timesync_valid = 1U;
  /* Boot: the network epoch must not fall below the epoch of a persisted
   * ordering mark (replay floor, fill cutoff), even after a whole-stack power
   * cycle. Raising never changes the clock and repeats are no-ops; it is
   * done only while this router has no network time (also covering the
   * main task restoring the fill cutoff after the router was created). */
  if (!timed)
  {
    uint64_t floor = 0U;
    if (board_recovery_floor_cached_cutoff(&floor)) telemetry_raise_mark_epoch_locked(router, floor);
    if (fill_settings_ready()) telemetry_raise_mark_epoch_locked(router, fill_settings_cutoff());
  }
  /* Keep an observed sample only; safety never enters the SDK or extrapolates. */
  telemetry_event_clock_observe(network_time_ms, (uint32_t)now_ticks);
  if (g_telemetry_discovery_seen != 0U &&
      g_telemetry_timesync_valid != 0U)
  {
    g_telemetry_network_ready = 1U;
  }
}

static SedsResult telemetry_poll_timesync_locked(void)
{
#ifndef TELEMETRY_ENABLED
  return SEDS_OK;
#else
  if (init_telemetry_router() != SEDS_OK)
  {
    return SEDS_ERR;
  }

  {
    const uint8_t *can_sent;
    size_t can_sent_len;
    uint64_t can_sent_us;
    if (g_can_side_id >= 0 && can_tx_queue_take_watched_sent(&can_sent, &can_sent_len, &can_sent_us)) {
      (void)seds_router_note_frame_sent(g_router.r, (uint32_t)g_can_side_id, can_sent, can_sent_len,
                                        telemetry_router_us(can_sent_us));
    }
  }
  telemetry_retry_safety_locked();
  const SedsResult result = seds_router_poll_timesync(g_router.r, NULL);
  if (result != SEDS_OK)
  {
    g_telemetry_timesync_poll_errors++;
  }
  telemetry_update_network_health(g_router.r);
  return result;
#endif
}

static void telemetry_service_link_hold(void);
SedsResult telemetry_poll_timesync(void)
{
  telemetry_service_link_hold();
#ifdef TELEMETRY_ENABLED
  if (!telemetry_router_enter()) return SEDS_BAD_ARG;
#endif
  SedsResult result = telemetry_poll_timesync_locked();
#ifdef TELEMETRY_ENABLED
  if (!telemetry_router_leave() && result == SEDS_OK) return SEDS_ERR;
#endif
  return result;
}


static SedsResult telemetry_announce_discovery_locked(void)
{
#ifndef TELEMETRY_ENABLED
  return SEDS_OK;
#else
  if (init_telemetry_router() != SEDS_OK)
  {
    return SEDS_ERR;
  }

  return seds_router_announce_discovery(g_router.r);
#endif
}

SedsResult telemetry_announce_discovery(void)
{
#ifdef TELEMETRY_ENABLED
  if (!telemetry_router_enter()) return SEDS_BAD_ARG;
#endif
  SedsResult result = telemetry_announce_discovery_locked();
#ifdef TELEMETRY_ENABLED
  if (!telemetry_router_leave() && result == SEDS_OK) return SEDS_ERR;
#endif
  return result;
}


#ifdef TELEMETRY_ENABLED
/* status-stall-service-begin */
static void telemetry_status_stall_service(SedsRouter *router, uint32_t now_ms)
{
  if (g_umbilical_status_last_result == SEDS_OK ||
      (uint32_t)(now_ms - g_umbilical_status_ok_ms) < TELEMETRY_STATUS_STALL_MS) return;
  g_umbilical_status_ok_ms = now_ms;
  ++g_network_self_recovery_count;
  (void)seds_router_clear_tx_queue(router);
  can_bus_request_restart();
  g_discovery_schema_announced = 0U;
  g_discovery_schema_retry_ms = 0ULL;
}
/* status-stall-service-end */
#endif

static SedsResult telemetry_poll_discovery_locked(void)
{
#ifdef TELEMETRY_ENABLED
  if (g_router.r) {
    board_health_poll(g_router.r);
    igniter_sense_poll(g_router.r);
  }
#endif

#ifndef TELEMETRY_ENABLED
  return SEDS_OK;
#else
  if (init_telemetry_router() != SEDS_OK)
  {
    return SEDS_ERR;
  }

  bool did_queue = false;
  const uint64_t now = tx_raw_now_ms_locked();
  telemetry_status_stall_service(g_router.r, (uint32_t)now);
  /* Cadence polling advertises routes, not schema. Publish the complete local
   * catalog once after startup so existing relays learn newly added types.
   * Leave queue processing running between bounded retries on queue pressure. */
  if (now >= g_discovery_schema_retry_ms) {
    if (!g_discovery_schema_announced) {
      g_discovery_schema_retry_ms = now + 1000ULL;
      if (seds_router_announce_discovery(g_router.r) == SEDS_OK) {
        g_discovery_schema_announced = 1U;
      }
    }
  }
  (void)flight_state_cache_poll(g_router.r);
  const SedsResult result = seds_router_poll_discovery(g_router.r, &did_queue);
  if (result == SEDS_OK) {
    sim_probe_emit_heartbeat(g_router.r, telemetry_now_ms());
  }
  telemetry_update_network_health(g_router.r);
  return result;
#endif
}

SedsResult telemetry_poll_discovery(void)
{
#ifdef TELEMETRY_ENABLED
  if (!telemetry_router_enter()) return SEDS_BAD_ARG;
#endif
  SedsResult result = telemetry_poll_discovery_locked();
#ifdef TELEMETRY_ENABLED
  if (!telemetry_router_leave() && result == SEDS_OK) return SEDS_ERR;
#endif
  return result;
}


#ifdef TELEMETRY_ENABLED
static SedsResult telemetry_log_umbilical_status(const uint8_t payload[2])
{
  if (!telemetry_router_enter()) return SEDS_BAD_ARG;
  SedsResult result = SEDS_ERR;
  if (g_router.r || init_telemetry_router() == SEDS_OK)
  {
    /* Stamped by the router's own network clock and epoch. */
    result = seds_router_log_bytes_ex(g_router.r, SEDS_DT_UMBILICAL_STATUS, payload, 2U,
                                      NULL, false);
  }
  if (!telemetry_router_leave() && result == SEDS_OK) result = SEDS_ERR;
  return result;
}
#endif

/* Planned link outage hold (link_outage_hold.h): its limit and its end at rest
 * are judged here on the network owner's pass; its answer or end goes out once
 * as UMBILICAL_STATUS [LINK_HOLD_REPORT_ID, code], again only if refused. */
static void telemetry_service_link_hold(void)
{
  (void)thread_comm_outage_hold(telemetry_now_ms());
#ifdef TELEMETRY_ENABLED
  const uint8_t report = thread_comm_outage_hold_report();
  const uint8_t payload[2] = {LINK_HOLD_REPORT_ID, (uint8_t)(report & 0x7FU)};
  if (report && telemetry_log_umbilical_status(payload) == SEDS_OK)
    thread_comm_outage_hold_report_sent(report);
#endif
}

SedsResult telemetry_publish_umbilical_status(uint8_t cmd_id, uint8_t on)
{
  const uint8_t payload[2] = {cmd_id, (uint8_t)((on != 0U) ? 1U : 0U)};

#ifndef TELEMETRY_ENABLED
  (void)payload;
  return SEDS_OK;
#else
  g_umbilical_status_attempts++;
  g_umbilical_status_last_payload = ((uint32_t)payload[0] << 8) | payload[1];
  /* Application state is independent of the transport ACK. Submit it now,
   * after the output action, rather than waiting behind periodic telemetry.
   * SEDSNet still owns routing, ordering and protocol acknowledgements. */
  const SedsResult result = telemetry_log_umbilical_status(payload);
  g_umbilical_status_last_result = (int32_t)result;
  if (result != SEDS_OK) g_umbilical_status_enqueue_failures++;
  else g_umbilical_status_ok_ms = (uint32_t)tx_raw_now_ms_locked();
  return result;
#endif
}

#ifdef TELEMETRY_USE_TLSF
static __attribute__((unused)) bool telemetry_memory_admission_probe(
    size_t additional, size_t largest, uint32_t work)
{
  if (work == SEDS_MEMORY_WORK_SMALL_PROTECTED)
    return telemetry_tlsf_admit_small_protected(additional, largest);
  return telemetry_tlsf_admit(additional, largest);
}
#endif

static SedsResult init_telemetry_router_locked(void)
{
#ifndef TELEMETRY_ENABLED
  return SEDS_OK;
#else
  SedsRouter *r = NULL;
  SedsResult result = SEDS_OK;

  if (g_router.created && g_router.r)
  {
    g_telemetry_init_error_code = TELEMETRY_INIT_OK;
    return SEDS_OK;
  }

  if (!g_can_rx_subscribed)
  {
    if (can_bus_subscribe_rx(telemetry_can_rx, NULL) == HAL_OK)
    {
      g_can_rx_subscribed = 1U;
    }
    else
    {
      g_telemetry_init_error_code = TELEMETRY_INIT_SUBSCRIBE_RX_FAILED;
    }
  }
  static const SedsLocalEndpointDesc locals[] = {
      {
          .endpoint = SEDS_EP_BOARD_RECOVERY,
          .packet_handler = Board_Recovery_handler,
          .packed_handler = NULL,
          .user = NULL,
      },
      {
          .endpoint = SEDS_EP_ACTUATOR_BOARD,
          .packet_handler = control_endpoint,
          .packed_handler = NULL,
          .user = NULL,
      },
      {
          .endpoint = SEDS_EP_ABORT,
          .packet_handler = Abort_handler,
          .packed_handler = NULL,
          .user = NULL,
      },
      {
          .endpoint = SEDS_EP_FLIGHT_STATE,
          .packet_handler = flight_state_endpoint,
          .packed_handler = NULL,
          .user = NULL,
      },
      {
          .endpoint = SEDS_EP_HEART_BEAT,
          .packet_handler = Heartbeat_handler,
          .packed_handler = NULL,
          .user = NULL,
      }};

#ifdef TELEMETRY_USE_TLSF
  seds_set_memory_admission_probe_v2(telemetry_memory_admission_probe);
#endif
  result = board_packet_store_init();
  if (result != SEDS_OK) return result;

  /* CoreLib's read-modify-write of the runtime tuning (docs/corelib.md):
   * payload_compress_threshold = SIZE_MAX and batch_max_delay_ms = 0 (SEDSnet
   * 11 delta batching off: frames never wait for a batch).
   * Never try zstd payload compression on transmit. ZSTD_compress keeps a
   * 3.8 KiB context on the calling stack and then mallocs a workspace of at
   * least 18.9 KiB from the newlib heap, which here has 8,328 B free, so
   * every attempt failed after spending ~4.5 KiB of the router thread's stack
   * and the payload went out uncompressed anyway. */
  if (seds_core_tuning_no_batch(true) != SEDS_CORE_OK) return SEDS_ERR;

  /* Keep one clock origin through construction and initial queue service. */
  g_router.start_time = tx_raw_now_ms_locked();
  r = seds_router_new(node_now_since_ms, NULL, locals,
                      sizeof(locals) / sizeof(locals[0]));
  seds_set_clock_us(node_now_since_us);
  if (!r)
  {
    g_telemetry_init_error_code = TELEMETRY_INIT_ROUTER_NEW_FAILED;
    g_router.r = NULL;
    g_router.created = 0U;
    g_can_side_id = -1;
    return SEDS_ERR;
  }

  if (seds_router_set_preferred_discovery_master(r, "GS", 2U) != SEDS_OK)
  {
    seds_router_free(r);
    return SEDS_ERR;
  }

  /* FDCAN already retries link-level transmission and this is a shared
   * broadcast medium.  Hop-level reliable framing on the whole CAN side can
   * create ACK/retry storms during simultaneous startup; discovery and time
   * sync are periodic, while OTA has its own chunk/update acknowledgements. */
  g_can_side_id = seds_router_add_side_packed_profile_with_priority(
      r, "can", 3U, tx_send_with_priority, NULL, false,
      SEDS_SIDE_TRANSPORT_PROFILE_IPV6_LIKE, BOARD_CAN_MAX_FRAME_BYTES, 0U,
      BOARD_SIDE_TRANSPORT_TEMPLATES);
  if (g_can_side_id < 0)
  {
    g_telemetry_init_error_code = TELEMETRY_INIT_ADD_CAN_SIDE_FAILED;
    g_can_side_id = -1;
  }
  if (g_can_side_id >= 0) {
    /* SEDSnet 9 path scheduling: the CAN link's rate and one-way latency
     * (sedsnet_link_estimate.h); measurement refines both. */
    (void)seds_router_set_side_link_estimate(
        r, g_can_side_id, SEDSNET_LINK_CAN_FD_RATE_BPS(BOARD_CAN_NOMINAL_BIT_RATE),
        SEDSNET_LINK_CAN_LATENCY_US);
  }

  result = telemetry_configure_timesync_locked(r);
  if (result != SEDS_OK)
  {
    g_telemetry_init_error_code = TELEMETRY_INIT_CONFIGURE_TIMESYNC_FAILED;
    seds_router_free(r);
    g_router.r = NULL;
    g_router.created = 0U;
    g_can_side_id = -1;
    return result;
  }

  result = ota_stream_init(r);
  if (result != SEDS_OK)
  {
    g_telemetry_init_error_code = TELEMETRY_INIT_OTA_FAILED;
    seds_router_free(r);
    g_router.r = NULL;
    g_router.created = 0U;
    g_can_side_id = -1;
    return result;
  }

  /* Discovery begins from the normal poll loop after every node has had a
   * chance to initialize its CAN controller. */

  g_telemetry_init_error_code = TELEMETRY_INIT_OK;
  g_discovery_schema_announced = 0U;
  g_discovery_schema_retry_ms = 0ULL;
  result = flight_state_cache_init(r);
  if (result != SEDS_OK) {
    g_telemetry_init_error_code = TELEMETRY_INIT_CACHE_FAILED;
    seds_router_free(r);
    return result;
  }
  /* Publish only a complete router. RX and lazy producers share its mutex. */
  board_recovery_transport_set_router(r);
  g_router.r = r;
  g_router.created = 1U;
  return SEDS_OK;
#endif
}
SedsResult init_telemetry_router(void)
{
#ifdef TELEMETRY_ENABLED
  if (!telemetry_router_enter()) return SEDS_BAD_ARG;
#endif
  SedsResult result;
#ifdef TELEMETRY_ENABLED
  const uint32_t now_ms = (uint32_t)tx_raw_now_ms_locked();
  if (g_router.created && g_router.r) {
    result = SEDS_OK;
  } else if (g_router_retry_after_ms != 0U &&
             (int32_t)(now_ms - g_router_retry_after_ms) < 0) {
    result = SEDS_IO;
  } else {
    result = init_telemetry_router_locked();
    if (result == SEDS_OK) {
      g_router_retry_after_ms = 0U;
    } else {
      g_router_retry_after_ms = now_ms + TELEMETRY_ROUTER_RETRY_MS;
      if (g_router_retry_after_ms == 0U) g_router_retry_after_ms = 1U;
    }
  }
  if (!telemetry_router_leave() && result == SEDS_OK) return SEDS_ERR;
#else
  result = init_telemetry_router_locked();
#endif
  return result;
}


static inline SedsElemKind guess_kind_from_elem_size(size_t elem_size)
{
  if (elem_size == 4U || elem_size == 8U)
  {
    return SEDS_EK_FLOAT;
  }
  return SEDS_EK_UNSIGNED;
}

static SedsResult log_telemetry_synchronous_locked(SedsDataType data_type, const void *data,
                                     size_t element_count, size_t element_size)
{
#ifdef TELEMETRY_ENABLED
  if (!data || element_count == 0U || element_size == 0U)
  {
    return SEDS_BAD_ARG;
  }

  if (!g_router.r && init_telemetry_router() != SEDS_OK)
  {
    return SEDS_ERR;
  }

  return seds_router_log_typed(g_router.r, data_type, data, element_count, element_size,
                               guess_kind_from_elem_size(element_size));
#else
  (void)data_type;
  print_data_no_telem((void *)data, element_count * element_size);
  return SEDS_OK;
#endif
}

SedsResult log_telemetry_synchronous(SedsDataType data_type, const void *data,
                                     size_t element_count, size_t element_size)
{
#ifdef TELEMETRY_ENABLED
  if (!telemetry_router_enter()) return SEDS_BAD_ARG;
#endif
  SedsResult result = log_telemetry_synchronous_locked(data_type, data, element_count, element_size);
#ifdef TELEMETRY_ENABLED
  if (!telemetry_router_leave() && result == SEDS_OK) return SEDS_ERR;
#endif
  return result;
}


static SedsResult log_telemetry_asynchronous_locked(SedsDataType data_type, const void *data,
                                      size_t element_count, size_t element_size)
{
#ifdef TELEMETRY_ENABLED
  if (!data || element_count == 0U || element_size == 0U)
  {
    return SEDS_BAD_ARG;
  }

  if (!g_router.r && init_telemetry_router() != SEDS_OK)
  {
    return SEDS_ERR;
  }

  return seds_router_log_queue_typed(g_router.r, data_type, data, element_count, element_size,
                                     guess_kind_from_elem_size(element_size));
#else
  (void)data_type;
  print_data_no_telem((void *)data, element_count * element_size);
  return SEDS_OK;
#endif
}

SedsResult log_telemetry_asynchronous(SedsDataType data_type, const void *data,
                                      size_t element_count, size_t element_size)
{
#ifdef TELEMETRY_ENABLED
  if (!telemetry_router_enter()) return SEDS_BAD_ARG;
#endif
  SedsResult result = log_telemetry_asynchronous_locked(data_type, data, element_count, element_size);
#ifdef TELEMETRY_ENABLED
  if (!telemetry_router_leave() && result == SEDS_OK) return SEDS_ERR;
#endif
  return result;
}


static SedsResult log_telemetry_string_asynchronous_locked(SedsDataType data_type, const char *str, const uint64_t *original_utc)
{
#ifdef TELEMETRY_ENABLED
  if (!str)
  {
    return SEDS_BAD_ARG;
  }

  if (!g_router.r && init_telemetry_router() != SEDS_OK)
  {
    return SEDS_ERR;
  }

  return seds_router_log_string_ex(g_router.r, data_type, str, strlen(str), original_utc, 1);
#else
  (void)data_type;
  (void)str;
  (void)original_utc;
  return SEDS_OK;
#endif
}

static SedsResult telemetry_log_string_original(SedsDataType data_type, const char *str, const uint64_t *original_utc)
{
#ifdef TELEMETRY_ENABLED
  if (!telemetry_router_enter()) return SEDS_BAD_ARG;
#endif
  SedsResult result = log_telemetry_string_asynchronous_locked(data_type, str, original_utc);
#ifdef TELEMETRY_ENABLED
  if (!telemetry_router_leave() && result == SEDS_OK) return SEDS_ERR;
#endif
  return result;
}


SedsResult log_telemetry_string_asynchronous(SedsDataType type, const char *text)
{
  return telemetry_log_string_original(type, text, NULL);
}
SedsResult log_telemetry_string_asynchronous_at(SedsDataType type, const char *text,
                                               uint64_t original_utc)
{
  /* A pointer to zero is intentional unknown origin, never SDK "now". */
  return telemetry_log_string_original(type, text, &original_utc);
}

static SedsResult dispatch_tx_queue_locked(void)
{
#ifndef TELEMETRY_ENABLED
  return SEDS_OK;
#else
  if (!g_router.r && init_telemetry_router() != SEDS_OK)
  {
    return SEDS_ERR;
  }

  return seds_router_process_tx_queue(g_router.r);
#endif
}

SedsResult dispatch_tx_queue(void)
{
#ifdef TELEMETRY_ENABLED
  if (!telemetry_router_enter()) return SEDS_BAD_ARG;
#endif
  SedsResult result = dispatch_tx_queue_locked();
#ifdef TELEMETRY_ENABLED
  if (!telemetry_router_leave() && result == SEDS_OK) return SEDS_ERR;
#endif
  return result;
}


static SedsResult process_rx_queue_locked(void)
{
#ifndef TELEMETRY_ENABLED
  return SEDS_OK;
#else
  if (!g_router.r && init_telemetry_router() != SEDS_OK)
  {
    return SEDS_ERR;
  }

  return seds_router_process_rx_queue(g_router.r);
#endif
}

SedsResult process_rx_queue(void)
{
#ifdef TELEMETRY_ENABLED
  if (!telemetry_router_enter()) return SEDS_BAD_ARG;
#endif
  SedsResult result = process_rx_queue_locked();
#ifdef TELEMETRY_ENABLED
  if (!telemetry_router_leave() && result == SEDS_OK) return SEDS_ERR;
#endif
  return result;
}


static SedsResult dispatch_tx_queue_timeout_locked(uint32_t timeout_ms)
{
#ifndef TELEMETRY_ENABLED
  (void)timeout_ms;
  return SEDS_OK;
#else
  if (!g_router.r && init_telemetry_router() != SEDS_OK)
  {
    return SEDS_ERR;
  }

  return seds_router_process_tx_queue_with_timeout(g_router.r, timeout_ms);
#endif
}

SedsResult dispatch_tx_queue_timeout(uint32_t timeout_ms)
{
#ifdef TELEMETRY_ENABLED
  if (!telemetry_router_enter()) return SEDS_BAD_ARG;
#endif
  SedsResult result = dispatch_tx_queue_timeout_locked(timeout_ms);
#ifdef TELEMETRY_ENABLED
  if (!telemetry_router_leave() && result == SEDS_OK) return SEDS_ERR;
#endif
  return result;
}


static SedsResult process_rx_queue_timeout_locked(uint32_t timeout_ms)
{
#ifndef TELEMETRY_ENABLED
  (void)timeout_ms;
  return SEDS_OK;
#else
  if (!g_router.r && init_telemetry_router() != SEDS_OK)
  {
    return SEDS_ERR;
  }

  return seds_router_process_rx_queue_with_timeout(g_router.r, timeout_ms);
#endif
}

SedsResult process_rx_queue_timeout(uint32_t timeout_ms)
{
#ifdef TELEMETRY_ENABLED
  if (!telemetry_router_enter()) return SEDS_BAD_ARG;
#endif
  SedsResult result = process_rx_queue_timeout_locked(timeout_ms);
#ifdef TELEMETRY_ENABLED
  if (!telemetry_router_leave() && result == SEDS_OK) return SEDS_ERR;
#endif
  return result;
}


static SedsResult process_all_queues_timeout_locked(uint32_t timeout_ms)
{
#ifndef TELEMETRY_ENABLED
  (void)timeout_ms;
  return SEDS_OK;
#else
  if (!g_router.r && init_telemetry_router() != SEDS_OK)
  {
    return SEDS_ERR;
  }

  const SedsResult result = seds_router_process_all_queues_with_timeout(g_router.r, timeout_ms);
  g_telemetry_queue_service_last_result = (int32_t)result;
  if (result != SEDS_OK) g_telemetry_queue_service_errors++;
  return result;
#endif
}

SedsResult process_all_queues_timeout(uint32_t timeout_ms)
{
#ifdef TELEMETRY_ENABLED
  if (!telemetry_router_enter()) return SEDS_BAD_ARG;
#endif
  SedsResult result = process_all_queues_timeout_locked(timeout_ms);
#ifdef TELEMETRY_ENABLED
  if (!telemetry_router_leave() && result == SEDS_OK) return SEDS_ERR;
#endif
  return result;
}


/* The error log is CoreLib LOG (docs/corelib.md), bound to this board's
 * router, mutex, stdout and SEDS_DT_TELEMETRY_ERROR by board_corelib_port.h.
 * These are the board's names for it. */
SedsResult log_error_asynchronous(const char *fmt, ...)
{
#ifndef TELEMETRY_ENABLED
  (void)fmt;
  return SEDS_OK;
#else
  va_list args;
  SedsResult result;

  va_start(args, fmt);
  result = seds_core_log_error_v(true, fmt, args);
  va_end(args);
  return result;
#endif
}

SedsResult log_error_synchronous(const char *fmt, ...)
{
#ifndef TELEMETRY_ENABLED
  (void)fmt;
  return SEDS_OK;
#else
  va_list args;
  SedsResult result;

  va_start(args, fmt);
  result = seds_core_log_error_v(false, fmt, args);
  va_end(args);
  return result;
#endif
}

SedsResult log_error_asyncronous(const char *fmt, ...)
{
#ifndef TELEMETRY_ENABLED
  (void)fmt;
  return SEDS_OK;
#else
  va_list args;
  SedsResult result;

  va_start(args, fmt);
  result = seds_core_log_error_v(true, fmt, args);
  va_end(args);
  return result;
#endif
}

SedsResult log_error_syncronous(const char *fmt, ...)
{
#ifndef TELEMETRY_ENABLED
  (void)fmt;
  return SEDS_OK;
#else
  va_list args;
  SedsResult result;

  va_start(args, fmt);
  result = seds_core_log_error_v(false, fmt, args);
  va_end(args);
  return result;
#endif
}

SedsResult print_telemetry_error(const int32_t error_code)
{
#ifndef TELEMETRY_ENABLED
  (void)error_code;
  return SEDS_OK;
#else
  /* "Error: <SEDSnet's text>\r\n" on stdout. */
  return seds_core_print_error(error_code);
#endif
}

void die(const char *fmt, ...)
{
  char buf[128];
  va_list args;

  va_start(args, fmt);
  vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);

  while (1)
  {
    printf("FATAL: %s\r\n", buf);
    HAL_Delay(1000);
  }
}
