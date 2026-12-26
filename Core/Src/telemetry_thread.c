#include "board_watchdog.h"
// telemetry_thread.c
#include "AB-Threads.h"
#include "tx_api.h"
#include "telemetry.h"
#include "safety_diagnostics.h"
#include "can_bus.h"
#include "thread_comm.h"
#include "launch_network.h"
#include "main.h"
#include "ota_stream.h"
#include "board_boot_info.h"
#include "flight_state_cache.h"
TX_THREAD telemetry_thread;
#define TELEMETRY_THREAD_STACK_SIZE (16U * 1024U)
#define TELEMETRY_QUEUE_SERVICE_BUDGET_MS 1U

volatile uint32_t g_telemetry_stack_remaining = TELEMETRY_THREAD_STACK_SIZE;

static void sample_telemetry_stack(void)
{
    const volatile uint32_t *const start =
        (const volatile uint32_t *)telemetry_thread.tx_thread_stack_start;
    const volatile uint32_t *const end =
        (const volatile uint32_t *)telemetry_thread.tx_thread_stack_end;
    static const volatile uint32_t *high_water;
    if (start == NULL || end == NULL || start >= end) return;
    if (high_water == NULL || high_water < start || high_water > end) {
        high_water = start;
        while (high_water < end && *high_water == 0xEFEFEFEFUL) ++high_water;
    } else {
        while (high_water > start && high_water[-1] != 0xEFEFEFEFUL) --high_water;
    }
    const uint32_t remaining = (uint32_t)((uintptr_t)high_water -
        (uintptr_t)telemetry_thread.tx_thread_stack_start);
    if (remaining < g_telemetry_stack_remaining)
        g_telemetry_stack_remaining = remaining;
}

extern FDCAN_HandleTypeDef hfdcan2;

#ifdef TELEMETRY_TESTING
static void telemetry_disabled_command_cycle(void)
{
    static const thread_comm_msg_t on_commands[] = {
        // CMD_NITROGEN_OPEN,
        {.cmd = CMD_NITROGEN_OPEN, .timestamp_ms = 0ULL},
        {.cmd = CMD_NITROUS_OPEN, .timestamp_ms = 0ULL},
        
    };
    static const thread_comm_msg_t off_commands[] = {
        {.cmd = CMD_NITROGEN_CLOSE, .timestamp_ms = 0ULL},
        {.cmd = CMD_NITROUS_CLOSE, .timestamp_ms = 0ULL},
    };

    for (UINT i = 0; i < (UINT)(sizeof(on_commands) / sizeof(on_commands[0])); ++i)
    {
        (void)thread_comm_send(on_commands[i], TX_WAIT_FOREVER);
        tx_thread_sleep(1000);
    }
        tx_thread_sleep(1000);

    for (UINT i = 0; i < (UINT)(sizeof(off_commands) / sizeof(off_commands[0])); ++i)
    {
        (void)thread_comm_send(off_commands[i], TX_WAIT_FOREVER);
        tx_thread_sleep(1000);
    }
}
#endif

/* The automatic ABORT text below is at most its longest exact reason. */
_Static_assert(sizeof("SEDS_AUTO_ABORT_V1:") + sizeof("initial heartbeat missing") - 2U <= TELEMETRY_ABORT_TEXT_MAX,
               "every automatic ABORT text fits the station's ABORT cap");

/* Network-thread reporting keeps allocation and transport out of safety checks.
 * Retry only the current owner cause once per second; received Abort never echoes.
 * A lease spans SDK retain with no state lock and is drained before recovery. */
extern volatile uint8_t g_safety_adc_warning_pending;
/* Rate-limited operator warning for a failed safety-ADC start (never an Abort). */
static void telemetry_report_adc_warning(void)
{
    static ULONG last_sent;
    static uint8_t sent_once;
    const ULONG now = tx_time_get();
    if (!g_safety_adc_warning_pending ||
        (sent_once && (ULONG)(now - last_sent) < 10U * TX_TIMER_TICKS_PER_SECOND)) return;
    if (log_telemetry_string_asynchronous(SEDS_DT_WARNING,
            "Actuator Board safety ADC failed to start; continuity sensing unavailable, retrying") == SEDS_OK) {
        g_safety_adc_warning_pending = 0U;
        last_sent = now;
        sent_once = 1U;
    }
}

/* The bootloader's thermal report (board_boot_info.c, read in main()): when
 * it shows a restart after a thermal power-down or a hot chip, ONE WARNING
 * text for the ground station.
 * The SDK queues it at once (its queue is bounded); if the link is still down
 * at boot the SDK may drop it, so it is effectively sent once. Information only: nothing else reads
 * the report. */
static void telemetry_report_boot_info(void)
{
    static uint8_t done, attempted;
    static ULONG last_attempt;
    if (done) return;
    const board_boot_info_t *info = board_boot_info();
    if (!board_boot_info_warning_due(info)) { done = 1U; return; }
    const ULONG now = tx_time_get();
    if (attempted && (ULONG)(now - last_attempt) < TX_TIMER_TICKS_PER_SECOND) return;
    attempted = 1U; last_attempt = now;
    char text[BOARD_BOOT_INFO_TEXT_MAX];
    (void)board_boot_info_format_warning(info, "Actuator Board", text, sizeof text);
    if (log_telemetry_string_asynchronous(SEDS_DT_WARNING, text) == SEDS_OK) done = 1U;
}

static void telemetry_report_safety_abort(void)
{
    static uint8_t attempted;
    static uint32_t attempted_epoch;
    static ULONG last_attempt;

    const ULONG now = tx_time_get();
    thread_comm_safety_report_t report_owner;
    if (!thread_comm_safety_report_claim(&report_owner)) return;
    if (attempted && attempted_epoch == report_owner.epoch &&
        (ULONG)(now - last_attempt) < TX_TIMER_TICKS_PER_SECOND) {
        thread_comm_safety_report_finish(report_owner.lease, 0U);return;
    }
    attempted = 1U;attempted_epoch = report_owner.epoch;last_attempt = now;
    const char *reason;
    switch (report_owner.reason) {
    case SAFETY_ABORT_HEARTBEAT: reason = "heartbeat timeout"; break;
    case SAFETY_ABORT_INITIAL_HEARTBEAT: reason = "initial heartbeat missing"; break;
    case SAFETY_ABORT_CONTINUITY: reason = "continuity lost"; break;
    case SAFETY_ABORT_LAUNCH_CONTINUITY: reason = "launch continuity timeout"; break;
    case SAFETY_ABORT_ADC_START: reason = "ADC start failed"; break;
#if defined(AB_HALL_MISMATCH_ABORT) && AB_HALL_MISMATCH_ABORT
    case SAFETY_ABORT_CURRENT_MISMATCH: reason = "current mismatch"; break;
#endif
    default: reason = "local"; break;
    }
    static const char prefix[] = "SEDS_AUTO_ABORT_V1:";
    char report[sizeof(prefix) + sizeof("initial heartbeat missing") - 1U];
    _Static_assert(sizeof(prefix) + sizeof("heartbeat timeout") - 1U <= sizeof(report), "automatic report buffer must hold every exact reason");
    _Static_assert(sizeof(prefix) + sizeof("initial heartbeat missing") - 1U <= sizeof(report), "automatic report buffer must hold every exact reason");
    _Static_assert(sizeof(prefix) + sizeof("continuity lost") - 1U <= sizeof(report), "automatic report buffer must hold every exact reason");
    _Static_assert(sizeof(prefix) + sizeof("launch continuity timeout") - 1U <= sizeof(report), "automatic report buffer must hold every exact reason");
    _Static_assert(sizeof(prefix) + sizeof("ADC start failed") - 1U <= sizeof(report), "automatic report buffer must hold every exact reason");
    _Static_assert(sizeof(prefix) + sizeof("local") - 1U <= sizeof(report), "automatic report buffer must hold every exact reason");
    unsigned used = 0U;
    for (; used < sizeof(prefix) - 1U; ++used) report[used] = prefix[used];
    do { report[used++] = *reason; } while (*reason++ != '\0');
    const uint8_t retained = log_telemetry_string_asynchronous_at(SEDS_DT_ABORT, report,
                                              report_owner.original_utc) == SEDS_OK;
    thread_comm_safety_report_finish(report_owner.lease, retained);
}

/* Pad compaction of the persistent store (pad_compact.c): weak so that host
 * fixtures built without the store still link; the firmware links it
 * (tests/test_pad_compact.py checks the build lists it). */
extern void pad_compact_on_state(uint8_t network_state) __attribute__((weak));
bool pad_compact_on_telemetry_thread(void)
{
    return __get_IPSR() == 0U && tx_thread_identify() == &telemetry_thread;
}
void pad_compact_report_failure(uint32_t status)
{
    /* Reported only: no launch, valve or abort path waits on it. A fixed
     * text: log_error_asynchronous would link vsnprintf (about 2 KB). */
    char text[] = "Store pad compaction failed (status 0)";
    text[sizeof text - 3U] = (char)('0' + (status < 9U ? status : 9U));
    (void)log_telemetry_string_asynchronous(SEDS_DT_TELEMETRY_ERROR, text);
}
/* Entering Fill or Armed: make room so no store write compacts in flight. */
static void telemetry_pad_compact_poll(void)
{
    if (pad_compact_on_state != NULL) pad_compact_on_state(flight_state_cache_value());
}

void telemetry_thread_entry(ULONG initial_input)
{
    (void)initial_input;
    (void)ota_stream_register_owner();
    sample_telemetry_stack();
    can_bus_init(&hfdcan2);

#ifndef TELEMETRY_TESTING

    (void)init_telemetry_router();
#endif
#ifndef TELEMETRY_TESTING

    for (;;)
    {
        board_watchdog_progress(BOARD_WATCHDOG_NETWORK);

        can_bus_process_rx();
        (void)telemetry_poll_discovery();
        (void)telemetry_poll_timesync();
        ota_stream_poll();
        (void)process_all_queues_timeout(TELEMETRY_QUEUE_SERVICE_BUDGET_MS);
        launch_network_service();
        telemetry_report_safety_abort();
        telemetry_push_abort_status();
        telemetry_report_adc_warning();
        telemetry_report_boot_info();
        telemetry_pad_compact_poll();
        sample_telemetry_stack();
        tx_thread_sleep(1);
    }
#else
    for (;;)
    {
        board_watchdog_progress(BOARD_WATCHDOG_NETWORK);
        can_bus_process_rx();

        telemetry_disabled_command_cycle();

        tx_thread_sleep(000);
    }
#endif
}

UINT create_telemetry_thread(TX_BYTE_POOL *byte_pool)
{

    CHAR *pointer;

    /* Allocate the stack for test  */
    if (tx_byte_allocate(byte_pool, (VOID **)&pointer,
                         TELEMETRY_THREAD_STACK_SIZE, TX_NO_WAIT) != TX_SUCCESS)
    {
        return TX_POOL_ERROR;
    }

    UINT status = tx_thread_create(&telemetry_thread,
                                   "Telemetry Thread",
                                   telemetry_thread_entry,
                                   0,
                                   pointer,
                                   TELEMETRY_THREAD_STACK_SIZE,
                                   5,
                                   5,
                                   TX_NO_TIME_SLICE,
                                   TX_AUTO_START);

    return status;
}
