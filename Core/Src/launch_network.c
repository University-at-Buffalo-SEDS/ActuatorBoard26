#include "launch_network.h"
#include "board_recovery_boot.h"
#include "board_recovery_transport.h"
#include "launch_link.h"
#include "sedsnet_config.h"
#include "telemetry.h"
#include "tx_api.h"
#include <string.h>

#ifdef TELEMETRY_ENABLED
extern int telemetry_router_enter(void);
extern int telemetry_router_leave(void);

#define OTHER_BOARD "VB"
#define OWN_NAME "AB"
#define INBOX 4U

/* Both owned by the router lock. */
static struct { lx_message_t m; uint32_t at; } g_inbox[INBOX];
static uint32_t g_waiting;

void launch_network_handle(const SedsPacketView *packet)
{
    lx_message_t m;
    if (!packet || !packet->sender || packet->sender_len != sizeof OTHER_BOARD - 1U ||
        memcmp(packet->sender, OTHER_BOARD, sizeof OTHER_BOARD - 1U) != 0 ||
        !lx_decode(&m, packet->payload, (uint32_t)packet->payload_len)) return;
    if (g_waiting == INBOX) return; /* The other board sends again. */
    g_inbox[g_waiting].m = m;
    g_inbox[g_waiting++].at = (uint32_t)tx_time_get();
}

/* SEDSnet still delivers an exchange message of this board; with end, that delivery is ended. */
static bool delivering(bool end)
{
    SedsReliablePendingRow rows[8];
    bool found = false;
    const int32_t total = seds_router_copy_reliable_pending(g_router.r, 0U, rows, 8U);
    for (int32_t i = 0; i < total && i < 8; ++i)
        if (rows[i].data_type == SEDS_DT_LAUNCH_EXCHANGE) {
            found = true;
            if (end) (void)seds_router_complete_reliable(g_router.r, rows[i].packet_id);
        }
    return found;
}

/* Replaces this board's earlier message, so that no repeated copy carries old times. */
static void send(const lx_message_t *m)
{
    static const uint32_t receiver = SEDS_EP_VALVE_BOARD;
    uint8_t payload[LX_SIZE];
    if (m->kind == 0U) return;
    (void)delivering(true);
    lx_encode(m, payload);
    SedsPacketView packet = {
        .ty = SEDS_DT_LAUNCH_EXCHANGE, .data_size = LX_SIZE,
        .sender = OWN_NAME, .sender_len = sizeof OWN_NAME - 1U,
        .endpoints = &receiver, .num_endpoints = 1U,
        .payload = payload, .payload_len = LX_SIZE};
    if (seds_router_get_network_time_ms_with_epoch(g_router.r, &packet.timestamp, &packet.time_epoch) != SEDS_OK) {
        packet.timestamp = telemetry_now_ms();
        packet.time_epoch = 0U;
    }
    (void)seds_router_transmit_message_queue(g_router.r, &packet);
}

static bool receive(lx_message_t m, uint32_t at, lx_message_t *answer)
{
    const uint32_t now = (uint32_t)tx_time_get();
    const uint32_t waited = now - at;
    m.igniter_in = waited < m.igniter_in ? (uint16_t)(m.igniter_in - waited) : 0U;
    int64_t age;
    /* Without the stored command cutoff or the network's time no launch is taken yet. */
    if ((m.kind == LX_COMMAND && board_recovery_sync_command_cutoff() != SEDS_OK) ||
        !board_recovery_stamp_age(g_router.r, m.stamp, &age)) age = LAUNCH_LINK_AGE_UNKNOWN;
    return launch_link_receive(&m, age, (uint32_t)board_recovery_boot_current(), now, answer);
}

void launch_network_service(void)
{
    lx_message_t out;
    if (!telemetry_router_enter()) return;
    if (g_router.r) {
        while (g_waiting != 0U && receive(g_inbox[0].m, g_inbox[0].at, &out)) {
            memmove(&g_inbox[0], &g_inbox[1], --g_waiting * sizeof g_inbox[0]);
            send(&out);
        }
        if (launch_link_service((uint32_t)tx_time_get(), delivering(false), &out)) send(&out);
    }
    (void)telemetry_router_leave();
}
#else
void launch_network_handle(const SedsPacketView *packet) { (void)packet; }
void launch_network_service(void) {}
#endif
