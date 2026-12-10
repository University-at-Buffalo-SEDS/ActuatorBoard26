/* The Valve Board's COMMAND and CONFIRM for one launch, over the production launch_link.c.
 * Returns true once this board holds it; run the control pass in between with PASS(). */
static bool exchange_launch(uint64_t stamp, int64_t age, uint32_t now)
{
    lx_message_t answer, m = {.kind = LX_COMMAND, .stamp = stamp, .boot = 5U,
                              .igniter_in = age >= 5000 ? 0U : (uint16_t)(5000 - age)};
    if (!launch_link_receive(&m, age, 7U, now, &answer) || answer.kind != LX_ACCEPTED || answer.reason != LX_OK) return false;
    m.kind = LX_CONFIRM;
    for (unsigned i = 0U; i < 3U; ++i) {
        if (!launch_link_receive(&m, age, 7U, now, &answer)) return false;
        if (answer.kind != 0U) return answer.ab_state == LX_AB_ARMED;
        PASS();
    }
    return false;
}
