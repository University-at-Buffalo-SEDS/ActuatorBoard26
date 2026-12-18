/*
 * Bootloader/recovery_transport.c and platform.c against the host register
 * model (include/stm32g4xx.h). Checks the LCRP port hooks the board hands to
 * LaunchCore's recovery_lcrp.c: UART4/TIM2 setup, one-poll receive with error
 * clearing, transmit, TC flush, the TIM2 millisecond clock, the platform
 * hooks, teardown before the application jump, and the recovery entry policy.
 * Built twice: default and -DACTUATOR_RECOVERY_LISTEN_WINDOW=1. With
 * LAUNCHCORE_THERMAL (Bootloader/launchcore_config.h; off when the LaunchCore
 * in use has no STM32G4 thermal driver yet) also the thermal hooks, against
 * stubs of the driver and governor.
 */
#include "board_recovery_link.h"
#include "launchcore/platform.h"
#include "launchcore/provision.h"
#include "launchcore/recovery_lcrp.h"
#include "launchcore/storage.h"
#include "stm32g4xx.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

fake_rcc_t fake_rcc;
fake_tim_t fake_tim2;
fake_gpio_t fake_gpioc;
fake_usart_t fake_uart4;
fake_iwdg_t fake_iwdg;
uint32_t fake_uid[3] = {0x04030201u, 0x08070605u, 0x0C0B0A09u};

static unsigned listen_calls;
/* platform_system_reset() never returns; the harness only checks the hook. */
void NVIC_SystemReset(void) { abort(); }
/* Bootloader/platform.c's HAL_GetTick() reads LaunchCore's DWT clock. */
uint32_t SystemCoreClock = 16000000u;
void launchcore_dwt_init(void) {}
uint32_t launchcore_dwt_millis(uint32_t core_hz) { (void)core_hz; return 0u; }
const launchcore_storage_driver_t launchcore_board_storage_driver;
void launchcore_storage_set_driver(const launchcore_storage_driver_t *driver) { (void)driver; }
bool launchcore_lcrp_listen_after_reset(void)
{
    ++listen_calls;
    return true;
}

#if LAUNCHCORE_THERMAL
#include "launchcore/drivers/stm32g4_thermal.h"
#include "launchcore/thermal.h"
static unsigned thermal_polls, adc_stops, power_downs;
static uint32_t paused_ms;
static bool marker = true;
void launchcore_thermal_boot_poll(void) { ++thermal_polls; }
int16_t launchcore_stm32g4_adc_read_dc(void) { return 873; }
void launchcore_stm32g4_adc_stop(void) { ++adc_stops; }
void launchcore_stm32g4_pause_ms(uint32_t ms, void (*feed_watchdog)(void))
{
    paused_ms += ms;
    feed_watchdog();
}
bool launchcore_stm32g4_take_thermal_marker(void)
{
    const bool m = marker;
    marker = false;
    return m;
}
void launchcore_stm32g4_thermal_power_down(void) { ++power_downs; }

/* The hooks LaunchCore's thermal_boot.c calls, over the G4 driver. */
static void check_thermal_hooks(void)
{
    assert(platform_thermal_read_dc() == 873);
    platform_thermal_set_clock_step(0u); /* one clock step: nothing to do */
    /* Pauses feed the IWDG directly, never re-entering the governor, and the
     * millisecond clock counts the time slept (the DWT stops in WFI). */
    const uint32_t before = platform_thermal_millis();
    const unsigned polls = thermal_polls;
    fake_iwdg.KR = 0u;
    platform_thermal_pause_ms(7u);
    assert(paused_ms == 7u && fake_iwdg.KR == 0xAAAAu && thermal_polls == polls);
    assert(platform_thermal_millis() - before == 7u);
    assert(platform_thermal_take_shutdown_marker() && !platform_thermal_take_shutdown_marker());
    platform_thermal_power_down();
    assert(power_downs == 1u);
    /* The board powers down whenever critical (weak default kept). */
}
#endif

#define PIN_MODE(reg, pin) (((reg) >> ((pin) * 2u)) & 3u)
#define AF_HIGH(reg, pin) (((reg) >> (((pin) - 8u) * 4u)) & 0xFu)

int main(void)
{
    /* Unrelated GPIOC pins and clocks must survive init and deinit. */
    fake_gpioc.MODER = 0xFFFFFFFFu & ~(3u << (4u * 2u)); /* PC4 output-ish 00 */
    fake_gpioc.AFR[1] = 0x77777777u;
    fake_rcc.APB1ENR1 = 1u << 25; /* FDCAN */
    fake_uart4.ISR = USART_ISR_TC | USART_ISR_TXE_TXFNF;

    const launchcore_lcrp_port_t *port = launchcore_lcrp_board_port();
    assert(port != NULL && port == launchcore_lcrp_board_port());
    assert(port->read_byte && port->write && port->now_ms && port->flush && port->system_reset);
    assert(port->feed_watchdog == platform_feed_watchdog);
    assert(port->system_reset == platform_system_reset);

    /* 115200 8N1 from the 16 MHz reset clock, TX+RX, PC10/PC11 AF5. */
    assert(fake_uart4.BRR == 139u);
    assert(fake_uart4.CR1 == (USART_CR1_UE | USART_CR1_TE | USART_CR1_RE));
    assert((fake_rcc.APB1ENR1 & (RCC_APB1ENR1_UART4EN | RCC_APB1ENR1_TIM2EN | (1u << 25))) ==
           (RCC_APB1ENR1_UART4EN | RCC_APB1ENR1_TIM2EN | (1u << 25)));
    assert(fake_rcc.AHB2ENR & RCC_AHB2ENR_GPIOCEN);
    assert(PIN_MODE(fake_gpioc.MODER, 10u) == 2u && PIN_MODE(fake_gpioc.MODER, 11u) == 2u);
    assert(PIN_MODE(fake_gpioc.MODER, 4u) == 0u && PIN_MODE(fake_gpioc.MODER, 12u) == 3u);
    assert(AF_HIGH(fake_gpioc.AFR[1], 10u) == 5u && AF_HIGH(fake_gpioc.AFR[1], 11u) == 5u);
    assert(AF_HIGH(fake_gpioc.AFR[1], 9u) == 7u && AF_HIGH(fake_gpioc.AFR[1], 12u) == 7u);
    /* TIM2: 16 MHz / 16000 = 1 kHz, full 32-bit range, running. */
    assert(fake_tim2.PSC == 15999u && fake_tim2.ARR == 0xFFFFFFFFu);
    assert(fake_tim2.CR1 == TIM_CR1_CEN && (fake_tim2.EGR & TIM_EGR_UG));

    /* Opening the link twice must not reprogram it. */
    fake_uart4.BRR = 0u;
    board_recovery_link_init();
    (void)launchcore_lcrp_board_port();
    assert(fake_uart4.BRR == 0u);
    fake_uart4.BRR = 139u;

    /* Clock: TIM2->CNT, wrapping as uint32_t. */
    fake_tim2.CNT = 1234u;
    assert(port->now_ms() == 1234u);
    fake_tim2.CNT = 0xFFFFFFFFu;
    assert(port->now_ms() == 0xFFFFFFFFu);

    /* Receive: one poll, never blocks. */
    uint8_t byte = 0u;
    fake_uart4.ISR = USART_ISR_TC | USART_ISR_TXE_TXFNF;
    fake_uart4.ICR = 0u;
    assert(!port->read_byte(&byte, 10u) && fake_uart4.ICR == 0u);
    fake_uart4.ISR |= USART_ISR_RXNE_RXFNE;
    fake_uart4.RDR = 0x15Au;
    assert(port->read_byte(&byte, 0u) && byte == 0x5Au && fake_uart4.ICR == 0u);
    /* Overrun with data pending: clear the error, still deliver the byte. */
    fake_uart4.ISR = USART_ISR_RXNE_RXFNE | USART_ISR_ORE;
    fake_uart4.RDR = 0xA5u;
    assert(port->read_byte(&byte, 10u) && byte == 0xA5u);
    assert(fake_uart4.ICR == (USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF));
    /* Framing/noise/parity error without data: cleared, nothing delivered. */
    for (uint32_t error = USART_ISR_PE; error <= USART_ISR_ORE; error <<= 1) {
        fake_uart4.ICR = 0u;
        fake_uart4.ISR = error;
        byte = 0x11u;
        assert(!port->read_byte(&byte, 10u) && byte == 0x11u);
        assert(fake_uart4.ICR & USART_ICR_ORECF);
    }

    /* Transmit and flush (TXE/TC ready). */
    fake_uart4.ISR = USART_ISR_TC | USART_ISR_TXE_TXFNF;
    const uint8_t out[] = {0x4Cu, 0x43u};
    port->write(out, sizeof(out));
    assert(fake_uart4.TDR == 0x43u);
    fake_iwdg.KR = 0u;
    port->flush();
    port->feed_watchdog();
    assert(fake_iwdg.KR == 0xAAAAu);
#if LAUNCHCORE_THERMAL
    /* Feeding the watchdog also runs the governor (long erase/write work). */
    const unsigned polls = thermal_polls;
    platform_feed_watchdog();
    assert(thermal_polls == polls + 1u);
    check_thermal_hooks();
#endif

    /* Recovery entry: metadata request / no image only, unless the listen
     * window is built in. */
#if ACTUATOR_RECOVERY_LISTEN_WINDOW
    assert(platform_recovery_requested() && listen_calls == 1u);
#else
    assert(!platform_recovery_requested() && listen_calls == 0u);
#endif

    /* Jump: UART4/TIM2 reset and unclocked, PC10/PC11 back to analog AF0. */
    fake_rcc.APB1RSTR1 = 0u;
    platform_deinit_before_jump();
    assert((fake_rcc.APB1ENR1 & (RCC_APB1ENR1_UART4EN | RCC_APB1ENR1_TIM2EN)) == 0u);
    assert(fake_rcc.APB1ENR1 & (1u << 25));
    assert(fake_rcc.APB1RSTR1 == 0u);
    assert(PIN_MODE(fake_gpioc.MODER, 10u) == 3u && PIN_MODE(fake_gpioc.MODER, 11u) == 3u);
    assert(PIN_MODE(fake_gpioc.MODER, 4u) == 0u);
    assert(AF_HIGH(fake_gpioc.AFR[1], 10u) == 0u && AF_HIGH(fake_gpioc.AFR[1], 11u) == 0u);
    assert(AF_HIGH(fake_gpioc.AFR[1], 9u) == 7u);
#if LAUNCHCORE_THERMAL
    assert(adc_stops == 1u); /* ADC12 back to reset state for the application */
#endif
    /* A boot that never opened the link (or a second deinit) touches nothing. */
    fake_rcc.APB1ENR1 = 0xFFFFFFFFu;
    platform_deinit_before_jump();
    assert(fake_rcc.APB1ENR1 == 0xFFFFFFFFu);
    /* Provisioning binds blobs to the 96-bit UID, little endian, zero padded. */
    uint8_t uid[LAUNCHCORE_PROVISION_UID_SIZE];
    memset(uid, 0xAA, sizeof(uid));
    assert(launchcore_platform_device_uid(uid));
    for (uint32_t i = 0u; i < 12u; ++i) assert(uid[i] == (uint8_t)(i + 1u));
    for (uint32_t i = 12u; i < sizeof(uid); ++i) assert(uid[i] == 0u);
    puts("recovery transport hooks: ok");
    return 0;
}
