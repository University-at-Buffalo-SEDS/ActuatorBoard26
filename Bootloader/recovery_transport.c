/*
 * UART4 (PC10 TX, PC11 RX, 115200 8N1) byte transport for LaunchCore's LCRP
 * recovery core (bootloader/src/recovery_lcrp.c). Framing, commands and the
 * install state machine live in LaunchCore; this file only moves bytes and
 * supplies the millisecond clock the core uses for frame timeouts.
 */
#include "board_recovery_link.h"
#include "launchcore/platform.h"
#include "launchcore/recovery_lcrp.h"
#include "stm32g4xx.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#if !LAUNCHCORE_RECOVERY_LCRP
#error "Bootloader/recovery_transport.c needs LAUNCHCORE_RECOVERY_LCRP=1 (Bootloader/launchcore_config.h)"
#endif

/* The bootloader never leaves the reset clock: HSI16 drives SYSCLK, PCLK1
 * (UART4's reset kernel clock) and TIM2. */
#define RECOVERY_CLOCK_HZ 16000000u
#define RECOVERY_BAUD 115200u
#define RECOVERY_TICK_HZ 1000u

#define RECOVERY_RX_ERRORS (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE)
#define RECOVERY_RX_ERROR_CLEAR (USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF)
#define RECOVERY_PIN_MASK(pin, width) (((1u << (width)) - 1u) << ((pin) * (width)))

static bool link_active;

void board_recovery_link_init(void)
{
    if (link_active) return;
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOCEN;
    RCC->APB1ENR1 |= RCC_APB1ENR1_UART4EN | RCC_APB1ENR1_TIM2EN;
    (void)RCC->APB1ENR1;

    /* TIM2 is 32 bits wide: a free-running 1 kHz counter that wraps exactly
     * like the uint32_t millisecond clock the core expects. No interrupt. */
    TIM2->CR1 = 0u;
    TIM2->PSC = RECOVERY_CLOCK_HZ / RECOVERY_TICK_HZ - 1u;
    TIM2->ARR = 0xFFFFFFFFu;
    TIM2->EGR = TIM_EGR_UG; /* load PSC */
    TIM2->SR = 0u;
    TIM2->CNT = 0u;
    TIM2->CR1 = TIM_CR1_CEN;

    /* PC10/PC11 alternate function 5 (UART4). */
    GPIOC->MODER = (GPIOC->MODER & ~(RECOVERY_PIN_MASK(10u, 2u) | RECOVERY_PIN_MASK(11u, 2u))) |
                   (2u << (10u * 2u)) | (2u << (11u * 2u));
    GPIOC->AFR[1] = (GPIOC->AFR[1] & ~(RECOVERY_PIN_MASK(2u, 4u) | RECOVERY_PIN_MASK(3u, 4u))) |
                    (5u << (2u * 4u)) | (5u << (3u * 4u));
    UART4->CR1 = 0u;
    UART4->BRR = (RECOVERY_CLOCK_HZ + RECOVERY_BAUD / 2u) / RECOVERY_BAUD;
    UART4->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;
    link_active = true;
}

void board_recovery_link_deinit(void)
{
    if (!link_active) return;
    while ((UART4->ISR & USART_ISR_TC) == 0u) platform_feed_watchdog();
    RCC->APB1RSTR1 |= RCC_APB1RSTR1_UART4RST | RCC_APB1RSTR1_TIM2RST;
    RCC->APB1RSTR1 &= ~(RCC_APB1RSTR1_UART4RST | RCC_APB1RSTR1_TIM2RST);
    RCC->APB1ENR1 &= ~(RCC_APB1ENR1_UART4EN | RCC_APB1ENR1_TIM2EN);
    /* Back to the reset state: analog mode, AF0. GPIOC's clock stays as the
     * application's MX_GPIO_Init expects to enable it anyway. */
    GPIOC->AFR[1] &= ~(RECOVERY_PIN_MASK(2u, 4u) | RECOVERY_PIN_MASK(3u, 4u));
    GPIOC->MODER |= RECOVERY_PIN_MASK(10u, 2u) | RECOVERY_PIN_MASK(11u, 2u);
    link_active = false;
}

/* One poll of the receive register. The core bounds every wait itself, so
 * returning at once is allowed; it feeds the watchdog between polls. */
static bool uart_read_byte(uint8_t *byte, uint32_t timeout_ms)
{
    (void)timeout_ms;
    const uint32_t isr = UART4->ISR;
    /* An overrun or line error must not stall reception; the damaged frame
     * fails its CRC and the core hunts for the next magic. */
    if ((isr & RECOVERY_RX_ERRORS) != 0u) UART4->ICR = RECOVERY_RX_ERROR_CLEAR;
    if ((isr & USART_ISR_RXNE_RXFNE) == 0u) return false;
    *byte = (uint8_t)UART4->RDR;
    return true;
}

static void uart_write(const uint8_t *data, size_t len)
{
    while (len-- != 0u) {
        while ((UART4->ISR & USART_ISR_TXE_TXFNF) == 0u) platform_feed_watchdog();
        UART4->TDR = *data++;
    }
}

static void uart_flush(void)
{
    while ((UART4->ISR & USART_ISR_TC) == 0u) platform_feed_watchdog();
}

static uint32_t tim2_now_ms(void)
{
    return TIM2->CNT;
}

static const launchcore_lcrp_port_t recovery_port = {
    .read_byte = uart_read_byte,
    .write = uart_write,
    .now_ms = tim2_now_ms,
    .flush = uart_flush,
    .feed_watchdog = platform_feed_watchdog,
    .system_reset = platform_system_reset,
};

const launchcore_lcrp_port_t *launchcore_lcrp_board_port(void)
{
    board_recovery_link_init();
    return &recovery_port;
}
