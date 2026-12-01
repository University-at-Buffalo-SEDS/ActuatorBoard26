/* Host register model for Bootloader/recovery_transport.c and platform.c:
 * plain structs the harness inspects and preloads (no hardware behaviour). */
#pragma once
#include <stdint.h>

typedef struct { volatile uint32_t AHB2ENR, APB1ENR1, APB1RSTR1, CSR; } fake_rcc_t;
typedef struct { volatile uint32_t CR1, PSC, ARR, EGR, SR, CNT; } fake_tim_t;
typedef struct { volatile uint32_t MODER, AFR[2]; } fake_gpio_t;
typedef struct { volatile uint32_t CR1, BRR, ISR, ICR, RDR, TDR; } fake_usart_t;
typedef struct { volatile uint32_t KR; } fake_iwdg_t;

extern fake_rcc_t fake_rcc;
extern fake_tim_t fake_tim2;
extern fake_gpio_t fake_gpioc;
extern fake_usart_t fake_uart4;
extern fake_iwdg_t fake_iwdg;
extern uint32_t SystemCoreClock;

#define RCC (&fake_rcc)
#define TIM2 (&fake_tim2)
#define GPIOC (&fake_gpioc)
#define UART4 (&fake_uart4)
#define IWDG (&fake_iwdg)

#define RCC_AHB2ENR_GPIOCEN (1u << 2)
#define RCC_APB1ENR1_TIM2EN (1u << 0)
#define RCC_APB1ENR1_UART4EN (1u << 19)
#define RCC_APB1RSTR1_TIM2RST (1u << 0)
#define RCC_APB1RSTR1_UART4RST (1u << 19)
#define TIM_CR1_CEN (1u << 0)
#define TIM_EGR_UG (1u << 0)
#define USART_CR1_UE (1u << 0)
#define USART_CR1_RE (1u << 2)
#define USART_CR1_TE (1u << 3)
#define USART_ISR_PE (1u << 0)
#define USART_ISR_FE (1u << 1)
#define USART_ISR_NE (1u << 2)
#define USART_ISR_ORE (1u << 3)
#define USART_ISR_RXNE_RXFNE (1u << 5)
#define USART_ISR_TC (1u << 6)
#define USART_ISR_TXE_TXFNF (1u << 7)
#define USART_ICR_PECF (1u << 0)
#define USART_ICR_FECF (1u << 1)
#define USART_ICR_NECF (1u << 2)
#define USART_ICR_ORECF (1u << 3)

void NVIC_SystemReset(void);

/* The 96-bit unique ID (UID_BASE on the part) for the provisioning hook. */
extern uint32_t fake_uid[3];
#define UID_BASE ((uintptr_t)fake_uid)
