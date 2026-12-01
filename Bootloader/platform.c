#include "board_config.h"
#include "board_recovery_link.h"
#include "launchcore/drivers/cortex_m_dwt.h"
#include "launchcore/platform.h"
#include "launchcore/provision.h"
#include "launchcore/recovery_lcrp.h"
#include "launchcore/storage.h"
#include "stm32g4xx.h"

extern const launchcore_storage_driver_t launchcore_board_storage_driver;

void platform_early_init(void)
{
    platform_feed_watchdog();
    launchcore_dwt_init();
    launchcore_storage_set_driver(&launchcore_board_storage_driver);
}

void platform_clock_init(void) {}
void platform_external_ram_init(void) {}
void platform_external_flash_init(void) {}
void platform_deinit_before_jump(void)
{
    platform_feed_watchdog();
    board_recovery_link_deinit();
}

/* Recovery otherwise starts only from LaunchCore's own conditions: the
 * metadata recovery request set by the application, or no bootable image. */
bool platform_recovery_requested(void)
{
#if ACTUATOR_RECOVERY_LISTEN_WINDOW
    return launchcore_lcrp_listen_after_reset();
#else
    return false;
#endif
}

void platform_system_reset(void)
{
    NVIC_SystemReset();
    for (;;) {}
}

uint32_t platform_get_reset_reason(void) { return RCC->CSR; }

/* The STM32G4 96-bit unique ID (UID_BASE, RM0440 48.1), zero padded to 16
 * bytes: provisioning blobs bound to this MCU name it (LCRP CAPS reports it). */
bool launchcore_platform_device_uid(uint8_t uid[LAUNCHCORE_PROVISION_UID_SIZE])
{
    const volatile uint32_t *words = (const volatile uint32_t *)UID_BASE;
    for (uint32_t i = 0u; i < LAUNCHCORE_PROVISION_UID_SIZE; ++i) uid[i] = 0u;
    for (uint32_t word = 0u; word < 3u; ++word) {
        const uint32_t value = words[word];
        for (uint32_t byte = 0u; byte < 4u; ++byte) {
            uid[word * 4u + byte] = (uint8_t)(value >> (8u * byte));
        }
    }
    return true;
}
void platform_feed_watchdog(void) { IWDG->KR = 0xAAAAU; }

bool platform_validate_app_vector(uint32_t vector_table_addr, uint32_t stack_pointer,
                                  uint32_t reset_handler)
{
    const uint32_t app_end = ACTUATOR_SLOT_A_BASE + ACTUATOR_SLOT_A_SIZE;
    const bool vector_ok = vector_table_addr == ACTUATOR_VECTOR_TABLE;
    const bool stack_ok = stack_pointer >= LAUNCHCORE_INTERNAL_SRAM_BASE &&
                          stack_pointer <= LAUNCHCORE_INTERNAL_SRAM_BASE +
                                               LAUNCHCORE_INTERNAL_SRAM_SIZE;
    const bool reset_ok = reset_handler >= ACTUATOR_VECTOR_TABLE && reset_handler < app_end &&
                          (reset_handler & 1u) != 0u;
    return vector_ok && stack_ok && reset_ok;
}

/* HAL flash/ICACHE/HASH timeouts are milliseconds, so HAL_GetTick() is a
 * real clock (DWT cycle counter at SystemCoreClock, the reset clock here).
 * A counter that advanced once per call expired the HAL's 1 ms ICACHE
 * invalidation wait after two polls and its 1 s flash wait after about a
 * thousand: a metadata commit then reported an erase failure after erasing
 * the page (DAQ, 2026-11-30). Feeding the watchdog here keeps long flash
 * waits safe. */
uint32_t HAL_GetTick(void)
{
    platform_feed_watchdog();
    return launchcore_dwt_millis(SystemCoreClock);
}
