#include "board_config.h"
#include "board_recovery_link.h"
#include "launchcore/config.h"
#include "launchcore/drivers/cortex_m_dwt.h"
#include "launchcore/platform.h"
#include "launchcore/provision.h"
#include "launchcore/recovery_lcrp.h"
#include "launchcore/storage.h"
#include "stm32g4xx.h"
#if LAUNCHCORE_THERMAL
#include "launchcore/drivers/stm32g4_thermal.h"
#include "launchcore/thermal.h"
#endif

extern const launchcore_storage_driver_t launchcore_board_storage_driver;

static void feed_iwdg(void) { IWDG->KR = 0xAAAAU; }

#if LAUNCHCORE_THERMAL
/* Thermal protection (Bootloader/launchcore_config.h): LaunchCore's STM32G4
 * driver. ADC1 temperature sensor with the factory calibration and VREFINT,
 * pause steps only, Standby with an IWDG wake-up at 100 C. */
int16_t platform_thermal_read_dc(void) { return launchcore_stm32g4_adc_read_dc(); }
void platform_thermal_set_clock_step(uint8_t clock_step) { (void)clock_step; }

/* The DWT cycle counter stops while the CPU sleeps in WFI: add the time slept. */
static uint32_t s_thermal_slept_ms;

void platform_thermal_pause_ms(uint32_t ms)
{
    launchcore_stm32g4_pause_ms(ms, feed_iwdg);
    s_thermal_slept_ms += ms;
}

uint32_t platform_thermal_millis(void)
{
    return launchcore_dwt_millis(SystemCoreClock) + s_thermal_slept_ms;
}

void platform_thermal_power_down(void) { launchcore_stm32g4_thermal_power_down(); }
bool platform_thermal_take_shutdown_marker(void) { return launchcore_stm32g4_take_thermal_marker(); }
#endif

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
#if LAUNCHCORE_THERMAL
    launchcore_stm32g4_adc_stop(); /* ADC12 as after reset, for the application's own setup */
#endif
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
/* Also runs the thermal governor, so it keeps working through long erase,
 * write and recovery work (the storage driver, HAL_GetTick() and the LCRP
 * loop feed the watchdog). */
void platform_feed_watchdog(void)
{
    feed_iwdg();
#if LAUNCHCORE_THERMAL
    launchcore_thermal_boot_poll();
#endif
}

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
