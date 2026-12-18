#pragma once

/* LaunchCore build options for this board (LAUNCHCORE_CONFIG_FILE). */

/* Recovery uses LaunchCore's LCRP core over Bootloader/recovery_transport.c. */
#define LAUNCHCORE_RECOVERY_LCRP 1
/* STM32G4 internal flash programs 64-bit double words. */
#define LAUNCHCORE_LCRP_WRITE_ALIGN 8u

/* Optional post-reset recovery window: when 1, every boot listens on UART4
 * for LAUNCHCORE_LCRP_LISTEN_WINDOW_MS (300 ms) for a host INFO before
 * starting the application, so launchcore_recover.py --wait-for-bootloader
 * can claim a board whose application no longer answers. Off by default
 * because it delays every boot; configure with
 * -DACTUATOR_RECOVERY_LISTEN_WINDOW=ON to enable it. */
#ifndef ACTUATOR_RECOVERY_LISTEN_WINDOW
#define ACTUATOR_RECOVERY_LISTEN_WINDOW 0
#endif

/* Thermal protection (LaunchCore docs/thermal.md, STM32G4 driver): the
 * bootloader slows the chip from 90 C, holds it at or below 100 C and speeds
 * up again at or below 85 C, with pause steps only (no clock change: HCLK also
 * clocks UART4, the recovery link). At 115 C it powers down: marker in
 * TAMP->BKP23R, Standby, the IWDG restarts it about every 4 s, and it goes
 * straight back down while still at or above 105 C. Boots and installs are
 * never deferred. A pause masks interrupts for up to 200 ms; the polled
 * UART4 recovery link may then need a host retry while the chip is that hot. */
#ifndef LAUNCHCORE_THERMAL
#define LAUNCHCORE_THERMAL 1
#endif
#define LAUNCHCORE_THERMAL_POWER_DOWN 1
#define LAUNCHCORE_THERMAL_CLOCK_STEPS 1u
#define LAUNCHCORE_THERMAL_HOT_DC 900
#define LAUNCHCORE_THERMAL_LIMIT_DC 1000
#define LAUNCHCORE_THERMAL_COOL_DC 850
#define LAUNCHCORE_THERMAL_CRITICAL_DC 1150
#define LAUNCHCORE_THERMAL_RESTART_DC 1050
