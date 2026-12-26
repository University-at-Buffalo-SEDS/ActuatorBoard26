#pragma once

/* LaunchCore build options for this board (LAUNCHCORE_CONFIG_FILE). The
 * bootloader and the application's LaunchCore sources both include it. */

/* Bootloader version (LaunchCore config.h): a bundle carrying a newer one is
 * installed, and the boot-info block reports it. Boards before LaunchCore 4 ran
 * the default, 1. Raise it with every bootloader release. */
/* 2 was LaunchCore 4.0.0; 3 is 4.1.0 (flash ECC handling in the bootloader). */
#define LAUNCHCORE_BOOTLOADER_VERSION 3u

/* One bootloader, no first stage (LaunchCore 4 requires saying so; see
 * docs/two_bootloader_copies.md there). Two copies do not fit: the bootloader
 * is about 28 KiB of the 32 KiB region, a 2 KiB first stage plus two copies
 * would need about 60 KiB, and slot A has no room to give. */
#define LAUNCHCORE_BOOTLOADER_COPIES 0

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
 * bootloader slows the chip from 80 C, holds it at or below 90 C and speeds
 * up again at or below 75 C, with pause steps only (no clock change: HCLK also
 * clocks UART4, the recovery link). At 100 C it powers down: marker in
 * TAMP->BKP23R, Standby, the IWDG restarts it about every 4 s, and it goes
 * straight back down while still at or above 95 C. Boots and installs are
 * never deferred. A pause masks interrupts for up to 200 ms, but LCRP holds
 * pauses off for 2 s after every byte it receives and every response it sends
 * (LaunchCore 3.5.0), so a busy session on the polled UART4 recovery link
 * loses no bytes. A request after more than 2 s of silence can still be cut
 * by a pause: on a hot board start recovery with launchcore_recover.py
 * --wait-for-bootloader, which repeats INFO until the bootloader answers. */
#ifndef LAUNCHCORE_THERMAL
#define LAUNCHCORE_THERMAL 1
#endif
#define LAUNCHCORE_THERMAL_POWER_DOWN 1
#define LAUNCHCORE_THERMAL_CLOCK_STEPS 1u
#define LAUNCHCORE_THERMAL_HOT_DC 800
#define LAUNCHCORE_THERMAL_LIMIT_DC 900
#define LAUNCHCORE_THERMAL_COOL_DC 750
#define LAUNCHCORE_THERMAL_CRITICAL_DC 1000
#define LAUNCHCORE_THERMAL_RESTART_DC 950

/* Boot-info handoff (LaunchCore docs/boot_info.md), version 1.1 with the
 * thermal fields: written just before the jump into the 128 bytes at the
 * start of SRAM, which the generated linker scripts (CMakeLists.txt,
 * BOOT_INFO_REGION FIRMWARE_RAM) keep out of the bootloader's RAM and reserve
 * NOLOAD in the application. The generated bootloader script has no
 * __launchcore_boot_info_start, hence the fixed address. The application
 * reads it at start-up (Core/Src/board_boot_info.c). */
#define LAUNCHCORE_BOOT_INFO_ENABLE 1
#define LAUNCHCORE_BOOT_INFO_THERMAL_FIELDS 1
#define LAUNCHCORE_BOOT_INFO_ADDR 0x20000000u
