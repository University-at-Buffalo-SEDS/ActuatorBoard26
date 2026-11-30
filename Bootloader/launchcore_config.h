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
