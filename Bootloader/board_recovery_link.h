#pragma once

/* UART4 recovery link (Bootloader/recovery_transport.c). The first
 * launchcore_lcrp_board_port() call opens it; platform_deinit_before_jump()
 * closes it so the application starts from reset-state UART4/TIM2/PC10-11. */
void board_recovery_link_init(void);
void board_recovery_link_deinit(void);
