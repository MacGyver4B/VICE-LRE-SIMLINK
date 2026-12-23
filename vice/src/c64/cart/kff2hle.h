/*
 * kff2hle.h - Kung Fu Flash 2, high-level emulation.
 *
 * This file is part of VICE, the Versatile Commodore Emulator.
 * See README for copyright notice.
 *
 *  This program is free software; you can redistribute it and/or modify
 *  it under the terms of the GNU General Public License as published by
 *  the Free Software Foundation; either version 2 of the License, or
 *  (at your option) any later version.
 */

#ifndef VICE_KFF2HLE_H
#define VICE_KFF2HLE_H

#include "types.h"

int kff2hle_bin_attach(const char *filename, uint8_t *rawcart);
void kff2hle_config_setup(uint8_t *rawcart);
void kff2hle_config_init(void);
void kff2hle_reset(void);
void kff2hle_machine_reset(void);
void kff2hle_detach(void);

int kff2hle_resources_init(void);
void kff2hle_resources_shutdown(void);
int kff2hle_cmdline_options_init(void);

/* buttons: KFF2HLE_BTN_MENU/SPECIAL/RESET from kff2hle-api.h */
void kff2hle_button(unsigned int button, int pressed);
int kff2hle_cart_enabled(void);
int kff2hle_led(void);

#endif
