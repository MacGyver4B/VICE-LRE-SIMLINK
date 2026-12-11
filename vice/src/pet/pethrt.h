/*
 * pethrt.h - HRT Super-Res graphics board (High-Res Technologies, Toronto)
 *
 * This file is part of VICE, the Versatile Commodore Emulator.
 * See README for copyright notice.
 *
 *  This program is free software; you can redistribute it and/or modify
 *  it under the terms of the GNU General Public License as published by
 *  the Free Software Foundation; either version 2 of the License, or
 *  (at your option) any later version.
 *
 *  This program is distributed in the hope that it will be useful,
 *  but WITHOUT ANY WARRANTY; without even the implied warranty of
 *  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 *  GNU General Public License for more details.
 *
 *  You should have received a copy of the GNU General Public License
 *  along with this program; if not, write to the Free Software
 *  Foundation, Inc., 59 Temple Place, Suite 330, Boston, MA
 *  02111-1307  USA.
 *
 */

#ifndef VICE_PETHRT_H
#define VICE_PETHRT_H

extern int pethrt_enabled;

int pethrt_resources_init(void);
void pethrt_resources_shutdown(void);
int pethrt_cmdline_options_init(void);

void pethrt_init(void);
void pethrt_powerup(void);
void pethrt_reset(void);
void pethrt_shutdown(void);

const char *pethrt_conflicting_board(void);

#endif
