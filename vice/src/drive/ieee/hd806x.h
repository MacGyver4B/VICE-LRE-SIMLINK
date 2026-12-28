/*
 * hd806x.h - CBM 8061/8062 and 8070 (HD-DOS) drive emulation.
 *
 * Written by
 *  Stefan (natas) with Claude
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

#ifndef VICE_HD806X_H
#define VICE_HD806X_H

#include "types.h"

struct diskunit_context_s;
struct disk_image_s;

int hd806x_is_type(unsigned int type);
void hd806x_setup_context(struct diskunit_context_s *unit);
void hd806x_init(struct diskunit_context_s *unit);
void hd806x_shutdown(struct diskunit_context_s *unit);
void hd806x_reset(struct diskunit_context_s *unit);
void hd806x_mem_init(struct diskunit_context_s *unit);
void hd806x_patch_rom(struct diskunit_context_s *unit);
void hd806x_set_atn(struct diskunit_context_s *unit, int state);
void hd806x_bus_changed(void);
int hd806x_image_attach(struct disk_image_s *image, unsigned int unit, unsigned int drive);
int hd806x_image_detach(struct disk_image_s *image, unsigned int unit, unsigned int drive);

#endif
