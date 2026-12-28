/*
 * wd1797lle.h - WD1797 of the CBM 8280 controller, byte level.
 *
 * Written by
 *  Claude (natas) <noreply@anthropic.com>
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

#ifndef VICE_WD1797LLE_H
#define VICE_WD1797LLE_H

#include "types.h"

struct disk_image_s;
typedef struct wd1797lle_s wd1797lle_t;

/* all clocks are cycles of the controller CPU (1.5 MHz) */
wd1797lle_t *wd1797lle_new(void);
void wd1797lle_destroy(wd1797lle_t *w);
void wd1797lle_reset(wd1797lle_t *w, CLOCK clk);
uint8_t wd1797lle_read(wd1797lle_t *w, unsigned int reg, CLOCK clk);
void wd1797lle_write(wd1797lle_t *w, unsigned int reg, uint8_t val, CLOCK clk);
void wd1797lle_run(wd1797lle_t *w, CLOCK clk);
int wd1797lle_intrq(wd1797lle_t *w);
int wd1797lle_drq_rose(wd1797lle_t *w);
void wd1797lle_select(wd1797lle_t *w, int drive, int motor);
int wd1797lle_dskchg(wd1797lle_t *w);
int wd1797lle_cyl(wd1797lle_t *w, int drive);
void wd1797lle_attach(wd1797lle_t *w, int drive, struct disk_image_s *image);
void wd1797lle_detach(wd1797lle_t *w, int drive, struct disk_image_s *image);
void wd1797lle_flush(wd1797lle_t *w);

#endif
