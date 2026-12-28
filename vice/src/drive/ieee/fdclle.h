/*
 * fdclle.h - Disk controller of the SFD 1001, 8050 and 8250 at chip level.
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

#ifndef VICE_FDCLLE_H
#define VICE_FDCLLE_H

#include "types.h"

struct diskunit_context_s;
struct disk_image_s;

/* size of the controller ROM (2716; a 1 KB dump is mirrored) */
#define FDCLLE_ROM_SIZE 0x800

void fdclle_init(struct diskunit_context_s *drv);
void fdclle_reset(struct diskunit_context_s *drv);
void fdclle_shutdown(struct diskunit_context_s *drv);

/* is the controller emulated at chip level for this unit? */
int fdclle_active(struct diskunit_context_s *drv);

/* run the controller up to the clock of the DOS CPU */
void fdclle_sync(struct diskunit_context_s *drv);

int fdclle_attach_image(struct disk_image_s *image, unsigned int dnr, unsigned int drive);
int fdclle_detach_image(struct disk_image_s *image, unsigned int dnr, unsigned int drive);

/* controller ROM for a drive type: resources FDCName1001/8050/8250 */
int fdclle_load_rom(unsigned int type, const char *name);

#endif
