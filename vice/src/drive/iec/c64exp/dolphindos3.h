/*
 * dolphindos3.h - Parallel cable emulation for drives with DD3.
 *
 * Written by
 *  Andreas Boose <viceteam@t-online.de>
 *  groepaz <groepaz@gmx.net>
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

#ifndef VICE_DD3_H
#define VICE_DD3_H

struct diskunit_context_s;

void dd3_init(struct diskunit_context_s *drv);
void dd3_reset(struct diskunit_context_s *drv);
void dd3_mem_init(struct diskunit_context_s *drv, unsigned int type);

void dd3_set_signal(struct diskunit_context_s *diskunit_context);
void ms_pia_set_ca1(struct diskunit_context_s *diskunit_context, int level);

/* 1541 Multi-Speeder V3 (DolphinDOS 3 based, 512 KB RAM) */
#define MULTISPEEDER_ROM_BANK_SIZE  0x10000
#define MULTISPEEDER_ROM_SIZE_MAX   0x80000
#define MULTISPEEDER_RAM_SIZE       0x80000

int multispeeder_load(const char *name);
void multispeeder_set_rom_bank(int bank);
void multispeeder_shutdown(void);
/* MeGALoDOS V1.42F (Thomas Linke), mode "SuperRAM DOS DD": memory map and
   control registers instead of the Multi-Speeder decoder. Uses the image
   given with -multispeeder (512 KB flash, 64 banks of 8 KB). */
void megalodos_set_mode(int on);
void megalodos_set_dos_bank(int bank);
void megalodos_set_2mhz(int on);
/* in c64exp-resources.c: remember the bank chosen with "n@RNROM" */
void multispeeder_bank_changed(int bank);

#endif
