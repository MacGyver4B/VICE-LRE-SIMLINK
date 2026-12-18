/*
 * c64fastiec.c - Fast IEC bus handling for the C64.
 *
 * Written by
 *  Andreas Boose <viceteam@t-online.de>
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


#include "vice.h"

#include "c64fastiec.h"
#include "c64.h"
#include "c64iec.h"
#include "cia.h"
#include "drive.h"
#include "drivetypes.h"
#include "iecbus.h"
#include "iecdrive.h"
#include "maincpu.h"
#include "types.h"


/* Fast serial bus of the C64: SRQ goes to FLAG of CIA 1 (together with the
   datasette read line). With the burst mod, SP and CNT of CIA 1 or CIA 2 are
   wired to DATA and SRQ as well (user port pins 5/4 or 7/6), so the C64 can
   receive and send bit by bit like a C128.

   All devices pull SRQ and DATA open collector (wired-AND). Every edge is
   passed on with its clock: a drive's to the computer, the computer's to
   the drives, which are caught up first. */

int burst_mod;

/* bit n set: disk unit n pulls SRQ low; HOST_SRQ: the burst mod CIA's CNT */
#define HOST_SRQ (1u << NUM_DISK_UNITS)
static unsigned int srq_low = 0;

int set_burst_mod(int mode, void *param)
{
    switch (mode) {
        case BURST_MOD_NONE:
        case BURST_MOD_CIA1:
        case BURST_MOD_CIA2:
            break;
        default:
            return -1;
    }

    burst_mod = mode;

    /* a CIA that is no longer wired releases the lines */
    if (srq_low & HOST_SRQ) {
        srq_low &= ~HOST_SRQ;
    }
    c64iec_set_fast_data(0);
    return 0;
}

static void ext_fast_host_write(uint8_t data);

void c64fastiec_init(void)
{
    srq_low = 0;

    /* simlink: bytes of the external computer to the drives */
    iecbus_ext_fast_host_write = ext_fast_host_write;
}

/* the CIA wired by the burst mod, if any */
static cia_context_t *burst_cia(void)
{
    switch (burst_mod) {
        case BURST_MOD_CIA1:
            return machine_context.cia1;
        case BURST_MOD_CIA2:
            return machine_context.cia2;
        default:
            return NULL;
    }
}

/* the CIA of a drive that receives on the fast serial bus (FSDIR input) */
static cia_context_t *drive_fast_cia(diskunit_context_t *unit)
{
    if (!unit->enable || unit->fast_ser_dir) {
        return NULL;
    }
    switch (unit->type) {
        case DRIVE_TYPE_1570:
        case DRIVE_TYPE_1571:
        case DRIVE_TYPE_1571CR:
            return unit->cia1571;
        case DRIVE_TYPE_1581:
            return unit->cia1581;
        default:
            return NULL;
    }
}

/* level of DATA on the bus (1 = high) */
static int data_level(void)
{
    return (iecbus.cpu_port & 0x80) ? 1 : 0;
}

/* SRQ changed by device "who" (drive bit or HOST_SRQ) at main clock clk */
static void srq_changed(unsigned int old_low, unsigned int who, CLOCK clk)
{
    int level = srq_low ? 0 : 1;
    cia_context_t *cia;
    unsigned int dnr;

    if ((old_low ? 0 : 1) == level) {
        return;
    }

    /* falling edge: FLAG of CIA 1 */
    if (!level) {
        ciacore_set_flag_clk(machine_context.cia1, clk);
    }

    /* SRQ on CNT, DATA on SP of the burst mod CIA (it ignores CNT while its
       serial port is output) */
    cia = burst_cia();
    if (cia != NULL && who != HOST_SRQ) {
        ciacore_set_sp(cia, data_level());
        ciacore_set_cnt_clk(cia, level, clk);
    }

    /* and of every drive receiving on the fast serial bus */
    if (cia != NULL) {
        for (dnr = 0; dnr < NUM_DISK_UNITS; dnr++) {
            cia_context_t *dcia;

            if ((1u << dnr) == who) {
                continue;
            }
            dcia = drive_fast_cia(diskunit_context[dnr]);
            if (dcia != NULL) {
                ciacore_set_sp(dcia, data_level());
                ciacore_set_cnt(dcia, level);
            }
        }
    }
}

/* SRQ as driven by a drive's fast serial output */
void iec_fast_drive_srq(int level, unsigned int dnr, CLOCK clk)
{
    unsigned int old_low = srq_low;

    if (level) {
        srq_low &= ~(1u << dnr);
    } else {
        srq_low |= 1u << dnr;
    }
    srq_changed(old_low, 1u << dnr, clk);
}

/* serial port outputs of CIA 1 and CIA 2 (ciacore set_cnt/set_sp hooks) */
void c64fastiec_cia_set_cnt(cia_context_t *cia_context, CLOCK rclk, bool bit)
{
    unsigned int old_low = srq_low;

    if (cia_context != burst_cia()) {
        return;
    }
    /* the drives see the edge at this clock */
    drive_catch_up_hook(rclk);
    if (bit) {
        srq_low &= ~HOST_SRQ;
    } else {
        srq_low |= HOST_SRQ;
    }
    srq_changed(old_low, HOST_SRQ, rclk);
}

void c64fastiec_cia_set_sp(cia_context_t *cia_context, CLOCK rclk, bool bit)
{
    if (cia_context != burst_cia()) {
        return;
    }
    drive_catch_up_hook(rclk);
    c64iec_set_fast_data(!bit);
}

/* whole bytes are not passed any more, the bits go over SRQ and DATA */
void iec_fast_drive_write(uint8_t data, unsigned int dnr)
{
    /* simlink: the external computer only gets whole bytes */
    if (diskunit_context[dnr]->fast_ser_dir) {
        iecbus_ext_fast_drive_write(data, dnr);
    }
}

/* simlink: a byte of the external computer goes into the shift register of
   every drive receiving on the fast serial bus (byte wise, simlink has no
   bit clock) */
static void ext_fast_host_write(uint8_t data)
{
    unsigned int dnr;

    for (dnr = 0; dnr < NUM_DISK_UNITS; dnr++) {
        diskunit_context_t *unit = diskunit_context[dnr];
        cia_context_t *dcia = drive_fast_cia(unit);

        if (dcia != NULL) {
            drive_catch_up_one_hook(unit, maincpu_clk);
            ciacore_set_sdr(dcia, data);
        }
    }
}

void iec_fast_drive_direction(int direction, unsigned int dnr)
{
}
