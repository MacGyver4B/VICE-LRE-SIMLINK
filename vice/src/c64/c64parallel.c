/*
 * c64parallel.c - Parallel cable handling for the C64.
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

/* define for debug messages */
/* #define C64PAR_DEBUG */

#include "vice.h"

#include "c64.h"
#include "c64parallel.h"
#include "cia.h"
#include "dolphindos3.h"
#include "drive.h"
#include "drivetypes.h"
#include "iecdrive.h"
#include "joyport.h"
#include "log.h"
#include "maincpu.h"
#include "parallel.h"
#include "types.h"
#include "userport.h"
#include "via.h"

#ifdef C64PAR_DEBUG
#define DBG(x) log_printf  x
#else
#define DBG(x)
#endif

/*
"standard" (SpeedDOS) cable

VIA#1   User port plug
 2, PA0     C, PB0
 3, PA1     D, PB1
 4, PA2     E, PB2
 5, PA3     F, PB3
 6, PA4     H, PB4
 7, PA5     J, PB5
 8, PA6     K, PB6
 9, PA7     L, PB7

18, CB1     8, PC2      <- this one is NOT connected on the "21sec Backup" cable!
39, CA2     B, FLAG2


"Data Becker Floppy Express" cable

VIA#1   User port plug
 2, PA0     C, PB0
 3, PA1     D, PB1
 4, PA2     E, PB2
 5, PA3     F, PB3
 6, PA4     H, PB4
 7, PA5     J, PB5
 8, PA6     K, PB6
 9, PA7     L, PB7

39, CA2     B, FLAG2
???         M, PA2      <- connects to extra logic on the floppy board



Professional DOS 1571 cable

CIA#1   User port plug
10, PB0     C, PB0
11, PB1     D, PB1
12, PB2     E, PB2
13, PB3     F, PB3
14, PB4     H, PB4
15, PB5     J, PB5
16, PB6     K, PB6
17, PB7     L, PB7

18, /PC     B, FLAG2

            8, /PC2  - pulled up via 2k7 to VCC (2)


Multi-Speeder cable (6821 PIA at $5000 in the drive)

PIA     User port plug
 2, PA0     C, PB0
 3, PA1     D, PB1
 4, PA2     E, PB2
 5, PA3     F, PB3
 6, PA4     H, PB4
 7, PA5     J, PB5
 8, PA6     K, PB6
 9, PA7     L, PB7

40, CA1     8, PC2
39, CA2     B, FLAG2
*/

#define PC_PORT_STANDARD        0
#define PC_PORT_FORMEL64        1

#define PC_PORT_NUM             2

static uint8_t parallel_cable_drive_value[NUM_DISK_UNITS] = { 0xff, 0xff, 0xff, 0xff };
static uint8_t parallel_cable_cpu_value[PC_PORT_NUM] = { 0xff, 0xff };

static int parallel_cable_enabled = 0;

static const int portmap[DRIVE_PC_NUM] = {
    PC_PORT_STANDARD, /* DRIVE_PC_NONE */
    PC_PORT_STANDARD, /* DRIVE_PC_STANDARD */
    PC_PORT_STANDARD, /* DRIVE_PC_DD3 */
    PC_PORT_FORMEL64, /* DRIVE_PC_FORMEL64 */
    PC_PORT_STANDARD, /* DRIVE_PC_21SEC_BACKUP */
    PC_PORT_STANDARD, /* DRIVE_PC_MS_PIA */
    PC_PORT_STANDARD, /* DRIVE_PC_SFD */
};

/*
Userport adapter of the IEC-IEEE cable (DRIVE_PC_SFD), for an SFD 1001 with
an IEC DOS and a parallel transfer like MeGALoDOS V12 ("XQ"/"XZ")

User port   IEEE-488
 C-L, PB0-7  DIO1-8   direct
 8, PC2      EOI      7474 /PRE; /Q -> 7407 -> EOI (set = EOI low)
 B, FLAG2    NDAC     7407; NDAC low also clears the 7474 (/CLR)

ATN, CLK and DATA go through the IEC-IEEE cable (IECIEEECable).
*/

static int sfd_adapter_used(void)
{
    unsigned int dnr;

    for (dnr = 0; dnr < NUM_DISK_UNITS; dnr++) {
        if (diskunit_context[dnr]->enable
            && diskunit_context[dnr]->parallel_cable == DRIVE_PC_SFD) {
            return 1;
        }
    }
    return 0;
}

static int sfd_flipflop = 0;    /* 7474 set: EOI low */
static int sfd_ndac_low = 0;
static int sfd_warnings = 0;

static void sfd_set_flipflop(int set)
{
    if (set != sfd_flipflop) {
        sfd_flipflop = set;
        if (set) {
            parallel_set_eoi(PARALLEL_IECCABLE);
        } else {
            parallel_clr_eoi((uint8_t)~PARALLEL_IECCABLE);
        }
    }
}

/* the C64 drives the data lines of the IEEE-488 bus as PARALLEL_CPU */
static int sfd_bus_driven = 0;

static void sfd_set_bus(uint8_t data)
{
    if (sfd_adapter_used()) {
        parallel_cpu_set_bus(data);
        sfd_bus_driven = 1;
    } else if (sfd_bus_driven) {
        parallel_cpu_set_bus(0xff);
        sfd_bus_driven = 0;
    }
}

static void sfd_pc2(void)
{
    if (sfd_ndac_low) {
        /* /CLR wins, the pulse is lost. Normal during the detection under
           ATN, a timing error during the transfer itself */
        if (!parallel_atn && sfd_warnings < 10) {
            sfd_warnings++;
            log_warning(LOG_DEFAULT, "SFD userport adapter: PC2 while NDAC is low, pulse lost");
        }
        return;
    }
    sfd_set_flipflop(1);
}

static void sfd_after(uint8_t who, int line)
{
    int low;

    if (!(line & PARALLEL_LINE_NDAC)) {
        return;
    }
    low = (parallel_ndac & (uint8_t)~PARALLEL_IECCABLE) ? 1 : 0;
    if (low != sfd_ndac_low) {
        sfd_ndac_low = low;
        if (low && sfd_adapter_used()) {
            sfd_set_flipflop(0);
            ciacore_set_flag(machine_context.cia2);
        }
    }
}

static const parallel_listener_t sfd_listener = { NULL, sfd_after };

static uint8_t parallel_cable_value(int type)
{
    unsigned int dnr, port;
    uint8_t val;

    port = portmap[type];
    val = parallel_cable_cpu_value[port];

    for (dnr = 0; dnr < NUM_DISK_UNITS; dnr++) {
        if (diskunit_context[dnr]->enable && diskunit_context[dnr]->parallel_cable) {
            if (diskunit_context[dnr]->parallel_cable == DRIVE_PC_SFD) {
                /* data lines of the IEEE-488 bus */
                val &= parallel_bus;
            } else if (portmap[diskunit_context[dnr]->parallel_cable] == (int)port) {
                val &= parallel_cable_drive_value[dnr];
            }
        }
    }
    DBG(("PARCABLE (%d:%d) CPU %02x DRIVE %02x VAL %02x", type, port, parallel_cable_cpu_value[port], parallel_cable_drive_value[0], val));

    return val;
}

/* ------------------------------------------------------------------------- */

/* Some prototypes are needed */
static void userport_par_cable_store_pbx(uint8_t data, int pulse);
static uint8_t userport_par_cable_read_pbx(uint8_t orig);
static int userport_par_cable_enable(int value);

static userport_device_t par_cable_device = {
    "Userport parallel drive cable",      /* device name */
    JOYSTICK_ADAPTER_ID_NONE,             /* NOT a joystick adapter */
    USERPORT_DEVICE_TYPE_DRIVE_PAR_CABLE, /* device is a parallel drive cable */
    userport_par_cable_enable,            /* enable function */
    userport_par_cable_read_pbx,          /* read pb0-pb7 function */
    userport_par_cable_store_pbx,         /* NO store pb0-pb7 function */
    NULL,                                 /* NO read pa2 pin function */
    NULL,                                 /* NO store pa2 pin function */
    NULL,                                 /* NO read pa3 pin function */
    NULL,                                 /* NO store pa3 pin function */
    0,                                    /* pc pin is NOT needed */
    NULL,                                 /* NO store sp1 pin function */
    NULL,                                 /* NO read sp1 pin function */
    NULL,                                 /* NO store sp2 pin function */
    NULL,                                 /* NO read sp2 pin function */
    NULL,                                 /* NO reset pin function */
    NULL,                                 /* NO power toggle function */
    NULL,                                 /* NO snapshot write function */
    NULL                                  /* NO snapshot read function */
};

static int userport_par_cable_enable(int value)
{
    int val = value ? 1 : 0;

    parallel_cable_enabled = val;

    return 0;
}

static void userport_par_cable_store_pbx(uint8_t data, int pulse)
{
    if (pulse) {
        parallel_cable_cpu_pulse(DRIVE_PC_STANDARD);
    } else {
        parallel_cable_cpu_write(DRIVE_PC_STANDARD, data);
    }
}

static uint8_t userport_par_cable_read_pbx(uint8_t orig)
{
    return parallel_cable_cpu_read(DRIVE_PC_STANDARD, orig);
}

int parallel_cable_cpu_resources_init(void)
{
    parallel_listener_add(&sfd_listener);
    return userport_device_register(USERPORT_DEVICE_DRIVE_PAR_CABLE, &par_cable_device);
}

/* ------------------------------------------------------------------------- */

/*
    interface for the drive (read/write)
*/
void parallel_cable_drive_write(int type, uint8_t data, int handshake, unsigned int dnr)
{
    int port;

    DBG(("PARCABLE (%d:%d) DRV (%d) W DATA %02x HS %02x", type, portmap[type], dnr, data, handshake));

    port = portmap[type];

    if (handshake == PARALLEL_WRITE_HS || handshake == PARALLEL_HS) {
        if (port == PC_PORT_STANDARD) {
            ciacore_set_flag(machine_context.cia2);
        }
    }

    if (handshake == PARALLEL_WRITE_HS || handshake == PARALLEL_WRITE) {
        parallel_cable_drive_value[dnr] = data;
    }
}

/*
 * This function must have no side effects if handshake is false.
 */
uint8_t parallel_cable_drive_read(int type, int handshake)
{
    int port;
    uint8_t rc;

    port = portmap[type];

    if (handshake) {
        if (port == PC_PORT_STANDARD) {
            ciacore_set_flag(machine_context.cia2);
        }
    }

    rc = parallel_cable_value(type);

    DBG(("PARCABLE (%d:%d) DRV R DATA %02x HS %02x", type, portmap[type], rc, handshake));

    return rc;
}

/* execute drive cpu for all drives that are connected to the respective port
   on the C64
 */
void parallel_cable_cpu_execute(int type)
{
    unsigned int dnr;
    int port;

    port = portmap[type];

    for (dnr = 0; dnr < NUM_DISK_UNITS; dnr++) {
        diskunit_context_t *unit = diskunit_context[dnr];

        if (unit->enable && unit->parallel_cable) {
            if (portmap[unit->parallel_cable] == port) {
                drive_catch_up_one_hook(unit, maincpu_clk);
            }
        }
    }
}

void parallel_cable_cpu_write(int type, uint8_t data)
{
    int port;

    port = portmap[type];
    parallel_cable_cpu_execute(type);

    parallel_cable_cpu_value[port] = data;
    if (port == PC_PORT_STANDARD) {
        sfd_set_bus(data);
    }

    DBG(("PARCABLE (%d:%d) CPU W DATA %02x", type, port, data));
}

uint8_t parallel_cable_cpu_read(int type, uint8_t data)
{
    uint8_t rc;

    parallel_cable_cpu_execute(type);

    rc = parallel_cable_value(type);

    DBG(("PARCABLE (%d:%d) CPU R %02x", type, portmap[type], rc));

    return data & rc;
}

void parallel_cable_cpu_pulse(int type)
{
    unsigned int dnr;

    parallel_cable_cpu_execute(type);

    DBG(("PARCABLE (%d:%d) CPU Pulse", type, portmap[type]));

    for (dnr = 0; dnr < NUM_DISK_UNITS; dnr++) {
        diskunit_context_t *unit = diskunit_context[dnr];

        if (unit->enable && unit->parallel_cable) {
            switch (unit->parallel_cable) {
                case DRIVE_PC_DD3:
                    dd3_set_signal(unit);
                    break;
                case DRIVE_PC_MS_PIA:
                    /* PC2 goes low for one cycle */
                    ms_pia_set_ca1(unit, 0);
                    ms_pia_set_ca1(unit, 1);
                    break;
                case DRIVE_PC_FORMEL64:
                    viacore_signal(unit->via1d1541, VIA_SIG_CB1, VIA_SIG_FALL);
                    break;
                case DRIVE_PC_21SEC_BACKUP:
                    /* do nothing */
                    break;
                case DRIVE_PC_SFD:
                    sfd_pc2();
                    break;
                default:
                    if (unit->type == DRIVE_TYPE_1570 ||
                        unit->type == DRIVE_TYPE_1571 ||
                        unit->type == DRIVE_TYPE_1571CR) {
                        ciacore_set_flag(unit->cia1571);
                    } else {
                        viacore_signal(unit->via1d1541, VIA_SIG_CB1, VIA_SIG_FALL);
                    }
                    break;
            }
        }
    }
}

void parallel_cable_cpu_undump(int type, uint8_t data)
{
    parallel_cable_cpu_value[portmap[type]] = data;
}
