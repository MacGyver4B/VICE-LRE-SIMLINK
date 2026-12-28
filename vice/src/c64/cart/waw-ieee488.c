/*
 * waw-ieee488.c - WAW IEEE-488 interface.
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

#include "vice.h"

#include <stdio.h>
#include <string.h>

#include "cartio.h"
#include "cmdline.h"
#include "drive.h"
#include "maincpu.h"
#include "monitor.h"
#include "parallel.h"
#include "resources.h"
#include "types.h"
#include "waw-ieee488.h"

/*
    WAW IEEE-488 interface

    Also sold by JANN Datentechnik and REX Datentechnik, rebuilt by Dirk
    Wouters as IEC64W (https://dirkwouters.de/iec64w/). This follows his
    schematic "IEC64" rev 1.2.

    A 6821 PIA selected by /IO1 only, so it is mirrored every 4 bytes in
    $DE00-$DEFF. The MeGALoDOS-IEEE KERNAL uses $DE5C-$DE5F.

    +0  PA0-7  data (bus level)
    +1  CA2    ATN (low = active), CA1 not connected
    +2  PB7    NDAC
        PB6    NRFD
        PB5    DAV
        PB4    EOI
        PB3    SRQ
        PB0-2  DIP switches, open = high
    +3  CB1, CB2 not connected

    IFC is connected to the C64 reset line and REN to ground. The interrupt
    outputs are not connected.

    Not emulated: SRQ (always high), the switches (always open) and the socket
    for a replacement KERNAL; use -kernal for that.
*/

#define PB_EOI  0x10
#define PB_DAV  0x20
#define PB_NRFD 0x40
#define PB_NDAC 0x80

#define CR_OR   0x04    /* 1: output register, 0: data direction register */

static int waw_enabled = 0;

/* index 0: port A, 1: port B */
static uint8_t waw_or[2];
static uint8_t waw_ddr[2];
static uint8_t waw_cr[2];

/* ---------------------------------------------------------------------*/

static void waw_update_bus(void)
{
    /* inputs do not pull a line */
    uint8_t low = (uint8_t)(~waw_or[1] & waw_ddr[1]);

    parallel_cpu_set_bus((uint8_t)(waw_or[0] | ~waw_ddr[0]));
    parallel_cpu_set_eoi((uint8_t)(low & PB_EOI));
    parallel_cpu_set_ndac((uint8_t)(low & PB_NDAC));
    parallel_cpu_set_nrfd((uint8_t)(low & PB_NRFD));
    parallel_cpu_set_dav((uint8_t)(low & PB_DAV));
    /* CA2 as output, set by bit 3 of the control register */
    parallel_cpu_set_atn((uint8_t)((waw_cr[0] & 0x38) == 0x30));
}

static void waw_store(uint16_t addr, uint8_t byte)
{
    int port = (addr >> 1) & 1;

    if (addr & 1) {
        waw_cr[port] = byte & 0x3f;
    } else if (waw_cr[port] & CR_OR) {
        waw_or[port] = byte;
    } else {
        waw_ddr[port] = byte;
    }
    waw_update_bus();
}

static uint8_t waw_peek(uint16_t addr)
{
    int port = (addr >> 1) & 1;
    uint8_t in;

    if (addr & 1) {
        return waw_cr[port];
    }
    if (!(waw_cr[port] & CR_OR)) {
        return waw_ddr[port];
    }
    if (port == 0) {
        /* port A of the 6821 reads the pins */
        return parallel_bus;
    }
    in = 0xff;
    if (parallel_eoi) {
        in &= (uint8_t)~PB_EOI;
    }
    if (parallel_dav) {
        in &= (uint8_t)~PB_DAV;
    }
    if (parallel_nrfd) {
        in &= (uint8_t)~PB_NRFD;
    }
    if (parallel_ndac) {
        in &= (uint8_t)~PB_NDAC;
    }
    return (uint8_t)((waw_or[1] & waw_ddr[1]) | (in & ~waw_ddr[1]));
}

static uint8_t waw_read(uint16_t addr)
{
    if (!(addr & 1)) {
        drive_catch_up_hook(maincpu_clk);
    }
    return waw_peek(addr);
}

static int waw_dump(void)
{
    mon_out("Port A: OR %02x DDR %02x CR %02x\n",
            waw_or[0], waw_ddr[0], waw_cr[0]);
    mon_out("Port B: OR %02x DDR %02x CR %02x\n",
            waw_or[1], waw_ddr[1], waw_cr[1]);
    return 0;
}

static io_source_t waw_device = {
    "WAW IEEE-488",       /* name of the device */
    IO_DETACH_RESOURCE,   /* use resource to detach the device when involved in a read-collision */
    "WAWIEEE488",         /* resource to set to '0' */
    0xde00, 0xdeff, 0x03, /* range for the device, regs: $de00-$de03 */
    1,                    /* read is always valid */
    waw_store,            /* store function */
    NULL,                 /* NO poke function */
    waw_read,             /* read function */
    waw_peek,             /* peek function */
    waw_dump,             /* device state information dump function */
    IO_CART_ID_NONE,      /* not a cartridge */
    IO_PRIO_NORMAL,       /* normal priority, device read needs to be checked for collisions */
    0,                    /* insertion order, gets filled in by the registration function */
    IO_MIRROR_MASK        /* mirrored every 4 bytes */
};

static io_source_list_t *waw_list_item = NULL;

/* ---------------------------------------------------------------------*/

int waw_ieee488_enabled(void)
{
    return waw_enabled;
}

void waw_ieee488_reset(void)
{
    if (waw_enabled) {
        memset(waw_or, 0, sizeof(waw_or));
        memset(waw_ddr, 0, sizeof(waw_ddr));
        memset(waw_cr, 0, sizeof(waw_cr));
        waw_update_bus();
    }
}

static int set_waw_enabled(int value, void *param)
{
    int val = value ? 1 : 0;

    if (!waw_enabled && val) {
        waw_list_item = io_source_register(&waw_device);
        waw_enabled = 1;
        waw_ieee488_reset();
    } else if (waw_enabled && !val) {
        waw_ieee488_reset();    /* releases all lines */
        io_source_unregister(waw_list_item);
        waw_list_item = NULL;
        waw_enabled = 0;
    }
    return 0;
}

static const resource_int_t resources_int[] = {
    { "WAWIEEE488", 0, RES_EVENT_STRICT, (resource_value_t)0,
      &waw_enabled, set_waw_enabled, NULL },
    RESOURCE_INT_LIST_END
};

int waw_ieee488_resources_init(void)
{
    return resources_register_int(resources_int);
}

void waw_ieee488_resources_shutdown(void)
{
    if (waw_list_item != NULL) {
        io_source_unregister(waw_list_item);
        waw_list_item = NULL;
    }
}

static const cmdline_option_t cmdline_options[] =
{
    { "-wawieee488", SET_RESOURCE, CMDLINE_ATTRIB_NONE,
      NULL, NULL, "WAWIEEE488", (resource_value_t)1,
      NULL, "Enable the WAW IEEE-488 interface ($DE00-$DEFF, needs a KERNAL with a driver)" },
    { "+wawieee488", SET_RESOURCE, CMDLINE_ATTRIB_NONE,
      NULL, NULL, "WAWIEEE488", (resource_value_t)0,
      NULL, "Disable the WAW IEEE-488 interface" },
    CMDLINE_LIST_END
};

int waw_ieee488_cmdline_options_init(void)
{
    return cmdline_register_options(cmdline_options);
}
