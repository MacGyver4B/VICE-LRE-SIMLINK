/*
 * c64iec.c - IEC bus handling for the C64.
 *
 * Written by
 *  Andreas Boose <viceteam@t-online.de>
 *  Daniel Sladic <sladic@eecg.toronto.edu>
 *  Ettore Perazzoli <ettore@comm2000.it>
 *  Andre Fachat <fachat@physik.tu-chemnitz.de>
 *  Teemu Rantanen <tvr@cs.hut.fi>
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

#include "c64.h"
#include "c64cart.h"
#include "c64iec.h"
#include "cartridge.h"
#include "drive.h"
#include "iecbus.h"
#include "iecdrive.h"
#include "maincpu.h"
#include "parallel.h"
#include "types.h"
#include "waw-ieee488.h"

/* #define DEBUG_IECBUS_VCD */

#ifdef DEBUG_IECBUS_VCD

# include "machine.h"
# include "log.h"
# include <string.h>


#define IEC_DEBUG_PORTS() iec_debug_ports()

static void iec_debug_ports(void)
{
    unsigned int unit;

    /*! memory for the old state of the iecbus */
    static iecbus_t old_iecbus;

    /*! remember if this is the first call of this function (= 1) or not.
     *  We need this so that in case of the first call, all values are output.
     */
    static int firstcall = 1;

    static unsigned long cycles_per_second = 0;

    unsigned long time_usec;

    if (firstcall) {
        cycles_per_second = machine_get_cycles_per_second();

        if (cycles_per_second == 0) {
            /* make sure to output the cycle count instead. */
            cycles_per_second = 1000000;
        }
    }

    time_usec = (unsigned long) ((1000000. * maincpu_clk) / cycles_per_second );

    if ((old_iecbus.cpu_bus != iecbus.cpu_bus) || firstcall) {
        log_message(LOG_DEFAULT, "#%lu: cpu_bus changed from $%02x to $%02x.", time_usec, old_iecbus.cpu_bus, iecbus.cpu_bus);
        old_iecbus.cpu_bus = iecbus.cpu_bus;
    }

    if ((old_iecbus.cpu_port != iecbus.cpu_port) || firstcall) {
        log_message(LOG_DEFAULT, "#%lu: cpu_port changed from $%02x to $%02x.", time_usec, old_iecbus.cpu_port, iecbus.cpu_port);
        old_iecbus.cpu_port = iecbus.cpu_port;
    }

    if ((old_iecbus.drv_port != iecbus.drv_port) || firstcall) {
        log_message(LOG_DEFAULT, "#%lu: drv_port changed from $%02x to $%02x.", time_usec, old_iecbus.drv_port, iecbus.drv_port);
        old_iecbus.drv_port = iecbus.drv_port;
    }

    for (unit = 0; unit < 8 + NUM_DISK_UNITS; unit++) {
        if ((old_iecbus.drv_bus[unit] != iecbus.drv_bus[unit]) || firstcall) {
            log_message(LOG_DEFAULT, "#%lu: drv_bus[ %2u] changed from $%02x to $%02x.", time_usec, unit, old_iecbus.drv_bus[unit], iecbus.drv_bus[unit]);
            old_iecbus.drv_bus[unit] = iecbus.drv_bus[unit];
        }

        if ((old_iecbus.drv_data[unit] != iecbus.drv_data[unit]) || firstcall) {
            log_message(LOG_DEFAULT, "#%lu: drv_data[%2u] changed from $%02x to $%02x.", time_usec, unit, old_iecbus.drv_data[unit], iecbus.drv_data[unit]);
            old_iecbus.drv_data[unit] = iecbus.drv_data[unit];
        }
    }

    /* remember: we already have been called, no extra processing */

    firstcall = 0;
}

#else

#define IEC_DEBUG_PORTS()

#endif

int c64iec_active = 1;

/* computer outputs as written to $DD00, and DATA pulled by the CIA's SP
   through the burst mod (0x7f) */
static uint8_t cpu_bus_port = 0xff;
static uint8_t cpu_bus_fast = 0xff;

void iec_update_cpu_bus(uint8_t data)
{
    cpu_bus_port = (((data << 2) & 0x80) | ((data << 2) & 0x40) | ((data << 1) & 0x10));
    iecbus.cpu_bus = cpu_bus_port & cpu_bus_fast;
}

/* burst mod: the CIA's SP pulls DATA (low != 0) or releases it */
void c64iec_set_fast_data(int low)
{
    cpu_bus_fast = low ? 0x7f : 0xff;
    iecbus.cpu_bus = cpu_bus_port & cpu_bus_fast;
    iec_update_ports();
}

/* IEC bus to IEEE-488 bus cable (IECIEEECable), e.g. for an SFD 1001 with an
   IEC DOS:  ATN -> ATN,  CLK <-> DAV,  DATA <-> NRFD,  all open collector.
   The IEEE-488 drives keep their own lines on the parallel bus; the cable is
   one more participant there (PARALLEL_IECCABLE) and one more on the IEC bus
   (cable_iec_bus). */

/* IEC lines pulled by the IEEE-488 side: 0x40 CLK, 0x80 DATA, 0 = low */
static uint8_t cable_iec_bus = 0xff;
/* IEEE-488 lines pulled by the IEC side, 1 = low */
static uint8_t cable_atn = 0, cable_dav = 0, cable_nrfd = 0;
static int cable_busy = 0;

static void iec_recalc_ports(void)
{
    unsigned int unit;

    iecbus.cpu_port = iecbus.cpu_bus & cable_iec_bus;
    for (unit = 4; unit < 8 + NUM_DISK_UNITS; unit++) {
        iecbus.cpu_port &= iecbus.drv_bus[unit];
    }
    iecbus.cpu_port &= iecbus_ext_dev_bus;      /* simlink: externes Geraet */

    iecbus.drv_port = (((iecbus.cpu_port >> 4) & 0x4) | (iecbus.cpu_port >> 7) | ((iecbus.cpu_bus << 3) & 0x80));
}

static void cable_set_line(uint8_t *state, uint8_t low,
                           void (*set)(uint8_t), void (*clr)(uint8_t))
{
    if (*state != low) {
        *state = low;
        if (low) {
            set(PARALLEL_IECCABLE);
        } else {
            clr((uint8_t)~PARALLEL_IECCABLE);
        }
    }
}

/* IEC side -> IEEE-488 side */
static void cable_to_ieee(void)
{
    unsigned int unit;
    uint8_t iec = iecbus.cpu_bus;

    for (unit = 4; unit < 8 + NUM_DISK_UNITS; unit++) {
        iec &= iecbus.drv_bus[unit];
    }
    cable_set_line(&cable_atn, (iecbus.cpu_bus & 0x10) ? 0 : 1,
                   parallel_set_atn, parallel_clr_atn);
    cable_set_line(&cable_dav, (iec & 0x40) ? 0 : 1,
                   parallel_set_dav, parallel_clr_dav);
    cable_set_line(&cable_nrfd, (iec & 0x80) ? 0 : 1,
                   parallel_set_nrfd, parallel_clr_nrfd);
}

void iec_update_ports(void)
{
    iec_recalc_ports();

    if (iecbus_ieee_cable && !cable_busy) {
        /* the IEEE-488 side may answer at once (ATN acknowledge of the SFD),
           cable_after() then only updates cable_iec_bus */
        cable_busy = 1;
        cable_to_ieee();
        cable_busy = 0;
        iec_recalc_ports();
    }

    IEC_DEBUG_PORTS();
}

/* IEEE-488 side -> IEC side */
static void cable_after(uint8_t who, int line)
{
    uint8_t b = 0xff;

    if (!(line & (PARALLEL_LINE_DAV | PARALLEL_LINE_NRFD))) {
        return;
    }
    if (parallel_dav & (uint8_t)~PARALLEL_IECCABLE) {
        b &= 0xbf;
    }
    if (parallel_nrfd & (uint8_t)~PARALLEL_IECCABLE) {
        b &= 0x7f;
    }
    if (b != cable_iec_bus) {
        cable_iec_bus = b;
        iec_update_ports();
    }
}

static const parallel_listener_t cable_listener = { NULL, cable_after };

static void cable_changed(void)
{
    unsigned int dnr;

    cable_busy = 1;
    cable_set_line(&cable_atn, 0, parallel_set_atn, parallel_clr_atn);
    cable_set_line(&cable_dav, 0, parallel_set_dav, parallel_clr_dav);
    cable_set_line(&cable_nrfd, 0, parallel_set_nrfd, parallel_clr_nrfd);
    cable_busy = 0;
    cable_iec_bus = 0xff;
    iecbus.ieee_cable_update = iecbus_ieee_cable ? iec_update_ports : NULL;

    if (iecbus_ieee_cable) {
        /* IEEE-488 drives have no IEC port, nothing else releases their slot */
        for (dnr = 0; dnr < NUM_DISK_UNITS; dnr++) {
            if (diskunit_context[dnr] != NULL
                && !drive_check_iec((int)diskunit_context[dnr]->type)) {
                iecbus.drv_bus[dnr + 8] = 0xff;
            }
        }
        parallel_listener_add(&cable_listener);
        cable_after(0, PARALLEL_LINE_DAV);
    } else {
        parallel_listener_remove(&cable_listener);
    }
    iec_update_ports();
}

void iec_update_ports_embedded(void)
{
    iec_update_ports();
}

void iec_drive_write(uint8_t data, unsigned int dnr)
{
    iecbus.drv_bus[dnr + 8] = (((data << 3) & 0x40) | ((data << 6) & ((~data ^ iecbus.cpu_bus) << 3) & 0x80));
    iecbus.drv_data[dnr + 8] = data;
    iec_update_ports();
    if (drive_ext_iec_changed) {
        drive_ext_iec_changed(dnr);  /* simlink: Ausgaben veroeffentlichen */
    }
}

/* This function must have no side effects */
uint8_t iec_drive_read(unsigned int dnr)
{
    return iecbus.drv_port;
}

iecbus_t *iecbus_drive_port(void)
{
    return &iecbus;
}

/* This function is called from ui_update_menus() */
int iec_available_busses(void)
{
    if (waw_ieee488_enabled()) {
        return IEC_BUS_IEC | IEC_BUS_IEEE;
    }

    if (cartridge_type_enabled(CARTRIDGE_IEEE488) ||
        cartridge_type_enabled(CARTRIDGE_IEEEFLASH64) ||
        iecbus_ieee_cable) {
        return IEC_BUS_IEC | IEC_BUS_IEEE;
    } else {
        return IEC_BUS_IEC;
    }
}

/* simlink: externer Rechner am IEC-Bus */
static int c64iec_active_saved = 1;

static void c64iec_ext_disconnect(int on)
{
    if (on) {
        c64iec_active_saved = c64iec_active;
        c64iec_active = 0;      /* CIA2 des C64 nicht mehr am Bus */
    } else {
        c64iec_active = c64iec_active_saved;
    }
}

/* Leitungen wie ein Schreibzugriff des C64 auf CIA2 Port A uebergeben
   (Wert wie in c64cia2.c: invertiertes PA; PA3 ATN, PA4 CLK, PA5 DATA) */
static void c64iec_ext_host_write(uint8_t pull, CLOCK clk)
{
    uint8_t pa = 0;

    if (pull & IECBUS_EXT_ATN) {
        pa |= 0x08;
    }
    if (pull & IECBUS_EXT_CLK) {
        pa |= 0x10;
    }
    if (pull & IECBUS_EXT_DATA) {
        pa |= 0x20;
    }
    (*iecbus_callback_write)((uint8_t)~pa, clk);
}

static const iecbus_ext_machine_t c64iec_ext_machine = {
    c64iec_ext_disconnect,
    c64iec_ext_host_write
};

void c64iec_init(void)
{
    iecbus_update_ports = iec_update_ports;
    iecbus_ieee_cable_hook = cable_changed;
    /* the resource is set before the machine is initialized */
    if (iecbus_ieee_cable) {
        cable_changed();
    }
    iecbus_ext_machine = &c64iec_ext_machine;
}

void c64iec_enable(int val)
{
    c64iec_active = val ? 1 : 0;
}

int c64iec_get_active_state(void)
{
    return c64iec_active;
}

/* KLUDGES: dummy to satisfy linker, unused */
uint8_t plus4tcbm_outputa[2], plus4tcbm_outputb[2], plus4tcbm_outputc[2];

void plus4tcbm_update_pa(uint8_t byte, unsigned int dnr)
{
}

void plus4tcbm_update_pb(uint8_t byte, unsigned int dnr)
{
}

void plus4tcbm_update_pc(uint8_t byte, unsigned int dnr)
{
}
