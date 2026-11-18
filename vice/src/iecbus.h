
/*! \file iecbus.h
 *
 *  \brief IEC bus handling.
 *
 *  \author Andreas Boose <viceteam@t-online.de>
 */

/*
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

#ifndef VICE_IECBUS_H
#define VICE_IECBUS_H

#include "types.h"

#define IECBUS_NUM 16

#define IECBUS_STATUS_TRUEDRIVE      0
#define IECBUS_STATUS_DRIVETYPE      1
#define IECBUS_STATUS_IECDEVICE      2
#define IECBUS_STATUS_TRAPDEVICE     3

/*!
 *
 */
enum {
    IECBUS_DEVICE_READ_DATA  = 0x01,
    IECBUS_DEVICE_READ_CLK   = 0x04,
    IECBUS_DEVICE_READ_ATN   = 0x80,

    IECBUS_DEVICE_ATNA       = 0x10,

    IECBUS_DEVICE_WRITE_CLK  = 0x40,
    IECBUS_DEVICE_WRITE_DATA = 0x80
};

typedef struct iecbus_s {
    /*!
     * the drive output ports as described by the
     * IECBUS_DEVICE_WRITE_... macros
     */
    uint8_t drv_bus[IECBUS_NUM];

    /*! the drive output ports as seen by the drive */
    uint8_t drv_data[IECBUS_NUM];

    /*!
     * the drive input ports, as seen by the drive
     * and also by the IECBUS_DEVICE_READ_... macros
     */
    uint8_t drv_port;

    /*!
     * the computer output ports as described by the
     * IECBUS_DEVICE_WRITE_... macros
    */
    uint8_t cpu_bus;

    /*! the computer output ports as seen by the computer */
    uint8_t cpu_port;

    /*! \todo document */
    uint8_t iec_fast_1541;

    /*!
     * fast serial outputs of the drive (1570/1571/1581: CIA SP on DATA),
     * ANDed into drv_bus, 0xff when not driven
     */
    uint8_t drv_fast[IECBUS_NUM];

    /*! set while the IEC-IEEE cable is used: updates the ports and the
        cable; drives call it after changing their lines on the fast path */
    void (*ieee_cable_update)(void);
} iecbus_t;

extern iecbus_t iecbus;

iecbus_t *iecbus_drive_port(void);

void iecbus_init(void);
void iecbus_cpu_undump(uint8_t data);
void iecbus_status_set(unsigned int type, unsigned int unit, unsigned int enable);

extern uint8_t (*iecbus_callback_read)(CLOCK);
extern void (*iecbus_callback_write)(uint8_t, CLOCK);

uint8_t iecbus_device_read(void);
int iecbus_device_write(unsigned int unit, uint8_t data);

extern void (*iecbus_update_ports)(void);

/* IEC bus connected to the IEEE-488 bus by a cable (resource IECIEEECable,
   0 = none, 1 = ATN, CLK-DAV, DATA-NRFD); the machine sets the hook */
extern int iecbus_ieee_cable;
extern void (*iecbus_ieee_cable_hook)(void);
void iecbus_ieee_cable_set(int val);

/* simlink: externer Rechner am IEC-Bus (iecbus/iecbus-simlink.c) */
extern int iecbus_ext_active;
void iecbus_ext_drive_changed(unsigned int dnr);
/* Fast Serial (Byte ueber das Schieberegister) eines Laufwerks an den
   externen Rechner; Rechner -> Laufwerke ueber den Zeiger (gesetzt von
   c64fastiec_init/c128fastiec_init) */
void iecbus_ext_fast_drive_write(uint8_t data, unsigned int dnr);
extern void (*iecbus_ext_fast_host_write)(uint8_t data);

/* Leitungen des externen Rechners (1 = Leitung gezogen, wie simlink) */
#define IECBUS_EXT_ATN   0x01
#define IECBUS_EXT_CLK   0x02
#define IECBUS_EXT_DATA  0x04

/* von der Maschine bereitgestellt (z. B. c64iec.c) */
typedef struct iecbus_ext_machine_s {
    /* eigenen Rechner vom IEC-Bus trennen (1) bzw. wieder verbinden (0) */
    void (*disconnect)(int on);
    /* Leitungen des externen Rechners ueber den normalen Schreibweg
       (iecbus_callback_write) auf den Bus legen */
    void (*host_write)(uint8_t pull, CLOCK clk);
} iecbus_ext_machine_t;

extern const iecbus_ext_machine_t *iecbus_ext_machine;
void iecbus_ext_reset(void);

/* simlink: externes Geraet am IEC-Bus, der eigene Rechner bleibt am Bus
   (Ressource IECSimlinkDevice). Leitungen des Geraets im drv_bus-Format:
   0x40 CLK, 0x80 DATA, 1 = frei. Die Maschine rechnet sie in
   iec_update_ports() mit ein. */
extern int iecbus_ext_device;
extern uint8_t iecbus_ext_dev_bus;
/* vom Schreibweg des Rechners nach jeder Aenderung aufgerufen */
void iecbus_ext_host_changed(CLOCK clk);
/* Lese-/Schreibweg neu waehlen (mit externem Geraet immer der allgemeine) */
void iecbus_ext_update_callbacks(void);
int iecbus_simlink_is_xdrive(void);
int iecbus_simlink_resources_init(void);
void iecbus_simlink_resources_shutdown(void);
int iecbus_simlink_cmdline_options_init(void);

#endif
