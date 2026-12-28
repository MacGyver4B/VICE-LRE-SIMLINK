/*
 * dolphindos3.c - Parallel cable emulation for drives with DD3.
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

/* #define DD3_DEBUG */

#ifdef DD3_DEBUG
#define DBG(x)  log_printf x
#else
#define DBG(x)
#endif

#include "vice.h"

#include <stdio.h>
#include <string.h>

#include "alarm.h"
#include "dolphindos3.h"
#include "drive.h"
#include "drivemem.h"
#include "drivesync.h"
#include "via.h"
#include "viad.h"
#include "via1d1541.h"
#include "drivetypes.h"
#include "iecdrive.h"
#include "lib.h"
#include "log.h"
#include "mc6821core.h"
#include "resources.h"
#include "util.h"

/*
 * - 6821 mapped to $5000-$5fff for the parallel cable
 * - 8k extra RAM at $6000-$7fff
 * - 32k DOS ROM at $8000-$ffff
 *
 * x64sc -drive8type 1541 -drive8ram6000 -drive8dd3 -kernal kernal -dos1541 1541 -parallel8 "2" -userportdevice "21" foo.d64
 */

/*
 * 1541 Switchless Multi-Speeder V3 DD3 (512KB) by Frank Eggen
 *
 * - 512 KB EPROM (AM27C040) = 8 banks of 64 KB, the selected bank is mapped
 *   1:1 to the CPU address space (EPROM offset = CPU address)
 * - 512 KB SRAM, seen through one 8 KB window: the SRAM gets no CPU A13, so
 *   $4000-$5fff and $6000-$7fff (and $8000-$9fff in EPROM banks 0-3) all show
 *   the same 8 KB
 * - SRAM A13..A18 come from 6821 PB0..PB5, which have 10K pull-ups: a pin in
 *   input mode (DDRB bit = 0) reads as 1. After reset DDRB = 0 -> bank 63.
 *
 * Address decoder (ATF16V8 "V3PIA"), EPROM bank 0-3 / 4-7:
 *
 *   $0000-$1fff  1541 (RAM, VIAs)       1541 (RAM, VIAs)
 *   $2000-$3fff  ROM                    ROM
 *   $4000-$4fff  RAM                    RAM
 *   $5000-$5fff  RAM                    PIA 6821 (parallel cable, RAM bank)
 *   $6000-$7fff  RAM                    RAM
 *   $8000-$9fff  RAM                    ROM
 *   $a000-$ffff  ROM                    ROM
 *
 * x64sc -drive8type 1541 -drive8multispeeder -multispeeder dd26.bin -parallel8 2 ...
 *
 * C128DCR / 1571 Multi-Speeder DD3 512KB (v3.3, ATF16V8 "V3_0PIA_1571"):
 * same EPROM/SRAM/PIA wiring as the 1541 board, but one memory map for all
 * eight EPROM banks (decoder ignores EPROM A17/A18):
 *
 *   $0000-$1fff  1571 (RAM, VIAs)
 *   $2000-$2fff  1571 (WD1770)
 *   $3000-$3fff  ROM
 *   $4000-$4fff  1571 (CIA / MOS5710)
 *   $5000-$5fff  PIA 6821 (parallel cable, RAM bank)
 *   $6000-$7fff  RAM (8 KB window)
 *   $8000-$ffff  ROM
 *
 * x128 -drive8type 1571cr -drive8multispeeder -multispeeder dd26-1571.bin -parallel8 2 ...
 *
 * Parallel cable of the Multi-Speeder (same wiring on both boards):
 *
 *   PIA PA0-PA7 <-> userport PB0-PB7 (open bus with pull-ups)
 *   PIA CA1     <-  userport PC2     (low pulse on every access to $dd01)
 *   PIA CA2      -> userport FLAG2   (falling edge sets the FLAG interrupt bit)
 *
 * There are two ways to emulate it:
 *
 *   -parallel8 2 (DRIVE_PC_DD3)    the simplified Dolphin DOS 3 cable: CA1 is
 *                                  a plain "signal", FLAG2 is only triggered
 *                                  by a read of port A while CA2 is in "pulse"
 *                                  mode (control register A & $28 = $28)
 *   -parallel8 5 (DRIVE_PC_MS_PIA) the real thing: CA2 is an output line, each
 *                                  high-to-low transition reaches FLAG2 (pulse,
 *                                  handshake and manual mode), CA1 is a line
 *                                  with edge detection, port A honours the DDR
 */

static uint8_t *multispeeder_rom = NULL;     /* EPROM image (64 or 512 KB) */
static size_t multispeeder_rom_size = 0;
static int multispeeder_rom_bank = 7;        /* 0..7, also selects the memory map */

static mc6821_state my6821[NUM_DISK_UNITS];

/* level of the CA2 pin as seen by FLAG2 (Multi-Speeder PIA cable) */
static int ms_pia_ca2_line[NUM_DISK_UNITS] = { 1, 1, 1, 1 };

/*-----------------------------------------------------------------------*/
/* MC6821 hooks */

static void dd3_set_pa(mc6821_state *ctx)
{
    diskunit_context_t *drv = (diskunit_context_t *)(ctx->p);
    unsigned int dnr = (unsigned int)(drv->mynumber);

    if (drv->parallel_cable == DRIVE_PC_MS_PIA) {
        /* pins in input mode are pulled high */
        parallel_cable_drive_write(DRIVE_PC_MS_PIA, (uint8_t)((~ctx->ddrA) | ctx->dataA), PARALLEL_WRITE, dnr);
        return;
    }
    parallel_cable_drive_write(DRIVE_PC_DD3, ctx->dataA, PARALLEL_WRITE, dnr);
    /* DBG(("DD3 (%d) 6821 PA WR %02x", dnr, ctx->dataA)); */
}

static uint8_t dd3_get_pa(mc6821_state *ctx)
{
    diskunit_context_t *drv = (diskunit_context_t *)(ctx->p);
    unsigned int dnr = (unsigned int)(drv->mynumber);
    uint8_t data;
    int hs = 0;

    if (drv->parallel_cable == DRIVE_PC_MS_PIA) {
        /* just the state of the bus, the handshake is done by CA2 */
        return parallel_cable_drive_read(DRIVE_PC_MS_PIA, 0);
    }

    /* output all pins that are in input mode as 1 first */
    parallel_cable_drive_write(DRIVE_PC_DD3, (uint8_t)((~ctx->ddrA) | ctx->dataA), PARALLEL_WRITE, dnr);

    /* FIXME: this is an ugly hack */
    hs = 0;
    if ((ctx->ctrlA & 0x28) == 0x28) {
        hs = 1;
    }

    data = parallel_cable_drive_read(DRIVE_PC_DD3, hs);

    DBG(("DD3 6821 PA RD %02x CTRLA %02x CA2 %02x", data, ctx->ctrlA, ctx->CA2));
    return data;
}

/* Multi-Speeder PIA cable: CA2 is wired to FLAG2 of the userport. Work out
   the level of the pin and tell the host about a high-to-low transition. */
static void ms_pia_update_ca2(mc6821_state *ctx)
{
    diskunit_context_t *drv = (diskunit_context_t *)(ctx->p);
    unsigned int dnr = (unsigned int)(drv->mynumber);
    int level;

    if (ctx->ctrlA & MC6821_CTRL_C2DDR) {
        if (ctx->ctrlA & MC6821_CTRL_C2_RESET_C2) {
            /* manual mode: CA2 follows bit 3 */
            level = (ctx->ctrlA & 0x08) ? 1 : 0;
        } else {
            /* read strobe (pulse or handshake) */
            level = ctx->CA2 ? 1 : 0;
        }
    } else {
        /* CA2 is an input: FLAG2 is pulled high */
        level = 1;
    }

    if (ms_pia_ca2_line[dnr] && !level && (drv->parallel_cable == DRIVE_PC_MS_PIA)) {
        parallel_cable_drive_write(DRIVE_PC_MS_PIA, 0, PARALLEL_HS, dnr);
    }
    ms_pia_ca2_line[dnr] = level;
}

static void dd3_set_ca2(mc6821_state *ctx)
{
    /* used for handshaking */
    DBG(("DD3 6821 CA2 WR %02x", ctx->CA2));
    ms_pia_update_ca2(ctx);
}

static void dd3_set_pb(mc6821_state *ctx)
{
    /* nothing here ? */
    DBG(("DD3 6821 PB WR %02x", ctx->dataB));
}

static uint8_t dd3_get_pb(mc6821_state *ctx)
{
    uint8_t data = 0xff; /* unconnected pins return 1 */
    DBG(("DD3 6821 PB RD %02x", data));
    return data;
}

static void dd3_set_cb2(mc6821_state *ctx)
{
    /* nothing here ? */
    DBG(("DD3 6821 CB2 WR %02x", ctx->CB2));
}

/*-----------------------------------------------------------------------*/

static void mc6821_store(diskunit_context_t *drv, uint16_t addr, uint8_t byte)
{
    int port, reg;

    port = (addr >> 1) & 1; /* rs1 */
    reg = (addr >> 0) & 1;  /* rs0 */
    mc6821core_store(&my6821[drv->mynumber], port /* rs1 */, reg /* rs0 */, byte);

    if (port == 0 && reg == 1) {
        mc6821_state *ctx = &my6821[drv->mynumber];

        /* control register A: in the read strobe modes CA2 is high unless
           strobing */
        if ((ctx->ctrlA & (MC6821_CTRL_C2DDR | MC6821_CTRL_C2_RESET_C2)) == MC6821_CTRL_C2DDR) {
            ctx->CA2 = 1;
        }
        ms_pia_update_ca2(ctx);
    }
}

static uint8_t mc6821_read(diskunit_context_t *drv, uint16_t addr)
{
    int port, reg;

    port = (addr >> 1) & 1; /* rs1 */
    reg = (addr >> 0) & 1;  /* rs0 */
    return mc6821core_read(&my6821[drv->mynumber], port /* rs1 */, reg /* rs0 */);
}

static uint8_t mc6821_peek(diskunit_context_t *drv, uint16_t addr)
{
    int port, reg;

    port = (addr >> 1) & 1; /* rs1 */
    reg = (addr >> 0) & 1;  /* rs0 */
    return mc6821core_peek(&my6821[drv->mynumber], port /* rs1 */, reg /* rs0 */);
}

/*-----------------------------------------------------------------------*/
/* Multi-Speeder memory */

/* SRAM address for a CPU access to the 8 KB window */
static inline uint8_t *ms_ram_ptr(diskunit_context_t *drv, uint16_t addr)
{
    mc6821_state *ctx = &my6821[drv->mynumber];
    /* output pins drive ORB, input pins are pulled high */
    unsigned int bank = ((ctx->dataB & ctx->ddrB) | (uint8_t)~ctx->ddrB) & 0x3f;

    return &drv->multispeeder_ram[(bank << 13) | (addr & 0x1fff)];
}

static uint8_t ms_ram_read(diskunit_context_t *drv, uint16_t addr)
{
    return drv->cpu->cpu_last_data = *ms_ram_ptr(drv, addr);
}

static uint8_t ms_ram_peek(diskunit_context_t *drv, uint16_t addr)
{
    return *ms_ram_ptr(drv, addr);
}

static void ms_ram_store(diskunit_context_t *drv, uint16_t addr, uint8_t byte)
{
    drv->cpu->cpu_last_data = byte;
    *ms_ram_ptr(drv, addr) = byte;
}

static uint8_t *ms_rom_base(void)
{
    if (multispeeder_rom_size == MULTISPEEDER_ROM_SIZE_MAX) {
        return multispeeder_rom + (multispeeder_rom_bank * MULTISPEEDER_ROM_BANK_SIZE);
    }
    return multispeeder_rom;
}

static uint8_t ms_rom_read(diskunit_context_t *drv, uint16_t addr)
{
    return drv->cpu->cpu_last_data = ms_rom_base()[addr];
}

static uint8_t ms_rom_peek(diskunit_context_t *drv, uint16_t addr)
{
    return ms_rom_base()[addr];
}

static void ms_rom_store(diskunit_context_t *drv, uint16_t addr, uint8_t byte)
{
    drv->cpu->cpu_last_data = byte;
}

/*-----------------------------------------------------------------------*/
/* Bank switching by DOS command "n@RNROM" (n = 1..8)
 *
 * On the board an ATmega328P (or, in the FPGA version, a small detector)
 * watches the drive bus. Here the bytes written to the command buffer
 * $0200-$0229 are watched: when the seven characters n @ R N R O M have been
 * stored one after another and the DOS then clears the buffer (end of the
 * command), the bank is switched - after the time the board
 * needs to flash its LED n times - and the drive is reset.
 */

#define MS_RNROM_LEN  7

static uint8_t ms_rnrom_buf[NUM_DISK_UNITS][MS_RNROM_LEN];
static alarm_t *ms_rnrom_alarm[NUM_DISK_UNITS];
static int ms_rnrom_bank[NUM_DISK_UNITS];
static int ms_rnrom_armed[NUM_DISK_UNITS];   /* command seen, waiting for its end */

static void ms_rnrom_alarm_handler(CLOCK offset, void *data)
{
    diskunit_context_t *drv = (diskunit_context_t *)data;
    unsigned int dnr = drv->mynumber;

    alarm_unset(ms_rnrom_alarm[dnr]);
    ms_rnrom_armed[dnr] = 0;
    log_message(LOG_DEFAULT, "Multi-Speeder: drive %u switches to EPROM bank %d (%d@RNROM).",
                dnr + 8, ms_rnrom_bank[dnr], ms_rnrom_bank[dnr] + 1);
    /* sets the bank, rebuilds the memory map and remembers the bank */
    resources_set_int("DriveMultiSpeederRomBank", ms_rnrom_bank[dnr]);
    multispeeder_bank_changed(ms_rnrom_bank[dnr]);
    drive_cpu_trigger_reset(dnr);
}

static void ms_cmdbuf_store(diskunit_context_t *drv, uint16_t addr, uint8_t byte)
{
    unsigned int dnr = drv->mynumber;
    uint8_t *b = ms_rnrom_buf[dnr];

    drv->cpu->cpu_last_data = byte;
    drv->drive_ram[addr & 0x7ff] = byte;

    if ((addr & 0xff) >= 0x2a) {
        return;
    }

    /* The board only sees the command when the DOS has finished it and clears
       the command buffer from $0229 down to $0200 (clrcb). The blink time
       starts then - not while the command is still being executed and the
       computer waits for the status. */
    if (ms_rnrom_armed[dnr] && (addr & 0xff) == 0 && byte == 0) {
        int bank = ms_rnrom_bank[dnr];

        ms_rnrom_armed[dnr] = 0;
        /* LED: (n) times 30 ms off + 250 ms on, then 200 ms, as the ATmega does */
        alarm_set(ms_rnrom_alarm[dnr], *drv->clk_ptr + (CLOCK)((bank + 1) * 280000 + 200000));
        return;
    }

    memmove(b, b + 1, MS_RNROM_LEN - 1);
    b[MS_RNROM_LEN - 1] = byte;
    if (b[0] >= '1' && b[0] <= '8' && memcmp(b + 1, "@RNROM", 6) == 0) {
        ms_rnrom_bank[dnr] = b[0] - '1';
        memset(b, 0, MS_RNROM_LEN);
        if (ms_rnrom_alarm[dnr] == NULL) {
            char *name = lib_msprintf("MSRNROM%u", dnr);

            ms_rnrom_alarm[dnr] = alarm_new(drv->cpu->alarm_context, name, ms_rnrom_alarm_handler, drv);
            lib_free(name);
        }
        ms_rnrom_armed[dnr] = 1;
        /* fallback for a DOS that does not clear the buffer: 5 s */
        alarm_set(ms_rnrom_alarm[dnr], *drv->clk_ptr + (CLOCK)5000000);
    }
}

/*-----------------------------------------------------------------------*/
/* MeGALoDOS V1.42F by Thomas Linke, DOS slot "SuperRAM DOS DD"
 *
 * Built from the manual (Handbuch MeGALoDOS V1.42F, "Speicherbelegung"), not
 * from the CPLD equations, which are not published:
 *
 *   $0000-$07ff  2 KB drive RAM                 (1541)
 *   $0800-$0fff  2 KB additional RAM
 *   $1000-$17ff  control registers, write only
 *   $1800-$1fff  VIAs                           (1541)
 *   $3000-$3fff  4 KB additional RAM
 *   $4000-$5fff  track buffer bank: one of 64 RAM banks of 8 KB
 *   $6000-$7fff  flash bank: one of 64 flash banks of 8 KB
 *   $8000-$9fff  8 KB RAM
 *   $a000-$ffff  flash banks $1d, $1e, $1f
 *
 *   write $1000/$1080  track buffer bank off/on
 *   write $1100/$1180  flash bank off/on
 *   write $1200/$1280  2 MHz off/on (not emulated, logged)
 *   write $1300/$1380  ramdisks off/on (not emulated)
 *   write $1500        track buffer bank number (6 bits)
 *   write $1600        flash bank number (6 bits)
 *
 * Not documented and therefore chosen pessimistically: after a reset both
 * windows are off and the bank numbers are 0; a window that is off reads
 * open bus (high byte of the address) and ignores writes. Writes to flash are
 * ignored. Bank numbers $3d-$3f are plain RAM banks here.
 *
 * x64sc -drive8type 1541 -drive8multispeeder -megalodos -multispeeder flash.bin -parallel8 1 ...
 */

#define MEGA_FLASH_BANK_SIZE  0x2000
/* first flash bank of the DOS at $a000-$ffff (DriveMegalodosDosBank):
   $18 MeGALoDOS V12 K27, $1d DolphinDos26ML */
static int mega_dos_bank = 0x18;
#define MEGA_DOS_BANK         mega_dos_bank
/* $1280 switches to 2 MHz (DriveMegalodos2MHz) */
static int mega_2mhz = 1;

static int megalodos_mode = 0;

static struct {
    uint8_t tb_on, fl_on, tbank, fbank, mhz2;
    uint64_t dsh, esh;          /* GCR coder: read / write shift register */
    int dcnt, ebits;
    uint8_t ram8k[0x2000];      /* $8000-$9fff */
    uint8_t ram4k[0x1000];      /* $3000-$3fff */
    uint8_t ram2k[0x0800];      /* $0800-$0fff */
} mega[NUM_DISK_UNITS];

void megalodos_set_mode(int on)
{
    megalodos_mode = on;
}

void megalodos_set_dos_bank(int bank)
{
    mega_dos_bank = bank;
}

void megalodos_set_2mhz(int on)
{
    mega_2mhz = on;
}

/* GCR coder (CPLD V12): behaviour derived from the manual and from the way
   MeGALoDOS V12 uses it. Every read of $1c01 shifts a GCR byte in, $1000 shows
   the byte completed by it; $1740 takes a data byte, $1080 returns the next
   GCR byte. Invalid GCR codes read as 0 here (unknown on the real board). */
static const uint8_t mega_enc[16] = {
    10, 11, 18, 19, 14, 15, 22, 23, 9, 25, 26, 27, 13, 29, 30, 21
};

static uint8_t mega_dec(unsigned int g)
{
    int i;
    for (i = 0; i < 16; i++) {
        if (mega_enc[i] == (g & 0x1f)) {
            return (uint8_t)i;
        }
    }
    return 0;
}

static uint8_t mega_via2_read(diskunit_context_t *drv, uint16_t addr)
{
    uint8_t v = via2d_read(drv, addr);
    if ((addr & 0x0f) == 1) {
        unsigned int d = drv->mynumber;
        mega[d].dsh = (mega[d].dsh << 8) | v;
        mega[d].dcnt = mega[d].dcnt % 5 + 1;
    }
    return v;
}

static uint8_t mega_coder_peek(diskunit_context_t *drv, uint16_t addr)
{
    unsigned int d = drv->mynumber;
    if ((addr >> 8) != 0x10) {
        return (uint8_t)(addr >> 8);
    }
    if (addr & 0x80) {
        int n = mega[d].ebits;
        return n >= 8 ? (uint8_t)(mega[d].esh >> (n - 8)) : (uint8_t)(mega[d].esh << (8 - n));
    } else {
        int k = mega[d].dcnt;       /* 2..5: byte k-2, bits 10(k-2).. */
        unsigned int g;
        if (k < 2) {
            return 0;
        }
        g = (unsigned int)(mega[d].dsh >> (8 * k - 10 * (k - 1))) & 0x3ff;
        return (uint8_t)((mega_dec(g >> 5) << 4) | mega_dec(g));
    }
}

static uint8_t mega_coder_read(diskunit_context_t *drv, uint16_t addr)
{
    unsigned int d = drv->mynumber;
    uint8_t v = mega_coder_peek(drv, addr);
    if ((addr >> 8) == 0x10 && (addr & 0x80)) {
        mega[d].ebits = mega[d].ebits > 8 ? mega[d].ebits - 8 : 0;
    }
    return drv->cpu->cpu_last_data = v;
}

static void mega_reg_store(diskunit_context_t *drv, uint16_t addr, uint8_t byte)
{
    unsigned int dnr = drv->mynumber;
    uint8_t on = (addr & 0x80) ? 1 : 0;

    drv->cpu->cpu_last_data = byte;
    switch ((addr >> 8) & 7) {
        case 0:
            mega[dnr].tb_on = on;
            break;
        case 1:
            mega[dnr].fl_on = on;
            break;
        case 2:
            if (on != mega[dnr].mhz2 && mega_2mhz) {
                drivesync_set_1571(drv, on);
            }
            mega[dnr].mhz2 = on;
            break;
        case 5:
            mega[dnr].tbank = byte & 0x3f;
            break;
        case 6:
            mega[dnr].fbank = byte & 0x3f;
            break;
        case 7:
            if ((addr & 0xff) == 0x40) {
                mega[dnr].esh = (mega[dnr].esh << 10) | (mega_enc[byte >> 4] << 5) | mega_enc[byte & 15];
                mega[dnr].ebits += 10;
            } else if ((addr & 0xff) == 0x80) {
                mega[dnr].dcnt = mega[dnr].ebits = 0;
            }
            break;
        case 3:
            if (on) {
                log_message(LOG_DEFAULT, "MeGALoDOS: RAM disk 3/4 switched on (not emulated).");
            }
            break;
        default:
            break;
    }
}

static uint8_t mega_tb_peek(diskunit_context_t *drv, uint16_t addr)
{
    unsigned int dnr = drv->mynumber;

    if (!mega[dnr].tb_on) {
        return (uint8_t)(addr >> 8);
    }
    return drv->multispeeder_ram[((unsigned int)mega[dnr].tbank << 13) | (addr & 0x1fff)];
}

static uint8_t mega_tb_read(diskunit_context_t *drv, uint16_t addr)
{
    return drv->cpu->cpu_last_data = mega_tb_peek(drv, addr);
}

static void mega_tb_store(diskunit_context_t *drv, uint16_t addr, uint8_t byte)
{
    unsigned int dnr = drv->mynumber;

    drv->cpu->cpu_last_data = byte;
    if (mega[dnr].tb_on) {
        drv->multispeeder_ram[((unsigned int)mega[dnr].tbank << 13) | (addr & 0x1fff)] = byte;
    }
}

static uint8_t mega_fl_peek(diskunit_context_t *drv, uint16_t addr)
{
    unsigned int dnr = drv->mynumber;

    if (!mega[dnr].fl_on) {
        return (uint8_t)(addr >> 8);
    }
    return multispeeder_rom[((unsigned int)mega[dnr].fbank * MEGA_FLASH_BANK_SIZE) | (addr & 0x1fff)];
}

static uint8_t mega_fl_read(diskunit_context_t *drv, uint16_t addr)
{
    return drv->cpu->cpu_last_data = mega_fl_peek(drv, addr);
}

static uint8_t mega_dos_peek(diskunit_context_t *drv, uint16_t addr)
{
    return multispeeder_rom[MEGA_DOS_BANK * MEGA_FLASH_BANK_SIZE + (addr - 0xa000)];
}

static uint8_t mega_dos_read(diskunit_context_t *drv, uint16_t addr)
{
    return drv->cpu->cpu_last_data = mega_dos_peek(drv, addr);
}

#define MEGA_RAM(name, field, mask)                                               \
    static uint8_t name##_peek(diskunit_context_t *drv, uint16_t addr)            \
    {                                                                             \
        return mega[drv->mynumber].field[addr & (mask)];                          \
    }                                                                             \
    static uint8_t name##_read(diskunit_context_t *drv, uint16_t addr)            \
    {                                                                             \
        return drv->cpu->cpu_last_data = mega[drv->mynumber].field[addr & (mask)]; \
    }                                                                             \
    static void name##_store(diskunit_context_t *drv, uint16_t addr, uint8_t byte) \
    {                                                                             \
        drv->cpu->cpu_last_data = byte;                                           \
        mega[drv->mynumber].field[addr & (mask)] = byte;                          \
    }

MEGA_RAM(mega_ram8k, ram8k, 0x1fff)
MEGA_RAM(mega_ram4k, ram4k, 0x0fff)
MEGA_RAM(mega_ram2k, ram2k, 0x07ff)

static void megalodos_reset(diskunit_context_t *drv)
{
    unsigned int dnr = drv->mynumber;

    mega[dnr].tb_on = 0;
    mega[dnr].fl_on = 0;
    mega[dnr].tbank = 0;
    mega[dnr].fbank = 0;
    if (mega[dnr].mhz2) {
        drivesync_set_1571(drv, 0);
    }
    mega[dnr].dcnt = mega[dnr].ebits = 0;
    mega[dnr].mhz2 = 0;
}

static int megalodos_mem_init(diskunit_context_t *drv)
{
    drivecpud_context_t *cpud = drv->cpud;

    if (multispeeder_rom == NULL || multispeeder_rom_size != MULTISPEEDER_ROM_SIZE_MAX) {
        log_error(LOG_DEFAULT, "MeGALoDOS: needs a 512 KB flash image (-multispeeder <name>).");
        return -1;
    }
    if (drv->multispeeder_ram == NULL) {
        drv->multispeeder_ram = lib_calloc(1, MULTISPEEDER_RAM_SIZE);
    }
    drivemem_set_func(cpud, 0x08, 0x10, mega_ram2k_read, mega_ram2k_store, mega_ram2k_peek, NULL, 0);
    drivemem_set_func(cpud, 0x10, 0x18, mega_coder_read, mega_reg_store, mega_coder_peek, NULL, 0);
    drivemem_set_func(cpud, 0x1c, 0x20, mega_via2_read, via2d_store, via2d_peek, NULL, 0);
    drivemem_set_func(cpud, 0x30, 0x40, mega_ram4k_read, mega_ram4k_store, mega_ram4k_peek, NULL, 0);
    drivemem_set_func(cpud, 0x40, 0x60, mega_tb_read, mega_tb_store, mega_tb_peek, NULL, 0);
    drivemem_set_func(cpud, 0x60, 0x80, mega_fl_read, ms_rom_store, mega_fl_peek, NULL, 0);
    drivemem_set_func(cpud, 0x80, 0xa0, mega_ram8k_read, mega_ram8k_store, mega_ram8k_peek, NULL, 0);
    drivemem_set_func(cpud, 0xa0, 0x100, mega_dos_read, ms_rom_store, mega_dos_peek,
                      &multispeeder_rom[MEGA_DOS_BANK * MEGA_FLASH_BANK_SIZE], 0xa000fffd);
    log_message(LOG_DEFAULT, "MeGALoDOS: drive %u uses the SuperRAM DOS DD memory map.", drv->mynumber + 8);
    return 0;
}

static void multispeeder_mem_init(diskunit_context_t *drv, unsigned int type)
{
    drivecpud_context_t *cpud = drv->cpud;
    uint8_t *rom;
    int is1571;

    if (megalodos_mode && megalodos_mem_init(drv) == 0) {
        return;
    }

    switch (type) {
    case DRIVE_TYPE_1540:
    case DRIVE_TYPE_1541:
    case DRIVE_TYPE_1541II:
        is1571 = 0;
        break;
    case DRIVE_TYPE_1570:
    case DRIVE_TYPE_1571:
    case DRIVE_TYPE_1571CR:
        is1571 = 1;
        break;
    default:
        return;
    }

    if (drv->multispeeder_ram == NULL) {
        drv->multispeeder_ram = lib_calloc(1, MULTISPEEDER_RAM_SIZE);
    }
    if (multispeeder_rom == NULL) {
        /* no image loaded: empty EPROM */
        multispeeder_rom = lib_malloc(MULTISPEEDER_ROM_BANK_SIZE);
        memset(multispeeder_rom, 0xff, MULTISPEEDER_ROM_BANK_SIZE);
        multispeeder_rom_size = MULTISPEEDER_ROM_BANK_SIZE;
    }
    rom = ms_rom_base();

    /* command buffer page: watch for "n@RNROM" */
    memset(ms_rnrom_buf[drv->mynumber], 0, MS_RNROM_LEN);
    drivemem_set_func(cpud, 0x02, 0x03, NULL, ms_cmdbuf_store, NULL, &drv->drive_ram[0x0200], 0);

    if (is1571) {
        drivemem_set_func(cpud, 0x30, 0x40, ms_rom_read, ms_rom_store, ms_rom_peek, &rom[0x3000], 0x30003ffd);
        drivemem_set_func(cpud, 0x50, 0x60, mc6821_read, mc6821_store, mc6821_peek, NULL, 0);
        drivemem_set_func(cpud, 0x60, 0x80, ms_ram_read, ms_ram_store, ms_ram_peek, NULL, 0);
        drivemem_set_func(cpud, 0x80, 0x100, ms_rom_read, ms_rom_store, ms_rom_peek, &rom[0x8000], 0x8000fffd);
        return;
    }

    drivemem_set_func(cpud, 0x20, 0x40, ms_rom_read, ms_rom_store, ms_rom_peek, &rom[0x2000], 0x20003ffd);
    drivemem_set_func(cpud, 0x40, 0x80, ms_ram_read, ms_ram_store, ms_ram_peek, NULL, 0);
    if (multispeeder_rom_bank >= 4) {
        drivemem_set_func(cpud, 0x50, 0x60, mc6821_read, mc6821_store, mc6821_peek, NULL, 0);
        drivemem_set_func(cpud, 0x80, 0x100, ms_rom_read, ms_rom_store, ms_rom_peek, &rom[0x8000], 0x8000fffd);
    } else {
        drivemem_set_func(cpud, 0x80, 0xa0, ms_ram_read, ms_ram_store, ms_ram_peek, NULL, 0);
        drivemem_set_func(cpud, 0xa0, 0x100, ms_rom_read, ms_rom_store, ms_rom_peek, &rom[0xa000], 0xa000fffd);
    }
}

/* load a 64 KB (one bank) or 512 KB (whole EPROM) image */
int multispeeder_load(const char *name)
{
    uint8_t *buf;
    size_t size;

    if (util_check_null_string(name)) {
        return 0;
    }

    buf = lib_malloc(MULTISPEEDER_ROM_SIZE_MAX);
    size = MULTISPEEDER_ROM_SIZE_MAX;
    if (util_file_load(name, buf, size, 0) < 0) {
        size = MULTISPEEDER_ROM_BANK_SIZE;
        if (util_file_load(name, buf, size, 0) < 0) {
            log_error(LOG_DEFAULT, "Multi-Speeder: cannot load ROM image '%s' (must be 64 KB or 512 KB).", name);
            lib_free(buf);
            return -1;
        }
    }
    lib_free(multispeeder_rom);
    multispeeder_rom = buf;
    multispeeder_rom_size = size;
    log_message(LOG_DEFAULT, "Multi-Speeder: loaded %u KB ROM image '%s'.", (unsigned int)(size >> 10), name);
    return 0;
}

void multispeeder_set_rom_bank(int bank)
{
    multispeeder_rom_bank = bank & 7;
}

void multispeeder_shutdown(void)
{
    int dnr;

    for (dnr = 0; dnr < NUM_DISK_UNITS; dnr++) {
        if (diskunit_context[dnr] != NULL) {
            lib_free(diskunit_context[dnr]->multispeeder_ram);
            diskunit_context[dnr]->multispeeder_ram = NULL;
        }
    }
    lib_free(multispeeder_rom);
    multispeeder_rom = NULL;
    multispeeder_rom_size = 0;
}

/*-----------------------------------------------------------------------*/

/* gets called by host parallel_cable_cpu_pulse() */
void dd3_set_signal(diskunit_context_t *drv)
{
    /* only call if this drive has the dd3 parallel cable */
    if (drv->parallel_cable != DRIVE_PC_DD3) {
        return;
    }
/*    DBG(("DD3 (%d) 6821 SIGNAL\n", dnr)); */
    mc6821core_set_signal(&my6821[drv->mynumber], MC6821_SIGNAL_CA1);
}

/* gets called by host parallel_cable_cpu_pulse(): level of userport PC2,
   which is wired to CA1 */
void ms_pia_set_ca1(diskunit_context_t *drv, int level)
{
    if (drv->parallel_cable != DRIVE_PC_MS_PIA) {
        return;
    }
    if (!drv->dolphindos3 && !drv->multispeeder) {
        return;
    }
    /* may end a CA2 handshake strobe, the hook updates the line */
    mc6821core_set_ca1(&my6821[drv->mynumber], level);
}

/* CAUTION: gets called no matter if dd3 is enabled or not */
void dd3_init(diskunit_context_t *drv)
{
    if (!drv->dolphindos3 && !drv->multispeeder) {
        return;
    }
    my6821[drv->mynumber].p = (void*)drv;
    my6821[drv->mynumber].CA1 = 1;  /* PC2 idles high */
    my6821[drv->mynumber].set_pa = dd3_set_pa;
    my6821[drv->mynumber].set_pb = dd3_set_pb;
    my6821[drv->mynumber].get_pa = dd3_get_pa;
    my6821[drv->mynumber].get_pb = dd3_get_pb;
    my6821[drv->mynumber].set_ca2 = dd3_set_ca2;
    my6821[drv->mynumber].set_cb2 = dd3_set_cb2;
}

/* CAUTION: gets called no matter if dd3 is enabled or not */
void dd3_reset(diskunit_context_t *drv)
{
    if (!drv->dolphindos3 && !drv->multispeeder) {
        return;
    }
    megalodos_reset(drv);
    mc6821core_reset(&my6821[drv->mynumber]);
    /* all lines are inputs now: FLAG2 is pulled high */
    ms_pia_ca2_line[drv->mynumber] = 1;
}

/* CAUTION: gets called no matter if dd3 is enabled or not */
void dd3_mem_init(struct diskunit_context_s *drv, unsigned int type)
{
    drivecpud_context_t *cpud = drv->cpud;

    if (drv->multispeeder) {
        multispeeder_mem_init(drv, type);
        return;
    }

    if (!drv->dolphindos3) {
        return;
    }

    /* Setup parallel cable */
    switch (type) {
    case DRIVE_TYPE_1540:
    case DRIVE_TYPE_1541:
    case DRIVE_TYPE_1541II:
    case DRIVE_TYPE_1570:
    case DRIVE_TYPE_1571:
    case DRIVE_TYPE_1571CR:
        drivemem_set_func(cpud, 0x50, 0x60, mc6821_read, mc6821_store, mc6821_peek, NULL, 0);
        break;
    default:
        break;
    }
}
