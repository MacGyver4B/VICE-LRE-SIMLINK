/*
 * pethrt.c - HRT Super-Res graphics board (High-Res Technologies, Toronto)
 *
 * Written by
 *  Claude (natas) for Stefan "natas"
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

/*
 * The HRT Super-Res board (1984/85) sits in the 6502 socket of a PET with a
 * 12" monitor (8032/8096/SuperPET). It has its own 64 KiB of DRAM and its
 * own 6545 CRTC (row/column addressing). Its picture is mixed into the
 * PET video signal; the PET CRTC stays the timing master.
 *
 * Registers (from the 6809 sources and the 6502 driver on the HRT disk):
 *
 *  $EA80  Y, bits 0-7
 *  $EA81  bit 7 = Y bit 8, bits 0-6 = X/8 (byte column, 128 bytes/line)
 *  $EA82  data byte at (Y, X/8), MSB = leftmost pixel, read/write
 *  $EA83  bit 0 = PET text on, bit 1 = graphics on
 *  $EB80  6545 register index
 *  $EB81  6545 register data
 *  $EB82  "sync" - here: realign the board picture with the PET picture
 *  $EB83  "shift" - every access moves the picture one pixel to the right
 *
 * Only 80 column machines (12" monitor, 60 Hz editor): the driver and the
 * demo disk are for them; nothing is known about the 40 column version.
 *
 * Mid-level emulation: the picture is drawn into the PET raster line through
 * the CRTC hires callback. From the board's 6545 only the window registers
 * are used (R1 width/16, R6 height/8, R12 start row, R13 start column, R9)
 * plus R0/R4/R5/R9 for the frame length, which lets the picture drift
 * vertically against the PET picture as on the real board (used by the
 * driver's frame adjust routine). R2/R3/R7 (sync) are not connected.
 */

#include "vice.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "cartio.h"
#include "cmdline.h"
#include "crtc.h"
#include "crtctypes.h"
#include "lib.h"
#include "log.h"
#include "monitor.h"
#include "pethrt.h"
#include "petmem.h"
#include "pets.h"
#include "resources.h"
#include "types.h"
#include "uiapi.h"

#define HRT_RAM_SIZE 0x10000

int pethrt_enabled = 0;

static log_t pethrt_log = LOG_DEFAULT;

static uint8_t *hrt_ram = NULL;

static uint8_t hrt_ylo;         /* $EA80 */
static uint8_t hrt_xhi;         /* $EA81 */
static uint8_t hrt_ctrl = 1;    /* $EA83, text on after power-up */
static uint8_t hrt_crtc_idx;    /* $EB80 */
static uint8_t hrt_crtc[32];    /* 6545 registers */

/* The HRT driver is for 60 Hz machines. VICE's 80 column models start with
   the 50 Hz editor; enabling the board selects the 60 Hz one instead and
   disabling restores the previous one (only if nobody changed it since). */
#define HRT_EDITOR_50HZ "edit-4-80-b-50Hz.901474-04.bin"
#define HRT_EDITOR_60HZ "edit-4-80-b-60Hz.901474-03.bin"
static int hrt_editor_switched = 0;

static int hrt_xoff;            /* pixels, from $EB83 */
static int hrt_yoff;            /* raster lines, from the frame drift */
static int hrt_last_y = -1;

static int pethrt_activate(void);
static int pethrt_deactivate(void);
static void pethrt_DRAW(uint8_t *p, int xstart, int xend, int scr_rel, int ymod8);

/* ------------------------------------------------------------------------- */

static unsigned int hrt_addr(void)
{
    return ((unsigned int)hrt_ylo << 8) | hrt_xhi;
}

static uint8_t read_hrt_ea(uint16_t addr)
{
    switch (addr & 3) {
        case 0:
            return hrt_ylo;
        case 1:
            return hrt_xhi;
        case 2:
            return hrt_ram[hrt_addr()];
        default:
            return hrt_ctrl;
    }
}

static uint8_t peek_hrt_ea(uint16_t addr)
{
    return read_hrt_ea(addr);
}

static void store_hrt_ea(uint16_t addr, uint8_t value)
{
    switch (addr & 3) {
        case 0:
            hrt_ylo = value;
            break;
        case 1:
            hrt_xhi = value;
            break;
        case 2:
            hrt_ram[hrt_addr()] = value;
            break;
        default:
            hrt_ctrl = value;
            break;
    }
}

/* Length of one board line in board pixels: (R0 + 1) clocks of 16 pixels
   (800 with the driver's table). The board runs freely next to the PET
   picture, so its picture wraps around after one line. */
static int hrt_line_pixels(void)
{
    return (hrt_crtc[0] + 1) * 16;
}

static void hrt_shift(void)
{
    hrt_xoff = (hrt_xoff + 1) % hrt_line_pixels();
}

static uint8_t read_hrt_eb(uint16_t addr)
{
    switch (addr & 3) {
        case 0:
            return hrt_crtc_idx;
        case 1:
            return hrt_crtc[hrt_crtc_idx & 0x1f];
        case 2:
            return 0xff;
        default:
            hrt_shift();
            return 0xff;
    }
}

static uint8_t peek_hrt_eb(uint16_t addr)
{
    switch (addr & 3) {
        case 0:
            return hrt_crtc_idx;
        case 1:
            return hrt_crtc[hrt_crtc_idx & 0x1f];
        default:
            return 0xff;
    }
}

static void store_hrt_eb(uint16_t addr, uint8_t value)
{
    switch (addr & 3) {
        case 0:
            hrt_crtc_idx = value & 0x1f;
            break;
        case 1:
            hrt_crtc[hrt_crtc_idx & 0x1f] = value;
            break;
        case 2:
            hrt_xoff = 0;
            hrt_yoff = 0;
            break;
        default:
            hrt_shift();
            break;
    }
}

static int pethrt_dump(void)
{
    int i;

    mon_out("Address Y=%d X/8=%d (latch $%02x $%02x), control $%02x (text %s, graphics %s)\n",
            hrt_ylo | ((hrt_xhi & 0x80) << 1), hrt_xhi & 0x7f, hrt_ylo, hrt_xhi,
            hrt_ctrl, (hrt_ctrl & 1) ? "on" : "off", (hrt_ctrl & 2) ? "on" : "off");
    mon_out("6545:");
    for (i = 0; i < 18; i++) {
        mon_out(" %02x", hrt_crtc[i]);
    }
    mon_out("\nWindow %d x %d at start row %d col %d, offset x %d y %d\n",
            hrt_crtc[1] * 16, hrt_crtc[6] * (hrt_crtc[9] + 1),
            hrt_crtc[12], hrt_crtc[13], hrt_xoff, hrt_yoff);
    return 0;
}

static io_source_t pethrt_ea_device = {
    "PETHRT EA80",        /* name of the device */
    IO_DETACH_RESOURCE,   /* use resource to detach the device when involved in a read-collision */
    "PETHRT",             /* resource to set to '0' */
    0xea80, 0xea83, 0x03, /* range for the device, regs:$ea80-$ea83 */
    1,                    /* read is always valid */
    store_hrt_ea,         /* store function */
    NULL,                 /* NO poke function */
    read_hrt_ea,          /* read function */
    peek_hrt_ea,          /* peek function */
    pethrt_dump,          /* device state information dump function */
    IO_CART_ID_NONE,      /* not a cartridge */
    IO_PRIO_NORMAL,       /* normal priority */
    0,                    /* insertion order, gets filled in by the registration function */
    IO_MIRROR_NONE        /* NO mirroring */
};

static io_source_t pethrt_eb_device = {
    "PETHRT EB80",        /* name of the device */
    IO_DETACH_RESOURCE,   /* use resource to detach the device when involved in a read-collision */
    "PETHRT",             /* resource to set to '0' */
    0xeb80, 0xeb83, 0x03, /* range for the device, regs:$eb80-$eb83 */
    1,                    /* read is always valid */
    store_hrt_eb,         /* store function */
    NULL,                 /* NO poke function */
    read_hrt_eb,          /* read function */
    peek_hrt_eb,          /* peek function */
    pethrt_dump,          /* device state information dump function */
    IO_CART_ID_NONE,      /* not a cartridge */
    IO_PRIO_NORMAL,       /* normal priority */
    0,                    /* insertion order, gets filled in by the registration function */
    IO_MIRROR_NONE        /* NO mirroring */
};

static io_source_list_t *pethrt_ea_list_item = NULL;
static io_source_list_t *pethrt_eb_list_item = NULL;

/* ------------------------------------------------------------------------- */

/* Boards that cannot be used together with the HRT board. They are looked
   up by resource name at run time, so no build dependency exists (LRE lives
   in its own branch). LRE and HRT both sit in the 6502 socket; DWW uses
   $EB00-$EBFF and, like HRE, the single CRTC hires callback. */
static const struct {
    const char *resource;
    const char *name;
} hrt_conflicts[] = {
    { "PETLRE", "PET 2001 LRE" },
    { "PETDWW", "PET DWW hi-res graphics" },
    { "PETHRE", "PET HRE hi-res graphics" },
    { NULL, NULL }
};

/** \brief  Name of an enabled board that excludes the HRT board, or NULL */
const char *pethrt_conflicting_board(void)
{
    int i, v;

    for (i = 0; hrt_conflicts[i].resource != NULL; i++) {
        if (resources_get_int(hrt_conflicts[i].resource, &v) == 0 && v) {
            return hrt_conflicts[i].name;
        }
    }
    return NULL;
}

static int set_pethrt_enabled(int value, void *param)
{
    int val = value ? 1 : 0;

    if (pethrt_enabled == val) {
        return 0;
    }

    if (val) {
        const char *other = pethrt_conflicting_board();

        if (other != NULL) {
            ui_error("Cannot enable HRT Super-Res: %s is enabled.\n"
                     "Only one of these boards can be used at a time.", other);
            log_message(pethrt_log, "Cannot enable HRT: %s is enabled.", other);
            return -1;
        }
        if (pethrt_activate() < 0) {
            return -1;
        }
        {
            const char *ed = NULL;

            if (resources_get_string("EditorName", &ed) == 0 && ed != NULL
                && strcmp(ed, HRT_EDITOR_50HZ) == 0) {
                if (resources_set_string("EditorName", HRT_EDITOR_60HZ) == 0) {
                    hrt_editor_switched = 1;
                    log_message(pethrt_log, "Editor ROM set to %s (60 Hz, as the HRT driver"
                                " expects); takes effect at the next reset.", HRT_EDITOR_60HZ);
                }
            }
        }
        pethrt_ea_list_item = io_source_register(&pethrt_ea_device);
        pethrt_eb_list_item = io_source_register(&pethrt_eb_device);
        pethrt_enabled = 1;
        crtc_set_hires_draw_callback(pethrt_DRAW);
    } else {
        crtc_set_hires_draw_callback(NULL);
        io_source_unregister(pethrt_ea_list_item);
        io_source_unregister(pethrt_eb_list_item);
        pethrt_ea_list_item = NULL;
        pethrt_eb_list_item = NULL;
        pethrt_deactivate();
        pethrt_enabled = 0;
        if (hrt_editor_switched) {
            const char *ed = NULL;

            if (resources_get_string("EditorName", &ed) == 0 && ed != NULL
                && strcmp(ed, HRT_EDITOR_60HZ) == 0) {
                resources_set_string("EditorName", HRT_EDITOR_50HZ);
                log_message(pethrt_log, "Editor ROM set back to %s.", HRT_EDITOR_50HZ);
            }
            hrt_editor_switched = 0;
        }
    }
    return 0;
}

static const resource_int_t resources_int[] = {
    { "PETHRT", 0, RES_EVENT_SAME, NULL,
      &pethrt_enabled, set_pethrt_enabled, NULL },
    RESOURCE_INT_LIST_END
};

int pethrt_resources_init(void)
{
    return resources_register_int(resources_int);
}

void pethrt_resources_shutdown(void)
{
}

static const cmdline_option_t cmdline_options[] =
{
    { "-pethrt", SET_RESOURCE, CMDLINE_ATTRIB_NONE,
      NULL, NULL, "PETHRT", (resource_value_t)1,
      NULL, "Enable the HRT Super-Res graphics board (needs IOSize 2048)" },
    { "+pethrt", SET_RESOURCE, CMDLINE_ATTRIB_NONE,
      NULL, NULL, "PETHRT", (resource_value_t)0,
      NULL, "Disable the HRT Super-Res graphics board" },
    CMDLINE_LIST_END
};

int pethrt_cmdline_options_init(void)
{
    return cmdline_register_options(cmdline_options);
}

/* ------------------------------------------------------------------------- */

void pethrt_init(void)
{
    pethrt_log = log_open("PETHRT");
}

void pethrt_powerup(void)
{
    if (hrt_ram) {
        memset(hrt_ram, 0, HRT_RAM_SIZE);
    }
    hrt_ylo = 0;
    hrt_xhi = 0;
    hrt_ctrl = 1;
    hrt_crtc_idx = 0;
    memset(hrt_crtc, 0, sizeof(hrt_crtc));
    hrt_xoff = 0;
    hrt_yoff = 0;
}

void pethrt_reset(void)
{
    /* The board RAM and registers survive a reset; the CRTC reset clears
       the draw callback, so install it again. */
    if (pethrt_enabled) {
        crtc_set_hires_draw_callback(pethrt_DRAW);
    }
}

/* Screen width in columns: the VideoSize setting, or the editor ROM's if
   that is "auto" (0 while no ROM is loaded yet). */
static int hrt_columns(void)
{
    return petres.model.video ? petres.model.video : petres.rom_video;
}

static int pethrt_activate(void)
{
    if (petres.model.IOSize < 2048) {
        ui_error("Cannot enable HRT: $ea00-$ebff needs IOSize 2048");
        log_message(pethrt_log, "Cannot enable HRT: IOSize too small (%d but must be 2KiB)",
                    petres.model.IOSize);
        return -1;
    }

    /* Only the 80 column version is documented (driver, demo disk, photos
       of the board); nothing is known about the 40 column version. */
    if (hrt_columns() == 40) {
        ui_error("Cannot enable HRT: only 80 column machines are supported\n"
                 "(8032, 8096, 8296, SuperPET).");
        log_message(pethrt_log, "Cannot enable HRT: 40 column machine.");
        return -1;
    }
    if (hrt_ram == NULL) {
        hrt_ram = lib_malloc(HRT_RAM_SIZE);
    }
    log_message(pethrt_log, "%dKiB of HRT Super-Res RAM installed.", HRT_RAM_SIZE >> 10);
    pethrt_powerup();
    return 0;
}

static int pethrt_deactivate(void)
{
    if (hrt_ram != NULL) {
        lib_free(hrt_ram);
        hrt_ram = NULL;
    }
    return 0;
}

void pethrt_shutdown(void)
{
    pethrt_deactivate();
}

/* ------------------------------------------------------------------------- */

/* Lines per frame as the 6545 counts them: (R4 + 1) * (R9 + 1) + R5 */
static int frame_lines(const uint8_t *regs)
{
    return (regs[4] + 1) * (regs[9] + 1) + regs[5];
}

static void pethrt_DRAW(uint8_t *p, int xstart, int xend, int scr_rel, int ymod8)
{
    uint8_t *line = crtc.raster.draw_buffer_ptr;
    int text_x = crtc.xoffset + crtc.hjitter;
    int width = (crtc.rl_len + 1) * crtc.hw_cols * 8 + text_x;
    int y = crtc.current_charline * (crtc.regs[9] + 1) + ymod8;
    int hrt_lines;
    int ly;

    if (hrt_ram == NULL) {
        return;
    }
    if (crtc.hw_cols != 2) {
        /* 40 column machine (model changed after enabling): not supported */
        static int warned = 0;

        if (!warned) {
            warned = 1;
            log_message(pethrt_log, "HRT: 40 column machine, board picture not shown.");
        }
        return;
    }
    if (width > (int)crtc.screen_width) {
        width = (int)crtc.screen_width;
    }

    /* New PET frame: let the board picture drift by the difference of the
       frame lengths (the HRT driver adjusts the picture with R5). */
    if (y < hrt_last_y && hrt_crtc[9] != 0) {
        int pet = frame_lines(crtc.regs);
        int diff = frame_lines(hrt_crtc) - pet;

        if (diff != 0 && pet > 0) {
            hrt_yoff = (hrt_yoff + diff) % pet;
        }
    }
    hrt_last_y = y;

    /* The board picture wraps around: vertically after one PET frame,
       horizontally after one board line. Keep both offsets in range. */
    {
        int pet = frame_lines(crtc.regs);

        if (pet > 0) {
            hrt_yoff %= pet;
            if (hrt_yoff < 0) {
                hrt_yoff += pet;
            }
        }
        hrt_xoff %= hrt_line_pixels();
    }

    if (!(hrt_ctrl & 1)) {
        memset(line, 0, (size_t)width);
    }
    if (!(hrt_ctrl & 2)) {
        return;
    }

    hrt_lines = hrt_crtc[9] + 1;
    ly = y - hrt_yoff;
    if (ly < 0) {
        ly += frame_lines(crtc.regs);     /* came in again from the top */
    }
    if (ly < 0 || ly >= hrt_crtc[6] * hrt_lines) {
        return;
    }

    {
        int row = ly / hrt_lines;
        int ra = ly % hrt_lines;
        unsigned int yy = (((hrt_crtc[12] + row) & 0x3f) << 3) | (ra & 7);
        unsigned int base = ((yy & 0xff) << 8) | ((yy & 0x100) >> 1);
        /* The board shifts 16 pixels per 1 MHz character clock, one canvas
           pixel per board pixel on 80 column machines. */
        int linepix = hrt_line_pixels();
        int period = (crtc.rl_len + 1) * crtc.hw_cols * 8;   /* PET line, canvas pixels */
        int px = hrt_xoff;
        int col, half, bit;

        for (col = 0; col < hrt_crtc[1]; col++) {
            for (half = 0; half < 2; half++) {
                unsigned int xb = ((((unsigned int)hrt_crtc[13] + col) & 0x3f) << 1) | half;
                uint8_t d = hrt_ram[base | xb];

                for (bit = 0; bit < 8; bit++, px++) {
                    /* past the end of the line: in again from the left */
                    int x = text_x + (px % linepix);

                    if (x >= width) {
                        x -= period;
                    }
                    if (x >= 0 && x < width && (d & (0x80 >> bit))) {
                        line[x] = 1;
                    }
                }
            }
        }
    }
}
