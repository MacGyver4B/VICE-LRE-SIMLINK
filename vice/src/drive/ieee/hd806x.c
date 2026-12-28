/*
 * hd806x.c - CBM 8061/8062 and 8070 (HD-DOS) drive emulation.
 *
 * Written by
 *  Stefan (natas) with Claude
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
 * The 8061/8062 ("Phoenix" 8" floppy, DOS 901488) and the 8070 (8" floppy
 * on drive 1 plus 8" hard disk on drive 0) have one 6502 that runs both
 * the DOS ($CC78 resp. $CE50 upwards) and the controller part (CU, $C000).
 * The DOS talks to the CU only through a job queue and four entry points
 * (START/CHECK $C000, POR $C013, PORBMP $C016, IRQPOL $C019).
 *
 * This file emulates the drive at job level:
 *  - the DOS part of the ROM runs on the emulated 6502 as it is,
 *  - the CU part is replaced by a small stub (custub.a65) that writes to
 *    a trap port; the jobs are then carried out on the disk images
 *    (D61/D62 on the floppy drives, D70 on the 8070 hard disk),
 *  - the IEEE-488 interface (6522 at $A000, 6520s at $6000 and $4000 and
 *    the outboard handshake logic) is emulated at signal level.
 * There is no sequencer, no DMA chip and no NMI (the NMI only refreshes
 * the RAM and samples the door switches); the door state is set directly.
 *
 * Memory map: $0000-$3FFF RAM (8 KB on the 806x, 11 KB on the 8070),
 * $4000 6520 disk control, $6000 6520 transceiver control, $8000 8257
 * DMA (here: trap port at $9F00), $A000 6522 IEEE, $C000-$FFFF ROM.
 */

#include "vice.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "alarm.h"
#include "diskconstants.h"
#include "diskimage.h"
#include "drive.h"
#include "drivemem.h"
#include "drivetypes.h"
#include "hd806x.h"
#include "interrupt.h"
#include "lib.h"
#include "maincpu.h"
#include "log.h"
#include "parallel.h"
#include "types.h"
#include "via.h"

/* controller job commands and results */
#define JOB_READ    0x80
#define JOB_WRITE   0x90
#define JOB_VERIFY  0xa0
#define JOB_SENSE   0xb0
#define JOB_BUMP    0xc0
#define JOB_FORMAT  0xf0

#define RES_OK      0x01
#define RES_NOHDR   0x02        /* 20 READ ERROR */
#define RES_VERIFY  0x07        /* 25 WRITE ERROR */
#define RES_WPROT   0x08        /* 26 WRITE PROTECT ON */
#define RES_NOTRDY  0x56        /* 74 DRIVE NOT READY */

typedef struct pia6520_s {
    uint8_t ora, ddra, cra;
    uint8_t orb, ddrb, crb;
} pia6520_t;

/* the listeners must be ready (NRFD high, NDAC low) this long before DAV
   goes out.  When the PET ends a TALK it releases NRFD and 6 cycles later
   NDAC, then pulls ATN; a byte the DOS had already queued would go out on
   NRFD high and the release of NDAC would look like its acceptance, so it
   was lost.  With the hold time the byte stays queued, ATN comes, and the
   DOS sends it again after the next TALK. */
#define HD_DAV_SETTLE 12
#define HD_MAX_JOBS 64          /* job queue entries (the 8070 ROM has 34) */
#define HD_JOB_TIME 2000        /* drive cycles until a job reports back */

typedef struct hd806x_s {
    diskunit_context_t *unit;
    via_context_t *via;
    pia6520_t dr;               /* $6000 transceiver control */
    pia6520_t pd;               /* $4000 physical disk control */
    unsigned int pia_int_num;

    int busy, again;
    /* input states for edge detection */
    int s_atn, s_davi, s_ndaci, s_eoi;
    uint8_t pa_latch;
    /* output states */
    int o_nrfd, o_ndac, o_dav, o_eoi;
    uint8_t o_bus;
    int dav_latched;
    int rfd_lock, rfd_armed;    /* RFDMSK: NRFD lock on ATN low-then-high */
    alarm_t *bus_alarm;         /* reacts to bus changes one cycle later */
    alarm_t *dav_alarm;         /* DAV after the listeners stayed ready */
    CLOCK ready_since;          /* NRFD high and NDAC low since, 0 = not */
    int bus_pending;

    /* found in the ROM */
    int valid;
    uint16_t jobs, hdrs, realid, dskid, nmiram;
    unsigned int njobs;
    uint8_t bufpage;

    /* activity LED per drive: green while reading, red while writing; a job
       takes no time at job level, so the LED stays on for LED_HOLD cycles */
    CLOCK led_until[2];
    /* a job's result is reported HD_JOB_TIME cycles after it was done,
       roughly like the controller code of fdc.c, which looks for new jobs
       about every 2 ms; the real drive needs much longer */
    CLOCK job_until[HD_MAX_JOBS];
    uint8_t job_res[HD_MAX_JOBS];
    alarm_t *led_alarm;         /* switches the LEDs off */
} hd806x_t;

#define LED_HOLD    50000       /* drive cycles, 50 ms at 1 MHz */
#define LED_READ    1           /* led_status bit 0: LED1, green */
#define LED_WRITE   2           /* led_status bit 1: LED2, red */

typedef struct hd806x_via_prv_s {
    hd806x_t *hd;
} hd806x_via_prv_t;

static log_t hd_log = LOG_DEFAULT;
static hd806x_t *hd_ctx[NUM_DISK_UNITS];
static disk_image_t *hd_img[NUM_DISK_UNITS][2];
static int hd_changed[NUM_DISK_UNITS][2];
static int hd806x_debug = -1;
static long hd_job_delay = HD_JOB_TIME; /* HD806X_JOBDELAY=<cycles> overrides it */

static void hd_update(hd806x_t *hd);
static void hd_led_job(hd806x_t *hd, unsigned int d, int kind);

int hd806x_is_type(unsigned int type)
{
    return type == DRIVE_TYPE_8062 || type == DRIVE_TYPE_8070;
}

static int hd_active(hd806x_t *hd)
{
    return hd != NULL && hd->unit->enable && hd806x_is_type(hd->unit->type);
}

/* ------------------------------------------------------------------------- */
/* ROM: find the DOS addresses and put in the CU stub */

static const uint8_t custub[] = {
    0x8d, 0x00, 0x9f, 0x60, 0xea, 0xea, 0xea, 0xea, 0xea, 0xea, 0xea, 0xea,
    0xea, 0xea, 0xea, 0xea, 0xea, 0xea, 0xea, 0x4c, 0x1d, 0xc0, 0x4c, 0x46,
    0xc0, 0x8d, 0x01, 0x9f, 0x60, 0xa9, 0x7f, 0x8d, 0x0e, 0xa0, 0xa9, 0x00,
    0x8d, 0x03, 0xa0, 0xa9, 0x60, 0x8d, 0x00, 0xa0, 0xa9, 0x70, 0x8d, 0x02,
    0xa0, 0xa9, 0xec, 0x8d, 0x06, 0xa0, 0xa9, 0x01, 0x8d, 0x05, 0xa0, 0xa9,
    0xc0, 0x8d, 0x0b, 0xa0, 0x8d, 0x02, 0x9f, 0x4c, 0xff, 0xff, 0x8d, 0x03,
    0x9f, 0x60
};
#define CUSTUB_RETURN 0x44      /* operand of JMP RETURN */
#define CUSTUB_CHKSUM 0xff      /* $C0FF: checksum correction */

static uint8_t *rom_at(diskunit_context_t *unit, unsigned int addr)
{
    return &unit->rom[addr - 0x8000];
}

/* search the DOS part; '?' bytes in the pattern are given as -1 */
static int rom_find(diskunit_context_t *unit, const int *pat, int len,
                    unsigned int from)
{
    unsigned int a;
    int i;

    for (a = from; a + len <= 0x10000; a++) {
        for (i = 0; i < len; i++) {
            if (pat[i] >= 0 && *rom_at(unit, a + i) != pat[i]) {
                break;
            }
        }
        if (i == len) {
            return (int)a;
        }
    }
    return -1;
}

static uint16_t rom_word(diskunit_context_t *unit, unsigned int addr)
{
    return (uint16_t)(*rom_at(unit, addr) | (*rom_at(unit, addr + 1) << 8));
}

static void hd_find_params(hd806x_t *hd)
{
    diskunit_context_t *unit = hd->unit;
    /* SETJOB: STA ERRCNT,X / PLA / STA CMD / STA JOBS,X / STA LSTJOB,X / JMP */
    static const int p_setjob_abs[] = { 0x9d, -1, -1, 0x68, 0x8d, -1, -1, 0x9d, -1, -1, 0x9d, -1, -1, 0x4c };
    static const int p_setjob_zp[] = { 0x9d, -1, -1, 0x68, 0x85, -1, 0x9d, -1, -1, 0x9d, -1, -1, 0x4c };
    /* SETH: ASL / TAY / LDA TRACK / STA HDRS,Y / LDA SECTOR / STA HDRS+1,Y */
    static const int p_seth[] = { 0x0a, 0xa8, 0xa5, -1, 0x99, -1, -1, 0xa5, -1, 0x99 };
    /* TRDY: LDA DOMSK,X / AND DOOPSW / BEQ / ORA #$FF / RTS / TXA / ASL /
       TAX / LDA #$FF / CMP REALID,X */
    static const int p_trdy[] = { 0xbd, -1, -1, 0x2d, -1, -1, 0xf0, 0x03, 0x09, 0xff, 0x60, 0x8a, 0x0a, 0xaa, 0xa9, 0xff, 0xdd };
    /* DSKINT: JMP POR / JMP PERR / RETURN */
    static const int p_por[] = { 0x4c, 0x13, 0xc0, 0x4c };
    int a, b;
    uint16_t ret;

    hd->valid = 0;

    a = rom_find(unit, p_setjob_abs, 14, 0xcc78);
    if (a >= 0) {
        hd->jobs = rom_word(unit, a + 8);
    } else {
        a = rom_find(unit, p_setjob_zp, 13, 0xcc78);
        if (a < 0) {
            log_error(hd_log, "ROM: job queue not found.");
            return;
        }
        hd->jobs = rom_word(unit, a + 7);
    }
    a = rom_find(unit, p_seth, 10, 0xcc78);
    if (a < 0) {
        log_error(hd_log, "ROM: header table not found.");
        return;
    }
    hd->hdrs = rom_word(unit, a + 5);
    if (hd->hdrs <= hd->jobs || hd->hdrs - hd->jobs > 64) {
        log_error(hd_log, "ROM: job queue $%04x / header table $%04x do not fit.",
                  hd->jobs, hd->hdrs);
        return;
    }
    hd->njobs = hd->hdrs - hd->jobs;
    a = rom_find(unit, p_trdy, 17, 0xcc78);
    if (a < 0) {
        log_error(hd_log, "ROM: drive ready test not found.");
        return;
    }
    hd->nmiram = rom_word(unit, a + 4);
    hd->realid = rom_word(unit, a + 17);
    {
        int p_init[] = { 0xbd, hd->realid & 0xff, hd->realid >> 8, 0x9d };
        b = rom_find(unit, p_init, 4, 0xcc78);
        if (b < 0) {
            log_error(hd_log, "ROM: disk ID not found.");
            return;
        }
        hd->dskid = rom_word(unit, b + 4);
    }
    /* the job buffers follow the page with the NMI code */
    hd->bufpage = (uint8_t)((hd->nmiram >> 8) + 1);
    a = rom_find(unit, p_por, 4, 0xcc78);
    if (a < 0) {
        log_error(hd_log, "ROM: power up return not found.");
        return;
    }
    ret = (uint16_t)(a + 6);
    *rom_at(unit, 0xc000 + CUSTUB_RETURN) = ret & 0xff;
    *rom_at(unit, 0xc000 + CUSTUB_RETURN + 1) = ret >> 8;
    hd->valid = 1;
    log_message(hd_log, "Unit %u: jobs $%04x (%u), headers $%04x, buffers $%02x00, "
                "door $%04x, IDs $%04x/$%04x, return $%04x.",
                unit->mynumber + 8, hd->jobs, hd->njobs, hd->hdrs, hd->bufpage,
                hd->nmiram, hd->realid, hd->dskid, ret);
}

void hd806x_patch_rom(diskunit_context_t *unit)
{
    hd806x_t *hd = hd_ctx[unit->mynumber];
    unsigned int a;
    uint8_t x = 0;

    if (hd == NULL) {
        return;
    }
    memcpy(rom_at(unit, 0xc000), custub, sizeof(custub));
    hd_find_params(hd);
    /* the DOS checks that each 8K ROM XORs to its high page ($C0/$E0) */
    *rom_at(unit, 0xc000 + CUSTUB_CHKSUM) = 0;
    for (a = 0xc000; a < 0xe000; a++) {
        x ^= *rom_at(unit, a);
    }
    *rom_at(unit, 0xc000 + CUSTUB_CHKSUM) = x ^ 0xc0;
}

/* ------------------------------------------------------------------------- */
/* drives: images, door switches and IDs */

static unsigned int hd_heads(disk_image_t *img)
{
    unsigned int h = img->sectors >> 6;
    return h ? h : 1;
}

static int hd_read(disk_image_t *img, uint8_t *buf, unsigned int t, unsigned int s)
{
    disk_addr_t dadr;

    dadr.track = t;
    dadr.sector = s;
    return disk_image_read_sector(img, buf, &dadr);
}

static int hd_write(disk_image_t *img, const uint8_t *buf, unsigned int t, unsigned int s)
{
    disk_addr_t dadr;

    dadr.track = t;
    dadr.sector = s;
    return disk_image_write_sector(img, buf, &dadr);
}

static void hd_refresh_drive(hd806x_t *hd, unsigned int d)
{
    uint8_t *ram = hd->unit->drive_ram;
    disk_image_t *img = hd_img[hd->unit->mynumber][d];
    uint8_t mask = d ? 0x80 : 0x40;
    uint8_t vl[256];
    int ok = 0;

    if (img != NULL && hd_read(img, vl, HD_VOL_TRACK, HD_VOL_SECTOR) >= 0
        && vl[0] == 0xff && vl[1] == 0xff && vl[HD_VOL_TYPE] == 1) {
        ok = 1;
    }
    if (img != NULL) {
        ram[hd->nmiram] &= (uint8_t)~mask;         /* door closed */
    } else {
        ram[hd->nmiram] |= mask;                    /* door open */
    }
    ram[hd->realid + d * 2] = ok ? vl[HD_VOL_ID] : 0xff;
    ram[hd->realid + d * 2 + 1] = ok ? vl[HD_VOL_ID + 1] : 0xff;
    if (hd806x_debug) {
        log_message(hd_log, "drive %u: image %p ok %d door $%02x id %02x %02x",
                    d, (void *)img, ok, ram[hd->nmiram], ram[hd->realid + d * 2], ram[hd->realid + d * 2 + 1]);
    }
    if (hd_changed[hd->unit->mynumber][d]) {
        /* another disk: make the DOS initialize it even with the same ID */
        ram[hd->dskid + d * 2] = ram[hd->realid + d * 2] ^ 0xff;
        hd_changed[hd->unit->mynumber][d] = 0;
    }
}

static uint8_t hd_do_job(hd806x_t *hd, unsigned int j, uint8_t job)
{
    uint8_t *ram = hd->unit->drive_ram;
    unsigned int d = job & 1;
    disk_image_t *img = hd_img[hd->unit->mynumber][d];
    unsigned int t = ram[hd->hdrs + j * 2];
    unsigned int s = ram[hd->hdrs + j * 2 + 1];
    uint8_t *buf = &ram[(hd->bufpage + j) << 8];
    uint8_t tmp[256];
    unsigned int h, x, n;

    if (img == NULL) {
        return RES_NOTRDY;
    }
    /* track display in the UI: the cylinder of the job */
    if (hd->unit->drives[d] != NULL) {
        hd->unit->drives[d]->current_half_track = 2 * t;
        hd->unit->drives[d]->side = 0;
    }
    switch (job & 0xf0) {
        case JOB_READ:
        case JOB_VERIFY:
            hd_led_job(hd, d, LED_READ);
            break;
        case JOB_WRITE:
        case JOB_FORMAT:
            hd_led_job(hd, d, LED_WRITE);
            break;
        default:
            break;
    }
    switch (job & 0xf0) {
        case JOB_READ:
            return hd_read(img, buf, t, s) < 0 ? RES_NOHDR : RES_OK;
        case JOB_WRITE:
            if (img->read_only) {
                return RES_WPROT;
            }
            return hd_write(img, buf, t, s) < 0 ? RES_NOHDR : RES_OK;
        case JOB_VERIFY:
            if (hd_read(img, tmp, t, s) < 0) {
                return RES_NOHDR;
            }
            return memcmp(tmp, buf, 256) ? RES_VERIFY : RES_OK;
        case JOB_FORMAT:
            /* the formatter overlay is lost; clear the cylinder */
            if (img->read_only) {
                return RES_WPROT;
            }
            memset(tmp, 0, sizeof(tmp));
            n = disk_image_hddos_sectors(img->type, t);
            for (h = 0; h < hd_heads(img); h++) {
                for (x = 0; x < n; x++) {
                    hd_write(img, tmp, t, (h << 6) | x);
                }
            }
            return RES_OK;
        case JOB_SENSE:
        case JOB_BUMP:
            return RES_OK;
        default:
            log_warning(hd_log, "Unit %u: unknown job $%02x.", hd->unit->mynumber + 8, job);
            return RES_OK;
    }
}

/* LED of drive d; keeps the on time of LED1 for its brightness (PWM) */
static void hd_led_set(hd806x_t *hd, unsigned int d, int status)
{
    drive_t *drive = hd->unit->drives[d];
    CLOCK now = *(hd->unit->clk_ptr);

    if (drive == NULL || drive->led_status == status) {
        return;
    }
    if (drive->led_status & 1) {
        drive->led_active_ticks += now - drive->led_last_change_clk;
    }
    drive->led_last_change_clk = now;
    drive->led_status = status;
}

static void hd_led_job(hd806x_t *hd, unsigned int d, int kind)
{
    drive_t *drive = hd->unit->drives[d];

    if (drive == NULL) {
        return;
    }
    /* one colour at a time (the UI mixes both into one LED): red wins
       while writes are still within the hold time */
    if (drive->led_status & LED_WRITE) {
        kind = LED_WRITE;
    }
    hd_led_set(hd, d, kind);
    hd->led_until[d] = *(hd->unit->clk_ptr) + LED_HOLD;
    if (hd->led_alarm != NULL) {
        alarm_set(hd->led_alarm, hd->led_until[d]);
    }
}

static void hd_led_expire(hd806x_t *hd)
{
    unsigned int d;
    CLOCK next = 0;

    for (d = 0; d < 2; d++) {
        drive_t *drive = hd->unit->drives[d];

        if (drive == NULL || drive->led_status == 0) {
            continue;
        }
        if (*(hd->unit->clk_ptr) >= hd->led_until[d]) {
            hd_led_set(hd, d, 0);
        } else if (next == 0 || hd->led_until[d] < next) {
            next = hd->led_until[d];
        }
    }
    if (hd->led_alarm != NULL) {
        if (next != 0) {
            alarm_set(hd->led_alarm, next);
        } else {
            alarm_unset(hd->led_alarm);
        }
    }
}

static void hd_led_alarm(CLOCK offset, void *data)
{
    hd_led_expire((hd806x_t *)data);
}

static void hd_run_jobs(hd806x_t *hd)
{
    uint8_t *ram = hd->unit->drive_ram;
    unsigned int j, d;

    if (!hd->valid) {
        return;
    }
    hd_led_expire(hd);
    for (d = 0; d < 2; d++) {
        if (hd_changed[hd->unit->mynumber][d]) {
            hd_refresh_drive(hd, d);
        }
    }
    for (j = 0; j < hd->njobs; j++) {
        uint8_t job = ram[hd->jobs + j];

        if (!(job & 0x80) && j < HD_MAX_JOBS) {
            hd->job_until[j] = 0;       /* taken back or done */
        }
        if ((job & 0x80) && hd_job_delay > 0 && j < HD_MAX_JOBS) {
            CLOCK now = *(hd->unit->clk_ptr);
            if (hd->job_until[j] == 0) {
                hd->job_res[j] = hd_do_job(hd, j, job);
                hd->job_until[j] = now + (CLOCK)hd_job_delay;
                continue;
            }
            if (now < hd->job_until[j]) {
                continue;
            }
            hd->job_until[j] = 0;
            ram[hd->jobs + j] = hd->job_res[j];
            if (hd806x_debug) {
                log_message(hd_log, "job %u: $%02x t=%u s=$%02x -> $%02x",
                            j, job, ram[hd->hdrs + j * 2], ram[hd->hdrs + j * 2 + 1],
                            ram[hd->jobs + j]);
            }
            continue;
        }
        if (job & 0x80) {
            ram[hd->jobs + j] = hd_do_job(hd, j, job);
            if (hd806x_debug) {
                log_message(hd_log, "job %u: $%02x t=%u s=$%02x -> $%02x",
                            j, job, ram[hd->hdrs + j * 2], ram[hd->hdrs + j * 2 + 1],
                            ram[hd->jobs + j]);
            }
        }
    }
}

int hd806x_image_attach(disk_image_t *image, unsigned int unit, unsigned int drive)
{
    if (unit < 8 || unit >= 8 + NUM_DISK_UNITS || drive > 1) {
        return -1;
    }
    switch (image->type) {
        case DISK_IMAGE_TYPE_D61:
        case DISK_IMAGE_TYPE_D62:
        case DISK_IMAGE_TYPE_D70:
            break;
        default:
            return -1;
    }
    if (hd806x_debug > 0) {
        log_message(hd_log, "attach unit %u drive %u type %u", unit, drive, image->type);
    }
    hd_img[unit - 8][drive] = image;
    hd_changed[unit - 8][drive] = 1;
    if (hd_active(hd_ctx[unit - 8])) {
        disk_image_attach_log(image, hd_log, unit, drive);
    }
    return 0;
}

int hd806x_image_detach(disk_image_t *image, unsigned int unit, unsigned int drive)
{
    if (unit < 8 || unit >= 8 + NUM_DISK_UNITS || drive > 1) {
        return -1;
    }
    if (hd_img[unit - 8][drive] != image) {
        return -1;
    }
    if (hd_active(hd_ctx[unit - 8])) {
        disk_image_detach_log(image, hd_log, unit, drive);
    }
    hd_img[unit - 8][drive] = NULL;
    hd_changed[unit - 8][drive] = 1;
    return 0;
}

/* ------------------------------------------------------------------------- */
/* 6520 PIAs (only what the DOS uses) */

static void pia_update_irq(hd806x_t *hd)
{
    const pia6520_t *p[2] = { &hd->dr, &hd->pd };
    int i, irq = 0;

    for (i = 0; i < 2; i++) {
        if (((p[i]->cra & 0x81) == 0x81)
            || ((p[i]->cra & 0x68) == 0x48)
            || ((p[i]->crb & 0x81) == 0x81)
            || ((p[i]->crb & 0x68) == 0x48)) {
            irq = 1;
        }
    }
    interrupt_set_irq(hd->unit->cpu->int_status, hd->pia_int_num,
                      irq ? IK_IRQ : 0, *(hd->unit->clk_ptr));
}

/* edge on C1 (c2 = 0) or C2 (c2 = 1) of port A or B */
static void pia_edge(hd806x_t *hd, pia6520_t *p, int portb, int c2, int level)
{
    uint8_t *cr = portb ? &p->crb : &p->cra;

    if (!c2) {
        if (((*cr & 0x02) != 0) == (level != 0)) {
            *cr |= 0x80;
        }
    } else if (!(*cr & 0x20)) {
        if (((*cr & 0x10) != 0) == (level != 0)) {
            *cr |= 0x40;
        }
    }
    pia_update_irq(hd);
}

static uint8_t pia_input(hd806x_t *hd, pia6520_t *p, int portb)
{
    uint8_t v = 0xff;
    int d;

    if (p == &hd->pd && portb) {
        /* door open (1), write protect (1 = not protected), NRFD/NDAC in,
           track 0 */
        v = 0x03;
        for (d = 0; d < 2; d++) {
            disk_image_t *img = hd_img[hd->unit->mynumber][d];

            if (img == NULL) {
                v |= d ? 0x80 : 0x40;
            } else if (!img->read_only) {
                v |= d ? 0x20 : 0x10;
            }
        }
        if (!parallel_nrfd) {
            v |= 0x08;
        }
        if (!parallel_ndac) {
            v |= 0x04;
        }
    }
    return v;
}

static uint8_t pia_read(hd806x_t *hd, pia6520_t *p, unsigned int reg, int peek)
{
    uint8_t v;

    switch (reg & 3) {
        case 0:
            if (!(p->cra & 0x04)) {
                return p->ddra;
            }
            v = (uint8_t)((p->ora & p->ddra) | (pia_input(hd, p, 0) & ~p->ddra));
            if (!peek) {
                p->cra &= 0x3f;
                pia_update_irq(hd);
            }
            return v;
        case 1:
            return p->cra;
        case 2:
            if (!(p->crb & 0x04)) {
                return p->ddrb;
            }
            v = (uint8_t)((p->orb & p->ddrb) | (pia_input(hd, p, 1) & ~p->ddrb));
            if (!peek) {
                p->crb &= 0x3f;
                pia_update_irq(hd);
            }
            return v;
        default:
            return p->crb;
    }
}

static void pia_store(hd806x_t *hd, pia6520_t *p, unsigned int reg, uint8_t v)
{
    switch (reg & 3) {
        case 0:
            if (p->cra & 0x04) {
                p->ora = v;
            } else {
                p->ddra = v;
            }
            break;
        case 1:
            p->cra = (uint8_t)((p->cra & 0xc0) | (v & 0x3f));
            break;
        case 2:
            if (p->crb & 0x04) {
                p->orb = v;
            } else {
                p->ddrb = v;
            }
            break;
        default:
            if (p == &hd->dr && (p->crb & 0x38) != 0x38 && (v & 0x38) == 0x38) {
                /* CB2 low to high: re-enable the ATN glitch check */
                hd->rfd_lock = 0;
                hd->rfd_armed = 1;
            }
            p->crb = (uint8_t)((p->crb & 0xc0) | (v & 0x3f));
            break;
    }
    pia_update_irq(hd);
    hd_update(hd);
}

/* ------------------------------------------------------------------------- */
/* IEEE-488 interface logic */

static void hd_update(hd806x_t *hd)
{
    via_context_t *via;
    diskunit_context_t *unit;
    int loops = 0;

    if (!hd_active(hd)) {
        return;
    }
    if (hd->busy) {
        hd->again = 1;
        return;
    }
    hd->busy = 1;
    via = hd->via;
    unit = hd->unit;

    do {
        uint8_t orb, bus;
        int atn, atnack, atn_hold, nrfd, ndac, dav_req, dav, eoi;
        int davi, ndaci, eoisig;

        hd->again = 0;

        orb = (uint8_t)(via->via[VIA_PRB] | ~via->via[VIA_DDRB]);
        atn = parallel_atn != 0;
        atnack = (hd->pd.crb & 0x38) == 0x38;       /* CB2 high */
        atn_hold = atn && !atnack;

        /* NRFDO: VIA CA2 high pulls NRFD low; the RFDMSK lock holds it
           low after ATN went away and came back until the DOS re-arms */
        nrfd = atn_hold || via->ca2_out_state || hd->rfd_lock;
        /* NDACO: low unless disabled (PB5) or DAV low while NRFD low */
        if (atn_hold) {
            ndac = 1;
        } else if (orb & 0x20) {
            ndac = 0;
        } else {
            ndac = !(parallel_dav && nrfd);
        }
        /* DAVO: CB2 low while talking (PB6 low); goes out once the
           listeners have been ready for HD_DAV_SETTLE cycles */
        dav_req = !(orb & 0x40) && !via->cb2_out_state;
        {
            uint8_t me = (uint8_t)(PARALLEL_DRV0 << unit->mynumber);
            int ready = !(parallel_nrfd & ~me) && (parallel_ndac & ~me) && !atn;
            CLOCK now = *(unit->clk_ptr);

            if (!ready) {
                hd->ready_since = 0;
            } else if (hd->ready_since == 0) {
                hd->ready_since = now;
            }
            if (!dav_req) {
                hd->dav_latched = 0;
            } else if (!hd->dav_latched && ready) {
                if (now - hd->ready_since >= HD_DAV_SETTLE) {
                    hd->dav_latched = 1;
                } else if (hd->dav_alarm != NULL) {
                    alarm_set(hd->dav_alarm, hd->ready_since + HD_DAV_SETTLE);
                }
            }
        }
        dav = hd->dav_latched;
        eoi = !(orb & 0x10) && !(orb & 0x40) ? 1 : 0;
        bus = (uint8_t)(via->via[VIA_PRA] | ~via->via[VIA_DDRA]);
        if (orb & 0x40) {
            bus = 0xff;                         /* listening */
        }

        if (hd806x_debug && (nrfd != hd->o_nrfd || ndac != hd->o_ndac || dav != hd->o_dav)) {
            log_message(hd_log, "mclk=%lu clk=%lu pc=%04x atn=%d ack=%d nrfd=%d ndac=%d dav=%d eoi=%d bus=%02x | in dav=%d ndac=%d nrfd=%d orb=%02x pcr=%02x ifr=%02x ier=%02x cra=%02x",
                        (unsigned long)maincpu_clk, (unsigned long)*(unit->clk_ptr), (unsigned int)unit->cpu->cpu_regs.pc, atn, atnack, nrfd, ndac, dav, eoi, bus,
                        parallel_dav != 0, parallel_ndac != 0, parallel_nrfd != 0, orb, via->via[VIA_PCR], (unsigned int)via->ifr, (unsigned int)via->ier, hd->dr.cra);
        }
        if (nrfd != hd->o_nrfd) {
            hd->o_nrfd = nrfd;
            unit->func->parallel_set_nrfd((uint8_t)nrfd);
        }
        if (ndac != hd->o_ndac) {
            hd->o_ndac = ndac;
            unit->func->parallel_set_ndac((uint8_t)ndac);
        }
        if (bus != hd->o_bus) {
            hd->o_bus = bus;
            unit->func->parallel_set_bus(bus);
        }
        if (eoi != hd->o_eoi) {
            hd->o_eoi = eoi;
            unit->func->parallel_set_eoi((uint8_t)eoi);
        }
        if (dav != hd->o_dav) {
            hd->o_dav = dav;
            unit->func->parallel_set_dav((uint8_t)dav);
        }

        /* inputs: edges to the VIA and the PIA */
        davi = !parallel_dav;                   /* line level */
        if (davi != hd->s_davi) {
            hd->s_davi = davi;
            if (!davi) {
                hd->pa_latch = parallel_bus;    /* ACR bit 0: latch on CA1 */
            }
            viacore_signal(via, VIA_SIG_CA1, davi ? VIA_SIG_RISE : VIA_SIG_FALL);
        }
        /* NDAC to CB1: while talking only an acceptance counts, i.e. NDAC
           going high while our DAV is out (IEEE-488 source handshake).
           Without this the release of NDAC at the end of a TALK (the PET
           lets go of NRFD and NDAC before ATN) looked like the acceptance
           of a byte the DOS had queued but never sent, and it was lost. */
        if (!(orb & 0x40)) {
            ndaci = !parallel_ndac && hd->o_dav;
        } else {
            ndaci = !parallel_ndac;
        }
        if (ndaci != hd->s_ndaci) {
            hd->s_ndaci = ndaci;
            viacore_set_cb1(via, ndaci != 0);
        }
        if (atn != hd->s_atn) {
            hd->s_atn = atn;
            if (atn && hd->rfd_armed) {
                hd->rfd_lock = 1;
                hd->rfd_armed = 0;
                hd->again = 1;
            }
            pia_edge(hd, &hd->dr, 0, 0, atn);   /* CA1: ATN going true */
            pia_edge(hd, &hd->dr, 0, 1, atn);   /* CA2: ATN going false */
        }
        eoisig = !(parallel_eoi && parallel_dav);
        if (eoisig != hd->s_eoi) {
            hd->s_eoi = eoisig;
            pia_edge(hd, &hd->dr, 1, 0, eoisig);
        }
    } while (hd->again && ++loops < 16);

    hd->busy = 0;
}

/* the listeners have been ready for HD_DAV_SETTLE cycles: DAV may go out */
static void hd_dav_alarm(CLOCK offset, void *data)
{
    hd806x_t *hd = (hd806x_t *)data;

    alarm_unset(hd->dav_alarm);
    hd_update(hd);
}

/* The drive reacts to changes on the bus a cycle later, never from inside
   the line change of another device (the virtual IEEE device expects the
   handshake in order). */

static void hd_bus_alarm(CLOCK offset, void *data)
{
    hd806x_t *hd = (hd806x_t *)data;

    alarm_unset(hd->bus_alarm);
    hd->bus_pending = 0;
    hd_update(hd);
}

static void hd_schedule(hd806x_t *hd)
{
    if (!hd->bus_pending && hd->bus_alarm != NULL) {
        hd->bus_pending = 1;
        alarm_set(hd->bus_alarm, *(hd->unit->clk_ptr) + 1);
    }
}

void hd806x_set_atn(diskunit_context_t *unit, int state)
{
    hd806x_t *hd = hd_ctx[unit->mynumber];

    /* the ATN acknowledge is pure hardware and must be there at once
       (the computer checks for "device not present") */
    if (hd_active(hd)) {
        hd_update(hd);
    }
}

/* called from the parallel bus code when DAV, NDAC, NRFD or EOI change */
void hd806x_bus_changed(void)
{
    unsigned int i;

    for (i = 0; i < NUM_DISK_UNITS; i++) {
        if (hd_active(hd_ctx[i])) {
            if (hd_ctx[i]->busy) {
                hd_ctx[i]->again = 1;   /* reaction to our own change */
            } else {
                hd_schedule(hd_ctx[i]);
            }
        }
    }
}

/* listener of the parallel bus code (fixes): DAV, NDAC, NRFD and EOI; ATN
   comes in through the drive's own ATN hook */
static void hd_line_after(uint8_t who, int line)
{
    if (line == PARALLEL_LINE_DAV || line == PARALLEL_LINE_NDAC
        || line == PARALLEL_LINE_NRFD || line == PARALLEL_LINE_EOI) {
        hd806x_bus_changed();
    }
}

static const parallel_listener_t hd_listener = { NULL, hd_line_after };

/* ------------------------------------------------------------------------- */
/* VIA hooks */

static hd806x_t *via_hd(via_context_t *via)
{
    return ((hd806x_via_prv_t *)via->prv)->hd;
}

static void v_set_ca2(via_context_t *via, int state)
{
    hd_update(via_hd(via));
}

static void v_set_cb2(via_context_t *via, int state, int offset)
{
    hd_update(via_hd(via));
}

static void v_set_int(via_context_t *via, unsigned int int_num, int value, CLOCK rclk)
{
    diskunit_context_t *dc = (diskunit_context_t *)(via->context);

    interrupt_set_irq(dc->cpu->int_status, int_num, value, rclk);
}

static void v_restore_int(via_context_t *via, unsigned int int_num, int value)
{
    diskunit_context_t *dc = (diskunit_context_t *)(via->context);

    interrupt_restore_irq(dc->cpu->int_status, int_num, value);
}

static void v_undump_pra(via_context_t *via, uint8_t byte)
{
}

static void v_store_pra(via_context_t *via, uint8_t byte, uint8_t oldpa, uint16_t addr)
{
    hd_update(via_hd(via));
}

static void v_undump_prb(via_context_t *via, uint8_t byte)
{
}

static void v_store_prb(via_context_t *via, uint8_t byte, uint8_t oldpb, uint16_t addr)
{
    hd_update(via_hd(via));
}

static void v_undump_pcr(via_context_t *via, uint8_t byte)
{
}

static uint8_t v_store_pcr(via_context_t *via, uint8_t byte, uint16_t addr)
{
    return byte;
}

static void v_undump_acr(via_context_t *via, uint8_t byte)
{
}

static void v_store_acr(via_context_t *via, uint8_t byte)
{
}

static void v_store_sr(via_context_t *via, uint8_t byte)
{
}

static void v_store_t2l(via_context_t *via, uint8_t byte)
{
}

static void v_reset(via_context_t *via)
{
    hd806x_t *hd = via_hd(via);

    hd->dav_latched = 0;
}

static uint8_t v_read_pra(via_context_t *via, uint16_t addr, bool peek)
{
    hd806x_t *hd = via_hd(via);
    uint8_t in;

    if (!peek) {
        hd_update(hd);
    }
    in = (via->via[VIA_ACR] & 0x01) ? hd->pa_latch : parallel_bus;
    return (uint8_t)((in & ~via->via[VIA_DDRA]) | (via->via[VIA_PRA] & via->via[VIA_DDRA]));
}

static uint8_t v_read_prb(via_context_t *via, bool peek)
{
    hd806x_t *hd = via_hd(via);
    uint8_t in = 0xf0;

    if (!peek) {
        hd_update(hd);
    }
    in |= hd->unit->mynumber & 3;           /* address jumpers */
    if (parallel_atn) {
        in |= 0x04;                         /* high = ATN */
    }
    if (!parallel_dav) {
        in |= 0x08;                         /* DAV line level */
    }
    return (uint8_t)((in & ~via->via[VIA_DDRB]) | (via->via[VIA_PRB] & via->via[VIA_DDRB]));
}

/* ------------------------------------------------------------------------- */
/* memory */

static uint8_t hd_read_ram(diskunit_context_t *drv, uint16_t addr)
{
    return drv->cpu->cpu_last_data = drv->drive_ram[addr & 0x3fff];
}

static void hd_store_ram(diskunit_context_t *drv, uint16_t addr, uint8_t v)
{
    drv->cpu->cpu_last_data = v;
    drv->drive_ram[addr & 0x3fff] = v;
}

/* page 0: the CPU core passes zero page,X addresses unwrapped */
static uint8_t hd_read_zero(diskunit_context_t *drv, uint16_t addr)
{
    return drv->cpu->cpu_last_data = drv->drive_ram[addr & 0xff];
}

static void hd_store_zero(diskunit_context_t *drv, uint16_t addr, uint8_t v)
{
    drv->cpu->cpu_last_data = v;
    drv->drive_ram[addr & 0xff] = v;
}

static uint8_t hd_read_rom(diskunit_context_t *drv, uint16_t addr)
{
    return drv->cpu->cpu_last_data = drv->trap_rom[addr & 0x7fff];
}

static uint8_t hd_peek_rom(diskunit_context_t *drv, uint16_t addr)
{
    return drv->rom[addr & 0x7fff];
}

static uint8_t hd_read_pd(diskunit_context_t *drv, uint16_t addr)
{
    hd806x_t *hd = hd_ctx[drv->mynumber];
    return drv->cpu->cpu_last_data = pia_read(hd, &hd->pd, addr, 0);
}

static uint8_t hd_peek_pd(diskunit_context_t *drv, uint16_t addr)
{
    hd806x_t *hd = hd_ctx[drv->mynumber];
    return pia_read(hd, &hd->pd, addr, 1);
}

static void hd_store_pd(diskunit_context_t *drv, uint16_t addr, uint8_t v)
{
    hd806x_t *hd = hd_ctx[drv->mynumber];
    drv->cpu->cpu_last_data = v;
    pia_store(hd, &hd->pd, addr, v);
}

static uint8_t hd_read_dr(diskunit_context_t *drv, uint16_t addr)
{
    hd806x_t *hd = hd_ctx[drv->mynumber];
    hd_update(hd);
    return drv->cpu->cpu_last_data = pia_read(hd, &hd->dr, addr, 0);
}

static uint8_t hd_peek_dr(diskunit_context_t *drv, uint16_t addr)
{
    hd806x_t *hd = hd_ctx[drv->mynumber];
    return pia_read(hd, &hd->dr, addr, 1);
}

static void hd_store_dr(diskunit_context_t *drv, uint16_t addr, uint8_t v)
{
    hd806x_t *hd = hd_ctx[drv->mynumber];
    drv->cpu->cpu_last_data = v;
    pia_store(hd, &hd->dr, addr, v);
}

static uint8_t hd_read_via(diskunit_context_t *drv, uint16_t addr)
{
    hd806x_t *hd = hd_ctx[drv->mynumber];
    return drv->cpu->cpu_last_data = viacore_read(hd->via, addr & 0x0f);
}

static uint8_t hd_peek_via(diskunit_context_t *drv, uint16_t addr)
{
    hd806x_t *hd = hd_ctx[drv->mynumber];
    return viacore_peek(hd->via, addr & 0x0f);
}

static void hd_store_via(diskunit_context_t *drv, uint16_t addr, uint8_t v)
{
    hd806x_t *hd = hd_ctx[drv->mynumber];
    drv->cpu->cpu_last_data = v;
    viacore_store(hd->via, addr & 0x0f, v);
}

static uint8_t hd_read_dma(diskunit_context_t *drv, uint16_t addr)
{
    return drv->cpu->cpu_last_data = 0xff;
}

static void hd_store_dma(diskunit_context_t *drv, uint16_t addr, uint8_t v)
{
    hd806x_t *hd = hd_ctx[drv->mynumber];
    unsigned int d;

    drv->cpu->cpu_last_data = v;
    if ((addr & 0xfff0) != 0x9f00) {
        return;
    }
    switch (addr & 0x0f) {
        case 0:                         /* START / CHECK */
            if (hd806x_debug && hd->valid) {
                static uint8_t last[6];
                uint8_t now[6] = { drv->drive_ram[hd->nmiram], drv->drive_ram[hd->realid],
                                   drv->drive_ram[hd->realid + 1], drv->drive_ram[hd->dskid],
                                   drv->drive_ram[hd->dskid + 1], 0 };
                if (memcmp(now, last, 5)) {
                    log_message(hd_log, "door $%02x realid %02x%02x dskid %02x%02x",
                                now[0], now[1], now[2], now[3], now[4]);
                    memcpy(last, now, 5);
                }
            }
            hd_run_jobs(hd);
            hd_update(hd);
            break;
        case 1:                         /* IRQPOL */
            hd_update(hd);
            break;
        case 2:                         /* POR */
            if (hd806x_debug) {
                log_message(hd_log, "POR");
            }
            if (hd->valid) {
                drv->drive_ram[hd->nmiram + 4] = 0x40;  /* RTI, no NMIs here */
            }
            break;
        case 3:                         /* PORBMP */
            if (hd806x_debug) {
                log_message(hd_log, "PORBMP");
            }
            if (hd->valid) {
                for (d = 0; d < 2; d++) {
                    hd_changed[drv->mynumber][d] = 0;
                    hd_refresh_drive(hd, d);
                }
            }
            break;
    }
}

void hd806x_mem_init(diskunit_context_t *drv)
{
    drivecpud_context_t *cpud = drv->cpud;

    drv->cpu->pageone = drv->drive_ram + 0x100;
    drivemem_set_func(cpud, 0x00, 0x01, hd_read_zero, hd_store_zero, NULL, drv->drive_ram, 0x000000fd);
    drivemem_set_func(cpud, 0x01, 0x40, hd_read_ram, hd_store_ram, NULL, &drv->drive_ram[0x0100], 0x01003ffd);
    drivemem_set_func(cpud, 0x40, 0x60, hd_read_pd, hd_store_pd, hd_peek_pd, NULL, 0);
    drivemem_set_func(cpud, 0x60, 0x80, hd_read_dr, hd_store_dr, hd_peek_dr, NULL, 0);
    drivemem_set_func(cpud, 0x80, 0xa0, hd_read_dma, hd_store_dma, NULL, NULL, 0);
    drivemem_set_func(cpud, 0xa0, 0xc0, hd_read_via, hd_store_via, hd_peek_via, NULL, 0);
    drivemem_set_func(cpud, 0xc0, 0x100, hd_read_rom, NULL, hd_peek_rom, &drv->trap_rom[0x4000], 0xc000fffd);
}

/* ------------------------------------------------------------------------- */

void hd806x_setup_context(diskunit_context_t *unit)
{
    hd806x_t *hd;
    via_context_t *via;
    hd806x_via_prv_t *prv;

    if (hd_log == LOG_DEFAULT) {
        hd_log = log_open("HD806x");
    }
    if (hd806x_debug < 0) {
        hd806x_debug = getenv("HD806X_DEBUG") != NULL;
        if (getenv("HD806X_JOBDELAY") != NULL) {
            hd_job_delay = atol(getenv("HD806X_JOBDELAY"));
        }
    }
    hd = lib_calloc(1, sizeof(hd806x_t));
    hd->unit = unit;
    hd_ctx[unit->mynumber] = hd;

    via = lib_calloc(1, sizeof(via_context_t));
    hd->via = via;
    prv = lib_malloc(sizeof(hd806x_via_prv_t));
    prv->hd = hd;
    via->prv = prv;
    via->context = (void *)unit;
    via->rmw_flag = &(unit->cpu->rmw_flag);
    via->clk_ptr = unit->clk_ptr;
    via->myname = lib_msprintf("806xDrive%uVia", unit->mynumber);
    via->my_module_name = lib_msprintf("806xVIA%u", unit->mynumber);
    viacore_setup_context(via);
    via->irq_line = IK_IRQ;
    via->undump_pra = v_undump_pra;
    via->undump_prb = v_undump_prb;
    via->undump_pcr = v_undump_pcr;
    via->undump_acr = v_undump_acr;
    via->store_pra = v_store_pra;
    via->store_prb = v_store_prb;
    via->store_pcr = v_store_pcr;
    via->store_acr = v_store_acr;
    via->store_sr = v_store_sr;
    via->store_t2l = v_store_t2l;
    via->read_pra = v_read_pra;
    via->read_prb = v_read_prb;
    via->set_int = v_set_int;
    via->restore_int = v_restore_int;
    via->set_ca2 = v_set_ca2;
    via->set_cb2 = v_set_cb2;
    via->reset = v_reset;
}

void hd806x_init(diskunit_context_t *unit)
{
    hd806x_t *hd = hd_ctx[unit->mynumber];

    viacore_init(hd->via, unit->cpu->alarm_context, unit->cpu->int_status);
    hd->pia_int_num = interrupt_cpu_status_int_new(unit->cpu->int_status, "806xPIA");
    hd->bus_alarm = alarm_new(unit->cpu->alarm_context, "806xBus", hd_bus_alarm, hd);
    hd->led_alarm = alarm_new(unit->cpu->alarm_context, "806xLED", hd_led_alarm, hd);
    hd->dav_alarm = alarm_new(unit->cpu->alarm_context, "806xDAV", hd_dav_alarm, hd);
    parallel_listener_add(&hd_listener);
}

void hd806x_shutdown(diskunit_context_t *unit)
{
    hd806x_t *hd = hd_ctx[unit->mynumber];

    if (hd != NULL) {
        /* the alarm goes with the drive CPU's alarm context */
        viacore_shutdown(hd->via);
        lib_free(hd);
        hd_ctx[unit->mynumber] = NULL;
    }
}

void hd806x_reset(diskunit_context_t *unit)
{
    hd806x_t *hd = hd_ctx[unit->mynumber];

    if (hd == NULL) {
        return;
    }
    memset(&hd->dr, 0, sizeof(hd->dr));
    memset(hd->job_until, 0, sizeof(hd->job_until));
    memset(&hd->pd, 0, sizeof(hd->pd));
    hd->busy = hd->again = 0;
    hd->s_atn = parallel_atn != 0;
    hd->s_davi = !parallel_dav;
    hd->s_ndaci = !parallel_ndac;
    hd->s_eoi = !(parallel_eoi && parallel_dav);
    hd->dav_latched = 0;
    hd->rfd_lock = hd->rfd_armed = 0;
    if (hd->bus_alarm != NULL) {
        alarm_unset(hd->bus_alarm);
    }
    if (hd->led_alarm != NULL) {
        alarm_unset(hd->led_alarm);
    }
    if (hd->dav_alarm != NULL) {
        alarm_unset(hd->dav_alarm);
    }
    hd->ready_since = 0;
    hd->bus_pending = 0;
    if (hd806x_is_type(unit->type)) {
        unsigned int d;

        /* track display: the volume label and the first directory block
           are on track 0 */
        for (d = 0; d < 2; d++) {
            if (unit->drives[d] != NULL) {
                unit->drives[d]->current_half_track = 0;
                unit->drives[d]->side = 0;
                unit->drives[d]->led_status = 0;
            }
            hd->led_until[d] = 0;
        }
        viacore_reset(hd->via);
        /* release the lines */
        hd->o_nrfd = hd->o_ndac = hd->o_dav = hd->o_eoi = 0;
        hd->o_bus = 0xff;
        unit->func->parallel_set_nrfd(0);
        unit->func->parallel_set_ndac(0);
        unit->func->parallel_set_dav(0);
        unit->func->parallel_set_eoi(0);
        unit->func->parallel_set_bus(0xff);
        hd_changed[unit->mynumber][0] = hd_changed[unit->mynumber][1] = 1;
        pia_update_irq(hd);
    } else {
        viacore_disable(hd->via);
    }
}
