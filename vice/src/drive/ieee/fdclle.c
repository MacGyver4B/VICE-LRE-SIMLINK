/*
 * fdclle.c - Disk controller of the SFD 1001 at chip level.
 *
 * Written by
 *  Claude (natas) <noreply@anthropic.com>
 *
 * The behaviour of the read/write logic (bit clock, shift registers, sync,
 * byte ready, GCR ROM 901467) and the track layout follow the MAME emulation
 * of the 8050 FDC by Curt Coder (BSD-3-Clause, src/devices/bus/ieee488/
 * c8050fdc.cpp, src/lib/formats/d80_dsk.cpp). The port assignments follow
 * the source of the SFD 1001 controller ROM (single.src, 1981/1983) and
 * schematic 251406.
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
 * Controller of the SFD 1001 (and of the 8250 LP):
 *
 *   6502, 1 MHz, BYTE READY on SO
 *   $0000-$003f  RAM of the 6530 (mirrored at $0100, $0200, $0300)
 *   $0040-$004f  6522: PA = data in, PB = steppers, motors, PLL, SYNC (PB7)
 *                CA1 = READY, CA2 = MODE SEL (sync), CB1 = ERROR,
 *                CB2 = R/W SEL (1 = read)
 *   $0080-$008f  6530 I/O: PA = data out, PB0 = drive select, PB1/2 = bit
 *                density, PB3 = write protect (1 = protected), PB4 = odd head
 *                (1 = side 0), PB6 = 0 double sided; timer IRQ to the CPU
 *   $0400-$13ff  4 KB RAM shared with the DOS CPU ($1000-$4fff there)
 *   $1800-$1fff  controller ROM (2716)
 *   only A0-A12 are decoded
 *
 * The disk turns at 300 rpm. A track is a ring of bits written with the bit
 * clock of its zone, 6 MHz / (16 - DS). The head reads at its own bit clock,
 * so the angle of the disk is kept in ticks of 6 MHz (1200000 per turn).
 */

#include "vice.h"

#include <stdio.h>
#include <string.h>

#include "alarm.h"
#include "diskimage.h"
#include "drive.h"
#include "drivetypes.h"
#include "crc32.h"
#include "fdclle.h"
#include "sasille.h"
#include "wd1797lle.h"
#include "lib.h"
#include "log.h"
#include "sysfile.h"
#include "types.h"

/* #define FDCLLE_DEBUG */

#define TICKS_PER_TURN  1200000         /* 6 MHz, 200 ms */
#define NUM_CYL         80              /* head positions */
#define NUM_SIDES       2
#define CYL_TRACKS      77              /* tracks per side on the disk */
#define CPU_RUN_SLICE   32              /* cycles between alarms */

/* ------------------------------------------------------------------------- */
/* GCR ROM 901467 and its bit order, as in MAME c8050fdc.cpp */

#define BITN(x, n) (((x) >> (n)) & 1)
#define GCR_DECODE(_e, _i) \
    ((BITN(_e, 6) << 7) | (BITN(_i, 7) << 6) | ((_e) & 0x33) | (BITN(_e, 2) << 3) | ((_i) & 0x04))
#define GCR_ENCODE(_e, _i) \
    ((((_e) & 0xc0) << 2) | ((_i) & 0x80) | (((_e) & 0x3c) << 1) | ((_i) & 0x04) | ((_e) & 0x03))

static const uint8_t gcr_tab[16] = {
    0x0a, 0x0b, 0x12, 0x13, 0x0e, 0x0f, 0x16, 0x17,
    0x09, 0x19, 0x1a, 0x1b, 0x0d, 0x1d, 0x1e, 0x15
};

/* gap after the data block, per zone (MAME d80_dsk.cpp) */
static const unsigned int zone_gap2[4] = { 30, 23, 21, 22 };
/* skew in 1/100000 turn, as the CBM DOS 2.7 formatter of the SFD 1001
   (controller 251257-02A) leaves it, measured with this emulation:
   side 0 of a cylinder against side 0 of the previous one, and side 1
   against side 0 of the same cylinder. The Speedos controller differs by
   about 0.4 sectors. */
static const uint32_t step_skew[4] = { 57261, 35440, 13611, 91776 };
static const uint32_t head_skew[4] = { 74680, 63760, 52850, 41930 };

static int track_zone(unsigned int track) /* track 1..77 on a side */
{
    if (track <= 39) {
        return 3;
    } else if (track <= 53) {
        return 2;
    } else if (track <= 64) {
        return 1;
    }
    return 0;
}

static unsigned int zone_sectors(int zone)
{
    static const unsigned int s[4] = { 23, 25, 27, 29 };
    return s[zone];
}

/* 2040/3040/4040: 35 tracks, zones as on the 1541 */
#define CBM2040_TRACKS 35

static int track_zone_2040(unsigned int track)
{
    if (track <= 17) {
        return 3;
    } else if (track <= 24) {
        return 2;
    } else if (track <= 30) {
        return 1;
    }
    return 0;
}

/* DOS 1 (2040, D67) has 20 sectors in zone 2, DOS 2 (3040/4040, D64) 19 */
static unsigned int zone_sectors_2040(int zone, int dos1)
{
    static const unsigned int s[4] = { 17, 18, 19, 21 };
    return (zone == 2 && dos1) ? 20 : s[zone];
}

/* ------------------------------------------------------------------------- */

typedef struct gcr_track_s {
    uint8_t *data;              /* bits, MSB first */
    unsigned int bits;          /* length of the ring in bits */
    int zone;                   /* bit clock it was written with */
    int dirty;
} gcr_track_t;

/* one drive mechanism with its disk */
typedef struct fdclle_mech_s {
    int motor;                  /* 1 = on */
    int stp;                    /* stepper phases */
    int counts;                 /* counter stepper: counts since the last track */
    int cyl;                    /* 0 = track 1 */
    uint32_t angle;             /* of the disk, 0..TICKS_PER_TURN-1 */
    int wps_override;           /* -1 none, else forced value */
    CLOCK wps_until;
    struct disk_image_s *image;
    gcr_track_t trk[NUM_SIDES][NUM_CYL];
} fdclle_mech_t;

typedef struct fdclle_s {
    diskunit_context_t *drv;
    alarm_t *alarm;
    int running;

    /* CPU */
    uint8_t a, x, y, sp, p;
    uint16_t pc;
    CLOCK clk;
    int jammed;

    /* memory */
    uint8_t ram[128];           /* 6530: 64 bytes, 8280: 128 bytes */
    uint8_t *shared;            /* 4 KB, shared with the DOS CPU */

    /* 6530 */
    uint8_t m_pa, m_ddra, m_pb, m_ddrb;
    int m_tshift;
    int m_tspin;                /* timer ran out, counts with clock/1 */
    CLOCK m_ttarget;            /* clock when the counter reaches 0 */
    int m_tirq, m_tie;

    /* 6522 */
    uint8_t v_orb, v_ora, v_ddrb, v_ddra;
    uint8_t v_acr, v_pcr, v_ifr, v_ier;
    uint8_t v_t1ll, v_t1lh, v_t2ll;
    CLOCK v_t1start;
    uint16_t v_t1startval;
    int v_t1armed;
    CLOCK v_t2start;
    uint16_t v_t2startval;
    int v_t2armed;
    uint8_t v_ira_latch;

    /* read/write logic */
    CLOCK e_clk;                /* engine is up to this CPU clock */
    unsigned int e_ticks;       /* 6 MHz ticks towards the next bit */
    unsigned int bitpos;        /* bit under the head */
    int bitpos_valid;           /* 0: take it from the angle */
    uint16_t shift_reg;
    uint16_t shift_reg_write;
    int bit_counter;
    int sync;                   /* 0 = sync */
    int ready;                  /* 0 = byte ready */
    int brdy;
    int error;
    uint8_t e;
    unsigned int i;
    int so_pending;

    /* drive outputs */
    int ds;
    int mode_sel;
    int rw_sel;
    int odd_hd;
    uint8_t pi;
    int drv_sel;                /* 6530 PB0 */
    int side;                   /* both heads of a drive select the same side */
    int single_sided;           /* 8050: 6530 PB6 = 1 */
    int counter_stepper;        /* binary stepper: counts per track, 0 = phases */
    int fam2040;                /* 2040/3040/4040 */
    int fam8280;                /* 8280: WD1797 instead of the GCR logic */
    unsigned int clk_mul, clk_div;  /* controller clock / drive clock */
    uint8_t fk5;                /* 8280: drive select, density, motor */
    wd1797lle_t *wd;
    int fam9000;                /* D9060/D9090: SASI at the 6522 */
    sasille_t *sasi;
    unsigned int req_seen;      /* REQ assertions already given to CA1 */
    unsigned int clk_ticks;     /* bit clock ticks per CPU cycle: 6 or 4 */
    const uint8_t *rom;

    fdclle_mech_t mech[2];      /* drive 0 and 1 */
} fdclle_t;

static fdclle_t fdcl[NUM_DISK_UNITS];
/* controller ROMs: 0 = 1001, 1 = 8050, 2 = 8250, 3 = 2040, 4 = 3040,
   5 = 4040, 6 = 8280, 7 = D9060/D9090 */
#define NUM_FDC_ROMS 8
static uint8_t fdc_rom[NUM_FDC_ROMS][FDCLLE_ROM_SIZE];
static int fdc_rom_loaded[NUM_FDC_ROMS];
/* 8050 Micropolis: the stepper lines are a binary counter, four counts
   per track */
static int fdc_rom_counter_stepper[NUM_FDC_ROMS];

/* controller ROMs for drives whose stepper lines count in binary
   (CRC32 of the 1 KB 6530 ROM); the IRQ routine adds or subtracts one
   per interrupt and moves the track number every fourth time */
static const uint32_t counter_stepper_roms[] = {
    0xbab998c9,     /* 901885-04, DOS 2.7 Micropolis */
};

/* 2040/3040/4040: 35 tracks, 16 MHz bit clock, SYNC at the 6530,
   BYTE READY only at the VIA */
static int is_2040_family(unsigned int type)
{
    return type == DRIVE_TYPE_2040 || type == DRIVE_TYPE_3040 || type == DRIVE_TYPE_4040;
}

static uint8_t gcr_rom[0x800];
static int gcr_rom_loaded = 0;
static log_t fdclle_log = LOG_DEFAULT;

/* ------------------------------------------------------------------------- */
/* ROMs */

/* all bytes the same */
static int is_filler(const uint8_t *p, size_t len)
{
    size_t k;

    for (k = 1; k < len; k++) {
        if (p[k] != p[0]) {
            return 0;
        }
    }
    return 1;
}

static int rom_index(unsigned int type)
{
    switch (type) {
        case DRIVE_TYPE_1001:
            return 0;
        case DRIVE_TYPE_8050:
            return 1;
        case DRIVE_TYPE_8250:
            return 2;
        case DRIVE_TYPE_2040:
            return 3;
        case DRIVE_TYPE_3040:
            return 4;
        case DRIVE_TYPE_4040:
            return 5;
        case DRIVE_TYPE_8280:
            return 6;
        case DRIVE_TYPE_9000:
            return 7;
        default:
            return -1;
    }
}

int fdclle_load_rom(unsigned int type, const char *name)
{
    uint8_t buf[FDCLLE_ROM_SIZE];
    int len;
    int n = rom_index(type);

    if (n < 0) {
        return -1;
    }
    fdc_rom_loaded[n] = 0;
    if (name == NULL || *name == 0) {
        return 0;
    }
    len = sysfile_load(name, "DRIVES", buf, 0x400, FDCLLE_ROM_SIZE);
    if (len < 0) {
        log_message(fdclle_log, "controller ROM `%s' not found, controller emulated at job level.", name);
        return 0;
    }
    /* sysfile_load puts a 1 KB ROM (in the 6530 at $1c00) at the end;
       mirror it into the lower half */
    if (len == 0x400) {
        memcpy(buf, buf + 0x400, 0x400);
    }
    /* three ROM variants: the 1 KB ROM inside the 6530, a 2 KB 2716
       (SFD 1001, Speedos) and the 2316 of the 8250 LP, of which only
       1 KB is connected; its dump (251474-01B) has the code in the
       lower half and a single filler byte above */
    if (len == FDCLLE_ROM_SIZE && is_filler(buf + 0x400, 0x400)) {
        memcpy(buf + 0x400, buf, 0x400);
        log_message(fdclle_log, "controller ROM `%s': only the lower 1 KB is used.", name);
    }
    memcpy(fdc_rom[n], buf, FDCLLE_ROM_SIZE);
    fdc_rom_loaded[n] = 1;
    fdc_rom_counter_stepper[n] = 0;
    {
        uint32_t crc = crc32_buf((const char *)buf + 0x400, 0x400);
        size_t k;

        for (k = 0; k < sizeof counter_stepper_roms / sizeof counter_stepper_roms[0]; k++) {
            if (crc == counter_stepper_roms[k]) {
                fdc_rom_counter_stepper[n] = 1;
                log_message(fdclle_log, "controller ROM `%s': Micropolis stepper.", name);
            }
        }
    }


    if (!gcr_rom_loaded) {
        if (sysfile_load("gcr-901467.bin", "DRIVES", gcr_rom, 0x800, 0x800) >= 0) {
            gcr_rom_loaded = 1;
        } else {
            log_warning(fdclle_log, "GCR ROM `gcr-901467.bin' not found, controller emulated at job level.");
        }
    }
    return 0;
}

int fdclle_active(diskunit_context_t *drv)
{
    int n = rom_index(drv->type);

    /* the 8280 has a WD1797 and needs no GCR ROM */
    return n >= 0 && fdc_rom_loaded[n]
           && (gcr_rom_loaded || drv->type == DRIVE_TYPE_8280
               || drv->type == DRIVE_TYPE_9000)
           && drv->drives[0]->true_emulation;
}

/* ------------------------------------------------------------------------- */
/* disk: GCR tracks from the image and back */

typedef struct bitw_s {
    uint8_t *buf;
    unsigned int pos;
    unsigned int max;
} bitw_t;

static void bw_bit(bitw_t *w, int b)
{
    if (w->pos < w->max) {
        if (b) {
            w->buf[w->pos >> 3] |= (uint8_t)(0x80 >> (w->pos & 7));
        }
        w->pos++;
    }
}

static void bw_gcr(bitw_t *w, uint8_t byte)
{
    unsigned int v = (unsigned int)(gcr_tab[byte >> 4] << 5) | gcr_tab[byte & 15];
    int n;

    for (n = 9; n >= 0; n--) {
        bw_bit(w, (v >> n) & 1);
    }
}

static void bw_sync(bitw_t *w, int bytes)
{
    int n;

    for (n = 0; n < bytes * 10; n++) {
        bw_bit(w, 1);
    }
}

static int get_bit(const gcr_track_t *t, unsigned int n)
{
    return (t->data[n >> 3] >> (7 - (n & 7))) & 1;
}

static void put_bit(gcr_track_t *t, unsigned int n, int b)
{
    if (b) {
        t->data[n >> 3] |= (uint8_t)(0x80 >> (n & 7));
    } else {
        t->data[n >> 3] &= (uint8_t)~(0x80 >> (n & 7));
    }
}

static void free_tracks(fdclle_mech_t *m)
{
    int s, c;

    for (s = 0; s < NUM_SIDES; s++) {
        for (c = 0; c < NUM_CYL; c++) {
            lib_free(m->trk[s][c].data);
            m->trk[s][c].data = NULL;
            m->trk[s][c].bits = 0;
            m->trk[s][c].dirty = 0;
        }
    }
}

static void build_tracks_2040(fdclle_mech_t *m);

static void build_tracks(fdclle_mech_t *m)
{
    struct disk_image_s *img = m->image;
    uint8_t sec[256];
    uint8_t id1 = 0, id2 = 0;
    int sides, s, c;
    uint32_t skew0 = 0;         /* angle of side 0 of the cylinder */
    disk_addr_t dadr;

    free_tracks(m);
    if (img == NULL) {
        return;
    }
    if (img->type == DISK_IMAGE_TYPE_D64 || img->type == DISK_IMAGE_TYPE_D67) {
        build_tracks_2040(m);
        return;
    }
    sides = (img->type == DISK_IMAGE_TYPE_D82) ? 2 : 1;

    dadr.track = 39;
    dadr.sector = 0;
    if (disk_image_read_sector(img, sec, &dadr) == 0) {
        id1 = sec[0x18];
        id2 = sec[0x19];
    }

    for (c = 0; c < CYL_TRACKS; c++) {
        if (c) {
            skew0 = (skew0 + step_skew[track_zone((unsigned int)c + 1)]) % 100000u;
        }
        for (s = 0; s < sides; s++) {
            gcr_track_t *t = &m->trk[s][c];
            int zone = track_zone((unsigned int)c + 1);
            unsigned int ns = zone_sectors(zone);
            /* bits per turn at the bit clock of the zone, 6 MHz / (16 - zone) */
            unsigned int total = TICKS_PER_TURN / (unsigned int)(16 - zone);
            unsigned int logtrk = (unsigned int)(1 + c + s * CYL_TRACKS);
            unsigned int n, off;
            uint8_t *tmp;
            bitw_t w;

            t->bits = total;
            t->zone = zone;
            t->data = lib_calloc(1, (total + 7) / 8);
            tmp = lib_calloc(1, (total + 7) / 8);
            w.buf = tmp;
            w.pos = 0;
            w.max = total;

            for (n = 0; n < ns; n++) {
                uint8_t chk = 0;
                unsigned int k;

                dadr.track = logtrk;
                dadr.sector = n;
                memset(sec, 0, sizeof sec);
                disk_image_read_sector(img, sec, &dadr);

                bw_sync(&w, 4);
                bw_gcr(&w, 0x08);
                bw_gcr(&w, (uint8_t)(n ^ logtrk ^ id2 ^ id1));
                bw_gcr(&w, (uint8_t)n);
                bw_gcr(&w, (uint8_t)logtrk);
                bw_gcr(&w, id2);
                bw_gcr(&w, id1);
                for (k = 0; k < 20; k++) {
                    bw_gcr(&w, 0x0f);
                }
                bw_sync(&w, 5);
                bw_gcr(&w, 0x07);
                for (k = 0; k < 256; k++) {
                    bw_gcr(&w, sec[k]);
                    chk ^= sec[k];
                }
                bw_gcr(&w, chk);
                bw_gcr(&w, chk);
                bw_gcr(&w, 0x00);
                for (k = 0; k < zone_gap2[zone]; k++) {
                    bw_gcr(&w, 0x00);
                }
            }
            while (w.pos + 10 <= total) {
                bw_gcr(&w, 0x00);
            }
            /* the rest stays 0 */

            /* skew, as the drive formats a disk */
            off = (unsigned int)(((uint64_t)((skew0 + (s ? head_skew[zone] : 0)) % 100000u) * total) / 100000u);
            for (n = 0; n < total; n++) {
                put_bit(t, (n + off) % total, (tmp[n >> 3] >> (7 - (n & 7))) & 1);
            }
            lib_free(tmp);
        }
    }
}

/* 2040/3040/4040 (D67, D64): sectors evenly spread over the track,
   header and data block as the 4040 writes them */
static void build_tracks_2040(fdclle_mech_t *m)
{
    struct disk_image_s *img = m->image;
    int dos1 = (img->type == DISK_IMAGE_TYPE_D67);
    uint8_t sec[256];
    uint8_t id1 = 0, id2 = 0;
    unsigned int c;
    disk_addr_t dadr;

    dadr.track = 18;
    dadr.sector = 0;
    if (disk_image_read_sector(img, sec, &dadr) == 0) {
        id1 = sec[0xa2];
        id2 = sec[0xa3];
    }

    for (c = 0; c < CBM2040_TRACKS; c++) {
        gcr_track_t *t = &m->trk[0][c];
        unsigned int logtrk = c + 1;
        int zone = track_zone_2040(logtrk);
        unsigned int ns = zone_sectors_2040(zone, dos1);
        /* bits per turn at the bit clock of the zone, 4 MHz / (16 - zone) */
        unsigned int total = 800000u / (unsigned int)(16 - zone);
        unsigned int n;
        bitw_t w;

        t->bits = total;
        t->zone = zone;
        t->data = lib_calloc(1, (total + 7) / 8);
        w.buf = t->data;
        w.max = total;

        for (n = 0; n < ns; n++) {
            uint8_t chk = 0;
            unsigned int k;

            dadr.track = logtrk;
            dadr.sector = n;
            memset(sec, 0, sizeof sec);
            disk_image_read_sector(img, sec, &dadr);

            w.pos = (unsigned int)(((uint64_t)n * total) / ns);
            bw_sync(&w, 4);
            bw_gcr(&w, 0x08);
            bw_gcr(&w, (uint8_t)(n ^ logtrk ^ id2 ^ id1));
            bw_gcr(&w, (uint8_t)n);
            bw_gcr(&w, (uint8_t)logtrk);
            bw_gcr(&w, id2);
            bw_gcr(&w, id1);
            bw_gcr(&w, 0x0f);
            bw_gcr(&w, 0x0f);
            for (k = 0; k < 9; k++) {
                bw_gcr(&w, 0x00);
            }
            bw_sync(&w, 4);
            bw_gcr(&w, 0x07);
            for (k = 0; k < 256; k++) {
                bw_gcr(&w, sec[k]);
                chk ^= sec[k];
            }
            bw_gcr(&w, chk);
            bw_gcr(&w, 0x00);
            bw_gcr(&w, 0x00);
            /* gap up to the next sector */
            while (w.pos + 10 <= (unsigned int)(((uint64_t)(n + 1) * total) / ns)) {
                bw_gcr(&w, 0x00);
            }
        }
    }
}

static int gcr_val(unsigned int v)
{
    int n;

    for (n = 0; n < 16; n++) {
        if (gcr_tab[n] == v) {
            return n;
        }
    }
    return -1;
}

/* read a GCR byte at bit position p, -1 on a code error */
static int read_gcr_byte(const gcr_track_t *t, unsigned int p)
{
    unsigned int v = 0;
    int n, hi, lo;

    for (n = 0; n < 10; n++) {
        v = (v << 1) | (unsigned int)get_bit(t, (p + (unsigned int)n) % t->bits);
    }
    hi = gcr_val(v >> 5);
    lo = gcr_val(v & 31);
    if (hi < 0 || lo < 0) {
        return -1;
    }
    return (hi << 4) | lo;
}

/* after a sync starting at p: position of the first bit after it, or -1 */
static int find_sync(const gcr_track_t *t, unsigned int start, unsigned int *after)
{
    unsigned int n, ones = 0;

    for (n = 0; n < t->bits + 20; n++) {
        unsigned int p = (start + n) % t->bits;
        if (get_bit(t, p)) {
            ones++;
        } else {
            if (ones >= 10) {
                *after = p;
                return (int)n;
            }
            ones = 0;
        }
    }
    return -1;
}

/* decode a changed track back into the image */
/* bits of a sector with header, gaps and data block (zone 0, generous) */
#define SECTOR_SCAN_EXTRA 4000

static void flush_track(fdclle_mech_t *m, int s, int c)
{
    gcr_track_t *t = &m->trk[s][c];
    unsigned int pos = 0, scanned = 0, after;
    unsigned int logtrk = (unsigned int)(1 + c + s * CYL_TRACKS);
    int last_sector = -1;

    if (t->data == NULL || !t->dirty || m->image == NULL) {
        return;
    }
    t->dirty = 0;
#ifdef FDCLLE_DEBUG
    {
        /* angle of the header of sector 0, for the skew of the formatter */
        unsigned int q = 0, sc = 0, aft;
        int nn;
        while (sc < t->bits && (nn = find_sync(t, q, &aft)) >= 0) {
            sc += (unsigned int)nn + 1;
            q = aft;
            if (read_gcr_byte(t, q) == 0x08 && read_gcr_byte(t, q + 20) == 0) {
                log_message(fdclle_log, "skew side %d cyl %d zone %d sector0 at %u of %u (angle %.4f)",
                            s, c, t->zone, q, t->bits, (double)q / t->bits);
                break;
            }
            q = (q + 10) % t->bits;
            sc += 10;
        }
    }
#endif
    if (m->image->read_only) {
        return;
    }

    /* one turn plus one sector, so that a sector whose header lies
       before the end of the ring and whose data block lies after it
       is decoded too */
    while (scanned < t->bits + SECTOR_SCAN_EXTRA) {
        int n = find_sync(t, pos, &after);
        int b;

        if (n < 0) {
            break;
        }
        scanned += (unsigned int)n + 1;
        pos = after;
        b = read_gcr_byte(t, pos);
        if (b == 0x08) {
            int sec = read_gcr_byte(t, pos + 20);
            int trk = read_gcr_byte(t, pos + 30);
            last_sector = (trk == (int)logtrk) ? sec : -1;
        } else if (b == 0x07 && last_sector >= 0) {
            uint8_t buf[256];
            uint8_t chk = 0;
            int k, ok = 1;
            disk_addr_t dadr;

            for (k = 0; k < 256; k++) {
                int v = read_gcr_byte(t, pos + 10 + (unsigned int)k * 10);
                if (v < 0) {
                    ok = 0;
                    break;
                }
                buf[k] = (uint8_t)v;
                chk ^= (uint8_t)v;
            }
            if (ok && read_gcr_byte(t, pos + 10 + 2560) == chk) {
                dadr.track = logtrk;
                dadr.sector = (unsigned int)last_sector;
                disk_image_write_sector(m->image, buf, &dadr);
            }
            last_sector = -1;
        }
        pos = (pos + 10) % t->bits;
        scanned += 10;
    }
}

static void flush_all(fdclle_mech_t *m)
{
    int s, c;

    for (s = 0; s < NUM_SIDES; s++) {
        for (c = 0; c < NUM_CYL; c++) {
            flush_track(m, s, c);
        }
    }
}

/* ------------------------------------------------------------------------- */
/* mechanics */

static gcr_track_t *cur_track(fdclle_t *f)
{
    fdclle_mech_t *m = &f->mech[f->drv_sel];
    gcr_track_t *t = &m->trk[f->side][m->cyl];

    return t->data ? t : NULL;
}

static void show_track(fdclle_t *f, int d)
{
    drive_t *drive = f->drv->drives[d];

    if (drive != NULL) {
        drive->current_half_track = (unsigned int)(2 * (f->mech[d].cyl + 1 + f->side * CYL_TRACKS));
    }
}

static void head_moved(fdclle_t *f, int d, int newcyl)
{
    fdclle_mech_t *m = &f->mech[d];

    if (newcyl < 0) {
        newcyl = 0;
    }
    if (newcyl >= NUM_CYL) {
        newcyl = NUM_CYL - 1;
    }
    if (newcyl != m->cyl) {
        flush_track(m, f->side, m->cyl);
        m->cyl = newcyl;
        if (d == f->drv_sel) {
            f->bitpos_valid = 0;
        }
        show_track(f, d);
    }
}

static void side_changed(fdclle_t *f, int newside)
{
    int d;

    if (newside != f->side) {
        for (d = 0; d < 2; d++) {
            flush_track(&f->mech[d], f->side, f->mech[d].cyl);
        }
        f->side = newside;
        f->bitpos_valid = 0;
        for (d = 0; d < 2; d++) {
            show_track(f, d);
        }
    }
}

static void stepper(fdclle_t *f, int d, int stp)
{
    fdclle_mech_t *m = &f->mech[d];
    int dir = 0;

    if (!m->motor) {
        m->stp = stp;
        return;
    }
    if (f->counter_stepper) {
        /* counting up moves the head inwards */
        if (stp == ((m->stp + 1) & 3)) {
            m->counts++;
        } else if (stp == ((m->stp - 1) & 3)) {
            m->counts--;
        }
        m->stp = stp;
        if (m->counts >= f->counter_stepper) {
            m->counts = 0;
            head_moved(f, d, m->cyl + 1);
        } else if (m->counts <= -f->counter_stepper) {
            m->counts = 0;
            head_moved(f, d, m->cyl - 1);
        }
        return;
    }
    switch (m->stp) {
        case 0: dir = (stp == 1) ? 1 : (stp == 2) ? -1 : 0; break;
        case 1: dir = (stp == 3) ? 1 : (stp == 0) ? -1 : 0; break;
        case 2: dir = (stp == 0) ? 1 : (stp == 3) ? -1 : 0; break;
        case 3: dir = (stp == 2) ? 1 : (stp == 1) ? -1 : 0; break;
    }
    m->stp = stp;
    if (dir) {
        head_moved(f, d, m->cyl + dir);
    }
}

/* write protect switch of the selected drive */
static int wps_now(fdclle_t *f)
{
    fdclle_mech_t *m = &f->mech[f->drv_sel];

    if (m->wps_override >= 0) {
        if (f->clk < m->wps_until) {
            return m->wps_override;
        }
        m->wps_override = -1;
    }
    if (m->image == NULL) {
        return 0;
    }
    return m->image->read_only ? 1 : 0;
}

/* ------------------------------------------------------------------------- */
/* read/write logic, one bit cell */

static void via_ca1(fdclle_t *f, int level, int old);
static void via_cb1(fdclle_t *f, int level, int old);

static void engine_bit(fdclle_t *f)
{
    gcr_track_t *t = cur_track(f);
    int bit = 0;
    int sync, ready, brdy, error;

    if (t != NULL) {
        unsigned int p;

        /* at the bit clock the track was written with, the head moves one
           bit per clock; otherwise the bits are taken by the angle */
        if (f->bitpos_valid && t->zone == f->ds) {
            p = f->bitpos + 1;
            if (p >= t->bits) {
                p = 0;
            }
        } else {
            p = (unsigned int)(((uint64_t)f->mech[f->drv_sel].angle * t->bits) / TICKS_PER_TURN);
            f->bitpos_valid = (t->zone == f->ds);
        }
        f->bitpos = p;

        if (f->rw_sel) {
            bit = get_bit(t, p);
        } else if (!wps_now(f) && f->mech[f->drv_sel].motor) {
            put_bit(t, p, (f->shift_reg_write >> 9) & 1);
            t->dirty = 1;
        }
    }

    f->shift_reg = (uint16_t)(((f->shift_reg << 1) | (unsigned int)bit) & 0x3ff);
    sync = !((f->shift_reg == 0x3ff) && f->rw_sel);

    if (!sync) {
        f->bit_counter = 0;
    } else if (f->sync) {
        f->bit_counter++;
        if (f->bit_counter == 10) {
            f->bit_counter = 0;
        }
    }

    if (f->rw_sel) {
        f->i = (1u << 10) | f->shift_reg;
    } else {
        f->i = ((unsigned int)(f->pi & 0xf0) << 1) | ((unsigned int)f->mode_sel << 4) | (f->pi & 0x0f);
    }
    f->e = gcr_rom[f->i & 0x7ff];

    ready = !(f->bit_counter == 9);
    brdy = ready;
    error = !(ready || BITN(f->e, 3));

    if (!ready) {
        f->shift_reg_write = (uint16_t)GCR_ENCODE(f->e, f->i);
    } else {
        f->shift_reg_write = (uint16_t)((f->shift_reg_write << 1) & 0x3ff);
    }

    if (brdy != f->brdy) {
        if (!brdy && !f->fam2040) {
            f->so_pending = 1;      /* 8050: BYTE READY also at SO */
        }
        f->brdy = brdy;
    }
    if (ready != f->ready) {
        int old = f->ready;
        f->ready = ready;
        via_ca1(f, ready, old);
    }
    f->sync = sync;
    if (error != f->error) {
        int old = f->error;
        f->error = error;
        via_cb1(f, error, old);
    }
}

/* run the read/write logic and the disk up to CPU clock c */
static void engine_run(fdclle_t *f, CLOCK c)
{
    if (f->fam9000) {
        f->e_clk = c;
        return;
    }
    if (f->fam8280) {
        int d;

        wd1797lle_run(f->wd, c);
        if (wd1797lle_drq_rose(f->wd)) {
            f->so_pending = 1;  /* DRQ at SO */
        }
        for (d = 0; d < 2; d++) {
            if (f->drv->drives[d] != NULL) {
                f->drv->drives[d]->current_half_track = (unsigned int)(2 * wd1797lle_cyl(f->wd, d));
            }
        }
        return;
    }
    while (f->e_clk < c) {
        int d;

        f->e_clk++;
        for (d = 0; d < 2; d++) {
            if (f->mech[d].motor) {
                f->mech[d].angle += 6;
                if (f->mech[d].angle >= TICKS_PER_TURN) {
                    f->mech[d].angle -= TICKS_PER_TURN;
                }
            }
        }
        if (!f->mech[f->drv_sel].motor) {
            continue;
        }
        f->e_ticks += f->clk_ticks;
        while (f->e_ticks >= (unsigned int)(16 - f->ds)) {
            f->e_ticks -= (unsigned int)(16 - f->ds);
            engine_bit(f);
        }
    }
}

/* ------------------------------------------------------------------------- */
/* 6530 */

static void m_timer_update(fdclle_t *f, CLOCK c)
{
    if (!f->m_tspin && c >= f->m_ttarget) {
        f->m_tspin = 1;
        f->m_tirq = 1;
    }
}

static uint8_t m_timer_value(fdclle_t *f, CLOCK c)
{
    m_timer_update(f, c);
    if (f->m_tspin) {
        return (uint8_t)(0xff - ((c - f->m_ttarget) & 0xff));
    } else {
        CLOCK remain = f->m_ttarget - c;
        uint8_t val = (uint8_t)(remain >> f->m_tshift);
        return (remain & ((1u << f->m_tshift) - 1)) ? val : (uint8_t)(val - 1);
    }
}

static void m_timer_start(fdclle_t *f, uint8_t data, CLOCK c)
{
    f->m_tspin = 0;
    f->m_ttarget = c + 1 + ((CLOCK)data << f->m_tshift);
}

static uint8_t m_pb_in(fdclle_t *f)
{
    uint8_t in = 0xff;

    in &= (uint8_t)~0x08;
    if (wps_now(f)) {
        in |= 0x08;
    }
    in &= (uint8_t)~0x40;
    if (f->fam2040 ? f->sync : f->single_sided) {
        in |= 0x40;
    }
    return (uint8_t)((f->m_pb & f->m_ddrb) | (in & ~f->m_ddrb));
}

static void m_pb_out(fdclle_t *f)
{
    uint8_t out = (uint8_t)((f->m_pb & f->m_ddrb) | ~f->m_ddrb);
    int ds = (out >> 1) & 3;
    int odd = (out >> 4) & 1;
    int sel = out & 1;

    if (f->drv->type == DRIVE_TYPE_1001) {
        sel = 0;
    }
    if (f->fam2040) {
        odd = 1;                /* single sided */
    }
    if (sel != f->drv_sel) {
        f->drv_sel = sel;
        f->bitpos_valid = 0;
    }

    if (ds != f->ds) {
        f->ds = ds;
        f->bitpos_valid = 0;
    }
    if (odd != f->odd_hd) {
        f->odd_hd = odd;
        side_changed(f, (odd || f->single_sided || f->fam2040) ? 0 : 1);
    }
}

static uint8_t m_read(fdclle_t *f, unsigned int reg, CLOCK c)
{
    switch (reg & 0x0f) {
        case 0x0:
        case 0x8:
            return (uint8_t)((f->m_pa & f->m_ddra) | ~f->m_ddra);
        case 0x1:
        case 0x9:
            return f->m_ddra;
        case 0x2:
        case 0xa:
            return m_pb_in(f);
        case 0x3:
        case 0xb:
            return f->m_ddrb;
        case 0x4:
        case 0x6:
        case 0xc:
        case 0xe: {
            uint8_t v = m_timer_value(f, c);
            f->m_tirq = 0;
            if (f->m_tspin) {
                m_timer_start(f, v, c);
            }
            f->m_tie = (reg & 8) ? 1 : 0;
            return v;
        }
        default:
            m_timer_update(f, c);
            return f->m_tirq ? 0x80 : 0x00;
    }
}

static void m_write(fdclle_t *f, unsigned int reg, uint8_t val, CLOCK c)
{
    static const int shifts[4] = { 0, 3, 6, 10 };

    switch (reg & 0x0f) {
        case 0x0:
            f->m_pa = val;
            f->pi = (uint8_t)((f->m_pa & f->m_ddra) | ~f->m_ddra);
            break;
        case 0x1:
            f->m_ddra = val;
            f->pi = (uint8_t)((f->m_pa & f->m_ddra) | ~f->m_ddra);
            break;
        case 0x2:
            f->m_pb = val;
            m_pb_out(f);
            break;
        case 0x3:
            f->m_ddrb = val;
            m_pb_out(f);
            break;
        case 0x4: case 0x5: case 0x6: case 0x7:
        case 0xc: case 0xd: case 0xe: case 0xf:
            f->m_tshift = shifts[reg & 3];
            m_timer_start(f, val, c);
            f->m_tirq = 0;
            f->m_tie = (reg & 8) ? 1 : 0;
            break;
        default:
            break;
    }
}

/* ------------------------------------------------------------------------- */
/* 6522 */

#define VIA_IFR_CA2 0x01
#define VIA_IFR_CA1 0x02
#define VIA_IFR_SR  0x04
#define VIA_IFR_CB2 0x08
#define VIA_IFR_CB1 0x10
#define VIA_IFR_T2  0x20
#define VIA_IFR_T1  0x40

static void via_ca1(fdclle_t *f, int level, int old)
{
    int pos = f->v_pcr & 0x01;

    if ((pos && !old && level) || (!pos && old && !level)) {
        f->v_ifr |= VIA_IFR_CA1;
        f->v_ira_latch = (uint8_t)GCR_DECODE(f->e, f->i);
    }
}

static void via_cb1(fdclle_t *f, int level, int old)
{
    int pos = (f->v_pcr >> 4) & 0x01;

    if ((pos && !old && level) || (!pos && old && !level)) {
        f->v_ifr |= VIA_IFR_CB1;
    }
}

static uint16_t via_t1_value(fdclle_t *f, CLOCK c)
{
    return (uint16_t)(f->v_t1startval - (uint16_t)(c - f->v_t1start));
}

static void via_timers_update(fdclle_t *f, CLOCK c)
{
    if (f->v_t1armed && (c - f->v_t1start) > f->v_t1startval) {
        f->v_ifr |= VIA_IFR_T1;
        if (f->v_acr & 0x40) {
            uint16_t latch = (uint16_t)(f->v_t1ll | (f->v_t1lh << 8));
            f->v_t1start += (CLOCK)f->v_t1startval + 2;
            f->v_t1startval = latch;
        } else {
            f->v_t1armed = 0;
        }
    }
    if (f->v_t2armed && (c - f->v_t2start) > f->v_t2startval) {
        f->v_ifr |= VIA_IFR_T2;
        f->v_t2armed = 0;
    }
}

/* D9060/D9090: SASI at the 6522 (MAME d9060.cpp): PA data, PB0 SEL,
   PB1 RST, PB2 C/D, PB3 BSY, PB4/PB5 jumpers J14/J13 (heads), PB6 I/O,
   PB7 MSG; CA1 REQ, CA2 ACK, CB2 low = PA drives the bus */
static uint8_t sasi_bus_out(fdclle_t *f)
{
    if ((f->v_pcr & 0xe0) != 0xc0) {
        return 0;                       /* CB2 not low: data not driven */
    }
    return (uint8_t)(f->v_ora & f->v_ddra);
}

static void sasi_req_update(fdclle_t *f)
{
    unsigned int n = sasille_req_count(f->sasi);

    if (n != f->req_seen) {
        f->req_seen = n;
        via_ca1(f, 1, 0);               /* a new REQ: rising edge */
    }
}

static uint8_t sasi_pb_in(fdclle_t *f)
{
    sasille_t *s = f->sasi;
    int heads = sasille_heads(s);
    uint8_t in = 0x03;

    in |= (uint8_t)(sasille_cd(s) << 2);
    in |= (uint8_t)(sasille_bsy(s) << 3);
    in |= (uint8_t)((heads == 4) << 4);     /* J14: 1 = D9060 */
    in |= (uint8_t)((heads != 4) << 5);     /* J13: 1 = D9090 */
    in |= (uint8_t)(sasille_io(s) << 6);
    in |= (uint8_t)(sasille_msg(s) << 7);
    return in;
}

static uint8_t sasi_pa_in(fdclle_t *f)
{
    if (sasille_io(f->sasi)) {
        return sasille_data(f->sasi);
    }
    return sasi_bus_out(f);
}

/* CA2 in pulse or handshake mode: an ACK after each access to ORA */
static void sasi_ora_access(fdclle_t *f)
{
    unsigned int ca2 = (f->v_pcr >> 1) & 7;

    if (ca2 == 4 || ca2 == 5) {
        sasille_ack(f->sasi, sasi_bus_out(f));
        sasi_req_update(f);
    }
}

static void via_pb_out(fdclle_t *f)
{
    uint8_t out = (uint8_t)((f->v_orb & f->v_ddrb) | ~f->v_ddrb);
    int d;

    if (f->fam9000) {
        uint8_t o = (uint8_t)(f->v_orb & f->v_ddrb);
        sasille_rst(f->sasi, o & 0x02);
        sasille_sel(f->sasi, o & 0x01, sasi_bus_out(f));
        sasi_req_update(f);
        return;
    }

    /* PB5/PB4 motor 0/1 (0 = on), PB3-2/PB1-0 stepper 0/1 */
    for (d = 0; d < 2; d++) {
        fdclle_mech_t *m = &f->mech[d];
        int motor = !((out >> (5 - d)) & 1);

        if (motor != m->motor) {
            m->motor = motor;
            if (d == f->drv_sel) {
                f->bitpos_valid = 0;
            }
            if (!motor) {
                flush_track(m, f->side, m->cyl);
            }
        }
        stepper(f, d, (out >> (d ? 0 : 2)) & 3);
    }
}

static void via_pcr_out(fdclle_t *f)
{
    if (f->fam9000) {
        return;                         /* CA2/CB2 are read where needed */
    }
    int ca2 = ((f->v_pcr & 0x0e) == 0x0c) ? 0 : 1;
    int cb2 = ((f->v_pcr & 0xe0) == 0xc0) ? 0 : 1;

    f->mode_sel = ca2;
    if (cb2 != f->rw_sel) {
        f->rw_sel = cb2;
    }
}

static uint8_t via_read(fdclle_t *f, unsigned int reg, CLOCK c)
{
    via_timers_update(f, c);
    switch (reg & 0x0f) {
        case 0x0: {
            uint8_t in = f->fam9000 ? sasi_pb_in(f)
                         : (uint8_t)(0x7f | ((f->sync || f->fam2040) ? 0x80 : 0x00));
            f->v_ifr &= (uint8_t)~VIA_IFR_CB1;
            return (uint8_t)((f->v_orb & f->v_ddrb) | (in & ~f->v_ddrb));
        }
        case 0x1:
        case 0xf: {
            uint8_t in, v;
            if (f->fam9000) {
                in = sasi_pa_in(f);
            } else {
                in = (f->v_acr & 0x01) ? f->v_ira_latch : (uint8_t)GCR_DECODE(f->e, f->i);
            }
            if ((reg & 0x0f) == 0x1) {
                f->v_ifr &= (uint8_t)~VIA_IFR_CA1;
            }
            v = (uint8_t)((f->v_ora & f->v_ddra) | (in & ~f->v_ddra));
            if (f->fam9000 && (reg & 0x0f) == 0x1) {
                sasi_ora_access(f);
            }
            return v;
        }
        case 0x2:
            return f->v_ddrb;
        case 0x3:
            return f->v_ddra;
        case 0x4:
            f->v_ifr &= (uint8_t)~VIA_IFR_T1;
            return (uint8_t)(via_t1_value(f, c) & 0xff);
        case 0x5:
            return (uint8_t)(via_t1_value(f, c) >> 8);
        case 0x6:
            return f->v_t1ll;
        case 0x7:
            return f->v_t1lh;
        case 0x8:
            f->v_ifr &= (uint8_t)~VIA_IFR_T2;
            return (uint8_t)((uint16_t)(f->v_t2startval - (uint16_t)(c - f->v_t2start)) & 0xff);
        case 0x9:
            return (uint8_t)((uint16_t)(f->v_t2startval - (uint16_t)(c - f->v_t2start)) >> 8);
        case 0xa:
            return 0xff;
        case 0xb:
            return f->v_acr;
        case 0xc:
            return f->v_pcr;
        case 0xd: {
            uint8_t ifr = f->v_ifr & 0x7f;
            return (uint8_t)(ifr | ((ifr & f->v_ier) ? 0x80 : 0));
        }
        case 0xe:
            return (uint8_t)(f->v_ier | 0x80);
    }
    return 0xff;
}

static void via_write(fdclle_t *f, unsigned int reg, uint8_t val, CLOCK c)
{
    via_timers_update(f, c);
    switch (reg & 0x0f) {
        case 0x0:
            f->v_orb = val;
            f->v_ifr &= (uint8_t)~VIA_IFR_CB1;
            via_pb_out(f);
            break;
        case 0x1:
            f->v_ora = val;
            f->v_ifr &= (uint8_t)~VIA_IFR_CA1;
            if (f->fam9000) {
                sasi_ora_access(f);
            }
            break;
        case 0xf:
            f->v_ora = val;
            break;
        case 0x2:
            f->v_ddrb = val;
            via_pb_out(f);
            break;
        case 0x3:
            f->v_ddra = val;
            break;
        case 0x4:
        case 0x6:
            f->v_t1ll = val;
            break;
        case 0x5:
            f->v_t1lh = val;
            f->v_t1startval = (uint16_t)(f->v_t1ll | (val << 8));
            f->v_t1start = c + 1;
            f->v_t1armed = 1;
            f->v_ifr &= (uint8_t)~VIA_IFR_T1;
            break;
        case 0x7:
            f->v_t1lh = val;
            f->v_ifr &= (uint8_t)~VIA_IFR_T1;
            break;
        case 0x8:
            f->v_t2ll = val;
            break;
        case 0x9:
            f->v_t2startval = (uint16_t)(f->v_t2ll | (val << 8));
            f->v_t2start = c + 1;
            f->v_t2armed = 1;
            f->v_ifr &= (uint8_t)~VIA_IFR_T2;
            break;
        case 0xb:
            f->v_acr = val;
            break;
        case 0xc:
            f->v_pcr = val;
            via_pcr_out(f);
            break;
        case 0xd:
            f->v_ifr &= (uint8_t)~(val & 0x7f);
            break;
        case 0xe:
            if (val & 0x80) {
                f->v_ier |= (uint8_t)(val & 0x7f);
            } else {
                f->v_ier &= (uint8_t)~(val & 0x7f);
            }
            break;
        default:
            break;
    }
}

/* ------------------------------------------------------------------------- */
/* memory of the controller */

/* 8280: RAM $0000-$007F, WD1797 $0080-$0083 (both mirrored up to $03FF),
   shared RAM $0400-$13FF, latch FK5 $1400-$17FF, ROM $1800-$1FFF */
static uint8_t fk5_read(fdclle_t *f)
{
    /* bit 3 DCHG, bit 4 TSID (two sided), bits 6/7 read 0 */
    return (uint8_t)((f->fk5 & 0x27) | (wd1797lle_dskchg(f->wd) << 3) | 0x10);
}

static void fk5_write(fdclle_t *f, uint8_t val)
{
    int sel = (val & 0x01) ? 0 : ((val & 0x02) ? 1 : -1);

    f->fk5 = val;
    /* bit 0/1 drive select, bit 2 /DDEN (the 8280 uses MFM only),
       bit 5 motor enable */
    wd1797lle_select(f->wd, sel, (val & 0x20) ? 1 : 0);
}

static uint8_t mem_read(fdclle_t *f, uint16_t addr)
{
    unsigned int a = addr & 0x1fff;

    if (f->fam8280) {
        if (a < 0x0400) {
            if (a & 0x80) {
                engine_run(f, f->clk);
                return wd1797lle_read(f->wd, a & 3, f->clk);
            }
            return f->ram[a & 0x7f];
        }
        if (a < 0x1400) {
            return f->shared[a - 0x400];
        }
        if (a < 0x1800) {
            return fk5_read(f);
        }
        return f->rom[a & 0x7ff];
    }
    if (f->fam9000) {
        /* RAM $0000-$007F, 6522 $0080-$008F (both mirrored up to $03FF),
           shared RAM $0400-$13FF, ROM $1800-$1FFF */
        if (a < 0x0400) {
            if (a & 0x80) {
                return via_read(f, a, f->clk);
            }
            return f->ram[a & 0x7f];
        }
        if (a < 0x1400) {
            return f->shared[a - 0x400];
        }
        if (a >= 0x1800) {
            return f->rom[a & 0x7ff];
        }
        return (uint8_t)(addr >> 8);
    }

    if (a < 0x0400) {
        switch (a & 0xc0) {
            case 0x00:
                return f->ram[a & 0x3f];
            case 0x40:
                engine_run(f, f->clk);
                return via_read(f, a, f->clk);
            case 0x80:
                return m_read(f, a, f->clk);
            default:
                return (uint8_t)(addr >> 8);
        }
    }
    if (a < 0x1400) {
        return f->shared[a - 0x400];
    }
    if (a >= 0x1800) {
        return f->rom[a & 0x7ff];
    }
    return (uint8_t)(addr >> 8);
}

static void mem_write(fdclle_t *f, uint16_t addr, uint8_t val)
{
    unsigned int a = addr & 0x1fff;

    if (f->fam8280) {
        if (a < 0x0400) {
            if (a & 0x80) {
                engine_run(f, f->clk);
                wd1797lle_write(f->wd, a & 3, val, f->clk);
            } else {
                f->ram[a & 0x7f] = val;
            }
        } else if (a < 0x1400) {
            f->shared[a - 0x400] = val;
        } else if (a < 0x1800) {
            fk5_write(f, val);
        }
        return;
    }
    if (f->fam9000) {
        if (a < 0x0400) {
            if (a & 0x80) {
                via_write(f, a, val, f->clk);
            } else {
                f->ram[a & 0x7f] = val;
            }
        } else if (a < 0x1400) {
            f->shared[a - 0x400] = val;
        }
        return;
    }

    if (a < 0x0400) {
        switch (a & 0xc0) {
            case 0x00:
                f->ram[a & 0x3f] = val;
                break;
            case 0x40:
                engine_run(f, f->clk);
                via_write(f, a, val, f->clk);
                break;
            case 0x80:
                engine_run(f, f->clk);
                m_write(f, a, val, f->clk);
                break;
            default:
                break;
        }
        return;
    }
    if (a < 0x1400) {
#ifdef FDCLLE_DEBUG
        if (a >= 0x403 && a <= 0x411 && val < 0x80) {
            log_message(fdclle_log, "%lu job %u result %02x cyl %d side %d motor %d",
                        (unsigned long)f->clk, a - 0x403, val, f->mech[f->drv_sel].cyl, f->side, f->mech[f->drv_sel].motor);
        }
#endif
        f->shared[a - 0x400] = val;
    }
}

/* ------------------------------------------------------------------------- */
/* 6502 */

#define P_C 0x01
#define P_Z 0x02
#define P_I 0x04
#define P_D 0x08
#define P_B 0x10
#define P_U 0x20
#define P_V 0x40
#define P_N 0x80

#define RD(adr) mem_read(f, (uint16_t)(adr))
#define WR(adr, v) mem_write(f, (uint16_t)(adr), (uint8_t)(v))
#define SETNZ(v) f->p = (uint8_t)((f->p & ~(P_N | P_Z)) | ((v) & 0x80) | (((v) & 0xff) ? 0 : P_Z))
#define PUSH(v) do { WR(0x100 + f->sp, (v)); f->sp--; } while (0)
#define PULL() (f->sp++, RD(0x100 + f->sp))

static uint16_t rd16(fdclle_t *f, uint16_t adr)
{
    return (uint16_t)(RD(adr) | (RD((uint16_t)(adr + 1)) << 8));
}

static uint16_t rd16zp(fdclle_t *f, uint8_t adr)
{
    return (uint16_t)(RD(adr) | (RD((uint8_t)(adr + 1)) << 8));
}

static void op_adc(fdclle_t *f, uint8_t v)
{
    unsigned int c = f->p & P_C;

    if (f->p & P_D) {
        unsigned int lo = (f->a & 0x0f) + (v & 0x0f) + c;
        unsigned int hi = (f->a & 0xf0) + (v & 0xf0);
        unsigned int bin = (unsigned int)f->a + v + c;
        f->p &= (uint8_t)~(P_N | P_Z | P_V | P_C);
        if ((bin & 0xff) == 0) {
            f->p |= P_Z;
        }
        if (lo > 9) {
            hi += 0x10;
            lo += 6;
        }
        if (hi & 0x80) {
            f->p |= P_N;
        }
        if (!((f->a ^ v) & 0x80) && ((f->a ^ hi) & 0x80)) {
            f->p |= P_V;
        }
        if (hi > 0x90) {
            hi += 0x60;
        }
        if (hi & 0xff00) {
            f->p |= P_C;
        }
        f->a = (uint8_t)((lo & 0x0f) | (hi & 0xf0));
    } else {
        unsigned int r = (unsigned int)f->a + v + c;
        f->p &= (uint8_t)~(P_V | P_C);
        if (~(f->a ^ v) & (f->a ^ r) & 0x80) {
            f->p |= P_V;
        }
        if (r & 0x100) {
            f->p |= P_C;
        }
        f->a = (uint8_t)r;
        SETNZ(f->a);
    }
}

static void op_sbc(fdclle_t *f, uint8_t v)
{
    unsigned int c = (f->p & P_C) ? 0 : 1;
    unsigned int r = (unsigned int)f->a - v - c;

    if (f->p & P_D) {
        unsigned int lo = (f->a & 0x0f) - (v & 0x0f) - c;
        unsigned int hi = (f->a & 0xf0) - (v & 0xf0);
        f->p &= (uint8_t)~(P_N | P_Z | P_V | P_C);
        if (lo & 0x10) {
            lo -= 6;
            hi -= 0x10;
        }
        if (hi & 0x100) {
            hi -= 0x60;
        }
        if (((f->a ^ v) & (f->a ^ r)) & 0x80) {
            f->p |= P_V;
        }
        if (!(r & 0x100)) {
            f->p |= P_C;
        }
        if (r & 0x80) {
            f->p |= P_N;
        }
        if (!(r & 0xff)) {
            f->p |= P_Z;
        }
        f->a = (uint8_t)((lo & 0x0f) | (hi & 0xf0));
    } else {
        f->p &= (uint8_t)~(P_V | P_C);
        if (((f->a ^ v) & (f->a ^ r)) & 0x80) {
            f->p |= P_V;
        }
        if (!(r & 0x100)) {
            f->p |= P_C;
        }
        f->a = (uint8_t)r;
        SETNZ(f->a);
    }
}

static void op_cmp(fdclle_t *f, uint8_t reg, uint8_t v)
{
    unsigned int r = (unsigned int)reg - v;

    f->p = (uint8_t)((f->p & ~P_C) | ((reg >= v) ? P_C : 0));
    SETNZ(r & 0xff);
}

static uint8_t op_asl(fdclle_t *f, uint8_t v)
{
    f->p = (uint8_t)((f->p & ~P_C) | (v >> 7));
    v = (uint8_t)(v << 1);
    SETNZ(v);
    return v;
}

static uint8_t op_rol(fdclle_t *f, uint8_t v)
{
    uint8_t c = f->p & P_C;

    f->p = (uint8_t)((f->p & ~P_C) | (v >> 7));
    v = (uint8_t)((v << 1) | c);
    SETNZ(v);
    return v;
}

static uint8_t op_lsr(fdclle_t *f, uint8_t v)
{
    f->p = (uint8_t)((f->p & ~P_C) | (v & 1));
    v = (uint8_t)(v >> 1);
    SETNZ(v);
    return v;
}

static uint8_t op_ror(fdclle_t *f, uint8_t v)
{
    uint8_t c = (uint8_t)((f->p & P_C) << 7);

    f->p = (uint8_t)((f->p & ~P_C) | (v & 1));
    v = (uint8_t)((v >> 1) | c);
    SETNZ(v);
    return v;
}

static uint8_t op_inc(fdclle_t *f, uint8_t v)
{
    v++;
    SETNZ(v);
    return v;
}

static uint8_t op_dec(fdclle_t *f, uint8_t v)
{
    v--;
    SETNZ(v);
    return v;
}

static void do_irq(fdclle_t *f, uint16_t vec, int brk)
{
    PUSH(f->pc >> 8);
    PUSH(f->pc & 0xff);
    PUSH((f->p | P_U | (brk ? P_B : 0)) & (brk ? 0xff : ~P_B));
    f->p |= P_I;
    f->pc = rd16(f, vec);
    f->clk += 7;
}

static int irq_pending(fdclle_t *f)
{
    /* only the 6530 timer; the IRQ output of the 6522 is not connected,
       the 4040 polls IFR bit 7 for BYTE READY (as in MAME) */
    if (f->fam8280) {
        return wd1797lle_intrq(f->wd);  /* INTRQ at IRQ */
    }
    if (f->fam9000) {
        via_timers_update(f, f->clk);
        return (f->v_ifr & f->v_ier & 0x7f) != 0;   /* 6522 at IRQ */
    }
    m_timer_update(f, f->clk);
    return f->m_tie && f->m_tirq;
}

/* one instruction; returns 0 if the CPU is jammed */
static int cpu_step(fdclle_t *f)
{
    uint8_t op, v, zp;
    uint16_t adr, base;
    int cyc = 0;

    engine_run(f, f->clk);
    if (f->so_pending) {
        f->so_pending = 0;
        f->p |= P_V;
    }
    if (f->jammed) {
        f->clk++;
        return 0;
    }
    if (!(f->p & P_I) && irq_pending(f)) {
        do_irq(f, 0xfffe, 0);
        return 1;
    }

    op = RD(f->pc);
    f->pc++;

/* addressing modes; each sets adr and adds the base cycles */
#define A_IMM   adr = f->pc++
#define A_ZP    adr = RD(f->pc++)
#define A_ZPX   adr = (uint8_t)(RD(f->pc++) + f->x)
#define A_ZPY   adr = (uint8_t)(RD(f->pc++) + f->y)
#define A_ABS   adr = rd16(f, f->pc); f->pc += 2
#define A_ABX_R base = rd16(f, f->pc); f->pc += 2; adr = (uint16_t)(base + f->x); cyc += ((base ^ adr) & 0xff00) ? 1 : 0
#define A_ABY_R base = rd16(f, f->pc); f->pc += 2; adr = (uint16_t)(base + f->y); cyc += ((base ^ adr) & 0xff00) ? 1 : 0
#define A_ABX_W base = rd16(f, f->pc); f->pc += 2; adr = (uint16_t)(base + f->x)
#define A_ABY_W base = rd16(f, f->pc); f->pc += 2; adr = (uint16_t)(base + f->y)
#define A_IZX   zp = (uint8_t)(RD(f->pc++) + f->x); adr = rd16zp(f, zp)
#define A_IZY_R zp = RD(f->pc++); base = rd16zp(f, zp); adr = (uint16_t)(base + f->y); cyc += ((base ^ adr) & 0xff00) ? 1 : 0
#define A_IZY_W zp = RD(f->pc++); base = rd16zp(f, zp); adr = (uint16_t)(base + f->y)

#define BRANCH(cond) \
    { int8_t rel = (int8_t)RD(f->pc++); cyc = 2; \
      if (cond) { uint16_t np = (uint16_t)(f->pc + rel); cyc++; \
                  if ((np ^ f->pc) & 0xff00) { cyc++; } f->pc = np; } }

    switch (op) {
        /* LDA */
        case 0xa9: A_IMM; f->a = RD(adr); SETNZ(f->a); cyc += 2; break;
        case 0xa5: A_ZP; f->a = RD(adr); SETNZ(f->a); cyc += 3; break;
        case 0xb5: A_ZPX; f->a = RD(adr); SETNZ(f->a); cyc += 4; break;
        case 0xad: A_ABS; f->a = RD(adr); SETNZ(f->a); cyc += 4; break;
        case 0xbd: A_ABX_R; f->a = RD(adr); SETNZ(f->a); cyc += 4; break;
        case 0xb9: A_ABY_R; f->a = RD(adr); SETNZ(f->a); cyc += 4; break;
        case 0xa1: A_IZX; f->a = RD(adr); SETNZ(f->a); cyc += 6; break;
        case 0xb1: A_IZY_R; f->a = RD(adr); SETNZ(f->a); cyc += 5; break;
        /* LDX */
        case 0xa2: A_IMM; f->x = RD(adr); SETNZ(f->x); cyc += 2; break;
        case 0xa6: A_ZP; f->x = RD(adr); SETNZ(f->x); cyc += 3; break;
        case 0xb6: A_ZPY; f->x = RD(adr); SETNZ(f->x); cyc += 4; break;
        case 0xae: A_ABS; f->x = RD(adr); SETNZ(f->x); cyc += 4; break;
        case 0xbe: A_ABY_R; f->x = RD(adr); SETNZ(f->x); cyc += 4; break;
        /* LDY */
        case 0xa0: A_IMM; f->y = RD(adr); SETNZ(f->y); cyc += 2; break;
        case 0xa4: A_ZP; f->y = RD(adr); SETNZ(f->y); cyc += 3; break;
        case 0xb4: A_ZPX; f->y = RD(adr); SETNZ(f->y); cyc += 4; break;
        case 0xac: A_ABS; f->y = RD(adr); SETNZ(f->y); cyc += 4; break;
        case 0xbc: A_ABX_R; f->y = RD(adr); SETNZ(f->y); cyc += 4; break;
        /* STA */
        case 0x85: A_ZP; WR(adr, f->a); cyc += 3; break;
        case 0x95: A_ZPX; WR(adr, f->a); cyc += 4; break;
        case 0x8d: A_ABS; WR(adr, f->a); cyc += 4; break;
        case 0x9d: A_ABX_W; WR(adr, f->a); cyc += 5; break;
        case 0x99: A_ABY_W; WR(adr, f->a); cyc += 5; break;
        case 0x81: A_IZX; WR(adr, f->a); cyc += 6; break;
        case 0x91: A_IZY_W; WR(adr, f->a); cyc += 6; break;
        /* STX, STY */
        case 0x86: A_ZP; WR(adr, f->x); cyc += 3; break;
        case 0x96: A_ZPY; WR(adr, f->x); cyc += 4; break;
        case 0x8e: A_ABS; WR(adr, f->x); cyc += 4; break;
        case 0x84: A_ZP; WR(adr, f->y); cyc += 3; break;
        case 0x94: A_ZPX; WR(adr, f->y); cyc += 4; break;
        case 0x8c: A_ABS; WR(adr, f->y); cyc += 4; break;
        /* transfers */
        case 0xaa: f->x = f->a; SETNZ(f->x); cyc = 2; break;
        case 0xa8: f->y = f->a; SETNZ(f->y); cyc = 2; break;
        case 0x8a: f->a = f->x; SETNZ(f->a); cyc = 2; break;
        case 0x98: f->a = f->y; SETNZ(f->a); cyc = 2; break;
        case 0xba: f->x = f->sp; SETNZ(f->x); cyc = 2; break;
        case 0x9a: f->sp = f->x; cyc = 2; break;
        /* stack */
        case 0x48: PUSH(f->a); cyc = 3; break;
        case 0x08: PUSH(f->p | P_B | P_U); cyc = 3; break;
        case 0x68: f->a = PULL(); SETNZ(f->a); cyc = 4; break;
        case 0x28: f->p = (uint8_t)((PULL() & ~P_B) | P_U); cyc = 4; break;
        /* logic */
#define LOGIC(o, expr) \
        case o + 0x09: A_IMM; f->a = (uint8_t)(f->a expr RD(adr)); SETNZ(f->a); cyc += 2; break; \
        case o + 0x05: A_ZP; f->a = (uint8_t)(f->a expr RD(adr)); SETNZ(f->a); cyc += 3; break; \
        case o + 0x15: A_ZPX; f->a = (uint8_t)(f->a expr RD(adr)); SETNZ(f->a); cyc += 4; break; \
        case o + 0x0d: A_ABS; f->a = (uint8_t)(f->a expr RD(adr)); SETNZ(f->a); cyc += 4; break; \
        case o + 0x1d: A_ABX_R; f->a = (uint8_t)(f->a expr RD(adr)); SETNZ(f->a); cyc += 4; break; \
        case o + 0x19: A_ABY_R; f->a = (uint8_t)(f->a expr RD(adr)); SETNZ(f->a); cyc += 4; break; \
        case o + 0x01: A_IZX; f->a = (uint8_t)(f->a expr RD(adr)); SETNZ(f->a); cyc += 6; break; \
        case o + 0x11: A_IZY_R; f->a = (uint8_t)(f->a expr RD(adr)); SETNZ(f->a); cyc += 5; break;
        LOGIC(0x00, |)
        LOGIC(0x20, &)
        LOGIC(0x40, ^)
#undef LOGIC
        /* ADC, SBC, CMP */
#define ARITH(o, call) \
        case o + 0x09: A_IMM; call(f, RD(adr)); cyc += 2; break; \
        case o + 0x05: A_ZP; call(f, RD(adr)); cyc += 3; break; \
        case o + 0x15: A_ZPX; call(f, RD(adr)); cyc += 4; break; \
        case o + 0x0d: A_ABS; call(f, RD(adr)); cyc += 4; break; \
        case o + 0x1d: A_ABX_R; call(f, RD(adr)); cyc += 4; break; \
        case o + 0x19: A_ABY_R; call(f, RD(adr)); cyc += 4; break; \
        case o + 0x01: A_IZX; call(f, RD(adr)); cyc += 6; break; \
        case o + 0x11: A_IZY_R; call(f, RD(adr)); cyc += 5; break;
        ARITH(0x60, op_adc)
        ARITH(0xe0, op_sbc)
#undef ARITH
        case 0xc9: A_IMM; op_cmp(f, f->a, RD(adr)); cyc += 2; break;
        case 0xc5: A_ZP; op_cmp(f, f->a, RD(adr)); cyc += 3; break;
        case 0xd5: A_ZPX; op_cmp(f, f->a, RD(adr)); cyc += 4; break;
        case 0xcd: A_ABS; op_cmp(f, f->a, RD(adr)); cyc += 4; break;
        case 0xdd: A_ABX_R; op_cmp(f, f->a, RD(adr)); cyc += 4; break;
        case 0xd9: A_ABY_R; op_cmp(f, f->a, RD(adr)); cyc += 4; break;
        case 0xc1: A_IZX; op_cmp(f, f->a, RD(adr)); cyc += 6; break;
        case 0xd1: A_IZY_R; op_cmp(f, f->a, RD(adr)); cyc += 5; break;
        case 0xe0: A_IMM; op_cmp(f, f->x, RD(adr)); cyc += 2; break;
        case 0xe4: A_ZP; op_cmp(f, f->x, RD(adr)); cyc += 3; break;
        case 0xec: A_ABS; op_cmp(f, f->x, RD(adr)); cyc += 4; break;
        case 0xc0: A_IMM; op_cmp(f, f->y, RD(adr)); cyc += 2; break;
        case 0xc4: A_ZP; op_cmp(f, f->y, RD(adr)); cyc += 3; break;
        case 0xcc: A_ABS; op_cmp(f, f->y, RD(adr)); cyc += 4; break;
        /* BIT */
        case 0x24: A_ZP; v = RD(adr); goto bit;
        case 0x2c: A_ABS; v = RD(adr); cyc++;
bit:
            f->p = (uint8_t)((f->p & ~(P_N | P_V | P_Z)) | (v & (P_N | P_V)) | ((f->a & v) ? 0 : P_Z));
            cyc += 3;
            break;
        /* shifts, INC, DEC on memory */
#define RMW(o, fn) \
        case o + 0x06: A_ZP; v = RD(adr); v = fn(f, v); WR(adr, v); cyc += 5; break; \
        case o + 0x16: A_ZPX; v = RD(adr); v = fn(f, v); WR(adr, v); cyc += 6; break; \
        case o + 0x0e: A_ABS; v = RD(adr); v = fn(f, v); WR(adr, v); cyc += 6; break; \
        case o + 0x1e: A_ABX_W; v = RD(adr); v = fn(f, v); WR(adr, v); cyc += 7; break;
        RMW(0x00, op_asl)
        RMW(0x20, op_rol)
        RMW(0x40, op_lsr)
        RMW(0x60, op_ror)
        RMW(0xc0, op_dec)
        RMW(0xe0, op_inc)
#undef RMW
        case 0x0a: f->a = op_asl(f, f->a); cyc = 2; break;
        case 0x2a: f->a = op_rol(f, f->a); cyc = 2; break;
        case 0x4a: f->a = op_lsr(f, f->a); cyc = 2; break;
        case 0x6a: f->a = op_ror(f, f->a); cyc = 2; break;
        case 0xe8: f->x++; SETNZ(f->x); cyc = 2; break;
        case 0xc8: f->y++; SETNZ(f->y); cyc = 2; break;
        case 0xca: f->x--; SETNZ(f->x); cyc = 2; break;
        case 0x88: f->y--; SETNZ(f->y); cyc = 2; break;
        /* branches */
        case 0x10: BRANCH(!(f->p & P_N)); break;
        case 0x30: BRANCH(f->p & P_N); break;
        case 0x50: BRANCH(!(f->p & P_V)); break;
        case 0x70: BRANCH(f->p & P_V); break;
        case 0x90: BRANCH(!(f->p & P_C)); break;
        case 0xb0: BRANCH(f->p & P_C); break;
        case 0xd0: BRANCH(!(f->p & P_Z)); break;
        case 0xf0: BRANCH(f->p & P_Z); break;
        /* jumps */
        case 0x4c: f->pc = rd16(f, f->pc); cyc = 3; break;
        case 0x6c:
            base = rd16(f, f->pc);
            f->pc = (uint16_t)(RD(base) | (RD((base & 0xff00) | ((base + 1) & 0xff)) << 8));
            cyc = 5;
            break;
        case 0x20:
            adr = rd16(f, f->pc);
            f->pc++;
            PUSH(f->pc >> 8);
            PUSH(f->pc & 0xff);
            f->pc = adr;
            cyc = 6;
            break;
        case 0x60:
            f->pc = PULL();
            f->pc |= (uint16_t)(PULL() << 8);
            f->pc++;
            cyc = 6;
            break;
        case 0x40:
            f->p = (uint8_t)((PULL() & ~P_B) | P_U);
            f->pc = PULL();
            f->pc |= (uint16_t)(PULL() << 8);
            cyc = 6;
            break;
        case 0x00:
            f->pc++;
            do_irq(f, 0xfffe, 1);
            return 1;
        /* flags */
        case 0x18: f->p &= (uint8_t)~P_C; cyc = 2; break;
        case 0x38: f->p |= P_C; cyc = 2; break;
        case 0x58: f->p &= (uint8_t)~P_I; cyc = 2; break;
        case 0x78: f->p |= P_I; cyc = 2; break;
        case 0xb8: f->p &= (uint8_t)~P_V; cyc = 2; break;
        case 0xd8: f->p &= (uint8_t)~P_D; cyc = 2; break;
        case 0xf8: f->p |= P_D; cyc = 2; break;
        case 0xea: cyc = 2; break;
        default:
            log_warning(fdclle_log, "unit %u: controller CPU jammed at $%04x (opcode $%02x)",
                        f->drv->mynumber + 8, (unsigned int)(f->pc - 1) & 0x1fff, op);
            f->jammed = 1;
            f->clk++;
            return 0;
    }
    f->clk += (CLOCK)cyc;
    return 1;
}

#undef A_IMM

/* ------------------------------------------------------------------------- */

static void cpu_reset(fdclle_t *f)
{
    f->jammed = 0;
    f->sp = 0xfd;
    f->p = P_I | P_U;
    f->pc = rd16(f, 0xfffc);
}

static void run_to(fdclle_t *f, CLOCK target)
{
    while (f->clk < target) {
        cpu_step(f);
    }
    engine_run(f, target);
}

void fdclle_sync(diskunit_context_t *drv)
{
    fdclle_t *f = &fdcl[drv->mynumber];

    if (f->running) {
        run_to(f, *(drv->clk_ptr) * f->clk_mul / f->clk_div);
    }
}

static void fdclle_alarm(CLOCK offset, void *data)
{
    fdclle_t *f = (fdclle_t *)data;
    CLOCK now = *(f->drv->clk_ptr) - offset;

    if (!f->running) {
        return;
    }
    run_to(f, now * f->clk_mul / f->clk_div);
    alarm_set(f->alarm, now + CPU_RUN_SLICE);
}

void fdclle_init(diskunit_context_t *drv)
{
    fdclle_t *f = &fdcl[drv->mynumber];
    char *name;

    if (fdclle_log == LOG_DEFAULT) {
        fdclle_log = log_open("FDCLLE");
    }
    f->drv = drv;
    f->shared = drv->drive_ram + 0x100;
    f->mech[0].wps_override = -1;
    f->mech[1].wps_override = -1;
    f->clk_mul = f->clk_div = 1;
    if (f->wd == NULL) {
        f->wd = wd1797lle_new();
    }
    if (f->sasi == NULL) {
        f->sasi = sasille_new();
    }
    name = lib_msprintf("fdclle%u", drv->mynumber);
    f->alarm = alarm_new(drv->cpu->alarm_context, name, fdclle_alarm, f);
    lib_free(name);
}

void fdclle_reset(diskunit_context_t *drv)
{
    fdclle_t *f = &fdcl[drv->mynumber];
    CLOCK now = *(drv->clk_ptr);
    int n;

    n = rom_index(drv->type);
    f->running = fdclle_active(drv);
    alarm_unset(f->alarm);
    if (!f->running || n < 0) {
        return;
    }
    f->rom = fdc_rom[n];
    f->single_sided = (drv->type == DRIVE_TYPE_8050);
    f->fam2040 = is_2040_family(drv->type);
    /* 2040: the stepper lines count in binary, two counts per track */
    f->counter_stepper = f->fam2040 ? 2 : (fdc_rom_counter_stepper[n] ? 4 : 0);
    f->clk_ticks = f->fam2040 ? 4 : 6;      /* 16 MHz / 4 or 12 MHz / 2 */
    f->fam8280 = (drv->type == DRIVE_TYPE_8280);
    f->fam9000 = (drv->type == DRIVE_TYPE_9000);
    /* the 8280 controller runs at 1.5 MHz (12 MHz / 8), the DOS CPU of
       VICE at 1 MHz */
    f->clk_mul = f->fam8280 ? 3 : 1;
    f->clk_div = f->fam8280 ? 2 : 1;

    memset(f->ram, 0, sizeof f->ram);
    f->m_pa = f->m_ddra = f->m_pb = f->m_ddrb = 0;
    f->m_tshift = 10;
    f->m_tspin = 0;
    f->m_ttarget = now + (256 << 10);
    f->m_tirq = 0;
    f->m_tie = 0;
    f->v_orb = f->v_ora = f->v_ddrb = f->v_ddra = 0;
    f->v_acr = f->v_pcr = f->v_ifr = f->v_ier = 0;
    f->v_t1armed = f->v_t2armed = 0;
    f->v_t1start = f->v_t2start = now;
    f->v_t1startval = f->v_t2startval = 0xffff;
    f->pi = 0xff;
    f->ds = 3;
    f->mode_sel = 1;
    f->rw_sel = 1;
    f->mech[0].motor = f->mech[1].motor = 0;
    f->odd_hd = 1;
    f->side = 0;
    f->drv_sel = 0;
    f->ready = f->brdy = f->sync = f->error = 1;
    f->bit_counter = 0;
    f->shift_reg = f->shift_reg_write = 0;
    f->so_pending = 0;

    f->clk = now * f->clk_mul / f->clk_div;
    f->e_clk = f->clk;
    if (f->fam8280) {
        wd1797lle_reset(f->wd, f->clk);
        fk5_write(f, 0);
    }
    if (f->fam9000) {
        sasille_reset(f->sasi);
        f->req_seen = sasille_req_count(f->sasi);
    }
    cpu_reset(f);
    alarm_set(f->alarm, now + CPU_RUN_SLICE);
    log_message(fdclle_log, "unit %u: controller at chip level, start $%04x",
                drv->mynumber + 8, f->pc);
}

void fdclle_shutdown(diskunit_context_t *drv)
{
    fdclle_t *f = &fdcl[drv->mynumber];
    int d;

    for (d = 0; d < 2; d++) {
        flush_all(&f->mech[d]);
        free_tracks(&f->mech[d]);
    }
}

int fdclle_attach_image(struct disk_image_s *image, unsigned int dnr, unsigned int drive)
{
    fdclle_mech_t *m;

    if (dnr >= NUM_DISK_UNITS || drive > 1) {
        return -1;
    }
    if (image->type == DISK_IMAGE_TYPE_D90) {
        if (fdcl[dnr].sasi == NULL) {
            fdcl[dnr].sasi = sasille_new();
        }
        sasille_attach(fdcl[dnr].sasi, image);
        return 0;
    }
    if (image->type == DISK_IMAGE_TYPE_D8280) {
        if (fdcl[dnr].wd == NULL) {
            fdcl[dnr].wd = wd1797lle_new();
        }
        wd1797lle_attach(fdcl[dnr].wd, (int)drive, image);
        return 0;
    }
    m = &fdcl[dnr].mech[drive];
    if (image->type != DISK_IMAGE_TYPE_D80 && image->type != DISK_IMAGE_TYPE_D82
        && image->type != DISK_IMAGE_TYPE_D64 && image->type != DISK_IMAGE_TYPE_D67) {
        return 0;
    }
    m->image = image;
    build_tracks(m);
    /* the light barrier sees the disk edge first: write protect */
    m->wps_override = 1;
    m->wps_until = fdcl[dnr].clk + 500000;
    return 0;
}

int fdclle_detach_image(struct disk_image_s *image, unsigned int dnr, unsigned int drive)
{
    fdclle_mech_t *m;

    if (dnr >= NUM_DISK_UNITS || drive > 1) {
        return -1;
    }
    if (image->type == DISK_IMAGE_TYPE_D90) {
        if (fdcl[dnr].sasi != NULL) {
            sasille_detach(fdcl[dnr].sasi, image);
        }
        return 0;
    }
    if (image->type == DISK_IMAGE_TYPE_D8280) {
        if (fdcl[dnr].wd != NULL) {
            wd1797lle_detach(fdcl[dnr].wd, (int)drive, image);
        }
        return 0;
    }
    m = &fdcl[dnr].mech[drive];
    if (m->image != image) {
        return 0;
    }
    flush_all(m);
    free_tracks(m);
    m->image = NULL;
    m->wps_override = 1;
    m->wps_until = fdcl[dnr].clk + 500000;
    return 0;
}
