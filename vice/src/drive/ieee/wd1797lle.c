/*
 * wd1797lle.c - WD1797 of the CBM 8280 controller, byte level.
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

/* The 8280 has two 8" drives (77 tracks, two sides, MFM, 500 kbit/s,
   360 rpm) at a WD1797 that a 6502 at 1.5 MHz drives (ROM 300541).

   A track is kept as a ring of bytes as the drive writes them, with a mark
   for the bytes with a missing clock (A1 and C2 of the address marks).
   Tracks are built from the D83 image in the layout the 300541 formatter
   writes and decoded back into the image after each write command.

   The commands the 300541 uses are emulated: restore, seek, step in, read
   sector, write sector, read address, write track and force interrupt.
   The side comes from the U bit of the type II/III commands (SSO); the
   1797 does not compare the side byte of the ID field. */

#include "vice.h"

#include <string.h>

#include "diskimage.h"
#include "diskconstants.h"
#include "lib.h"
#include "log.h"
#include "types.h"
#include "wd1797lle.h"

#define RING            10416   /* bytes per turn: 500 kbit/s MFM, 360 rpm */
#define BYTE_CYC        24      /* CPU cycles (1.5 MHz) per byte (16 us) */
#define MS              1500    /* CPU cycles per ms */
#define NUM_CYL         80      /* head positions */
#define NUM_TRK         77      /* tracks on the disk */
#define NUM_SEC         26      /* sectors 1-26 per side */
#define INDEX_BYTES     60      /* width of the index pulse (about 1 ms) */
#define SEARCH_TURNS    5       /* ID search gives up after 5 index pulses */

/* status bits */
#define ST_BUSY         0x01
#define ST_DRQ          0x02    /* type II/III */
#define ST_INDEX        0x02    /* type I */
#define ST_LOST         0x04    /* type II/III */
#define ST_TR00         0x04    /* type I */
#define ST_CRC          0x08
#define ST_RNF          0x10    /* type II/III; seek error for type I */
#define ST_HLD          0x20    /* type I */
#define ST_WP           0x40
#define ST_NOTRDY       0x80

enum {
    S_IDLE,
    S_TYPE1,            /* stepping and verify done at ev */
    S_READ_DATA,        /* byte n of a sector at ev */
    S_READ_CRC,         /* end of a sector at ev */
    S_WRITE_DRQ,        /* first DRQ of a write sector at ev */
    S_WRITE_CHECK,      /* check that the first byte is there */
    S_WRITE_DATA,       /* byte n of a sector at ev */
    S_WRITE_END,        /* CRC written, done at ev */
    S_ADDR,             /* byte n of an ID field at ev */
    S_TRACK_START,      /* write track: index pulse at ev */
    S_TRACK_BYTE,       /* write track: next byte at ev */
    S_DONE              /* command ends at ev with status */
};

typedef struct ring_s {
    uint8_t *data;
    uint8_t *mark;      /* 1 = byte with a missing clock (A1, C2) */
} ring_t;

typedef struct wd_drive_s {
    struct disk_image_s *image;
    ring_t trk[2][NUM_TRK];
    int cyl;
    int dskchg;         /* 0 = disk changed since the last step */
} wd_drive_t;

struct wd1797lle_s {
    uint8_t status, track, sector, data, cmd;
    int type1;          /* status shows type I bits */
    int busy, drq, intrq, drq_rose;
    int dir;            /* last step direction: 1 = in */
    int side;           /* SSO */
    int sel;            /* selected drive or -1 */
    int motor;
    int state;
    CLOCK ev;           /* time of the next step of the command */
    unsigned int pos;   /* ring position of the current byte */
    int n;              /* byte counter */
    uint16_t crc;
    uint8_t idbuf[6];
    int crc_bytes;      /* write track: CRC bytes still to write */
    int dirty;          /* ring of sel/side/cyl changed by this command */
    wd_drive_t drv[2];
};

static log_t wd_log = LOG_DEFAULT;

/* ------------------------------------------------------------------------- */
/* CRC-CCITT as the WD17xx computes it */

static uint16_t crc_byte(uint16_t crc, uint8_t b)
{
    int i;

    crc ^= (uint16_t)(b << 8);
    for (i = 0; i < 8; i++) {
        crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
    return crc;
}

/* ------------------------------------------------------------------------- */
/* tracks */

static unsigned int ring_pos(CLOCK clk)
{
    return (unsigned int)((clk / BYTE_CYC) % RING);
}

/* clock at which the ring byte p passes the head next, after clk */
static CLOCK time_of(CLOCK clk, unsigned int p)
{
    unsigned int now = ring_pos(clk);
    CLOCK base = (clk / BYTE_CYC) * BYTE_CYC;
    unsigned int d = (p + RING - now) % RING;

    if (d == 0) {
        d = RING;
    }
    return base + (CLOCK)d * BYTE_CYC;
}

static void put(ring_t *r, unsigned int *p, uint8_t b, int mark)
{
    r->data[*p % RING] = b;
    r->mark[*p % RING] = (uint8_t)mark;
    (*p)++;
}

static void put_n(ring_t *r, unsigned int *p, uint8_t b, int n)
{
    while (n-- > 0) {
        put(r, p, b, 0);
    }
}

/* address mark: three A1 with missing clock and the mark byte */
static uint16_t put_am(ring_t *r, unsigned int *p, uint8_t m)
{
    uint16_t crc = 0xffff;
    int i;

    for (i = 0; i < 3; i++) {
        put(r, p, 0xa1, 1);
        crc = crc_byte(crc, 0xa1);
    }
    put(r, p, m, 0);
    return crc_byte(crc, m);
}

static void free_drive(wd_drive_t *d)
{
    int s, c;

    for (s = 0; s < 2; s++) {
        for (c = 0; c < NUM_TRK; c++) {
            lib_free(d->trk[s][c].data);
            lib_free(d->trk[s][c].mark);
            d->trk[s][c].data = NULL;
            d->trk[s][c].mark = NULL;
        }
    }
}

/* the layout of the 300541 formatter: gap 4a 80 x 4E, 12 x 00, 3 x C2,
   FC, gap 1 50 x 4E; per sector 12 x 00, IDAM, track, side, sector, 01,
   CRC, gap 2 22 x 4E, 12 x 00, DAM, 256 bytes, CRC, gap 3 54 x 4E */
static void build_drive(wd_drive_t *d)
{
    uint8_t buf[256];
    int s, c, n, i;

    free_drive(d);
    if (d->image == NULL) {
        return;
    }
    for (c = 0; c < NUM_TRK; c++) {
        for (s = 0; s < 2; s++) {
            ring_t *r = &d->trk[s][c];
            unsigned int p = 0;
            uint16_t crc;
            disk_addr_t dadr;

            r->data = lib_malloc(RING);
            r->mark = lib_calloc(1, RING);
            memset(r->data, 0x4e, RING);

            put_n(r, &p, 0x4e, 80);
            put_n(r, &p, 0x00, 12);
            for (i = 0; i < 3; i++) {
                put(r, &p, 0xc2, 1);
            }
            put(r, &p, 0xfc, 0);
            put_n(r, &p, 0x4e, 50);
            for (n = 1; n <= NUM_SEC; n++) {
                put_n(r, &p, 0x00, 12);
                crc = put_am(r, &p, 0xfe);
                put(r, &p, (uint8_t)c, 0);
                put(r, &p, (uint8_t)s, 0);
                put(r, &p, (uint8_t)n, 0);
                put(r, &p, 0x01, 0);
                crc = crc_byte(crc_byte(crc_byte(crc_byte(crc, (uint8_t)c), (uint8_t)s), (uint8_t)n), 0x01);
                put(r, &p, (uint8_t)(crc >> 8), 0);
                put(r, &p, (uint8_t)crc, 0);
                put_n(r, &p, 0x4e, 22);
                put_n(r, &p, 0x00, 12);
                crc = put_am(r, &p, 0xfb);
                dadr.track = (unsigned int)c;
                dadr.sector = (unsigned int)((s << 5) | n);
                memset(buf, 0, sizeof buf);
                disk_image_read_sector(d->image, buf, &dadr);
                for (i = 0; i < 256; i++) {
                    put(r, &p, buf[i], 0);
                    crc = crc_byte(crc, buf[i]);
                }
                put(r, &p, (uint8_t)(crc >> 8), 0);
                put(r, &p, (uint8_t)crc, 0);
                put_n(r, &p, 0x4e, 54);
            }
        }
    }
}

static uint8_t rb(const ring_t *r, unsigned int p)
{
    return r->data[p % RING];
}

static int rm(const ring_t *r, unsigned int p)
{
    return r->mark[p % RING];
}

/* is there an address mark m at p (A1 A1 A1 m)? */
static int am_at(const ring_t *r, unsigned int p, uint8_t m)
{
    return rm(r, p) && rb(r, p) == 0xa1 && rm(r, p + 1) && rb(r, p + 1) == 0xa1
           && rm(r, p + 2) && rb(r, p + 2) == 0xa1 && !rm(r, p + 3) && rb(r, p + 3) == m;
}

static uint16_t crc_range(const ring_t *r, unsigned int p, unsigned int len)
{
    uint16_t crc = 0xffff;
    unsigned int i;

    for (i = 0; i < len; i++) {
        crc = crc_byte(crc, rb(r, p + i));
    }
    return crc;
}

/* ID field at p (start of the A1 bytes) with a good CRC? */
static int id_ok(const ring_t *r, unsigned int p)
{
    uint16_t crc = crc_range(r, p, 8);

    return rb(r, p + 8) == (uint8_t)(crc >> 8) && rb(r, p + 9) == (uint8_t)crc;
}

/* data address mark (FB or F8) within 43 bytes after the ID ending at p;
   returns its position (start of the A1 bytes) or -1 */
static int find_dam(const ring_t *r, unsigned int p)
{
    unsigned int k;

    for (k = 0; k < 43; k++) {
        if (am_at(r, p + k, 0xfb) || am_at(r, p + k, 0xf8)) {
            return (int)((p + k) % RING);
        }
    }
    return -1;
}

/* decode a ring into the image */
static void flush_ring(wd_drive_t *d, int s, int c)
{
    ring_t *r = &d->trk[s][c];
    unsigned int p;

    if (r->data == NULL || d->image == NULL || d->image->read_only) {
        return;
    }
    for (p = 0; p < RING; p++) {
        int dam;
        uint8_t sec, side;
        uint8_t buf[256];
        uint16_t crc;
        unsigned int i;
        disk_addr_t dadr;

        if (!am_at(r, p, 0xfe) || !id_ok(r, p)) {
            continue;
        }
        side = rb(r, p + 5);
        sec = rb(r, p + 6);
        if (rb(r, p + 4) != (uint8_t)c || side > 1 || sec < 1 || sec > NUM_SEC
            || rb(r, p + 7) != 0x01) {
            continue;
        }
        dam = find_dam(r, p + 10);
        if (dam < 0) {
            continue;
        }
        crc = crc_range(r, (unsigned int)dam, 4);
        for (i = 0; i < 256; i++) {
            buf[i] = rb(r, (unsigned int)dam + 4 + i);
            crc = crc_byte(crc, buf[i]);
        }
        if (rb(r, (unsigned int)dam + 260) != (uint8_t)(crc >> 8)
            || rb(r, (unsigned int)dam + 261) != (uint8_t)crc) {
            continue;
        }
        dadr.track = (unsigned int)c;
        dadr.sector = (unsigned int)((side << 5) | sec);
        disk_image_write_sector(d->image, buf, &dadr);
    }
}

/* ------------------------------------------------------------------------- */

static wd_drive_t *cur_drive(wd1797lle_t *w)
{
    return (w->sel >= 0) ? &w->drv[w->sel] : NULL;
}

static ring_t *cur_ring(wd1797lle_t *w)
{
    wd_drive_t *d = cur_drive(w);

    if (d == NULL || d->cyl >= NUM_TRK || d->trk[w->side][d->cyl].data == NULL) {
        return NULL;
    }
    return &d->trk[w->side][d->cyl];
}

static int ready(wd1797lle_t *w)
{
    wd_drive_t *d = cur_drive(w);

    return d != NULL && d->image != NULL && w->motor;
}

static int write_protected(wd1797lle_t *w)
{
    wd_drive_t *d = cur_drive(w);

    return d == NULL || d->image == NULL || d->image->read_only;
}

static void set_drq(wd1797lle_t *w)
{
    if (w->drq) {
        w->status |= ST_LOST;
    }
    w->drq = 1;
    w->drq_rose = 1;
}

static void finish(wd1797lle_t *w)
{
    wd_drive_t *d = cur_drive(w);

    if (w->dirty && d != NULL) {
        flush_ring(d, w->side, d->cyl);
    }
    w->dirty = 0;
    w->busy = 0;
    w->drq = 0;
    w->intrq = 1;
    w->state = S_IDLE;
}

static void step_once(wd1797lle_t *w, int dir)
{
    wd_drive_t *d = cur_drive(w);

    if (d == NULL) {
        return;
    }
    d->cyl += dir;
    if (d->cyl < 0) {
        d->cyl = 0;
    }
    if (d->cyl >= NUM_CYL) {
        d->cyl = NUM_CYL - 1;
    }
    if (d->image != NULL) {
        d->dskchg = 1;
    }
}

/* next ID field (start of the A1 bytes) at or after ring position from,
   within SEARCH_TURNS turns; match: -1 any, else track and sector */
static long find_id(wd1797lle_t *w, unsigned int from, int match)
{
    ring_t *r = cur_ring(w);
    unsigned int k;

    if (r == NULL) {
        return -1;
    }
    for (k = 0; k < RING * SEARCH_TURNS; k++) {
        unsigned int p = from + k;
        if (am_at(r, p, 0xfe)) {
            if (match < 0) {
                return (long)k;
            }
            if (id_ok(r, p) && rb(r, p + 4) == w->track
                && (match == 0 || rb(r, p + 6) == w->sector)) {
                return (long)k;
            }
        }
    }
    return -1;
}

static void cmd_type1(wd1797lle_t *w, CLOCK clk)
{
    static const int rates[4] = { 3, 6, 10, 15 };
    int steps = 0, dir = 0, n;
    int c = w->cmd >> 4;
    CLOCK t;

    w->type1 = 1;
    w->status &= (uint8_t)~(ST_CRC | ST_RNF);
    if (c == 0) {                       /* restore */
        wd_drive_t *d = cur_drive(w);
        steps = d ? d->cyl : 0;
        dir = -1;
        w->track = 0;
    } else if (c == 1) {                /* seek */
        dir = (w->data > w->track) ? 1 : -1;
        steps = (w->data > w->track) ? (w->data - w->track) : (w->track - w->data);
        w->track = w->data;
    } else {
        if (c >= 4 && c <= 5) {
            w->dir = 1;
        } else if (c >= 6) {
            w->dir = -1;
        }
        dir = w->dir;
        steps = 1;
        if (c & 1) {
            w->track = (uint8_t)(w->track + dir);
        }
    }
    if (steps) {
        w->dir = dir;
    }
    for (n = 0; n < steps; n++) {
        step_once(w, dir);
    }
    t = clk + 2 * BYTE_CYC + (CLOCK)steps * (CLOCK)(rates[w->cmd & 3] * MS);
    if (w->cmd & 0x04) {                /* verify */
        long k;
        t += 15 * MS;
        k = find_id(w, ring_pos(t), 0);
        if (k < 0 || !ready(w)) {
            w->status |= ST_RNF;
            t += (CLOCK)RING * SEARCH_TURNS * BYTE_CYC;
        } else {
            t += (CLOCK)(k + 10) * BYTE_CYC;
        }
    }
    w->state = S_TYPE1;
    w->ev = t;
}

static void cmd_type2(wd1797lle_t *w, CLOCK clk)
{
    long k;
    CLOCK t = clk + 2 * BYTE_CYC;
    int write = (w->cmd & 0x20) != 0;

    w->type1 = 0;
    w->side = (w->cmd >> 1) & 1;
    w->status = 0;
    if (!ready(w)) {
        w->status = ST_NOTRDY;
        w->state = S_DONE;
        w->ev = t;
        return;
    }
    if (write && write_protected(w)) {
        w->status = ST_WP;
        w->state = S_DONE;
        w->ev = t;
        return;
    }
    if (w->cmd & 0x04) {
        t += 15 * MS;
    }
    k = find_id(w, ring_pos(t), 1);
    if (k < 0) {
        w->status = ST_RNF;
        w->state = S_DONE;
        w->ev = t + (CLOCK)RING * SEARCH_TURNS * BYTE_CYC;
        return;
    }
    w->pos = (ring_pos(t) + (unsigned int)k + 10) % RING;    /* after the ID CRC */
    t += (CLOCK)(k + 10) * BYTE_CYC;
    if (!write) {
        int dam = find_dam(cur_ring(w), w->pos);
        if (dam < 0) {
            w->status = ST_RNF;
            w->state = S_DONE;
            w->ev = t + (CLOCK)RING * SEARCH_TURNS * BYTE_CYC;
            return;
        }
        if (rb(cur_ring(w), (unsigned int)dam + 3) == 0xf8) {
            w->status |= 0x20;          /* deleted data mark */
        }
        w->crc = crc_range(cur_ring(w), (unsigned int)dam, 4);
        w->pos = ((unsigned int)dam + 4) % RING;
        w->n = 0;
        w->state = S_READ_DATA;
        w->ev = time_of(t, w->pos);
    } else {
        w->state = S_WRITE_DRQ;
        w->ev = t + 2 * BYTE_CYC;
    }
}

static void cmd_type3(wd1797lle_t *w, CLOCK clk)
{
    CLOCK t = clk + 2 * BYTE_CYC;
    int c = w->cmd >> 4;

    w->type1 = 0;
    w->side = (w->cmd >> 1) & 1;
    w->status = 0;
    if (!ready(w)) {
        w->status = ST_NOTRDY;
        w->state = S_DONE;
        w->ev = t;
        return;
    }
    if (w->cmd & 0x04) {
        t += 15 * MS;
    }
    if (c == 0xc) {                     /* read address */
        long k = find_id(w, ring_pos(t), -1);
        if (k < 0) {
            w->status = ST_RNF;
            w->state = S_DONE;
            w->ev = t + (CLOCK)RING * SEARCH_TURNS * BYTE_CYC;
            return;
        }
        w->pos = (ring_pos(t) + (unsigned int)k + 4) % RING;
        w->crc = crc_range(cur_ring(w), w->pos + RING - 4, 4);
        w->n = 0;
        w->state = S_ADDR;
        w->ev = time_of(t, w->pos);
    } else if (c == 0xf) {              /* write track */
        if (write_protected(w)) {
            w->status = ST_WP;
            w->state = S_DONE;
            w->ev = t;
            return;
        }
        set_drq(w);
        w->state = S_TRACK_START;
        w->ev = time_of(t, 0);
    } else {                            /* read track: not used by the 8280 */
        log_warning(wd_log, "read track not emulated");
        w->status = ST_RNF;
        w->state = S_DONE;
        w->ev = t;
    }
}

static void event(wd1797lle_t *w)
{
    ring_t *r = cur_ring(w);

    switch (w->state) {
        case S_TYPE1:
        case S_DONE:
            finish(w);
            break;
        case S_READ_DATA:
            if (r == NULL) {
                w->status |= ST_RNF;
                finish(w);
                break;
            }
            w->data = rb(r, w->pos);
            w->crc = crc_byte(w->crc, w->data);
            set_drq(w);
            w->pos = (w->pos + 1) % RING;
            w->ev += BYTE_CYC;
            if (++w->n == 256) {
                w->state = S_READ_CRC;
                w->ev += BYTE_CYC;
            }
            break;
        case S_READ_CRC:
            if (r == NULL || rb(r, w->pos) != (uint8_t)(w->crc >> 8)
                || rb(r, w->pos + 1) != (uint8_t)w->crc) {
                w->status |= ST_CRC;
            }
            finish(w);
            break;
        case S_WRITE_DRQ:
            set_drq(w);
            w->state = S_WRITE_CHECK;
            w->ev += 20 * BYTE_CYC;
            break;
        case S_WRITE_CHECK: {
            unsigned int p;
            if (w->drq || r == NULL) {
                w->status |= ST_LOST;
                finish(w);
                break;
            }
            /* 12 x 00 and the data address mark after gap 2 */
            p = (w->pos + 22) % RING;
            put_n(r, &p, 0x00, 12);
            w->crc = put_am(r, &p, 0xfb);
            w->pos = p % RING;
            w->n = 0;
            w->dirty = 1;
            w->state = S_WRITE_DATA;
            w->ev += 16 * BYTE_CYC;
            break;
        }
        case S_WRITE_DATA: {
            uint8_t b = w->drq ? 0x00 : w->data;
            unsigned int p = w->pos;
            if (w->drq) {
                w->status |= ST_LOST;
            }
            put(r, &p, b, 0);
            w->crc = crc_byte(w->crc, b);
            w->pos = p % RING;
            w->ev += BYTE_CYC;
            if (++w->n < 256) {
                w->drq = 0;
                set_drq(w);
            } else {
                w->drq = 0;
                put(r, &p, (uint8_t)(w->crc >> 8), 0);
                put(r, &p, (uint8_t)w->crc, 0);
                put(r, &p, 0x4e, 0);
                w->state = S_WRITE_END;
                w->ev += 3 * BYTE_CYC;
            }
            break;
        }
        case S_WRITE_END:
            finish(w);
            break;
        case S_ADDR: {
            uint8_t b = (r != NULL) ? rb(r, w->pos) : 0;
            if (w->n < 4) {
                w->crc = crc_byte(w->crc, b);
            }
            w->idbuf[w->n] = b;
            w->data = b;
            set_drq(w);
            w->pos = (w->pos + 1) % RING;
            w->ev += BYTE_CYC;
            if (++w->n == 6) {
                w->sector = w->idbuf[0];
                if (w->idbuf[4] != (uint8_t)(w->crc >> 8) || w->idbuf[5] != (uint8_t)w->crc) {
                    w->status |= ST_CRC;
                }
                w->state = S_DONE;
            }
            break;
        }
        case S_TRACK_START:
            if (w->drq || r == NULL) {
                w->status |= ST_LOST;
                finish(w);
                break;
            }
            w->pos = 0;
            w->crc_bytes = 0;
            w->dirty = 1;
            w->state = S_TRACK_BYTE;
            event(w);                   /* the first byte goes out at the index */
            break;
        case S_TRACK_BYTE: {
            unsigned int p = w->pos;
            if (w->crc_bytes) {
                put(r, &p, (uint8_t)(w->crc_bytes == 2 ? (w->crc >> 8) : w->crc), 0);
                w->crc_bytes--;
            } else {
                uint8_t b = w->drq ? 0x00 : w->data;
                if (w->drq) {
                    w->status |= ST_LOST;
                }
                if (b == 0xf5) {
                    /* A1 with missing clock; the first of a row presets
                       the CRC, so that it covers all three */
                    if (!(rm(r, p + RING - 1) && rb(r, p + RING - 1) == 0xa1)) {
                        w->crc = 0xffff;
                    }
                    put(r, &p, 0xa1, 1);
                    w->crc = crc_byte(w->crc, 0xa1);
                } else if (b == 0xf6) {
                    put(r, &p, 0xc2, 1);
                } else if (b == 0xf7) {
                    put(r, &p, (uint8_t)(w->crc >> 8), 0);
                    w->crc_bytes = 1;
                } else {
                    put(r, &p, b, 0);
                    w->crc = crc_byte(w->crc, b);
                }
                w->drq = 0;
                if (!w->crc_bytes) {
                    set_drq(w);
                }
            }
            w->pos = p % RING;
            w->ev += BYTE_CYC;
            if (w->pos == 0) {          /* next index pulse */
                finish(w);
            } else if (!w->crc_bytes && !w->drq) {
                set_drq(w);             /* after the second CRC byte */
            }
            break;
        }
        default:
            w->state = S_IDLE;
            break;
    }
}

/* ------------------------------------------------------------------------- */

wd1797lle_t *wd1797lle_new(void)
{
    wd1797lle_t *w = lib_calloc(1, sizeof(wd1797lle_t));

    if (wd_log == LOG_DEFAULT) {
        wd_log = log_open("WD1797");
    }
    w->sel = -1;
    w->drv[0].dskchg = 1;
    w->drv[1].dskchg = 1;
    return w;
}

void wd1797lle_destroy(wd1797lle_t *w)
{
    if (w != NULL) {
        free_drive(&w->drv[0]);
        free_drive(&w->drv[1]);
        lib_free(w);
    }
}

void wd1797lle_reset(wd1797lle_t *w, CLOCK clk)
{
    w->status = 0;
    w->type1 = 1;
    w->busy = 0;
    w->drq = 0;
    w->intrq = 0;
    w->drq_rose = 0;
    w->state = S_IDLE;
    w->dir = 1;
    w->side = 0;
    w->dirty = 0;
    w->ev = clk;
}

void wd1797lle_run(wd1797lle_t *w, CLOCK clk)
{
    while (w->state != S_IDLE && w->ev <= clk) {
        event(w);
    }
}

uint8_t wd1797lle_read(wd1797lle_t *w, unsigned int reg, CLOCK clk)
{
    wd1797lle_run(w, clk);
    switch (reg & 3) {
        case 0: {
            uint8_t s = w->status & (uint8_t)~(ST_BUSY | ST_NOTRDY);
            wd_drive_t *d = cur_drive(w);
            if (w->busy) {
                s |= ST_BUSY;
            }
            if (!ready(w)) {
                s |= ST_NOTRDY;
            }
            if (w->type1) {
                s &= (uint8_t)~(ST_INDEX | ST_TR00 | ST_WP | ST_HLD);
                if (ready(w) && ring_pos(clk) < INDEX_BYTES) {
                    s |= ST_INDEX;
                }
                if (d != NULL && d->cyl == 0) {
                    s |= ST_TR00;
                }
                if (write_protected(w)) {
                    s |= ST_WP;
                }
                if (w->cmd & 0x08) {
                    s |= ST_HLD;
                }
            } else {
                s &= (uint8_t)~ST_DRQ;
                if (w->drq) {
                    s |= ST_DRQ;
                }
            }
            w->intrq = 0;
            return s;
        }
        case 1:
            return w->track;
        case 2:
            return w->sector;
        default:
            w->drq = 0;
            return w->data;
    }
}

void wd1797lle_write(wd1797lle_t *w, unsigned int reg, uint8_t val, CLOCK clk)
{
    wd1797lle_run(w, clk);
    switch (reg & 3) {
        case 0:
            w->intrq = 0;
            if ((val & 0xf0) == 0xd0) {     /* force interrupt */
                if (w->busy) {
                    w->busy = 0;
                    w->state = S_IDLE;
                } else {
                    w->type1 = 1;
                }
                w->drq = 0;
                if (val & 0x08) {
                    w->intrq = 1;
                }
                break;
            }
            if (w->busy) {
                break;
            }
            w->cmd = val;
            w->busy = 1;
            w->drq = 0;
            w->dirty = 0;
            if (!(val & 0x80)) {
                cmd_type1(w, clk);
            } else if (!(val & 0x40)) {
                cmd_type2(w, clk);
            } else {
                cmd_type3(w, clk);
            }
            break;
        case 1:
            w->track = val;
            break;
        case 2:
            w->sector = val;
            break;
        default:
            w->data = val;
            w->drq = 0;
            break;
    }
}

int wd1797lle_intrq(wd1797lle_t *w)
{
    return w->intrq;
}

int wd1797lle_drq_rose(wd1797lle_t *w)
{
    int r = w->drq_rose;

    w->drq_rose = 0;
    return r;
}

void wd1797lle_select(wd1797lle_t *w, int drive, int motor)
{
    w->sel = drive;
    w->motor = motor;
}

/* DCHG of the selected drive: 0 after a disk change until the next step */
int wd1797lle_dskchg(wd1797lle_t *w)
{
    wd_drive_t *d = cur_drive(w);

    return d ? d->dskchg : 1;
}

int wd1797lle_cyl(wd1797lle_t *w, int drive)
{
    return w->drv[drive & 1].cyl;
}

void wd1797lle_attach(wd1797lle_t *w, int drive, struct disk_image_s *image)
{
    wd_drive_t *d = &w->drv[drive & 1];

    d->image = image;
    build_drive(d);
    d->dskchg = 0;
}

void wd1797lle_detach(wd1797lle_t *w, int drive, struct disk_image_s *image)
{
    wd_drive_t *d = &w->drv[drive & 1];

    if (d->image != image) {
        return;
    }
    free_drive(d);
    d->image = NULL;
    d->dskchg = 0;
}

/* tracks are written back after each write command; nothing is pending */
void wd1797lle_flush(wd1797lle_t *w)
{
    (void)w;
}
