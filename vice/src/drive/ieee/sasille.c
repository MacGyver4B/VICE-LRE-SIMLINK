/*
 * sasille.c - SASI hard disk controller of the D9060/D9090 (Xebec S1410),
 *             command level.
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

/* The second 6502 of the D9060/D9090 (ROM 300515) talks SASI to a Xebec
   S1410 that drives the Tandon hard disk. The S1410 runs its own firmware
   (82S137 PROMs); here it answers at command level, like MAME's d9060hd:
   six byte commands, 256 byte blocks addressed by a 21 bit block
   number, which is the block number of the D90 image (track * heads * 32
   + head * 32 + sector). The target answers at once, without seek or
   rotation times. */

#include "vice.h"

#include <string.h>

#include "diskimage.h"
#include "lib.h"
#include "log.h"
#include "sasille.h"
#include "types.h"

enum {
    P_FREE,
    P_SELECTED,         /* BSY asserted, waiting for SEL to go away */
    P_COMMAND,
    P_DATA_IN,
    P_DATA_OUT,
    P_STATUS,
    P_MESSAGE
};

/* sense codes of the S1410 */
#define SENSE_NONE          0x00
#define SENSE_NOT_READY     0x04
#define SENSE_WRITE_FAULT   0x03
#define SENSE_BAD_COMMAND   0x20
#define SENSE_BAD_ADDRESS   0x21

struct sasille_s {
    struct disk_image_s *image;
    int phase;
    int req;
    unsigned int req_count;
    uint8_t cdb[6];
    int cdb_n;
    uint8_t *buf;
    unsigned int len, idx;
    uint32_t lba;
    unsigned int blocks;
    uint8_t status;
    uint8_t sense;
    uint32_t sense_lba;
    uint8_t lun;
};

static log_t sasi_log = LOG_DEFAULT;

static void assert_req(sasille_t *s)
{
    s->req = 1;
    s->req_count++;
}

static void bus_free(sasille_t *s)
{
    s->phase = P_FREE;
    s->req = 0;
    s->cdb_n = 0;
}

static void to_status(sasille_t *s, uint8_t sense)
{
    s->sense = sense;
    s->status = sense ? 0x02 : 0x00;    /* check condition / good */
    if (sense) {
        s->sense_lba = s->lba;
    }
    s->phase = P_STATUS;
    assert_req(s);
}

static uint32_t total_blocks(sasille_t *s)
{
    if (s->image == NULL) {
        return 0;
    }
    return (s->image->tracks + 1) * s->image->sectors;
}

static int block_io(sasille_t *s, uint32_t lba, uint8_t *data, int write)
{
    disk_addr_t dadr;

    dadr.track = lba / s->image->sectors;
    dadr.sector = lba % s->image->sectors;
    if (write) {
        return disk_image_write_sector(s->image, data, &dadr);
    }
    return disk_image_read_sector(s->image, data, &dadr);
}

static void data_in(sasille_t *s, unsigned int len)
{
    s->len = len;
    s->idx = 0;
    s->phase = P_DATA_IN;
    assert_req(s);
}

static void execute(sasille_t *s)
{
    uint8_t op = s->cdb[0];
    unsigned int i;

    s->lun = (uint8_t)(s->cdb[1] >> 5);
    s->lba = ((uint32_t)(s->cdb[1] & 0x1f) << 16) | ((uint32_t)s->cdb[2] << 8) | s->cdb[3];
    s->blocks = s->cdb[4] ? s->cdb[4] : 256;

    if (op == 0x03) {                   /* request sense */
        s->buf[0] = s->sense;
        s->buf[1] = (uint8_t)((s->lun << 5) | ((s->sense_lba >> 16) & 0x1f));
        s->buf[2] = (uint8_t)(s->sense_lba >> 8);
        s->buf[3] = (uint8_t)s->sense_lba;
        s->sense = SENSE_NONE;
        s->status = 0;
        data_in(s, 4);
        return;
    }
    if (s->image == NULL || s->lun != 0) {
        to_status(s, SENSE_NOT_READY);
        return;
    }
    switch (op) {
        case 0x00:                      /* test unit ready */
        case 0x01:                      /* recalibrate */
        case 0x0b:                      /* seek */
        case 0x0c:                      /* initialize drive characteristics */
        case 0x0e:                      /* format alternate track */
        case 0xc0:                      /* physical device ID */
        case 0xe3:                      /* drive diagnostics */
            to_status(s, SENSE_NONE);
            break;
        case 0x04:                      /* format unit: the whole disk */
        case 0x06: {                    /* format track */
            uint32_t n = (op == 0x04) ? total_blocks(s) : s->image->sectors;
            uint32_t first = (op == 0x04) ? 0 : s->lba;
            uint8_t zero[256];
            if (s->image->read_only) {
                to_status(s, SENSE_WRITE_FAULT);
                break;
            }
            memset(zero, 0, sizeof zero);
            for (i = 0; i < n; i++) {
                block_io(s, first + i, zero, 1);
            }
            to_status(s, SENSE_NONE);
            break;
        }
        case 0x08:                      /* read */
            if (s->lba + s->blocks > total_blocks(s)) {
                to_status(s, SENSE_BAD_ADDRESS);
                break;
            }
            for (i = 0; i < s->blocks; i++) {
                if (block_io(s, s->lba + i, s->buf + 256 * i, 0) < 0) {
                    to_status(s, SENSE_BAD_ADDRESS);
                    return;
                }
            }
            data_in(s, 256 * s->blocks);
            break;
        case 0x0a:                      /* write */
            if (s->lba + s->blocks > total_blocks(s)) {
                to_status(s, SENSE_BAD_ADDRESS);
                break;
            }
            if (s->image->read_only) {
                to_status(s, SENSE_WRITE_FAULT);
                break;
            }
            s->len = 256 * s->blocks;
            s->idx = 0;
            s->phase = P_DATA_OUT;
            assert_req(s);
            break;
        default:
            log_message(sasi_log, "command $%02x not emulated", op);
            to_status(s, SENSE_BAD_COMMAND);
            break;
    }
}

/* ------------------------------------------------------------------------- */

sasille_t *sasille_new(void)
{
    sasille_t *s = lib_calloc(1, sizeof(sasille_t));

    if (sasi_log == LOG_DEFAULT) {
        sasi_log = log_open("SASI");
    }
    s->buf = lib_malloc(256 * 256);
    bus_free(s);
    return s;
}

void sasille_destroy(sasille_t *s)
{
    if (s != NULL) {
        lib_free(s->buf);
        lib_free(s);
    }
}

void sasille_reset(sasille_t *s)
{
    bus_free(s);
    s->sense = SENSE_NONE;
}

int sasille_bsy(sasille_t *s)
{
    return s->phase != P_FREE;
}

int sasille_cd(sasille_t *s)
{
    return s->phase == P_COMMAND || s->phase == P_STATUS || s->phase == P_MESSAGE;
}

int sasille_io(sasille_t *s)
{
    return s->phase == P_DATA_IN || s->phase == P_STATUS || s->phase == P_MESSAGE;
}

int sasille_msg(sasille_t *s)
{
    return s->phase == P_MESSAGE;
}

int sasille_req(sasille_t *s)
{
    return s->req;
}

unsigned int sasille_req_count(sasille_t *s)
{
    return s->req_count;
}

uint8_t sasille_data(sasille_t *s)
{
    switch (s->phase) {
        case P_DATA_IN:
            return s->buf[s->idx];
        case P_STATUS:
            return s->status;
        default:
            /* message: the 300515 decodes this byte as the error code
               (class and code as in the sense byte) after a check
               condition, so the controller of the D9060/D9090 sends the
               sense code here */
            return (s->status & 0x02) ? s->sense : 0x00;
    }
}

void sasille_sel(sasille_t *s, int sel, uint8_t bus)
{
    if (s->phase == P_FREE && sel && (bus & 0x01)) {
        s->phase = P_SELECTED;          /* target ID 0 answers with BSY */
    } else if (s->phase == P_SELECTED && !sel) {
        s->phase = P_COMMAND;
        s->cdb_n = 0;
        assert_req(s);
    }
}

void sasille_rst(sasille_t *s, int rst)
{
    if (rst) {
        bus_free(s);
    }
}

void sasille_ack(sasille_t *s, uint8_t bus)
{
    if (!s->req) {
        return;
    }
    s->req = 0;
    switch (s->phase) {
        case P_COMMAND:
            s->cdb[s->cdb_n++] = bus;
            if (s->cdb_n == 6) {
                execute(s);
            } else {
                assert_req(s);
            }
            break;
        case P_DATA_IN:
            if (++s->idx >= s->len) {
                to_status(s, SENSE_NONE);
            } else {
                assert_req(s);
            }
            break;
        case P_DATA_OUT:
            s->buf[s->idx++] = bus;
            if (s->idx >= s->len) {
                unsigned int i;
                uint8_t sense = SENSE_NONE;
                for (i = 0; i < s->blocks; i++) {
                    if (block_io(s, s->lba + i, s->buf + 256 * i, 1) < 0) {
                        sense = SENSE_BAD_ADDRESS;
                    }
                }
                to_status(s, sense);
            } else {
                assert_req(s);
            }
            break;
        case P_STATUS:
            s->phase = P_MESSAGE;
            assert_req(s);
            break;
        case P_MESSAGE:
            bus_free(s);
            break;
        default:
            break;
    }
}

int sasille_heads(sasille_t *s)
{
    return s->image ? (int)(s->image->sectors / 32) : 0;
}

void sasille_attach(sasille_t *s, struct disk_image_s *image)
{
    s->image = image;
}

void sasille_detach(sasille_t *s, struct disk_image_s *image)
{
    if (s->image == image) {
        s->image = NULL;
    }
}
