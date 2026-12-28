/*
 * sasille.h - SASI hard disk controller of the D9060/D9090 (Xebec S1410),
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

#ifndef VICE_SASILLE_H
#define VICE_SASILLE_H

#include "types.h"

struct disk_image_s;
typedef struct sasille_s sasille_t;

sasille_t *sasille_new(void);
void sasille_destroy(sasille_t *s);
void sasille_reset(sasille_t *s);

/* lines driven by the target, 1 = asserted */
int sasille_bsy(sasille_t *s);
int sasille_cd(sasille_t *s);
int sasille_io(sasille_t *s);
int sasille_msg(sasille_t *s);
int sasille_req(sasille_t *s);
unsigned int sasille_req_count(sasille_t *s);  /* counts REQ assertions */
uint8_t sasille_data(sasille_t *s);             /* while I/O is asserted */

/* lines driven by the initiator */
void sasille_sel(sasille_t *s, int sel, uint8_t bus);
void sasille_rst(sasille_t *s, int rst);
void sasille_ack(sasille_t *s, uint8_t bus);    /* one ACK pulse */

int sasille_heads(sasille_t *s);                /* of the image, 0 = none */
void sasille_attach(sasille_t *s, struct disk_image_s *image);
void sasille_detach(sasille_t *s, struct disk_image_s *image);

#endif
