/** \file   src/diskimage/fsimage-check.c
 *
 * \brief   Validation functions for disk images
 *
 * Written by
 *  Andreas Boose <viceteam@t-online.de>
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

#include "diskconstants.h"
#include "diskimage.h"
#include "fsimage-check.h"


/** \brief  Check if (\a track, \a sector) is valid for \a image
 *
 * Check if \a sector is a valid sector number for \a track in \a image. This
 * function returns the offset in \a image in sectors for (\a track, \a sector)
 * or -1 on error
 *
 * \param[in]   image   disk image
 * \param[in]   track   track number
 * \param[in]   sector  sector number
 *
 * \return  offset in sectors in \a image for (\a track, \a sector) or -1 on
 *          error
 */
int fsimage_check_sector(const disk_image_t *image, unsigned int track,
                         unsigned int sector)
{
    unsigned int sectors = 0, i;

    if (image->type != DISK_IMAGE_TYPE_D90
        && image->type != DISK_IMAGE_TYPE_D8280
        && !disk_image_is_hddos(image->type) && track < 1) {
        return FSIMAGE_BAD_TRKNUM;
    }

    switch (image->type) {
        case DISK_IMAGE_TYPE_D64:
#ifdef HAVE_X64_IMAGE
        case DISK_IMAGE_TYPE_X64:
#endif
            if (track > MAX_TRACKS_1541) {
               return FSIMAGE_BAD_TRKNUM;
            }
            if (sector >= disk_image_sector_per_track(DISK_IMAGE_TYPE_D64, track)) {
                return FSIMAGE_BAD_SECNUM;
            }
            for (i = 1; i < track; i++) {
                sectors += disk_image_sector_per_track(DISK_IMAGE_TYPE_D64, i);
            }
            sectors += sector;
            break;
        case DISK_IMAGE_TYPE_D67:
            if (track > MAX_TRACKS_2040) {
               return FSIMAGE_BAD_TRKNUM;
            }
            if (sector >= disk_image_sector_per_track(DISK_IMAGE_TYPE_D67, track)) {
                return FSIMAGE_BAD_SECNUM;
            }
            for (i = 1; i < track; i++) {
                sectors += disk_image_sector_per_track(DISK_IMAGE_TYPE_D67, i);
            }
            sectors += sector;
            break;
        case DISK_IMAGE_TYPE_D71:
            if (track > MAX_TRACKS_1571) {
                return FSIMAGE_BAD_TRKNUM;
            }
            if (track > NUM_TRACKS_1541) {      /* The second side */
                track -= NUM_TRACKS_1541;
                sectors = NUM_BLOCKS_1541;
            }
            if (sector >= disk_image_sector_per_track(DISK_IMAGE_TYPE_D64, track)) {
                return FSIMAGE_BAD_SECNUM;
            }
            for (i = 1; i < track; i++) {
                sectors += disk_image_sector_per_track(DISK_IMAGE_TYPE_D64, i);
            }
            sectors += sector;
            break;
        case DISK_IMAGE_TYPE_D81:
            if (track > MAX_TRACKS_1581) {
               return FSIMAGE_BAD_TRKNUM;
            }
            if (sector >= NUM_SECTORS_1581) {
                return FSIMAGE_BAD_SECNUM;
            }
            sectors = (track - 1) * NUM_SECTORS_1581 + sector;
            break;
        case DISK_IMAGE_TYPE_D80:
            if (track > MAX_TRACKS_8050) {
               return FSIMAGE_BAD_TRKNUM;
            }
            if (sector >= disk_image_sector_per_track(DISK_IMAGE_TYPE_D80, track)) {
                return FSIMAGE_BAD_SECNUM;
            }
            for (i = 1; i < track; i++) {
                sectors += disk_image_sector_per_track(DISK_IMAGE_TYPE_D80, i);
            }
            sectors += sector;
            break;
        case DISK_IMAGE_TYPE_D82:
            if (track > MAX_TRACKS_8250) {
                return FSIMAGE_BAD_TRKNUM;
            }
            if (track > NUM_TRACKS_8050) {      /* The second side */
                track -= NUM_TRACKS_8050;
                sectors = NUM_BLOCKS_8050;
            }
            if (sector >= disk_image_sector_per_track(DISK_IMAGE_TYPE_D80, track)) {
                return FSIMAGE_BAD_SECNUM;
            }
            for (i = 1; i < track; i++) {
                sectors += disk_image_sector_per_track(DISK_IMAGE_TYPE_D80, i);
            }
            sectors += sector;
            break;
        case DISK_IMAGE_TYPE_G64:
        case DISK_IMAGE_TYPE_G71: /* FIXME: does this handle the second side correctly? */
        case DISK_IMAGE_TYPE_P64:
            if (track > image->tracks || track > MAX_TRACKS_1541) {
               return FSIMAGE_BAD_TRKNUM;
            }
            if (sector >= disk_image_sector_per_track(DISK_IMAGE_TYPE_D64, track)) {
                return FSIMAGE_BAD_SECNUM;
            }
            for (i = 1; i < track; i++) {
                sectors += disk_image_sector_per_track(DISK_IMAGE_TYPE_D64, i);
            }
            sectors += sector;
            break;
        case DISK_IMAGE_TYPE_D1M:
            if (track > NUM_TRACKS_1000) {
               return FSIMAGE_BAD_TRKNUM;
            }
            if (sector > 255
                    || (track == NUM_TRACKS_1000 && sector >= NUM_SYS_SECTORS_1000)) {
                return FSIMAGE_BAD_SECNUM;
            }
            sectors = (track - 1) * 256 + sector;
            break;
        case DISK_IMAGE_TYPE_D2M:
            if (track > NUM_TRACKS_2000) {
               return FSIMAGE_BAD_TRKNUM;
            }
            if (sector > 255
                    || (track == NUM_TRACKS_2000 && sector >= NUM_SYS_SECTORS_2000)) {
                return FSIMAGE_BAD_SECNUM;
            }
            sectors = (track - 1) * 256 + sector;
            break;
        case DISK_IMAGE_TYPE_D4M:
            if (track > NUM_TRACKS_4000) {
               return FSIMAGE_BAD_TRKNUM;
            }
            if (sector > 255
                    || (track == NUM_TRACKS_4000 && sector >= NUM_SYS_SECTORS_4000)) {
                return FSIMAGE_BAD_SECNUM;
            }
            sectors = (track - 1) * 256 + sector;
            break;
        case DISK_IMAGE_TYPE_DHD:
            /* for DHD images, just assume track/sector can be 16 bits each,
            which gives us LARGE disks */
            if (track > 0xffff) {
               return FSIMAGE_BAD_TRKNUM;
            }
            if (sector > 0xffff) {
                return FSIMAGE_BAD_SECNUM;
            }
            sectors = (track - 1) * 65536 + sector;
            break;
        case DISK_IMAGE_TYPE_D90:
            /* track 0 is allowed here as the fdc passes it */
            if (track > image->tracks) {
               return FSIMAGE_BAD_TRKNUM;
            }
            if (sector >= image->sectors) {
                return FSIMAGE_BAD_SECNUM;
            }
            /* use the mapping found in the FDC:
              sectors = track * (image->sectors >> 5) + (sector >> 5);
              sectors = (sectors << 5) + (sector & 31);
            we use a more optimized function here */
            sectors = track * (image->sectors & (~31)) + sector;
            break;
        case DISK_IMAGE_TYPE_D61:
        case DISK_IMAGE_TYPE_D62:
        case DISK_IMAGE_TYPE_D68:
            /* HD-DOS: head in bits 6-7, sector (from 0) in bits 0-5; the
               image is stored cylinder by cylinder, head by head */
            {
                unsigned int heads = disk_image_hddos_heads(image);
                unsigned int nsec, t;

                if (track > image->tracks) {
                    return FSIMAGE_BAD_TRKNUM;
                }
                nsec = disk_image_hddos_sectors(image->type, track);
                if ((sector >> 6) >= heads || (sector & 63) >= nsec) {
                    return FSIMAGE_BAD_SECNUM;
                }
                for (t = 0; t < track; t++) {
                    sectors += disk_image_hddos_sectors(image->type, t) * heads;
                }
                sectors += (sector >> 6) * nsec + (sector & 63);
            }
            break;
        case DISK_IMAGE_TYPE_D8280:
            /* the sector byte holds the side in bits 5-7 and the sector
               (1-26) in bits 0-4; the image is stored cylinder by cylinder:
               track, side, sector */
            if (track > NUM_TRACKS_8280) {
                return FSIMAGE_BAD_TRKNUM;
            }
            if ((sector >> 5) >= NUM_SIDES_8280 || (sector & 31) < 1
                || (sector & 31) > NUM_SECTORS_8280) {
                return FSIMAGE_BAD_SECNUM;
            }
            sectors = (track * NUM_SIDES_8280 + (sector >> 5)) * NUM_SECTORS_8280
                      + (sector & 31) - 1;
            break;
        default:
            return -1;
    }
    return (int)(sectors);
}

