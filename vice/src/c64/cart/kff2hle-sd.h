/*
 * kff2hle-sd.h - Kung Fu Flash 2 (HLE): SD card backend.
 *
 * The SD card is an image file or, on Windows, a USB drive (memory stick or
 * card reader) up to 32 GB, opened as \\.\PhysicalDriveN.
 *
 * This file is part of VICE, the Versatile Commodore Emulator.
 * See README for copyright notice.
 */

#ifndef VICE_KFF2HLE_SD_H
#define VICE_KFF2HLE_SD_H

#include <stddef.h>
#include <stdint.h>

#define KFF2_SD_SECTOR      512
#define KFF2_SD_USB_MAX     ((uint64_t)32 * 1024 * 1024 * 1024)   /* 32 GiB */

typedef struct kff2_sd_s kff2_sd_t;

typedef struct kff2_usb_info_s {
    char path[32];          /* \\.\PhysicalDriveN */
    char label[96];         /* vendor/product and size, for the UI */
    uint64_t bytes;
} kff2_usb_info_t;

/* 1 if name refers to a drive (not an image file) */
int kff2_sd_is_drive(const char *name);

/* Open an image file (always writable if the file is) or a drive.  A drive
   must be a USB drive up to 32 GB that does not hold the system; with
   allow_write its volumes are locked and dismounted, if that fails it is
   opened read-only.  err gets a message on failure (or a note). */
kff2_sd_t *kff2_sd_open(const char *name, int allow_write, char *err, size_t errlen);
void kff2_sd_close(kff2_sd_t *sd);
uint32_t kff2_sd_sectors(const kff2_sd_t *sd);
int kff2_sd_readonly(const kff2_sd_t *sd);
int kff2_sd_read(kff2_sd_t *sd, uint8_t *buf, uint32_t sector, uint32_t count);
int kff2_sd_write(kff2_sd_t *sd, const uint8_t *buf, uint32_t sector, uint32_t count);

/* USB drives that qualify (Windows; 0 elsewhere) */
int kff2_sd_list_usb(kff2_usb_info_t *list, int max);

#endif
