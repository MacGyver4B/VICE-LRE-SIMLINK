/*
 * kff2hle-sd.c - Kung Fu Flash 2 (HLE): SD card backend.
 *
 * Image file: stdio, 512 byte sectors.
 * Windows: USB drive (\\.\PhysicalDriveN).  Only drives on the USB, SD or
 * MMC bus, up to 32 GB, 512 byte sectors, not holding the Windows system.
 * Writing only after the drive's volumes were locked and dismounted, so
 * Windows and the KFF2 firmware never write to the same FAT at once;
 * closing unlocks them and Windows mounts them again.  Needs administrator
 * rights.
 *
 * Self-contained (no VICE headers), so it can be checked on its own.
 *
 * This file is part of VICE, the Versatile Commodore Emulator.
 * See README for copyright notice.
 *
 *  This program is free software; you can redistribute it and/or modify
 *  it under the terms of the GNU General Public License as published by
 *  the Free Software Foundation; either version 2 of the License, or
 *  (at your option) any later version.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "kff2hle-sd.h"

#ifdef _WIN32
#include <windows.h>
#include <winioctl.h>
#endif

#define MAX_LOCKED 26

struct kff2_sd_s {
    FILE *f;                    /* image file */
#ifdef _WIN32
    HANDLE h;                   /* drive */
    HANDLE locked[MAX_LOCKED];  /* locked volumes of the drive */
    int nlocked;
#endif
    uint32_t sectors;
    int readonly;
};

int kff2_sd_is_drive(const char *name)
{
    return name != NULL && strncmp(name, "\\\\.\\", 4) == 0;
}

/* ------------------------------------------------------------------------- */
/* Windows drives                                                            */

#ifdef _WIN32

/* drive number of a volume (first extent), -1 if none */
static int volume_disk(HANDLE hv)
{
    union {
        VOLUME_DISK_EXTENTS e;
        char buf[sizeof(VOLUME_DISK_EXTENTS) + 8 * sizeof(DISK_EXTENT)];
    } x;
    DWORD got;

    if (!DeviceIoControl(hv, IOCTL_VOLUME_GET_VOLUME_DISK_EXTENTS, NULL, 0,
                         &x, sizeof x, &got, NULL)
        || x.e.NumberOfDiskExtents < 1) {
        return -1;
    }
    return (int)x.e.Extents[0].DiskNumber;
}

/* drive number holding the Windows system, -1 if unknown */
static int system_disk(void)
{
    char dir[MAX_PATH];
    char vol[8];
    HANDLE hv;
    int n;

    if (GetSystemDirectoryA(dir, sizeof dir) == 0 || dir[1] != ':') {
        return -1;
    }
    snprintf(vol, sizeof vol, "\\\\.\\%c:", dir[0]);
    hv = CreateFileA(vol, 0, FILE_SHARE_READ | FILE_SHARE_WRITE, NULL,
                     OPEN_EXISTING, 0, NULL);
    if (hv == INVALID_HANDLE_VALUE) {
        return -1;
    }
    n = volume_disk(hv);
    CloseHandle(hv);
    return n;
}

/* Check a drive: bus, size, sector size.  0 = ok, else message in err. */
static int check_drive(HANDLE h, int *number, uint64_t *bytes, char *label,
                       size_t labellen, char *err, size_t errlen)
{
    STORAGE_PROPERTY_QUERY q;
    union {
        STORAGE_DEVICE_DESCRIPTOR d;
        char buf[1024];
    } desc;
    DISK_GEOMETRY_EX geo;
    STORAGE_DEVICE_NUMBER num;
    DWORD got;
    char vendor[64] = "", product[64] = "";
    int sys;

    memset(&q, 0, sizeof q);
    q.PropertyId = StorageDeviceProperty;
    q.QueryType = PropertyStandardQuery;
    memset(&desc, 0, sizeof desc);
    if (!DeviceIoControl(h, IOCTL_STORAGE_QUERY_PROPERTY, &q, sizeof q,
                         &desc, sizeof desc, &got, NULL)) {
        snprintf(err, errlen, "cannot query the drive (error %lu)", GetLastError());
        return -1;
    }
    if (desc.d.BusType != BusTypeUsb && desc.d.BusType != BusTypeSd
        && desc.d.BusType != BusTypeMmc) {
        snprintf(err, errlen, "not a USB drive or card reader");
        return -1;
    }
    if (!DeviceIoControl(h, IOCTL_DISK_GET_DRIVE_GEOMETRY_EX, NULL, 0,
                         &geo, sizeof geo, &got, NULL)) {
        snprintf(err, errlen, "no medium in the drive");
        return -1;
    }
    if (geo.Geometry.BytesPerSector != KFF2_SD_SECTOR) {
        snprintf(err, errlen, "sector size %lu not supported (only 512)",
                 (unsigned long)geo.Geometry.BytesPerSector);
        return -1;
    }
    *bytes = (uint64_t)geo.DiskSize.QuadPart;
    if (*bytes > KFF2_SD_USB_MAX) {
        snprintf(err, errlen, "larger than 32 GB");
        return -1;
    }
    if (!DeviceIoControl(h, IOCTL_STORAGE_GET_DEVICE_NUMBER, NULL, 0,
                         &num, sizeof num, &got, NULL)) {
        snprintf(err, errlen, "cannot get the drive number");
        return -1;
    }
    *number = (int)num.DeviceNumber;
    sys = system_disk();
    if (sys < 0 || sys == *number) {
        snprintf(err, errlen, "drive holds the Windows system (or it is unknown)");
        return -1;
    }
    if (label != NULL) {
        if (desc.d.VendorIdOffset && desc.d.VendorIdOffset < sizeof desc) {
            snprintf(vendor, sizeof vendor, "%s", desc.buf + desc.d.VendorIdOffset);
        }
        if (desc.d.ProductIdOffset && desc.d.ProductIdOffset < sizeof desc) {
            snprintf(product, sizeof product, "%s", desc.buf + desc.d.ProductIdOffset);
        }
        snprintf(label, labellen, "PhysicalDrive%d: %s%s%s (%.1f GB)", *number,
                 vendor, *vendor ? " " : "", product, (double)*bytes / 1e9);
    }
    return 0;
}

/* Lock and dismount all volumes on drive number n.  0 = all locked. */
static int lock_volumes(kff2_sd_t *sd, int n, char *err, size_t errlen)
{
    DWORD drives = GetLogicalDrives();
    DWORD got;
    char vol[8];
    int i;

    for (i = 0; i < 26; i++) {
        HANDLE hv;

        if (!(drives & (1u << i))) {
            continue;
        }
        snprintf(vol, sizeof vol, "\\\\.\\%c:", 'A' + i);
        hv = CreateFileA(vol, GENERIC_READ | GENERIC_WRITE,
                         FILE_SHARE_READ | FILE_SHARE_WRITE, NULL,
                         OPEN_EXISTING, 0, NULL);
        if (hv == INVALID_HANDLE_VALUE) {
            continue;
        }
        if (volume_disk(hv) != n) {
            CloseHandle(hv);
            continue;
        }
        if (!DeviceIoControl(hv, FSCTL_LOCK_VOLUME, NULL, 0, NULL, 0, &got, NULL)) {
            snprintf(err, errlen, "volume %c: is in use (open files?), drive read-only",
                     'A' + i);
            CloseHandle(hv);
            return -1;
        }
        DeviceIoControl(hv, FSCTL_DISMOUNT_VOLUME, NULL, 0, NULL, 0, &got, NULL);
        if (sd->nlocked < MAX_LOCKED) {
            sd->locked[sd->nlocked++] = hv;
        } else {
            CloseHandle(hv);
        }
    }
    return 0;
}

static void unlock_volumes(kff2_sd_t *sd)
{
    DWORD got;

    while (sd->nlocked > 0) {
        HANDLE hv = sd->locked[--sd->nlocked];
        DeviceIoControl(hv, FSCTL_UNLOCK_VOLUME, NULL, 0, NULL, 0, &got, NULL);
        CloseHandle(hv);
    }
}

static kff2_sd_t *drive_open(const char *name, int allow_write, char *err, size_t errlen)
{
    kff2_sd_t *sd;
    HANDLE h;
    int number;
    uint64_t bytes;

    h = CreateFileA(name, GENERIC_READ, FILE_SHARE_READ | FILE_SHARE_WRITE, NULL,
                    OPEN_EXISTING, 0, NULL);
    if (h == INVALID_HANDLE_VALUE) {
        DWORD e = GetLastError();
        snprintf(err, errlen, e == ERROR_ACCESS_DENIED
                 ? "access denied: VICE needs administrator rights for a USB drive"
                 : "cannot open the drive (error %lu)", e);
        return NULL;
    }
    if (check_drive(h, &number, &bytes, NULL, 0, err, errlen) < 0) {
        CloseHandle(h);
        return NULL;
    }
    sd = calloc(1, sizeof *sd);
    if (sd == NULL) {
        CloseHandle(h);
        return NULL;
    }
    sd->sectors = (uint32_t)(bytes / KFF2_SD_SECTOR);
    sd->readonly = 1;
    sd->h = h;
    if (allow_write) {
        if (lock_volumes(sd, number, err, errlen) == 0) {
            HANDLE hw = CreateFileA(name, GENERIC_READ | GENERIC_WRITE,
                                    FILE_SHARE_READ | FILE_SHARE_WRITE, NULL,
                                    OPEN_EXISTING, 0, NULL);
            if (hw != INVALID_HANDLE_VALUE) {
                CloseHandle(h);
                sd->h = hw;
                sd->readonly = 0;
            } else {
                snprintf(err, errlen, "cannot open the drive for writing, read-only");
                unlock_volumes(sd);
            }
        } else {
            unlock_volumes(sd);
        }
    }
    return sd;
}

static int drive_rw(kff2_sd_t *sd, void *buf, uint32_t sector, uint32_t count, int write)
{
    LARGE_INTEGER off;
    DWORD n = count * KFF2_SD_SECTOR;
    DWORD got = 0;
    BOOL ok;

    off.QuadPart = (LONGLONG)sector * KFF2_SD_SECTOR;
    if (!SetFilePointerEx(sd->h, off, NULL, FILE_BEGIN)) {
        return -1;
    }
    ok = write ? WriteFile(sd->h, buf, n, &got, NULL)
               : ReadFile(sd->h, buf, n, &got, NULL);
    return (ok && got == n) ? 0 : -1;
}

int kff2_sd_list_usb(kff2_usb_info_t *list, int max)
{
    int i, found = 0;

    for (i = 0; i < 32 && found < max; i++) {
        char path[32], err[128];
        HANDLE h;
        int number;
        uint64_t bytes;

        snprintf(path, sizeof path, "\\\\.\\PhysicalDrive%d", i);
        h = CreateFileA(path, 0, FILE_SHARE_READ | FILE_SHARE_WRITE, NULL,
                        OPEN_EXISTING, 0, NULL);
        if (h == INVALID_HANDLE_VALUE) {
            continue;
        }
        if (check_drive(h, &number, &bytes, list[found].label,
                        sizeof list[found].label, err, sizeof err) == 0) {
            snprintf(list[found].path, sizeof list[found].path, "%s", path);
            list[found].bytes = bytes;
            found++;
        }
        CloseHandle(h);
    }
    return found;
}

#else   /* !_WIN32 */

static kff2_sd_t *drive_open(const char *name, int allow_write, char *err, size_t errlen)
{
    snprintf(err, errlen, "USB drives are only supported on Windows");
    return NULL;
}

static int drive_rw(kff2_sd_t *sd, void *buf, uint32_t sector, uint32_t count, int write)
{
    return -1;
}

int kff2_sd_list_usb(kff2_usb_info_t *list, int max)
{
    return 0;
}

#endif

/* ------------------------------------------------------------------------- */
/* common                                                                    */

kff2_sd_t *kff2_sd_open(const char *name, int allow_write, char *err, size_t errlen)
{
    kff2_sd_t *sd;
    long size;

    if (err != NULL && errlen > 0) {
        *err = '\0';
    }
    if (name == NULL || *name == '\0') {
        snprintf(err, errlen, "no SD card image");
        return NULL;
    }
    if (kff2_sd_is_drive(name)) {
        return drive_open(name, allow_write, err, errlen);
    }
    sd = calloc(1, sizeof *sd);
    if (sd == NULL) {
        return NULL;
    }
    sd->f = fopen(name, "r+b");
    if (sd->f == NULL) {
        sd->f = fopen(name, "rb");
        sd->readonly = 1;
    }
    if (sd->f == NULL) {
        snprintf(err, errlen, "cannot open the SD card image");
        free(sd);
        return NULL;
    }
    fseek(sd->f, 0, SEEK_END);
    size = ftell(sd->f);
    sd->sectors = size > 0 ? (uint32_t)(size / KFF2_SD_SECTOR) : 0;
    return sd;
}

void kff2_sd_close(kff2_sd_t *sd)
{
    if (sd == NULL) {
        return;
    }
    if (sd->f != NULL) {
        fclose(sd->f);
    }
#ifdef _WIN32
    if (sd->h != NULL && sd->h != INVALID_HANDLE_VALUE) {
        CloseHandle(sd->h);
    }
    unlock_volumes(sd);
#endif
    free(sd);
}

uint32_t kff2_sd_sectors(const kff2_sd_t *sd)
{
    return sd != NULL ? sd->sectors : 0;
}

int kff2_sd_readonly(const kff2_sd_t *sd)
{
    return sd == NULL || sd->readonly;
}

int kff2_sd_read(kff2_sd_t *sd, uint8_t *buf, uint32_t sector, uint32_t count)
{
    size_t n = (size_t)count * KFF2_SD_SECTOR;

    if (sd == NULL || (uint64_t)sector + count > sd->sectors) {
        return -1;
    }
    if (sd->f == NULL) {
        return drive_rw(sd, buf, sector, count, 0);
    }
    if (fseek(sd->f, (long)sector * KFF2_SD_SECTOR, SEEK_SET) != 0
        || fread(buf, 1, n, sd->f) != n) {
        return -1;
    }
    return 0;
}

int kff2_sd_write(kff2_sd_t *sd, const uint8_t *buf, uint32_t sector, uint32_t count)
{
    size_t n = (size_t)count * KFF2_SD_SECTOR;

    if (sd == NULL || sd->readonly || (uint64_t)sector + count > sd->sectors) {
        return -1;
    }
    if (sd->f == NULL) {
        return drive_rw(sd, (void *)buf, sector, count, 1);
    }
    if (fseek(sd->f, (long)sector * KFF2_SD_SECTOR, SEEK_SET) != 0
        || fwrite(buf, 1, n, sd->f) != n || fflush(sd->f) != 0) {
        return -1;
    }
    return 0;
}
