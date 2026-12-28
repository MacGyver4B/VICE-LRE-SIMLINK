/*
 * ieee-resources.c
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

#include "drive.h"
#include "drivetypes.h"
#include "driverom.h"
#include "fdclle.h"
#include "ieee-resources.h"
#include "ieeerom.h"
#include "lib.h"
#include "resources.h"
#include "traps.h"
#include "util.h"

static char *dos_rom_name_2031 = NULL;
static char *dos_rom_name_1001 = NULL;
static char *fdc_rom_name_1001 = NULL;
static char *fdc_rom_name_8050 = NULL;
static char *fdc_rom_name_8250 = NULL;
static char *fdc_rom_name_2040 = NULL;
static char *fdc_rom_name_3040 = NULL;
static char *fdc_rom_name_4040 = NULL;
static char *fdc_rom_name_8280 = NULL;
static char *fdc_rom_name_9000 = NULL;
static char *dos_rom_name_2040 = NULL;
static char *dos_rom_name_3040 = NULL;
static char *dos_rom_name_4040 = NULL;
static char *dos_rom_name_9000 = NULL;
static char *dos_rom_name_8280 = NULL;
static char *dos_rom_name_8062 = NULL;
static char *dos_rom_name_8070 = NULL;

static int set_dos_rom_name_2040(const char *val, void *param)
{
    int reload = ((val != NULL) && (dos_rom_name_2040 != NULL));

    if (util_string_set(&dos_rom_name_2040, val)) {
        return 0;
    }

    if (reload) {
        return driverom_reload(DRIVE_TYPE_2040);
    }

    return ieeerom_load_2040();
}

static int set_dos_rom_name_3040(const char *val, void *param)
{
    int reload = ((val != NULL) && (dos_rom_name_3040 != NULL));

    if (util_string_set(&dos_rom_name_3040, val)) {
        return 0;
    }

    if (reload) {
        return driverom_reload(DRIVE_TYPE_3040);
    }

    return ieeerom_load_3040();
}

static int set_dos_rom_name_4040(const char *val, void *param)
{
    int reload = ((val != NULL) && (dos_rom_name_4040 != NULL));

    if (util_string_set(&dos_rom_name_4040, val)) {
        return 0;
    }

    if (reload) {
        return driverom_reload(DRIVE_TYPE_4040);
    }

    return ieeerom_load_4040();
}

static int set_fdc_rom_name_1001(const char *val, void *param)
{
    if (util_string_set(&fdc_rom_name_1001, val)) {
        return 0;
    }
    return fdclle_load_rom(DRIVE_TYPE_1001, fdc_rom_name_1001);
}

static int set_fdc_rom_name_8050(const char *val, void *param)
{
    if (util_string_set(&fdc_rom_name_8050, val)) {
        return 0;
    }
    return fdclle_load_rom(DRIVE_TYPE_8050, fdc_rom_name_8050);
}

static int set_fdc_rom_name_8250(const char *val, void *param)
{
    if (util_string_set(&fdc_rom_name_8250, val)) {
        return 0;
    }
    return fdclle_load_rom(DRIVE_TYPE_8250, fdc_rom_name_8250);
}

static int set_fdc_rom_name_2040(const char *val, void *param)
{
    if (util_string_set(&fdc_rom_name_2040, val)) {
        return 0;
    }
    return fdclle_load_rom(DRIVE_TYPE_2040, fdc_rom_name_2040);
}

static int set_fdc_rom_name_3040(const char *val, void *param)
{
    if (util_string_set(&fdc_rom_name_3040, val)) {
        return 0;
    }
    return fdclle_load_rom(DRIVE_TYPE_3040, fdc_rom_name_3040);
}

static int set_fdc_rom_name_4040(const char *val, void *param)
{
    if (util_string_set(&fdc_rom_name_4040, val)) {
        return 0;
    }
    return fdclle_load_rom(DRIVE_TYPE_4040, fdc_rom_name_4040);
}

static int set_fdc_rom_name_8280(const char *val, void *param)
{
    if (util_string_set(&fdc_rom_name_8280, val)) {
        return 0;
    }
    return fdclle_load_rom(DRIVE_TYPE_8280, fdc_rom_name_8280);
}

static int set_fdc_rom_name_9000(const char *val, void *param)
{
    if (util_string_set(&fdc_rom_name_9000, val)) {
        return 0;
    }
    return fdclle_load_rom(DRIVE_TYPE_9000, fdc_rom_name_9000);
}

static int set_dos_rom_name_1001(const char *val, void *param)
{
    int reload = ((val != NULL) && (dos_rom_name_1001 != NULL));

    if (util_string_set(&dos_rom_name_1001, val)) {
        return 0;
    }

    if (reload) {
        return driverom_reload(DRIVE_TYPE_1001);
    }

    return ieeerom_load_1001();
}

static int set_dos_rom_name_9000(const char *val, void *param)
{
    int reload = ((val != NULL) && (dos_rom_name_9000 != NULL));

    if (util_string_set(&dos_rom_name_9000, val)) {
        return 0;
    }

    if (reload) {
        return driverom_reload(DRIVE_TYPE_9000);
    }

    return ieeerom_load_9000();
}

static int set_dos_rom_name_8280(const char *val, void *param)
{
    int reload = ((val != NULL) && (dos_rom_name_8280 != NULL));

    if (util_string_set(&dos_rom_name_8280, val)) {
        return 0;
    }

    if (reload) {
        return driverom_reload(DRIVE_TYPE_8280);
    }

    return ieeerom_load_8280();
}

static int set_dos_rom_name_8062(const char *val, void *param)
{
    int reload = ((val != NULL) && (dos_rom_name_8062 != NULL));

    if (util_string_set(&dos_rom_name_8062, val)) {
        return 0;
    }

    if (reload) {
        return driverom_reload(DRIVE_TYPE_8062);
    }

    return ieeerom_load_8062();
}

static int set_dos_rom_name_8070(const char *val, void *param)
{
    int reload = ((val != NULL) && (dos_rom_name_8070 != NULL));

    if (util_string_set(&dos_rom_name_8070, val)) {
        return 0;
    }

    if (reload) {
        return driverom_reload(DRIVE_TYPE_8070);
    }

    return ieeerom_load_8070();
}

static int set_dos_rom_name_2031(const char *val, void *param)
{
    int reload = ((val != NULL) && (dos_rom_name_2031 != NULL));

    if (util_string_set(&dos_rom_name_2031, val)) {
        return 0;
    }

    if (reload) {
        return driverom_reload(DRIVE_TYPE_2031);
    }

    return ieeerom_load_2031();
}

static const resource_string_t resources_string[] = {
    { "DosName2031", DRIVE_ROM2031_NAME, RES_EVENT_NO, NULL,
      /* FIXME: should be same but names may differ */
      &dos_rom_name_2031, set_dos_rom_name_2031, NULL },
    { "DosName2040", DRIVE_ROM2040_NAME, RES_EVENT_NO, NULL,
      &dos_rom_name_2040, set_dos_rom_name_2040, NULL },
    { "DosName3040", DRIVE_ROM3040_NAME, RES_EVENT_NO, NULL,
      &dos_rom_name_3040, set_dos_rom_name_3040, NULL },
    { "DosName4040", DRIVE_ROM4040_NAME, RES_EVENT_NO, NULL,
      &dos_rom_name_4040, set_dos_rom_name_4040, NULL },
    { "DosName1001", DRIVE_ROM1001_NAME, RES_EVENT_NO, NULL,
      &dos_rom_name_1001, set_dos_rom_name_1001, NULL },
    { "FDCName1001", "fdc1001-251257-02a.bin", RES_EVENT_NO, NULL,
      &fdc_rom_name_1001, set_fdc_rom_name_1001, NULL },
    { "FDCName8050", "fdc8050-901869-01.bin", RES_EVENT_NO, NULL,
      &fdc_rom_name_8050, set_fdc_rom_name_8050, NULL },
    { "FDCName8250", "fdc8250-901884-01.bin", RES_EVENT_NO, NULL,
      &fdc_rom_name_8250, set_fdc_rom_name_8250, NULL },
    { "FDCName2040", "fdc2040-901466-01.bin", RES_EVENT_NO, NULL,
      &fdc_rom_name_2040, set_fdc_rom_name_2040, NULL },
    { "FDCName3040", "fdc3040-901466-04.bin", RES_EVENT_NO, NULL,
      &fdc_rom_name_3040, set_fdc_rom_name_3040, NULL },
    { "FDCName4040", "fdc4040-901466-04.bin", RES_EVENT_NO, NULL,
      &fdc_rom_name_4040, set_fdc_rom_name_4040, NULL },
    { "FDCName8280", "fdc8280-300541-revB.bin", RES_EVENT_NO, NULL,
      &fdc_rom_name_8280, set_fdc_rom_name_8280, NULL },
    { "FDCName9000", "fdc9000-300515-002.bin", RES_EVENT_NO, NULL,
      &fdc_rom_name_9000, set_fdc_rom_name_9000, NULL },
    { "DosName9000", DRIVE_ROM9000_NAME, RES_EVENT_NO, NULL,
      &dos_rom_name_9000, set_dos_rom_name_9000, NULL },
    { "DosName8280", DRIVE_ROM8280_NAME, RES_EVENT_NO, NULL,
      &dos_rom_name_8280, set_dos_rom_name_8280, NULL },
    { "DosName8062", DRIVE_ROM8062_NAME, RES_EVENT_NO, NULL,
      &dos_rom_name_8062, set_dos_rom_name_8062, NULL },
    { "DosName8070", DRIVE_ROM8070_NAME, RES_EVENT_NO, NULL,
      &dos_rom_name_8070, set_dos_rom_name_8070, NULL },
    RESOURCE_STRING_LIST_END
};

int ieee_resources_init(void)
{
    return resources_register_string(resources_string);
}

void ieee_resources_shutdown(void)
{
    lib_free(dos_rom_name_2031);
    lib_free(dos_rom_name_1001);
    lib_free(fdc_rom_name_1001);
    lib_free(fdc_rom_name_8050);
    lib_free(fdc_rom_name_8250);
    lib_free(fdc_rom_name_2040);
    lib_free(fdc_rom_name_3040);
    lib_free(fdc_rom_name_4040);
    lib_free(fdc_rom_name_8280);
    lib_free(fdc_rom_name_9000);
    lib_free(dos_rom_name_2040);
    lib_free(dos_rom_name_3040);
    lib_free(dos_rom_name_4040);
    lib_free(dos_rom_name_9000);
    lib_free(dos_rom_name_8280);
    lib_free(dos_rom_name_8062);
    lib_free(dos_rom_name_8070);
}
