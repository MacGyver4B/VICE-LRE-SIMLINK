/*
 * c64exp-resources.c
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

#include "dolphindos3.h"
#include "drive.h"
#include "drivemem.h"
#include "iecbus.h"
#include "init.h"
#include "lib.h"
#include "profdos.h"
#include "resources.h"
#include "stardos-exp.h"
#include "supercard.h"
#include "types.h"
#include "uiapi.h"
#include "userport.h"
#include "util.h"

#include "c64exp-resources.h"

/* #define DEBUG_C64EXP */

#ifdef DEBUG_C64EXP
#define DBG(x)  log_printf x
#else
#define DBG(x)
#endif

static char *profdos_1571_name = NULL;
static char *supercard_name = NULL;
static char *stardos_name = NULL;
static char *multispeeder_name = NULL;
static int multispeeder_rom_bank = 7;
/* file that remembers the bank chosen with "n@RNROM" (the board keeps it in
   the EEPROM of its ATmega, the FPGA version in its SPI flash) */
static char *multispeeder_bank_file = NULL;

/* rebuild the memory map of every drive using the Multi-Speeder */
static void multispeeder_mem_reinit(void)
{
    int dnr;

    for (dnr = 0; dnr < NUM_DISK_UNITS; dnr++) {
        diskunit_context_t *unit = diskunit_context[dnr];
        if (unit != NULL && unit->multispeeder) {
            drivemem_init(unit);
        }
    }
}

static int set_drive_parallel_cable(int val, void *param)
{
    diskunit_context_t *unit = diskunit_context[vice_ptr_to_uint(param)];
    int userport_device = -1;

    switch (val) {
        case DRIVE_PC_NONE:
        case DRIVE_PC_STANDARD:
        case DRIVE_PC_DD3:
        case DRIVE_PC_FORMEL64:
        case DRIVE_PC_21SEC_BACKUP:
        case DRIVE_PC_MS_PIA:
        case DRIVE_PC_SFD:
            break;
        default:
            return -1;
    }

    unit->parallel_cable = val;
    /* don't reset CMDHD drives */
    if (unit->type != DRIVE_TYPE_CMDHD) {
        drivemem_init(unit);
    }

    /* some magic to automatically insert or remove the parallel cable into/from the user port */
    resources_get_int("UserportDevice", &userport_device);

    if ((val == DRIVE_PC_NONE) && (userport_device == USERPORT_DEVICE_DRIVE_PAR_CABLE)) {
        int hasparcable = 0;
        int dnr;
        /* check if any drive has a parallel cable enabled */
        for (dnr = 0; dnr < NUM_DISK_UNITS; dnr++) {
            int cable;
            resources_get_int_sprintf("Drive%iParallelCable", &cable, dnr + 8);
            if (cable != DRIVE_PC_NONE) {
                hasparcable = 1;
            }
        }
        /* if no drive uses parallel cable, disable it in the userport settings */
        if (hasparcable == 0) {
            resources_set_int("UserportDevice", USERPORT_DEVICE_NONE);
        }
    } else if (val != DRIVE_PC_NONE) {
        if (userport_device == USERPORT_DEVICE_NONE) {
            resources_set_int("UserportDevice", USERPORT_DEVICE_DRIVE_PAR_CABLE);
        } else if (userport_device != USERPORT_DEVICE_DRIVE_PAR_CABLE) {
            if (init_main_is_done()) {
                ui_message("Warning: the user port is already being used for another device.\n"
                            "To be able to use the parallel cable, you must also set up the user port accordingly.");
            }
        }
    }

    return 0;
}

static int iec_ieee_cable = 0;

static int set_iec_ieee_cable(int val, void *param)
{
    if (val < 0 || val > 1) {
        return -1;
    }
    iec_ieee_cable = val;
    iecbus_ieee_cable_set(val);

    return 0;
}

static int set_drive_profdos(int val, void *param)
{
    diskunit_context_t *unit = diskunit_context[vice_ptr_to_uint(param)];

    DBG(("set_drive_profdos profdos:%d", val));

    unit->profdos = val ? 1 : 0;
    drivemem_init(unit);

    return 0;
}

static int set_profdos_1571_name(const char *val, void *param)
{
    DBG(("set_profdos_1571_name name:%s", val));

    if (util_string_set(&profdos_1571_name, val)) {
        return 0;
    }

    return profdos_load_1571(profdos_1571_name);
}

static int set_drive_supercard(int val, void *param)
{
    diskunit_context_t *unit = diskunit_context[vice_ptr_to_uint(param)];

    unit->supercard = val ? 1 : 0;
    drivemem_init(unit);

    return 0;
}

static int set_supercard_name(const char *val, void *param)
{
    if (util_string_set(&supercard_name, val)) {
        return 0;
    }

    return supercard_load(supercard_name);
}

static int set_drive_stardos(int val, void *param)
{
    diskunit_context_t *unit = diskunit_context[vice_ptr_to_uint(param)];

    unit->stardos = val ? 1 : 0;

    return 0;
}

static int set_stardos_name(const char *val, void *param)
{
    if (util_string_set(&stardos_name, val)) {
        return 0;
    }

    return stardos_exp_load(stardos_name);
}

static int set_drive_dd3(int val, void *param)
{
    diskunit_context_t *unit = diskunit_context[vice_ptr_to_uint(param)];

    unit->dolphindos3 = val ? 1 : 0;

    return 0;
}

static int set_drive_multispeeder(int val, void *param)
{
    diskunit_context_t *unit = diskunit_context[vice_ptr_to_uint(param)];

    unit->multispeeder = val ? 1 : 0;
    dd3_init(unit);
    drivemem_init(unit);

    return 0;
}

static int set_multispeeder_name(const char *val, void *param)
{
    if (util_string_set(&multispeeder_name, val)) {
        return 0;
    }

    if (multispeeder_load(multispeeder_name) < 0) {
        return -1;
    }
    multispeeder_mem_reinit();
    return 0;
}

static int set_multispeeder_rom_bank(int val, void *param)
{
    if (val < 0 || val > 7) {
        return -1;
    }
    multispeeder_rom_bank = val;
    multispeeder_set_rom_bank(val);
    multispeeder_mem_reinit();
    return 0;
}

/* The bank file holds one digit, 1-8, as in "n@RNROM". If it exists, it
   selects the bank at start; every "n@RNROM" rewrites it. */
static int set_multispeeder_bank_file(const char *val, void *param)
{
    FILE *f;
    int c;

    if (util_string_set(&multispeeder_bank_file, val)) {
        return 0;
    }
    if (util_check_null_string(multispeeder_bank_file)) {
        return 0;
    }
    f = fopen(multispeeder_bank_file, "r");
    if (f != NULL) {
        c = fgetc(f);
        fclose(f);
        if (c >= '1' && c <= '8') {
            set_multispeeder_rom_bank(c - '1', NULL);
        }
    }
    return 0;
}

void multispeeder_bank_changed(int bank)
{
    FILE *f;

    if (util_check_null_string(multispeeder_bank_file)) {
        return;
    }
    f = fopen(multispeeder_bank_file, "w");
    if (f != NULL) {
        fprintf(f, "%d\n", (bank & 7) + 1);
        fclose(f);
    }
}

static resource_int_t res_drive[] = {
    { NULL, DRIVE_PC_NONE, RES_EVENT_SAME, NULL,
      NULL, set_drive_parallel_cable, NULL },
    { NULL, 0, RES_EVENT_SAME, NULL,
      NULL, set_drive_profdos, NULL },
    { NULL, 0, RES_EVENT_SAME, NULL,
      NULL, set_drive_supercard, NULL },
    { NULL, 0, RES_EVENT_SAME, NULL,
      NULL, set_drive_stardos, NULL },
    { NULL, 0, RES_EVENT_SAME, NULL,
      NULL, set_drive_dd3, NULL },
    { NULL, 0, RES_EVENT_SAME, NULL,
      NULL, set_drive_multispeeder, NULL },
    RESOURCE_INT_LIST_END
};

static int megalodos_mode = 0;

static int set_megalodos_mode(int val, void *param)
{
    megalodos_mode = val ? 1 : 0;
    megalodos_set_mode(megalodos_mode);
    multispeeder_mem_reinit();
    return 0;
}

static int megalodos_dos_bank = 0x18;

static int set_megalodos_dos_bank(int val, void *param)
{
    if (val < 0 || val > 0x3d) {
        return -1;
    }
    megalodos_dos_bank = val;
    megalodos_set_dos_bank(val);
    multispeeder_mem_reinit();
    return 0;
}

static int megalodos_2mhz = 1;

static int set_megalodos_2mhz(int val, void *param)
{
    megalodos_2mhz = val ? 1 : 0;
    megalodos_set_2mhz(megalodos_2mhz);
    return 0;
}

static const resource_int_t resources_int[] = {
    { "IECIEEECable", 0, RES_EVENT_SAME, NULL,
      &iec_ieee_cable, set_iec_ieee_cable, NULL },
    { "DriveMultiSpeederRomBank", 7, RES_EVENT_SAME, NULL,
      &multispeeder_rom_bank, set_multispeeder_rom_bank, NULL },
    { "DriveMegalodos", 0, RES_EVENT_SAME, NULL,
      &megalodos_mode, set_megalodos_mode, NULL },
    { "DriveMegalodosDosBank", 0x18, RES_EVENT_SAME, NULL,
      &megalodos_dos_bank, set_megalodos_dos_bank, NULL },
    { "DriveMegalodos2MHz", 1, RES_EVENT_SAME, NULL,
      &megalodos_2mhz, set_megalodos_2mhz, NULL },
    RESOURCE_INT_LIST_END
};

static const resource_string_t resources_string[] =
{
    { "DriveProfDOS1571Name", "", RES_EVENT_NO, NULL,
      &profdos_1571_name, set_profdos_1571_name, NULL },
    { "DriveSuperCardName", "", RES_EVENT_NO, NULL,
      &supercard_name, set_supercard_name, NULL },
    { "DriveStarDosName", "", RES_EVENT_NO, NULL,
      &stardos_name, set_stardos_name, NULL },
    { "DriveMultiSpeederName", "", RES_EVENT_NO, NULL,
      &multispeeder_name, set_multispeeder_name, NULL },
    { "DriveMultiSpeederBankFile", "", RES_EVENT_NO, NULL,
      &multispeeder_bank_file, set_multispeeder_bank_file, NULL },
    RESOURCE_STRING_LIST_END
};

int c64exp_resources_init(void)
{
    int dnr;

    for (dnr = 0; dnr < NUM_DISK_UNITS; dnr++) {
        diskunit_context_t *unit = diskunit_context[dnr];

        res_drive[0].name = lib_msprintf("Drive%iParallelCable", dnr + 8);
        res_drive[0].value_ptr = &(unit->parallel_cable);
        res_drive[0].param = vice_uint_to_ptr(dnr);
        res_drive[1].name = lib_msprintf("Drive%iProfDOS", dnr + 8);
        res_drive[1].value_ptr = &(unit->profdos);
        res_drive[1].param = vice_uint_to_ptr(dnr);
        res_drive[2].name = lib_msprintf("Drive%iSuperCard", dnr + 8);
        res_drive[2].value_ptr = &(unit->supercard);
        res_drive[2].param = vice_uint_to_ptr(dnr);
        res_drive[3].name = lib_msprintf("Drive%iStarDos", dnr + 8);
        res_drive[3].value_ptr = &(unit->stardos);
        res_drive[3].param = vice_uint_to_ptr(dnr);
        res_drive[4].name = lib_msprintf("Drive%iDolphinDos3", dnr + 8);
        res_drive[4].value_ptr = &(unit->dolphindos3);
        res_drive[4].param = vice_uint_to_ptr(dnr);
        res_drive[5].name = lib_msprintf("Drive%iMultiSpeeder", dnr + 8);
        res_drive[5].value_ptr = &(unit->multispeeder);
        res_drive[5].param = vice_uint_to_ptr(dnr);

        if (resources_register_int(res_drive) < 0) {
            return -1;
        }

        lib_free(res_drive[0].name);
        lib_free(res_drive[1].name);
        lib_free(res_drive[2].name);
        lib_free(res_drive[3].name);
        lib_free(res_drive[4].name);
        lib_free(res_drive[5].name);
    }

    if (resources_register_int(resources_int) < 0) {
        return -1;
    }
    return resources_register_string(resources_string);
}

void c64exp_resources_shutdown(void)
{
    lib_free(profdos_1571_name);
    lib_free(supercard_name);
    lib_free(stardos_name);
    lib_free(multispeeder_name);
    lib_free(multispeeder_bank_file);
    multispeeder_shutdown();
}
