/*
 * c64exp-cmdline-options.c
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

#include "c64exp-cmdline-options.h"
#include "cmdline.h"
#include "drive.h"
#include "lib.h"

static const cmdline_option_t cmdline_options[] =
{
    { "-iecieeecable", SET_RESOURCE, CMDLINE_ATTRIB_NEED_ARGS,
      NULL, NULL, "IECIEEECable", NULL,
      "<Type>", "Connect the IEC bus to the IEEE-488 bus drives by a cable (0: none, 1: ATN, CLK-DAV, DATA-NRFD); give it before -drive#type" },
    { "-profdos1571", SET_RESOURCE, CMDLINE_ATTRIB_NEED_ARGS,
      NULL, NULL, "DriveProfDOS1571Name", NULL,
      "<Name>", "Specify name of Professional DOS 1571 ROM image" },
    { "-supercard", SET_RESOURCE, CMDLINE_ATTRIB_NEED_ARGS,
      NULL, NULL, "DriveSuperCardName", NULL,
      "<Name>", "Specify name of Supercard+ ROM image" },
    { "-stardos", SET_RESOURCE, CMDLINE_ATTRIB_NEED_ARGS,
      NULL, NULL, "DriveStarDosName", NULL,
      "<Name>", "Specify name of StarDOS ROM image" },
    { "-multispeeder", SET_RESOURCE, CMDLINE_ATTRIB_NEED_ARGS,
      NULL, NULL, "DriveMultiSpeederName", NULL,
      "<Name>", "Specify name of Multi-Speeder EPROM image (64 KB bank or 512 KB)" },
    { "-multispeederbank", SET_RESOURCE, CMDLINE_ATTRIB_NEED_ARGS,
      NULL, NULL, "DriveMultiSpeederRomBank", NULL,
      "<0-7>", "Select Multi-Speeder EPROM bank (7 = DolphinDOS 3 with PIA)" },
    { "-megalodos", SET_RESOURCE, CMDLINE_ATTRIB_NONE,
      NULL, NULL, "DriveMegalodos", (void *)1,
      NULL, "MeGALoDOS (SuperRAM DOS DD) memory map for the drive with -driveNmultispeeder; -multispeeder = 512 KB flash image" },
    { "-megalodosdosbank", SET_RESOURCE, CMDLINE_ATTRIB_NEED_ARGS,
      NULL, NULL, "DriveMegalodosDosBank", NULL,
      "<Bank>", "First flash bank of the MeGALoDOS DOS at $A000-$FFFF (0x18: V12 K27, 0x1d: DolphinDos26ML)" },
    { "-megalodos2mhz", SET_RESOURCE, CMDLINE_ATTRIB_NONE,
      NULL, NULL, "DriveMegalodos2MHz", (void *)1,
      NULL, "MeGALoDOS: register $1280 switches the drive to 2 MHz" },
    { "+megalodos2mhz", SET_RESOURCE, CMDLINE_ATTRIB_NONE,
      NULL, NULL, "DriveMegalodos2MHz", (void *)0,
      NULL, "MeGALoDOS: stay at 1 MHz" },
    { "-multispeederbankfile", SET_RESOURCE, CMDLINE_ATTRIB_NEED_ARGS,
      NULL, NULL, "DriveMultiSpeederBankFile", NULL,
      "<Name>", "File that remembers the Multi-Speeder bank chosen with n@RNROM" },
    CMDLINE_LIST_END
};

static cmdline_option_t cmd_drive[] =
{
    { NULL, SET_RESOURCE, CMDLINE_ATTRIB_NEED_ARGS,
      NULL, NULL, NULL, NULL,
      "<Type>", "Set parallel cable type (0: none, 1: standard, 2: Dolphin DOS 3, 3: Formel 64, 4: 21sec Backup, 5: Multi-Speeder PIA, 6: userport adapter for an IEEE-488 drive at -iecieeecable)" },
    { NULL, SET_RESOURCE, CMDLINE_ATTRIB_NONE,
      NULL, NULL, NULL, (void *)1,
      NULL, "Enable Professional DOS" },
    { NULL, SET_RESOURCE, CMDLINE_ATTRIB_NONE,
      NULL, NULL, NULL, (void *)0,
      NULL, "Disable Professional DOS" },
    { NULL, SET_RESOURCE, CMDLINE_ATTRIB_NONE,
      NULL, NULL, NULL, (void *)1,
      NULL, "Enable Supercard+" },
    { NULL, SET_RESOURCE, CMDLINE_ATTRIB_NONE,
      NULL, NULL, NULL, (void *)0,
      NULL, "Disable Supercard+" },
    { NULL, SET_RESOURCE, CMDLINE_ATTRIB_NONE,
      NULL, NULL, NULL, (void *)1,
      NULL, "Enable StarDOS" },
    { NULL, SET_RESOURCE, CMDLINE_ATTRIB_NONE,
      NULL, NULL, NULL, (void *)0,
      NULL, "Disable StarDOS" },
    { NULL, SET_RESOURCE, CMDLINE_ATTRIB_NONE,
      NULL, NULL, NULL, (void *)1,
      NULL, "Enable DolphinDOS3" },
    { NULL, SET_RESOURCE, CMDLINE_ATTRIB_NONE,
      NULL, NULL, NULL, (void *)0,
      NULL, "Disable DolphinDOS3" },
    { NULL, SET_RESOURCE, CMDLINE_ATTRIB_NONE,
      NULL, NULL, NULL, (void *)1,
      NULL, "Enable 1541 Multi-Speeder V3 (512 KB RAM)" },
    { NULL, SET_RESOURCE, CMDLINE_ATTRIB_NONE,
      NULL, NULL, NULL, (void *)0,
      NULL, "Disable 1541 Multi-Speeder V3 (512 KB RAM)" },
    CMDLINE_LIST_END
};

int c64exp_cmdline_options_init(void)
{
    int dnr;

    for (dnr = 0; dnr < NUM_DISK_UNITS; dnr++) {
        int i;

        cmd_drive[0].name = lib_msprintf("-parallel%i", dnr + 8);
        cmd_drive[0].resource_name
            = lib_msprintf("Drive%iParallelCable", dnr + 8);
        cmd_drive[1].name = lib_msprintf("-drive%iprofdos", dnr + 8);
        cmd_drive[1].resource_name
            = lib_msprintf("Drive%iProfDOS", dnr + 8);
        cmd_drive[2].name = lib_msprintf("+drive%iprofdos", dnr + 8);
        cmd_drive[2].resource_name
            = lib_msprintf("Drive%iProfDOS", dnr + 8);
        cmd_drive[3].name = lib_msprintf("-drive%isupercard", dnr + 8);
        cmd_drive[3].resource_name
            = lib_msprintf("Drive%iSuperCard", dnr + 8);
        cmd_drive[4].name = lib_msprintf("+drive%isupercard", dnr + 8);
        cmd_drive[4].resource_name
            = lib_msprintf("Drive%iSuperCard", dnr + 8);
        cmd_drive[5].name = lib_msprintf("-drive%istardos", dnr + 8);
        cmd_drive[5].resource_name
            = lib_msprintf("Drive%iStarDos", dnr + 8);
        cmd_drive[6].name = lib_msprintf("+drive%istardos", dnr + 8);
        cmd_drive[6].resource_name
            = lib_msprintf("Drive%iStarDos", dnr + 8);
        cmd_drive[7].name = lib_msprintf("-drive%idd3", dnr + 8);
        cmd_drive[7].resource_name
            = lib_msprintf("Drive%iDolphinDos3", dnr + 8);
        cmd_drive[8].name = lib_msprintf("+drive%idd3", dnr + 8);
        cmd_drive[8].resource_name
            = lib_msprintf("Drive%iDolphinDos3", dnr + 8);
        cmd_drive[9].name = lib_msprintf("-drive%imultispeeder", dnr + 8);
        cmd_drive[9].resource_name
            = lib_msprintf("Drive%iMultiSpeeder", dnr + 8);
        cmd_drive[10].name = lib_msprintf("+drive%imultispeeder", dnr + 8);
        cmd_drive[10].resource_name
            = lib_msprintf("Drive%iMultiSpeeder", dnr + 8);

        if (cmdline_register_options(cmd_drive) < 0) {
            return -1;
        }

        for (i = 0; i < 11; i++) {
            lib_free(cmd_drive[i].name);
            lib_free(cmd_drive[i].resource_name);
        }
    }

    return cmdline_register_options(cmdline_options);
}
