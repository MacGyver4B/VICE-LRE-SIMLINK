/** \file   settings_pethrt.c
 * \brief   Settings widget for the PET HRT Super-Res graphics board
 *
 * \author  Claude (natas)
 */

/*
 * $VICERES PETHRT  xpet
 */

/*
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
#include <gtk/gtk.h>

#include "vice_gtk3.h"

#include "resources.h"

#include "settings_pethrt.h"


/** \brief  Name of an enabled board that excludes the HRT board, or NULL
 *
 * Looked up by resource name only: this widget is linked into every
 * emulator, and LRE lives in its own branch.
 */
static const char *conflicting_board(void)
{
    static const char * const res[] = { "PETLRE", "PETDWW", "PETHRE", NULL };
    static const char * const name[] = {
        "PET 2001 LRE", "PET DWW hi-res graphics", "PET HRE hi-res graphics"
    };
    int i, v;

    for (i = 0; res[i] != NULL; i++) {
        if (resources_get_int(res[i], &v) == 0 && v) {
            return name[i];
        }
    }
    return NULL;
}


/** \brief  Create widget to control PET HRT resources
 *
 * \param[in]   parent  parent widget (unused)
 *
 * \return  GtkGrid
 */
GtkWidget *settings_pethrt_widget_create(GtkWidget *parent)
{
    GtkWidget *grid;
    GtkWidget *check;
    GtkWidget *label;

    grid  = gtk_grid_new();
    gtk_grid_set_row_spacing(GTK_GRID(grid), 8);
    check = vice_gtk3_resource_check_button_new("PETHRT",
                                                "Enable HRT Super-Res graphics board");
    gtk_grid_attach(GTK_GRID(grid), check, 0, 0, 1, 1);

    label = gtk_label_new(NULL);
    gtk_label_set_markup(GTK_LABEL(label),
            "<i>1024x512 graphics, registers at $EA80 and $EB80.\n"
            "80 column machines only (8032, 8096, 8296, SuperPET).\n"
            "Needs I/O size 2048 (Model settings).\n"
            "The HRT driver expects a 60 Hz machine: enabling the board\n"
            "selects the 60 Hz editor ROM (edit-4-80-b-60Hz) if the\n"
            "standard 50 Hz one is set; reset the machine afterwards.\n"
            "Disabling the board restores the 50 Hz editor.</i>");
    gtk_widget_set_halign(label, GTK_ALIGN_START);
    gtk_label_set_xalign(GTK_LABEL(label), 0.0);
    gtk_grid_attach(GTK_GRID(grid), label, 0, 1, 1, 1);

    /* Boards that exclude the HRT board: say which one, lock the switch */
    if (conflicting_board() != NULL) {
        char *text = g_markup_printf_escaped(
                "<b>Not available: %s is enabled.</b>\n"
                "Only one of these boards can be used at a time.",
                conflicting_board());

        label = gtk_label_new(NULL);
        gtk_label_set_markup(GTK_LABEL(label), text);
        g_free(text);
        gtk_widget_set_halign(label, GTK_ALIGN_START);
        gtk_label_set_xalign(GTK_LABEL(label), 0.0);
        gtk_grid_attach(GTK_GRID(grid), label, 0, 2, 1, 1);
        gtk_widget_set_sensitive(check, FALSE);
    }

    gtk_widget_show_all(grid);
    return grid;
}
