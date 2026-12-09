/** \file   settings_kff2.c
 * \brief   Settings widget for the Kung Fu Flash 2 (high-level emulation)
 *
 * SD card image, insert/remove the module, launcher file (only while VICE
 * is built without the KFF2 firmware library).
 *
 * Written for the VICE fork MacGyver4B/VICE-LRE-SIMLINK, branch kff2.
 */

/*
 * $VICERES KFF2SDImage         x64 x64sc xscpu64 x128
 * $VICERES KFF2LauncherFile    x64 x64sc xscpu64 x128
 */

/*
 * This file is part of VICE, the Versatile Commodore Emulator.
 * See README for copyright notice.
 *
 *  This program is free software; you can redistribute it and/or modify
 *  it under the terms of the GNU General Public License as published by
 *  the Free Software Foundation; either version 2 of the License, or
 *  (at your option) any later version.
 */

#include "vice.h"
#include <gtk/gtk.h>

#include "cartridge.h"
#include "kff2hle-ui.h"
#include "mainlock.h"
#include "resources.h"
#include "vice_gtk3.h"

#include "settings_kff2.h"


/** \brief  Check button "inserted" */
static GtkWidget *insert_check = NULL;

/** \brief  Label for messages (e.g. no SD image set) */
static GtkWidget *status_label = NULL;

/** \brief  Show the state of the module in the check button */
static void update_insert_check(void)
{
    int st = kff2hle_ui != NULL ? kff2hle_ui->state() : 0;

    gtk_toggle_button_set_active(GTK_TOGGLE_BUTTON(insert_check),
                                 (st & KFF2HLE_UI_ACTIVE) ? TRUE : FALSE);
}

/** \brief  Handler for the 'toggled' event of the "inserted" check button */
static void on_insert_toggled(GtkWidget *widget, gpointer data)
{
    gboolean on = gtk_toggle_button_get_active(GTK_TOGGLE_BUTTON(widget));
    int st;
    int rc = 0;

    if (kff2hle_ui == NULL) {
        return;
    }
    st = kff2hle_ui->state();
    if ((on ? 1 : 0) == ((st & KFF2HLE_UI_ACTIVE) ? 1 : 0)) {
        return;     /* nothing to do (set by update_insert_check) */
    }
    mainlock_obtain();
    rc = kff2hle_ui->insert(on ? 1 : 0);
    mainlock_release();

    if (rc < 0) {
        gtk_label_set_text(GTK_LABEL(status_label),
                           "Could not insert the module: is an SD card image set?");
    } else {
        gtk_label_set_text(GTK_LABEL(status_label), "");
    }
    g_signal_handlers_block_by_func(widget, on_insert_toggled, data);
    update_insert_check();
    g_signal_handlers_unblock_by_func(widget, on_insert_toggled, data);
}

/** \brief  Create widget to control the Kung Fu Flash 2
 *
 * \param[in]   parent  parent widget (unused)
 *
 * \return  GtkGrid
 */
GtkWidget *settings_kff2_widget_create(GtkWidget *parent)
{
    static const char * const sd_patterns[] = { "*.img", "*.ima", "*.bin", "*", NULL };
    static const char * const rom_patterns[] = { "*.bin", "*", NULL };
    GtkWidget *grid;
    GtkWidget *label;
    GtkWidget *sd;
    int row = 0;

    grid = gtk_grid_new();
    gtk_grid_set_row_spacing(GTK_GRID(grid), 8);
    gtk_grid_set_column_spacing(GTK_GRID(grid), 16);

    label = gtk_label_new(NULL);
    gtk_label_set_markup(GTK_LABEL(label), "<b>" CARTRIDGE_NAME_KFF2HLE "</b>");
    gtk_widget_set_halign(label, GTK_ALIGN_START);
    gtk_grid_attach(GTK_GRID(grid), label, 0, row++, 1, 1);

    sd = vice_gtk3_resource_browser_new("KFF2SDImage",
                                        sd_patterns,
                                        "SD card images",
                                        "Select SD card image (FAT32)",
                                        "SD card image",
                                        NULL);
    gtk_grid_attach(GTK_GRID(grid), sd, 0, row++, 1, 1);

    label = gtk_label_new("A changed image takes effect the next time the module is inserted.");
    gtk_widget_set_halign(label, GTK_ALIGN_START);
    gtk_grid_attach(GTK_GRID(grid), label, 0, row++, 1, 1);

    insert_check = gtk_check_button_new_with_label(
            "Kung Fu Flash 2 inserted (switching off removes it, like power off)");
    gtk_widget_set_halign(insert_check, GTK_ALIGN_START);
    update_insert_check();
    g_signal_connect(insert_check, "toggled", G_CALLBACK(on_insert_toggled), NULL);
    gtk_grid_attach(GTK_GRID(grid), insert_check, 0, row++, 1, 1);

    status_label = gtk_label_new("");
    gtk_widget_set_halign(status_label, GTK_ALIGN_START);
    gtk_grid_attach(GTK_GRID(grid), status_label, 0, row++, 1, 1);

    /* launcher file only without the firmware library (dummy firmware) */
    if (kff2hle_ui != NULL && !kff2hle_ui->has_launcher()) {
        GtkWidget *rom = vice_gtk3_resource_browser_new("KFF2LauncherFile",
                                                        rom_patterns,
                                                        "Launcher ROM",
                                                        "Select KFF2 launcher ROM (16 KiB)",
                                                        "Launcher ROM",
                                                        NULL);
        gtk_grid_attach(GTK_GRID(grid), rom, 0, row++, 1, 1);
        label = gtk_label_new("This VICE has no KFF2 firmware library (only a stand-in); "
                              "the launcher ROM has to be set here.");
        gtk_widget_set_halign(label, GTK_ALIGN_START);
        gtk_grid_attach(GTK_GRID(grid), label, 0, row++, 1, 1);
    }

    gtk_widget_show_all(grid);
    return grid;
}
