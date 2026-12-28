/*
 * kff2hle-ui.h - Kung Fu Flash 2 (HLE): interface for the user interface.
 *
 * The module exists only in the C64/C128 emulators, the status bar code is
 * shared by all of them.  The module sets kff2hle_ui when its resources are
 * registered; the UI checks for NULL.
 *
 * This file is part of VICE, the Versatile Commodore Emulator.
 * See README for copyright notice.
 */

#ifndef VICE_KFF2HLE_UI_H
#define VICE_KFF2HLE_UI_H

#define KFF2HLE_UI_ACTIVE   0x01    /* firmware running (module was attached) */
#define KFF2HLE_UI_PLUGGED  0x02    /* module is in the expansion port */
#define KFF2HLE_UI_LED      0x04    /* status LED on */

typedef struct kff2hle_ui_s {
    /* button: 1 menu, 2 special, 4 reset; call with the mainlock held */
    void (*button)(unsigned int button, int pressed);
    /* KFF2HLE_UI_* (may be read without the mainlock) */
    int (*state)(void);
    /* 1: insert with the image of resource KFF2SDImage, 0: remove (firmware
       stops, also a CRT started from the launcher goes); mainlock held */
    int (*insert)(int on);
    /* 1 if the firmware library brings its launcher (no KFF2LauncherFile) */
    int (*has_launcher)(void);
    /* USB drives usable as SD card (Windows, USB/SD bus, up to 32 GB, not
       the system drive): \\.\PhysicalDriveN and a label; returns count */
    int (*usb_list)(char paths[][32], char labels[][96], int max);
    /* reason why the last insert failed ("" if none) */
    const char *(*last_error)(void);
} kff2hle_ui_t;

extern const kff2hle_ui_t *kff2hle_ui;

#endif
