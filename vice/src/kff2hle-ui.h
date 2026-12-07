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
} kff2hle_ui_t;

extern const kff2hle_ui_t *kff2hle_ui;

#endif
