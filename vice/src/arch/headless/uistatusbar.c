/** \file   uistatusbar.c
 *  \brief  Headless UI statusbar stuff
 *
 *  The status bar widget is part of every machine window. This widget
 *  reacts to UI notifications from the emulation core and otherwise
 *  does not interact with the rest of the main menu.
 *
 *  Functions described as "Statusbar API functions" are called by the
 *  rest of the UI or the emulation system itself to report that the
 *  status displays must be updated to reflect possibly new
 *  information. It is not necessary for the data to be truly new; the
 *  statusbar implementation will treat repeated reports of the same
 *  state as no-ops when necessary for performance.
 *
 *  \author Marco van den Heuvel <blackystardust68@yahoo.com>
 *  \author Michael C. Martin <mcmartin@gmail.com>
 *  \author Bas Wassink <b.wassink@ziggo.nl>
 */

/*
 * Resources controlled by this widget. We probably need to expand this list.
 * (Do not add resources controlled by widgets #include'd by this widget, only
 *  add resources actually controlled from this widget)
 *
 * $VICERES SoundVolume all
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

#include <stdio.h>
#include <stdbool.h>
#include <string.h>

#include "cmdline.h"
#include "drive.h"
#include "machine.h"
#include "log.h"
#include "maincpu.h"
#include "uiapi.h"
#include "uistatusbar.h"


/* -drivestatuslog <file>: one line per change of the drive state.

   From the status bar (once per frame, clock of the frame):
     @<clk> <unit>:<drive> track <half track> <track> side <side> ...
     @<clk> <unit>:<drive> led <pwm1> <pwm2> ...
     @<clk> <unit> jam <reason> ...    (drive CPU, as in the GTK status bar)
     @<clk> main jam <reason> ...      (main CPU)
     @<clk> <unit>|main jam cleared    (after reset)
   From the drive's register writes (exact clock, only real changes):
     @<clk> <unit>:<drive> cpu 1|2 ...       1571: VIA1 PA5, 1 or 2 MHz
     @<clk> <unit>:<drive> zone 0-3 ...      VIA2 PB5/PB6 speed zone
     @<clk> <unit>:<drive> fs in|out ...     fast serial direction (1571 VIA1
                                             PA1, 1581 CIA PA5)
     @<clk> <unit>:<drive> fs timer <n> ...  CIA timer A started/force-loaded
                                             with a new value (1571, 1581)
     @<clk> <unit>:<drive> rev <track> side <s> ref=<n> rpm=<r> ...
                                             P64: the head passed the index;
                                             ref = 16 MHz reference cycles of
                                             the revolution that ended there
     @<clk> <unit>:<drive> write on <track> side <s> pos=<p> rpm=<r> ...
     @<clk> <unit>:<drive> write off pos=<p> len=<l> ref=<n> pulses=<f> ...
                                             write gate (VIA2 CB2); P64: head
                                             position (1/3200000 revolution),
                                             len positions, ref cycles and
                                             flux reversals written; other
                                             images: bit=<GCR head offset>
   Every line ends with
     dclk=<drive clock> t=<us>
   <clk> is the main CPU clock (in xdrive: the clock of the disconnected C64,
   PAL 985248 Hz).  t is the time in microseconds with ps resolution: the
   time of an external time base if one is registered (drive_statlog_time_fn,
   e.g. of a bus shared with other emulators), otherwise the
   main CPU clock divided by the machine's clock rate.

   Resets (the clocks restart there):
     @<clk> reset main ...          computer only (drives keep running, e.g.
                                    C64 without "reset goes to IEC")
     @<clk> reset main+8+9 ...      computer and the listed drives
     @<clk> reset 8 ...             drive only
   <clk> is the clock just before the reset, clk_before=<n> repeats it for
   the main CPU.  Without the option nothing is written and the
drive hooks cost one pointer check. */
static FILE *ds_log = NULL;
static CLOCK ds_reset_base_last = 0;

#define DS_KINDS 4
static int ds_last[NUM_DISK_UNITS][2][DS_KINDS];
static void ds_drive_event(unsigned int unit, unsigned int drive,
                           const char *what, int value,
                           CLOCK main_clk, CLOCK drive_clk);
static void ds_drive_reset(unsigned int unit, CLOCK main_clk, CLOCK drive_clk);
static void ds_machine_reset(int end);
static void ds_drive_text(unsigned int unit, unsigned int drive,
                          const char *text, CLOCK main_clk, CLOCK drive_clk);

static int ds_log_set(const char *param, void *extra)
{
    if (ds_log != NULL && ds_log != stdout) {
        fclose(ds_log);
    }
    ds_log = NULL;
    drive_statlog_fn = NULL;
    drive_statlog_text_fn = NULL;
    machine_reset_log_fn = NULL;
    if (param == NULL || *param == 0) {
        return 0;
    }
    {
        int u, d, k;
        for (u = 0; u < NUM_DISK_UNITS; u++) {
            for (d = 0; d < 2; d++) {
                for (k = 0; k < DS_KINDS; k++) {
                    ds_last[u][d][k] = -1;
                }
            }
        }
    }
    drive_statlog_fn = ds_drive_event;
    drive_statlog_text_fn = ds_drive_text;
    machine_reset_log_fn = ds_machine_reset;
    ds_reset_base_last = maincpu_clk_reset_base;
    if (strcmp(param, "-") == 0) {
        ds_log = stdout;
    } else {
        ds_log = fopen(param, "w");
        if (ds_log == NULL) {
            log_error(LOG_DEFAULT, "-drivestatuslog: cannot open '%s'.", param);
            return -1;
        }
    }
    setvbuf(ds_log, NULL, _IOLBF, 0);
    return 0;
}

static const cmdline_option_t ds_cmdline_options[] =
{
    { "-drivestatuslog", CALL_FUNCTION, CMDLINE_ATTRIB_NEED_ARGS,
      ds_log_set, NULL, NULL, NULL,
      "<file>", "Write drive track/side and LED changes with the main CPU clock to <file> (- = stdout)" },
    CMDLINE_LIST_END
};

/* end a line: drive clock (if any), time in us with ps resolution */
static void ds_eol(CLOCK main_clk, int unit)
{
    uint64_t ps;

    if (unit >= 0 && unit < NUM_DISK_UNITS && diskunit_context[unit] != NULL) {
        fprintf(ds_log, " dclk=%llu",
                (unsigned long long)*diskunit_context[unit]->clk_ptr);
    }
    if (drive_statlog_time_fn == NULL || !drive_statlog_time_fn((uint64_t)main_clk, &ps)) {
        long hz = machine_get_cycles_per_second();
        ps = hz > 0 ? (uint64_t)((long double)main_clk * 1e12L / (long double)hz) : 0;
    }
    fprintf(ds_log, " t=%llu.%06llu\n",
            (unsigned long long)(ps / 1000000u), (unsigned long long)(ps % 1000000u));
}

/* drive state change from a register write (see drive_statlog()) */

static void ds_drive_event(unsigned int unit, unsigned int drive,
                           const char *what, int value,
                           CLOCK main_clk, CLOCK drive_clk)
{
    int k;

    if (ds_log == NULL || unit >= NUM_DISK_UNITS || drive > 1) {
        return;
    }
    if (strcmp(what, "cpu") == 0) {
        k = 0;
    } else if (strcmp(what, "zone") == 0) {
        k = 1;
    } else if (strcmp(what, "fs") == 0) {
        k = 2;
    } else {
        k = 3;  /* fstimer */
    }
    if (k == 3 && strcmp(what, "reset") == 0) {
        ds_drive_reset(unit, main_clk, drive_clk);
        return;
    }
    if (ds_last[unit][drive][k] == value) {
        return;     /* only real changes */
    }
    ds_last[unit][drive][k] = value;
    fprintf(ds_log, "@%llu %u:%u ", (unsigned long long)main_clk, unit + 8, drive);
    switch (k) {
        case 0: fprintf(ds_log, "cpu %d", value); break;
        case 1: fprintf(ds_log, "zone %d", value); break;
        case 2: fprintf(ds_log, "fs %s", value ? "out" : "in"); break;
        default: fprintf(ds_log, "fs timer %d", value); break;
    }
    fprintf(ds_log, " dclk=%llu", (unsigned long long)drive_clk);
    ds_eol(main_clk, -1);   /* time of the event itself, not of the frame */
}

/* free text line of the drive (rotation: write gate, revolutions) */
static void ds_drive_text(unsigned int unit, unsigned int drive,
                          const char *text, CLOCK main_clk, CLOCK drive_clk)
{
    if (ds_log == NULL || unit >= NUM_DISK_UNITS || drive > 1) {
        return;
    }
    fprintf(ds_log, "@%llu %u:%u %s dclk=%llu", (unsigned long long)main_clk,
            unit + 8, drive, text, (unsigned long long)drive_clk);
    ds_eol(main_clk, -1);
}

/* resets: drive resets during a reset of the machine are collected and
   written as one line */
static int ds_in_main_reset = 0;
static char ds_reset_units[64];

static void ds_machine_reset(int end)
{
    CLOCK before;

    if (ds_log == NULL) {
        return;
    }
    if (!end) {
        ds_in_main_reset = 1;
        ds_reset_units[0] = 0;
        return;
    }
    ds_in_main_reset = 0;
    /* maincpu_clk has already restarted: the clock before the reset is the
       growth of maincpu_clk_reset_base since the last reset */
    before = maincpu_clk_reset_base - ds_reset_base_last;
    ds_reset_base_last = maincpu_clk_reset_base;
    fprintf(ds_log, "@%llu reset main%s clk_before=%llu",
            (unsigned long long)before, ds_reset_units,
            (unsigned long long)before);
    ds_eol(before, -1);
}

static void ds_drive_reset(unsigned int unit, CLOCK main_clk, CLOCK drive_clk)
{
    size_t n = strlen(ds_reset_units);
    int d;

    if (diskunit_context[unit] == NULL || !diskunit_context[unit]->enable) {
        return;     /* drive switched off */
    }
    for (d = 0; d < 2; d++) {
        int k;
        for (k = 0; k < DS_KINDS; k++) {
            ds_last[unit][d][k] = -1;   /* state starts over */
        }
    }
    if (ds_in_main_reset) {
        snprintf(ds_reset_units + n, sizeof ds_reset_units - n, "+%u", unit + 8);
        return;
    }
    fprintf(ds_log, "@%llu reset %u dclk=%llu",
            (unsigned long long)main_clk, unit + 8, (unsigned long long)drive_clk);
    ds_eol(main_clk, -1);
}

static bool ds_main_jammed = false;
static bool ds_drive_jammed[NUM_DISK_UNITS];

static void ds_jam_line(const char *who, int unit, const char *reason)
{
    size_t n;

    while (*reason == ' ') {
        reason++;
    }
    n = strlen(reason);
    while (n > 0 && reason[n - 1] == ' ') {
        n--;
    }
    fprintf(ds_log, "@%llu %s jam %.*s",
            (unsigned long long)maincpu_clk, who, (int)n, reason);
    ds_eol(maincpu_clk, unit);
}

/* Called once per frame and from the JAM dialog: write JAM state changes
   of the main CPU and the drive CPUs. */
void uistatusbar_check_jam(void)
{
    int i;
    char who[8];

    if (ds_log == NULL) {
        return;
    }
    if (machine_is_jammed() != ds_main_jammed) {
        ds_main_jammed = !ds_main_jammed;
        ds_jam_line("main", -1, ds_main_jammed && machine_jam_reason() != NULL
                    ? machine_jam_reason() : "cleared");
    }
    for (i = 0; i < NUM_DISK_UNITS; i++) {
        if (drive_is_jammed(i) != ds_drive_jammed[i]) {
            ds_drive_jammed[i] = !ds_drive_jammed[i];
            snprintf(who, sizeof who, "%d", i + 8);
            ds_jam_line(who, i, ds_drive_jammed[i] && drive_jam_reason(i) != NULL
                        ? drive_jam_reason(i) : "cleared");
        }
    }
}

int uistatusbar_cmdline_options_init(void)
{
    return cmdline_register_options(ds_cmdline_options);
}

void uistatusbar_shutdown(void)
{
    ds_log_set(NULL, NULL);
}


/** \brief Statusbar API function to register an elapsed time.
 *
 *  \param current The current time value in seconds
 *  \param total   The maximum time value in seconds
 *
 */
void ui_display_event_time(unsigned int current, unsigned int total)
{
    /* printf("%s\n", __func__); */
}


/** \brief Statusbar API function to display playback status.
 *
 *  \param playback_status  Unknown.
 *  \param version          seems to be the VICE version major.minor during
 *                          playback and `NULL` when playback is done.
 *
 *  \todo This function is not implemented and its API is not
 *        understood.
 *
 * \note    Since the statusbar message display widget has been removed, we
 *          have some space to implement a widget to display information
 *          regarding playback/recording.
 */
void ui_display_playback(int playback_status, char *version)
{
    /* printf("%s\n", __func__); */
}

/** \brief  Statusbar API function to display recording status.
 *
 *  \param  recording_status    seems to be bool indicating recording active
 *
 *  \todo   This function is not implemented and its API is not
 *          understood.
 *
 * \note    Since the statusbar message display widget has been removed, we
 *          have some space to implement a widget to display information
 *          regarding playback/recording.
 */
void ui_display_recording(int recording_status)
{
    /* printf("%s\n", __func__); */
}


/** \brief  Statusbar API function to display a message in the status bar.
 *
 *  \param  text    The text to display.
 *  \param  fadeout Erase the text after five seconds unless it has already
 *                  been replaced.
 */
void ui_display_statustext(const char *text, bool fadeout)
{
    /* printf("%s\n", __func__); */
}

/** \brief  Statusbar API function to display current volume
 *
 * This function is a NOP since the volume can be checked and altered via the
 * Mixer Controls via the statusbar.
 *
 * \param[in]   vol     new volume level
 */
void ui_display_volume(int vol)
{
    /* printf("%s\n", __func__); */
}


/** \brief  Statusbar API function to display current joyport inputs.
 *  \param  joyport An array of bytes of size at least
 *                  JOYPORT_MAX_PORTS+1, with data regarding each
 *                  active joyport.
 *  \warning The joyport array is, for all practical purposes,
 *           _1-indexed_. joyport[0] is unused.
 *  \sa ui_sb_state_s::current_joyports Describes the format of the
 *      data encoded in the joyport array. Note that current_joyports
 *      is 0-indexed as is typical for C arrays.
 */
void ui_display_joyport(uint16_t *joyport)
{
    /* printf("%s\n", __func__); */
}


/** \brief  Statusbar API function to report changes in tape control status.
 *
 *  \param control The new tape control. See the DATASETTE_CONTROL_*
 *                 constants in datasette.h for legal values of this
 *                 parameter.
 */
void ui_display_tape_control_status(int port, int control)
{
    /* printf("%s\n", __func__); */
}

/** \brief  Statusbar API function to report changes in tape position.
 *
 *  \param  counter The new value of the position counter.
 *
 *  \note   Only the last three digits of the counter will be displayed.
 */
void ui_display_tape_counter(int port, int counter)
{
    /* printf("%s\n", __func__); */
}


/** \brief  Statusbar API function to report changes in the tape motor.
 *
 *  \param  motor   Nonzero if the tape motor is now on.
 */
void ui_display_tape_motor_status(int port, int motor)
{
    /* printf("%s\n", __func__); */
}


/** \brief  Statusbar API function to report changes in tape status.
 *  \param  tape_status The new tape status.
 *  \note   This function does nothing and its API is not
 *          understood. Furthermore, no other extant UIs appear to react
 *          to this call.
 */
void ui_set_tape_status(int port, int tape_status)
{
    /* printf("%s\n", __func__); */
}


/** \brief  Statusbar API function to report mounting or unmounting of a tape
 *          image.
 *
 *  \param  image   The filename of the tape image (if mounted), or the
 *                  empty string or NULL (if unmounting).
 */
void ui_display_tape_current_image(int port, const char *image)
{
    /* printf("%s\n", __func__); */
}


/** \brief  Statusbar API function to report changes in drive LED intensity.
 *
 *  \param  drive_number    The unit to update (0-3 for drives 8-11)
 *  \param  pwm1            The intensity of the first LED (0=off,
 *                          1000=maximum intensity)
 *  \param  led_pwm2        The intensity of the second LED (0=off,
 *                          1000=maximum intensity)
 *  \todo   The statusbar API does not yet support dual-unit disk
 *          drives.
 */
void ui_display_drive_led(unsigned int drive_number,
                          unsigned int drive_base,
                          unsigned int pwm1,
                          unsigned int led_pwm2)
{
    if (ds_log == NULL) {
        return;
    }
    fprintf(ds_log, "@%llu %u:%u led %u %u",
            (unsigned long long)maincpu_clk, drive_number + 8, drive_base,
            pwm1, led_pwm2);
    ds_eol(maincpu_clk, (int)drive_number);
}


/** \brief  Statusbar API function to report changes in drive head location.
 *
 *  \param  drive_number        The unit to update (0-3 for drives 8-11)
 *  \param  drive_base          Currently unused.
 *  \param  half_track_number   Twice the value of the head
 *                              location. 18.0 is 36, while 18.5 would be 37.
 *
 *  \todo   The statusbar API does not yet support dual-unit disk
 *          drives. The drive_base argument will likely come into play
 *          once it does.
 */
void ui_display_drive_track(unsigned int drive_number,
                            unsigned int drive_base,
                            unsigned int half_track_number,
                            unsigned int drive_side)
{
    if (ds_log == NULL) {
        return;
    }
    fprintf(ds_log, "@%llu %u:%u track %u %u.%u side %u",
            (unsigned long long)maincpu_clk, drive_number + 8, drive_base,
            half_track_number, half_track_number / 2,
            (half_track_number & 1) ? 5u : 0u, drive_side);
    ds_eol(maincpu_clk, (int)drive_number);
}


/** \brief Update information about each drive.
 *
 *  \param state           A bitmask int, where bits 0-3 indicate
 *                         whether or not drives 8-11 respectively are
 *                         being emulated carefully enough to provide
 *                         LED information.
 *  \param drive_led_color An array of size at least NUM_DISK_UNITS that
 *                         provides information about the LEDs on this
 *                         drive. An element of this array will only
 *                         be checked if the corresponding bit in
 *                         state is 1.
 *  \note Before calling this function, the drive configuration
 *        resources (Drive8Type, Drive9Type, etc) should all be set to
 *        the values you wish to display.
 *  \warning If a drive's LEDs are active when its LED values change,
 *           the UI will not reflect the LED type change until the
 *           next time the led's values are updated. This should not
 *           happen under normal circumstances.
 *  \sa compute_drives_enabled_mask() for how this function determines
 *      which drives are truly active
 *  \sa ui_sb_state_s::drive_led_types for the data in each element of
 *      drive_led_color
 */
void ui_enable_drive_status(ui_drive_enable_t state, int *drive_led_color)
{
    /* printf("%s\n", __func__); */
}


/** \brief  Statusbar API function to report mounting or unmounting of
 *          a disk image.
 *
 *  \param  unit_number     0-3 to represent disk units at device 8-11.
 *  \param  drive_number    0-1 to represent the drives in a unit
 *  \param  image           The filename of the disk image (if mounted),
 *                          or the empty string or NULL (if unmounting).
 *  \todo This API is insufficient to describe drives with two disk units.
 */
void ui_display_drive_current_image(unsigned int unit_number, unsigned int drive_number, const char *image)
{
    /* printf("%s\n", __func__); */
}


/** \brief  Show reset on statusbar
 *
 * A device was reset, so we show it on the statusbar
 *
 * \param[in]   device  device number
 * \param[in]   mode    reset mode (only for the machine itself)
 */
void ui_display_reset(int device, int mode)
{
    /* NOP */
}
