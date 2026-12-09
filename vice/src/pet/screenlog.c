/*
 * screenlog.c - PET screen as text, for tests without a screenshot.
 *
 * -screenlog <file|->   every third frame (about 60 ms) the screen is read; if
 *                       the first line (the status line) starts with "#"
 *                       and has changed, it is written with the cycle count: "@<cycles> <text>".
 * -screenlogfull        also write the whole screen whenever it changed.
 * -screenexit           end VICE when the status line starts with "#END"
 *                       (exit 0) or "#FAIL" (exit 1), or when a BASIC error
 *                       ("?... error") appears anywhere (exit 3); the
 *                       screen is written before.
 *
 * Status line convention for test programs: line 1 always shows the
 * current step and TI, written with POKE so nothing scrolls (40 columns,
 * also on 80 column models), e.g. "#STEP 3/7 R71.D71 TI=12345". The "#"
 * in column 1 is written last (a space first), so a line starting with
 * "#" is complete; only such lines are logged. BASIC 4 subroutine
 * (s$ = text without "#"):
 *   60000 s$=s$+" ti="+mid$(str$(ti),2):poke32768,32
 *   60010 fori=2to40:c=32:ifi-1<=len(s$)thenc=asc(mid$(s$,i-1,1))
 *   60020 ifc>=64andc<96thenc=c-64
 *   60030 ifc>=192thenc=c-128
 *   60040 poke32767+i,c:next:poke32768,35:return
 *
 * Screen codes are written as ASCII: 1-26 as a-z, 65-90 as A-Z (text
 * mode), other graphics as '.'; reverse characters as the plain ones.
 * The tests compare case-insensitively.
 */

#include "vice.h"

#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "archdep.h"
#include "cmdline.h"
#include "lib.h"
#include "maincpu.h"
#include "pets.h"
#include "mem.h"
#include "petmem.h"
#include "screenlog.h"

#define SL_ROWS     25
#define SL_MAXCOLS  80

static char *sl_name = NULL;
static int sl_full = 0;
static int sl_exit = 0;
static FILE *sl_fp = NULL;
static int sl_active = 0;
static unsigned int sl_frames = 0;
static char sl_last[SL_ROWS][SL_MAXCOLS + 1];
static int sl_have_last = 0;

static int sl_cols(void)
{
    int cols = petres.rom_video ? petres.rom_video : petres.model.video;
    return cols == 80 ? 80 : 40;
}

static char sl_char(uint8_t c)
{
    c &= 0x7f;                          /* reverse: the plain character */
    if (c == 0) {
        return '@';
    }
    if (c >= 1 && c <= 26) {
        return (char)('a' + c - 1);
    }
    if (c >= 27 && c <= 31) {
        return "[\\]^_"[c - 27];
    }
    if (c >= 32 && c <= 63) {
        return (char)c;
    }
    if (c >= 65 && c <= 90) {
        return (char)('A' + c - 65);
    }
    return '.';
}

static void sl_read(char screen[SL_ROWS][SL_MAXCOLS + 1])
{
    int cols = sl_cols();
    int r, c, end;

    /* whole lines zeroed: the screens are compared with memcmp, bytes
       behind the end of a line must not be stack garbage */
    memset(screen, 0, SL_ROWS * (SL_MAXCOLS + 1));

    for (r = 0; r < SL_ROWS; r++) {
        for (c = 0; c < cols; c++) {
            screen[r][c] = sl_char(mem_ram[0x8000 + r * cols + c]);
        }
        for (end = cols; end > 0 && screen[r][end - 1] == ' '; end--) {
        }
        screen[r][end] = 0;
    }
}

static void sl_dump(char screen[SL_ROWS][SL_MAXCOLS + 1], const char *why)
{
    int r, last = SL_ROWS;

    while (last > 1 && screen[last - 1][0] == 0) {
        last--;
    }
    fprintf(sl_fp, "@%"PRIu64" screen%s%s\n", (uint64_t)maincpu_clk, why ? " " : "", why ? why : "");
    for (r = 0; r < last; r++) {
        fprintf(sl_fp, "| %s\n", screen[r]);
    }
    fflush(sl_fp);
}

static int sl_prefix(const char *line, const char *p)
{
    while (*p) {
        if (tolower((unsigned char)*line++) != tolower((unsigned char)*p++)) {
            return 0;
        }
    }
    return 1;
}

static int sl_basic_error(char screen[SL_ROWS][SL_MAXCOLS + 1])
{
    int r;
    char low[SL_MAXCOLS + 1];

    for (r = 1; r < SL_ROWS; r++) {
        size_t i, n = strlen(screen[r]);
        if (screen[r][0] != '?') {
            continue;
        }
        for (i = 0; i <= n; i++) {
            low[i] = (char)tolower((unsigned char)screen[r][i]);
        }
        if (strstr(low, " error") != NULL) {
            return 1;
        }
    }
    return 0;
}

static void sl_quit(char screen[SL_ROWS][SL_MAXCOLS + 1], const char *why, int code)
{
    sl_dump(screen, why);
    fprintf(sl_fp, "@%"PRIu64" exit %d\n", (uint64_t)maincpu_clk, code);
    fflush(sl_fp);
    archdep_vice_exit(code);
}

static void sl_check(void)
{
    static char prev[SL_ROWS][SL_MAXCOLS + 1];
    static int same_line = 0, same_screen = 0;
    static char logged[SL_MAXCOLS + 1];
    static int have_logged = 0;
    char screen[SL_ROWS][SL_MAXCOLS + 1];

    /* the status line counts once it starts with "#" (written last) and
       stayed the same for 50 ms */
    sl_read(screen);
    same_line = strcmp(screen[0], prev[0]) == 0 ? same_line + 1 : 0;
    same_screen = memcmp(screen, prev, sizeof prev) == 0 ? same_screen + 1 : 0;
    memcpy(prev, screen, sizeof prev);

    if (same_line == 1 && screen[0][0] == '#' &&
        (!have_logged || strcmp(screen[0], logged) != 0)) {
        fprintf(sl_fp, "@%"PRIu64" %s\n", (uint64_t)maincpu_clk, screen[0]);
        fflush(sl_fp);
        strcpy(logged, screen[0]);
        have_logged = 1;
        if (sl_exit && sl_prefix(screen[0], "#end")) {
            sl_quit(screen, "(#END)", 0);
        } else if (sl_exit && sl_prefix(screen[0], "#fail")) {
            sl_quit(screen, "(#FAIL)", 1);
        }
    }

    if (same_screen == 2 && (!sl_have_last || memcmp(screen, sl_last, sizeof sl_last) != 0)) {
        if (sl_full) {
            sl_dump(screen, NULL);
        }
        memcpy(sl_last, screen, sizeof sl_last);
        sl_have_last = 1;
        if (sl_exit && sl_basic_error(screen)) {
            sl_quit(screen, "(BASIC error)", 3);
        }
    }
}

void screenlog_init(void)
{
    if (sl_name == NULL || sl_name[0] == 0) {
        return;
    }
    if (strcmp(sl_name, "-") == 0) {
        sl_fp = stdout;
    } else {
        sl_fp = fopen(sl_name, "w");
        if (sl_fp == NULL) {
            fprintf(stderr, "screenlog: cannot write %s\n", sl_name);
            return;
        }
    }
    sl_active = 1;
}

/* called once per frame (vsync): the screen is checked every third frame,
   about 60 ms; the first 50 frames (power-on garbage, reset) are left out.
   Frames go on when a reset sets the cycle counter back, an alarm would not */
void screenlog_frame(void)
{
    if (!sl_active) {
        return;
    }
    if (++sl_frames < 50 || sl_frames % 3) {
        return;
    }
    sl_check();
}

void screenlog_shutdown(void)
{
    if (sl_fp != NULL && sl_fp != stdout) {
        fclose(sl_fp);
    }
    sl_fp = NULL;
    lib_free(sl_name);
    sl_name = NULL;
}

static int set_name(const char *param, void *extra)
{
    lib_free(sl_name);
    sl_name = lib_strdup(param);
    return 0;
}

static int set_flag(const char *param, void *extra)
{
    *(int *)extra = 1;
    return 0;
}

static const cmdline_option_t cmdline_options[] =
{
    { "-screenlog", CALL_FUNCTION, CMDLINE_ATTRIB_NEED_ARGS,
      set_name, NULL, NULL, NULL,
      "<file>", "Write the status line (screen line 1) to <file> (- = stdout) when it changes" },
    { "-screenlogfull", CALL_FUNCTION, CMDLINE_ATTRIB_NONE,
      set_flag, &sl_full, NULL, NULL,
      NULL, "With -screenlog: also write the whole screen when it changes" },
    { "-screenexit", CALL_FUNCTION, CMDLINE_ATTRIB_NONE,
      set_flag, &sl_exit, NULL, NULL,
      NULL, "With -screenlog: exit on #END (0), #FAIL (1) in line 1 or a BASIC error (3)" },
    CMDLINE_LIST_END
};

int screenlog_cmdline_options_init(void)
{
    return cmdline_register_options(cmdline_options);
}
