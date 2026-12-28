/*
 * kff2hle-api.h - Interface between VICE and the Kung Fu Flash 2 firmware
 *                 running as a high-level emulation (HLE).
 *
 * This file is shared by both sides:
 *   - VICE (c64/cart/kff2hle.c) implements the host functions
 *   - the KFF2 firmware library (MacGyver4B/KungFuFlash2, hle/) implements
 *     the kff2hle_* functions at the end of this file.
 *
 * Execution model
 * ---------------
 * kff2hle_main() is the firmware main loop.  VICE runs it in a thread of
 * its own, but never in parallel with the emulation: control is handed
 * back and forth.  The firmware runs only
 *   - when the C64 writes the command register $DE01,
 *   - when a deadline it asked for is reached (emulated time),
 *   - when a button changes, the C64 is reset or the module is plugged.
 * Inside one such run no emulated time passes.  The firmware gives control
 * back by calling host->wait().  Everything else (reads and writes of
 * $DE00-$DEFF by the C64) is handled by VICE directly on the shared KFF
 * RAM and data buffer, exactly like the bus handler in cartridges/kff.c.
 *
 * Rules for the firmware side (reproducibility):
 *   - never block or sleep except in host->wait()
 *   - no real time, no wall clock: use host->clk() (emulated cycles)
 *   - all host functions may only be called from the firmware thread
 *     while it has control (i.e. not after kff2hle_main() returned)
 *
 * Memory owned by the firmware library and shared with VICE:
 *   kff2hle_ram()  256 bytes, the KFF RAM at $DE00-$DEFF
 *                  ($DE01 command, $DE04/05 read pointer, $DE06/07 write
 *                  pointer (little endian), $DE09 ID)
 *   kff2hle_buf()  64 KiB data buffer (dat_buf), addressed by the pointers
 *
 * Version 1, 2026-12-07.
 * Version 2, 2026-12-08: KFF2HLE_CRT_KEEP (LED only).
 * Version 3, 2026-12-17: usb_read/usb_write (USB serial of the KFF2, e.g. TCP).  Change KFF2HLE_API_VERSION on every incompatible
 * change.
 */

#ifndef KFF2HLE_API_H
#define KFF2HLE_API_H

#include <stdint.h>

#define KFF2HLE_API_VERSION     3

#define KFF2HLE_RAM_SIZE        0x100
#define KFF2HLE_BUF_SIZE        0x10000
#define KFF2HLE_LAUNCHER_SIZE   0x4000
#define KFF2HLE_SD_SECTOR_SIZE  512

/* events, used as mask for wait() and as its result */
#define KFF2HLE_EV_COMMAND   0x01   /* C64 wrote $DE01 (the reply) */
#define KFF2HLE_EV_TIMER     0x02   /* deadline given to wait() reached */
#define KFF2HLE_EV_BUTTON    0x04   /* button state changed, see buttons() */
#define KFF2HLE_EV_C64RESET  0x08   /* the C64 was reset (by VICE or the user) */
#define KFF2HLE_EV_PLUG      0x10   /* module plugged in or unplugged, see plugged() */
#define KFF2HLE_EV_QUIT      0x80   /* VICE exits: return from kff2hle_main() */
                                    /* (always delivered, whatever the mask) */

/* buttons, result of buttons(): set while pressed */
#define KFF2HLE_BTN_MENU     0x01
#define KFF2HLE_BTN_SPECIAL  0x02
#define KFF2HLE_BTN_RESET    0x04

/* crt_control(): memory configuration, like C64_CRT_CONTROL */
#define KFF2HLE_CRT_NONE     0x00   /* no ROM (KFF registers stay active) */
#define KFF2HLE_CRT_8K       0x01
#define KFF2HLE_CRT_16K      0x02
#define KFF2HLE_CRT_ULTIMAX  0x03
#define KFF2HLE_CRT_MASK     0x03
#define KFF2HLE_LED_ON       0x100  /* status LED */
#define KFF2HLE_CRT_KEEP     0x200  /* keep the memory configuration, set only
                                       the LED (the launcher switches $DE02
                                       itself) */

typedef struct kff2hle_host_s {
    unsigned int api_version;           /* KFF2HLE_API_VERSION of VICE */

    /* --- time and control flow --- */
    uint64_t (*clk)(void);              /* emulated C64 cycles since power-on */
    uint32_t cycles_per_second;         /* C64 clock (PAL 985248, NTSC 1022727) */

    /* Give control back to VICE.  Returns when one of 'events' occurred or,
       if until_clk != 0, when clk() >= until_clk (KFF2HLE_EV_TIMER).
       Returns all events that occurred since the last call (also those not
       in the mask).  KFF2HLE_EV_QUIT is always returned. */
    unsigned int (*wait)(unsigned int events, uint64_t until_clk);

    unsigned int (*buttons)(void);      /* KFF2HLE_BTN_* currently pressed */
    int (*plugged)(void);               /* 1 = module is in the expansion port */

    /* --- C64 side --- */
    void (*crt_control)(unsigned int mode);   /* KFF2HLE_CRT_* | KFF2HLE_LED_ON,
                                                 or KFF2HLE_CRT_KEEP | LED */
    void (*c64_reset)(void);                   /* pull the reset line */

    /* Start a cartridge image (CRT file contents) on the C64.  VICE
       emulates the cartridge itself; the KFF2 module is unplugged from the
       port meanwhile (KFF2HLE_EV_PLUG), the firmware keeps running.  The
       menu button plugs it in again.  Takes effect after the next wait().
       Returns 0 if accepted. */
    int (*cartridge_attach)(const uint8_t *crt, uint32_t len);

    /* --- REU (the REU of VICE, controlled by the KFF2) --- */
    int (*reu_enable)(int on);          /* on: 1 MiB REU at $DF00; 0 = off */
    uint8_t *(*reu_mem)(uint32_t *size);/* REU memory or NULL if off */
    int (*reu_dirty)(int clear);        /* 1 if written since last clear */

    /* --- SD card (image file, 512 byte sectors) --- */
    uint32_t (*sd_sectors)(void);       /* 0 = no card */
    int (*sd_read)(uint8_t *buf, uint32_t sector, uint32_t count);        /* 0 = ok */
    int (*sd_write)(const uint8_t *buf, uint32_t sector, uint32_t count); /* 0 = ok */

    void (*log)(const char *text);      /* debug output into the VICE log */

    /* --- USB serial (CDC) of the KFF2, e.g. a TCP connection in VICE.
       NULL if not available.  This is real time from outside: only for
       transfers from/to the PC, not for reproducible tests of the C64 side. --- */
    int (*usb_read)(uint8_t *buf, int max);        /* bytes there now (0 = none), never blocks */
    int (*usb_write)(const uint8_t *buf, int len); /* 0 = ok (blocks until sent) */
} kff2hle_host_t;

/* --- provided by the firmware library --- */
unsigned int kff2hle_api_version(void);   /* must return KFF2HLE_API_VERSION */
uint8_t *kff2hle_ram(void);
uint8_t *kff2hle_buf(void);
const uint8_t *kff2hle_launcher(void);    /* 16 KiB, or NULL (VICE needs a file then) */
void kff2hle_main(const kff2hle_host_t *host);

#endif
