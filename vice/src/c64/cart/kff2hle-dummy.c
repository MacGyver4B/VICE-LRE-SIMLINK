/*
 * kff2hle-dummy.c - Stand-in for the KFF2 firmware library.
 *
 * Used until the HLE build of MacGyver4B/KungFuFlash2 exists.  It does
 * what the real firmware does after power-on (Ultimax, ID $2A), shows one
 * message in the launcher and then only logs the events it gets.
 *
 * This file is part of VICE, the Versatile Commodore Emulator.
 * See README for copyright notice.
 */

#include "vice.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "kff2hle-api.h"

#define CMD_NONE     0x00
#define CMD_MESSAGE  0x01
#define KFF_ID_VALUE 0x2a

static uint8_t ram[KFF2HLE_RAM_SIZE];
static uint8_t buf[KFF2HLE_BUF_SIZE];

unsigned int kff2hle_api_version(void)
{
    return KFF2HLE_API_VERSION;
}

uint8_t *kff2hle_ram(void)
{
    return ram;
}

uint8_t *kff2hle_buf(void)
{
    return buf;
}

const uint8_t *kff2hle_launcher(void)
{
    return NULL;    /* the real launcher comes with the firmware library */
}

static void set_command(uint8_t cmd)
{
    ram[4] = ram[5] = ram[6] = ram[7] = 0;
    ram[1] = cmd;
}

/* ASCII to PETSCII for the launcher's lower case character set */
static uint8_t petscii(char c)
{
    if (c >= 'a' && c <= 'z') {
        return (uint8_t)(c - 'a' + 'A');
    }
    if (c >= 'A' && c <= 'Z') {
        return (uint8_t)(c - 'A' + 0xc1);
    }
    return (uint8_t)c;
}

void kff2hle_main(const kff2hle_host_t *host)
{
    static const char text[] = "KFF2-HLE: Attrappe, keine Firmware";
    char line[80];
    size_t i, len = strlen(text) + 1;
    unsigned int ev;
    unsigned int counter = 0;     /* state that must survive unplugging */

    /* kff_init() */
    host->crt_control(KFF2HLE_CRT_ULTIMAX | KFF2HLE_LED_ON);
    ram[9] = KFF_ID_VALUE;
    set_command(CMD_NONE);
    host->log("dummy firmware started");

    /* wait until the launcher runs, then send one message */
    ev = host->wait(KFF2HLE_EV_TIMER, host->clk() + host->cycles_per_second / 2);
    if (ev & KFF2HLE_EV_QUIT) {
        return;
    }
    buf[0] = (uint8_t)len;
    buf[1] = (uint8_t)(len >> 8);
    for (i = 0; i + 1 < len; i++) {
        buf[2 + i] = petscii(text[i]);
    }
    buf[2 + i] = 0;
    set_command(CMD_MESSAGE);

    /* test path for the VICE diagnosis: wait with an expired deadline
       (like a one-shot timer polled after expiry) */
    if (getenv("KFF2HLE_DUMMY_EXPIRED") != NULL) {
        uint64_t past = host->clk();
        for (i = 0; i < 20000; i++) {
            if (host->wait(KFF2HLE_EV_TIMER, past) & KFF2HLE_EV_QUIT) {
                return;
            }
        }
        host->log("dummy firmware: 20000 waits with expired deadline done");
    }

    for (;;) {
        ev = host->wait(KFF2HLE_EV_COMMAND | KFF2HLE_EV_BUTTON | KFF2HLE_EV_C64RESET
                        | KFF2HLE_EV_PLUG, 0);
        if (ev & KFF2HLE_EV_QUIT) {
            host->log("dummy firmware: quit");
            return;
        }
        snprintf(line, sizeof line, "events $%02x at clk %llu: $DE01=$%02x buttons=$%x plugged=%d",
                 ev, (unsigned long long)host->clk(), ram[1], host->buttons(), host->plugged());
        host->log(line);
        if ((ev & KFF2HLE_EV_COMMAND) && ram[1] == 0x80) {
            /* reply to the message: LED off, memory configuration kept */
            host->crt_control(KFF2HLE_CRT_KEEP);
        }
        if (ev & KFF2HLE_EV_C64RESET) {
            host->crt_control(KFF2HLE_CRT_ULTIMAX | KFF2HLE_LED_ON);
            set_command(CMD_NONE);
        }
        /* test path: special button starts the CRT named in KFF2HLE_DUMMY_CRT
           (stands for "CRT selected in the launcher") */
        if ((ev & KFF2HLE_EV_BUTTON) && (host->buttons() & KFF2HLE_BTN_SPECIAL)) {
            const char *name = getenv("KFF2HLE_DUMMY_CRT");
            FILE *f = name != NULL ? fopen(name, "rb") : NULL;
            if (f != NULL) {
                size_t n = fread(buf, 1, sizeof buf, f);
                fclose(f);
                snprintf(line, sizeof line, "start CRT %s (%u bytes): %d", name,
                         (unsigned int)n, host->cartridge_attach(buf, (uint32_t)n));
                host->log(line);
                counter++;
            }
        }
        /* menu button: like restart_to_menu(), back into the launcher */
        if ((ev & KFF2HLE_EV_BUTTON) && (host->buttons() & KFF2HLE_BTN_MENU)) {
            snprintf(line, sizeof line, "menu: plugged=%d, CRT starts so far %u (state kept)",
                     host->plugged(), counter);
            host->log(line);
            host->crt_control(KFF2HLE_CRT_ULTIMAX | KFF2HLE_LED_ON);
            set_command(CMD_NONE);
            host->c64_reset();
        }
        if ((ev & KFF2HLE_EV_BUTTON) && (host->buttons() & KFF2HLE_BTN_RESET)) {
            /* like the loader: reset, then wait 300 ms (time runs on) */
            uint64_t t0 = host->clk();
            host->c64_reset();
            ev = host->wait(KFF2HLE_EV_TIMER, t0 + host->cycles_per_second * 3 / 10);
            snprintf(line, sizeof line, "300 ms after reset: events $%02x, clk %llu (+%llu)",
                     ev, (unsigned long long)host->clk(),
                     (unsigned long long)(host->clk() - t0));
            host->log(line);
            if (ev & KFF2HLE_EV_QUIT) {
                return;
            }
        }
    }
}
