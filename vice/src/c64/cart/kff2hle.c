/*
 * kff2hle.c - Kung Fu Flash 2, high-level emulation.
 *
 * The KFF2 firmware (menu, loader, disk drive, REU commands) runs as a
 * library in a thread of its own; see kff2hle-api.h for the execution
 * model.  This file provides the C64 side of the module:
 *
 *   $DE00      data register (read/write via the KFF buffer pointers)
 *   $DE02      control: bit 0 = 1 KFF ROM on (16K), 0 = off
 *   $DE01, $DE03-$DEFF  KFF RAM ($DE01 command, $DE04-$DE07 pointers,
 *                       $DE09 ID)
 *   $8000-$BFFF / $E000-$FFFF  16 KiB launcher ROM, Ultimax after power-on
 *
 * Modules started from the launcher are emulated by VICE itself
 * (cartridge_attach_image); the KFF2 is unplugged meanwhile, but the
 * firmware keeps its state.  The menu button plugs it in again.
 *
 * Written for the VICE fork MacGyver4B/VICE-LRE-SIMLINK, branch kff2.
 *
 * This file is part of VICE, the Versatile Commodore Emulator.
 * See README for copyright notice.
 *
 *  This program is free software; you can redistribute it and/or modify
 *  it under the terms of the GNU General Public License as published by
 *  the Free Software Foundation; either version 2 of the License, or
 *  (at your option) any later version.
 */

#include "vice.h"

#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CARTRIDGE_INCLUDE_SLOTMAIN_API
#include "c64cartsystem.h"
#undef CARTRIDGE_INCLUDE_SLOTMAIN_API
#include "alarm.h"
#include "archdep.h"
#include "c64mem.h"
#include "cartio.h"
#include "cartridge.h"
#include "cmdline.h"
#include "export.h"
#include "interrupt.h"
#include "kff2hle-api.h"
#include "kff2hle-sd.h"
#include "kff2hle-ui.h"
#include "kff2hle.h"
#include "lib.h"
#include "log.h"
#include "machine.h"
#include "maincpu.h"
#include "monitor.h"
#include "resources.h"
#include "reu.h"
#include "types.h"
#include "util.h"
#include "vicesocket.h"

static log_t kff2hle_log = LOG_DEFAULT;

/* --- module state (survives unplugging) --- */
static int kff2_plugged = 0;            /* in the expansion port */
static int kff2_mode = KFF2HLE_CRT_ULTIMAX;
static int kff2_led = 0;
static unsigned int kff2_buttons = 0;
static uint8_t *kff2_ram = NULL;
static uint8_t *kff2_buf = NULL;
static uint8_t kff2_launcher[KFF2HLE_LAUNCHER_SIZE];
static char *kff2_sd_name = NULL;
static kff2_sd_t *kff2_sd = NULL;       /* image file or USB drive */
static int kff2_sd_write_drive = 0;     /* KFF2SDWrite: writes to a USB drive */

/* resources */
static char *kff2_launcher_file = NULL;
static char *kff2_sd_image = NULL;      /* KFF2SDImage: SD card image (or drive) */
static char kff2_last_error[200] = "";  /* reason of the last failed insert (UI) */

/* set while a CRT selected in the launcher replaces the KFF2 in the port:
   that detach is no unplugging, the firmware keeps running */
static int kff2_launching = 0;

/* --- firmware thread --- */
static pthread_t fw_thread;
static pthread_mutex_t fw_mutex = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t fw_cond = PTHREAD_COND_INITIALIZER;
static int fw_started = 0;
static int fw_finished = 0;
static int fw_turn = 0;                 /* 1 = firmware has control */
static unsigned int fw_pending = 0;     /* events not yet seen by the firmware */
static unsigned int fw_wait_mask = 0;
static uint64_t fw_wait_until = 0;
static alarm_t *fw_alarm = NULL;
static int fw_in_run = 0;               /* guard against recursion */

/* diagnosis: wait() called again and again with a deadline already in the
   past (e.g. a one-shot timer polled like a periodic one): every wait then
   costs a thread hand-over per emulated cycle.  Warn once, no effect on
   the emulation. */
#define KFF2_EXPIRED_WARN 10000
static unsigned int fw_expired_waits = 0;
static int fw_expired_warned = 0;

/* actions requested by the firmware, done after its run */
static int act_reset = 0;
static int act_mode = -1;
static int act_led = -1;                /* LED only (KFF2HLE_CRT_KEEP) */
static uint8_t *act_crt = NULL;
static uint32_t act_crt_len = 0;

static void kff2_apply_mode(void);

/* time since power-on, does not restart at a C64 reset */
static uint64_t kff2_now(void)
{
    return (uint64_t)maincpu_clk_monotonic();
}

/* (re)arm the alarm for the firmware deadline (in kff2_now() units) */
static void kff2_arm_alarm(void)
{
    CLOCK at;

    if (!fw_started || fw_finished || fw_wait_until == 0) {
        alarm_unset(fw_alarm);
        return;
    }
    if (fw_wait_until <= kff2_now()) {
        at = maincpu_clk + 1;
    } else {
        at = (CLOCK)(fw_wait_until - (uint64_t)maincpu_clk_reset_base);
    }
    alarm_set(fw_alarm, at);
}

/* ------------------------------------------------------------------------- */
/* firmware thread and hand-over                                             */

static void *fw_thread_main(void *arg)
{
    const kff2hle_host_t *host = arg;

    pthread_mutex_lock(&fw_mutex);
    while (!fw_turn) {
        pthread_cond_wait(&fw_cond, &fw_mutex);
    }
    pthread_mutex_unlock(&fw_mutex);

    kff2hle_main(host);

    pthread_mutex_lock(&fw_mutex);
    fw_finished = 1;
    fw_turn = 0;
    pthread_cond_broadcast(&fw_cond);
    pthread_mutex_unlock(&fw_mutex);
    return NULL;
}

/* called by the firmware thread */
static unsigned int host_wait(unsigned int events, uint64_t until_clk)
{
    unsigned int ev;

    if (until_clk != 0 && until_clk <= kff2_now()) {
        if (++fw_expired_waits == KFF2_EXPIRED_WARN && !fw_expired_warned) {
            fw_expired_warned = 1;
            log_warning(kff2hle_log, "firmware called wait() %u times in a row with a "
                        "deadline already in the past (last %llu, now %llu): one thread "
                        "hand-over per cycle, emulation slow. Timer polled after expiry?",
                        (unsigned int)KFF2_EXPIRED_WARN, (unsigned long long)until_clk,
                        (unsigned long long)kff2_now());
        }
    } else {
        fw_expired_waits = 0;
    }

    pthread_mutex_lock(&fw_mutex);
    fw_wait_mask = events | KFF2HLE_EV_QUIT;
    fw_wait_until = until_clk;
    fw_turn = 0;
    pthread_cond_broadcast(&fw_cond);
    while (!fw_turn) {
        pthread_cond_wait(&fw_cond, &fw_mutex);
    }
    ev = fw_pending;
    fw_pending = 0;
    pthread_mutex_unlock(&fw_mutex);
    if (ev & ~(unsigned int)KFF2HLE_EV_TIMER) {
        fw_expired_waits = 0;   /* a real event came in between */
    }
    return ev;
}

static void fw_alarm_handler(CLOCK offset, void *data);

/* Do the actions the firmware asked for (in the emulation thread). */
static void kff2_attach_trap(uint16_t addr, void *data);

static void fw_after_run(void)
{
    if (act_mode >= 0) {
        kff2_mode = act_mode & KFF2HLE_CRT_MASK;
        kff2_led = (act_mode & KFF2HLE_LED_ON) ? 1 : 0;
        act_mode = -1;
        kff2_apply_mode();
    }
    if (act_led >= 0) {
        kff2_led = act_led;
        act_led = -1;
    }
    kff2_arm_alarm();
    if (act_crt != NULL) {
        interrupt_maincpu_trigger_trap(kff2_attach_trap, NULL);
    }
    if (act_reset) {
        act_reset = 0;
        machine_trigger_reset(MACHINE_RESET_MODE_RESET_CPU);
    }
}

/* Deliver events; let the firmware run if it waits for one of them.
   Called from the emulation thread only. */
static void fw_event(unsigned int events)
{
    int run;

    if (!fw_started || fw_finished) {
        return;
    }
    pthread_mutex_lock(&fw_mutex);
    fw_pending |= events;
    run = (fw_pending & fw_wait_mask) != 0 && !fw_in_run;
    if (run) {
        fw_in_run = 1;
        fw_turn = 1;
        pthread_cond_broadcast(&fw_cond);
        while (fw_turn) {
            pthread_cond_wait(&fw_cond, &fw_mutex);
        }
        fw_in_run = 0;
    }
    pthread_mutex_unlock(&fw_mutex);
    if (run) {
        fw_after_run();
    }
}

static void fw_alarm_handler(CLOCK offset, void *data)
{
    alarm_unset(fw_alarm);
    if (fw_wait_until != 0 && kff2_now() >= fw_wait_until) {
        fw_event(KFF2HLE_EV_TIMER);
    }
}

/* ------------------------------------------------------------------------- */
/* host functions                                                            */

static uint64_t host_clk(void)
{
    return kff2_now();
}

static unsigned int host_buttons(void)
{
    return kff2_buttons;
}

static int host_plugged(void)
{
    return kff2_plugged;
}

static void host_crt_control(unsigned int mode)
{
    if (mode & KFF2HLE_CRT_KEEP) {
        act_led = (mode & KFF2HLE_LED_ON) ? 1 : 0;
    } else {
        act_mode = (int)(mode & (KFF2HLE_CRT_MASK | KFF2HLE_LED_ON));
        act_led = -1;
    }
}

static void host_c64_reset(void)
{
    act_reset = 1;
}

static int host_cartridge_attach(const uint8_t *crt, uint32_t len)
{
    if (crt == NULL || len < 0x40 || act_crt != NULL) {
        return -1;
    }
    act_crt = lib_malloc(len);
    memcpy(act_crt, crt, len);
    act_crt_len = len;
    return 0;
}

static int host_reu_enable(int on)
{
    if (on) {
        if (resources_set_int("REUsize", 1024) < 0) {
            return -1;
        }
        return resources_set_int("REU", 1);
    }
    return resources_set_int("REU", 0);
}

static uint8_t *host_reu_mem(uint32_t *size)
{
    unsigned int s = 0;
    uint8_t *mem = reu_hle_mem(&s);

    if (size != NULL) {
        *size = (uint32_t)s;
    }
    return mem;
}

static int host_reu_dirty(int clear)
{
    return reu_hle_dirty(clear);
}

static uint32_t host_sd_sectors(void)
{
    return kff2_sd_sectors(kff2_sd);
}

static int host_sd_read(uint8_t *buf, uint32_t sector, uint32_t count)
{
    return kff2_sd_read(kff2_sd, buf, sector, count);
}

static int host_sd_write(const uint8_t *buf, uint32_t sector, uint32_t count)
{
    return kff2_sd_write(kff2_sd, buf, sector, count);
}

/* close the SD card (a USB drive is given back to Windows) */
static void kff2_sd_release(void)
{
    if (kff2_sd != NULL) {
        kff2_sd_close(kff2_sd);
        kff2_sd = NULL;
    }
    lib_free(kff2_sd_name);
    kff2_sd_name = NULL;
}

static void host_log(const char *text)
{
    log_message(kff2hle_log, "fw: %s", text);
}

/* ---------------------------------------------------------------------- */
/* USB serial of the KFF2 on a TCP port (KFF2USBPort, 0 = off): one       */
/* connection at a time, e.g. ef3usb localhost:6464 p file.               */
/* Real time from outside - only for transfers, not for reproducible      */
/* tests of the C64 side.                                                 */

static int kff2_usb_port = 0;
static vice_network_socket_t *usb_listen = NULL;
static vice_network_socket_t *usb_conn = NULL;

static void usb_close(void)
{
    if (usb_conn != NULL) {
        vice_network_socket_close(usb_conn);
        usb_conn = NULL;
    }
    if (usb_listen != NULL) {
        vice_network_socket_close(usb_listen);
        usb_listen = NULL;
    }
}

static int usb_open(void)
{
    vice_network_socket_address_t *ad;

    if (usb_listen != NULL || kff2_usb_port <= 0) {
        return usb_listen != NULL;
    }
    ad = vice_network_address_generate("127.0.0.1", (unsigned short)kff2_usb_port);
    if (ad == NULL) {
        return 0;
    }
    usb_listen = vice_network_server(ad);
    vice_network_address_close(ad);
    if (usb_listen == NULL) {
        log_error(kff2hle_log, "USB: can't listen on port %d", kff2_usb_port);
        return 0;
    }
    log_message(kff2hle_log, "USB: listening on 127.0.0.1:%d", kff2_usb_port);
    return 1;
}

static int host_usb_read(uint8_t *buf, int max)
{
    ssize_t n;

    if (!usb_open()) {
        return 0;
    }
    if (usb_conn == NULL) {
        if (vice_network_select_poll_one(usb_listen) <= 0) {
            return 0;
        }
        usb_conn = vice_network_accept(usb_listen);
        if (usb_conn == NULL) {
            return 0;
        }
        log_message(kff2hle_log, "USB: connected");
    }
    if (vice_network_select_poll_one(usb_conn) <= 0) {
        return 0;
    }
    n = vice_network_receive(usb_conn, buf, (size_t)max, 0);
    if (n <= 0) {
        log_message(kff2hle_log, "USB: disconnected");
        vice_network_socket_close(usb_conn);
        usb_conn = NULL;
        return 0;
    }
    return (int)n;
}

static int host_usb_write(const uint8_t *buf, int len)
{
    while (usb_conn != NULL && len > 0) {
        ssize_t n = vice_network_send(usb_conn, buf, (size_t)len, 0);
        if (n <= 0) {
            vice_network_socket_close(usb_conn);
            usb_conn = NULL;
            return -1;
        }
        buf += n;
        len -= (int)n;
    }
    return len > 0 ? -1 : 0;
}

static kff2hle_host_t kff2_host = {
    KFF2HLE_API_VERSION,
    host_clk,
    0,
    host_wait,
    host_buttons,
    host_plugged,
    host_crt_control,
    host_c64_reset,
    host_cartridge_attach,
    host_reu_enable,
    host_reu_mem,
    host_reu_dirty,
    host_sd_sectors,
    host_sd_read,
    host_sd_write,
    host_log,
    NULL,           /* usb_read, usb_write: set in fw_start (KFF2USBPort) */
    NULL
};

static int fw_start(void)
{
    if (fw_started) {
        return 0;
    }
    if (kff2hle_api_version() != KFF2HLE_API_VERSION) {
        log_error(kff2hle_log, "firmware library has API version %u, VICE %u.",
                  kff2hle_api_version(), (unsigned int)KFF2HLE_API_VERSION);
        return -1;
    }
    kff2_ram = kff2hle_ram();
    kff2_buf = kff2hle_buf();
    kff2_host.cycles_per_second = (uint32_t)machine_get_cycles_per_second();
    kff2_host.usb_read = kff2_usb_port > 0 ? host_usb_read : NULL;
    kff2_host.usb_write = kff2_usb_port > 0 ? host_usb_write : NULL;
    if (fw_alarm == NULL) {
        fw_alarm = alarm_new(maincpu_alarm_context, "KFF2HLE", fw_alarm_handler, NULL);
    }
    fw_turn = 0;
    fw_finished = 0;
    fw_pending = 0;
    fw_wait_mask = 0;
    fw_wait_until = 0;
    fw_expired_waits = 0;
    fw_expired_warned = 0;
    if (pthread_create(&fw_thread, NULL, fw_thread_main, &kff2_host) != 0) {
        log_error(kff2hle_log, "cannot start firmware thread.");
        return -1;
    }
    fw_started = 1;

    /* first run: firmware initializes and waits */
    pthread_mutex_lock(&fw_mutex);
    fw_in_run = 1;
    fw_turn = 1;
    pthread_cond_broadcast(&fw_cond);
    while (fw_turn) {
        pthread_cond_wait(&fw_cond, &fw_mutex);
    }
    fw_in_run = 0;
    pthread_mutex_unlock(&fw_mutex);
    fw_after_run();
    log_message(kff2hle_log, "firmware started.");
    return 0;
}

static void fw_stop(void)
{
    if (!fw_started) {
        return;
    }
    if (!fw_finished) {
        pthread_mutex_lock(&fw_mutex);
        fw_pending |= KFF2HLE_EV_QUIT;
        fw_turn = 1;
        pthread_cond_broadcast(&fw_cond);
        while (fw_turn) {
            pthread_cond_wait(&fw_cond, &fw_mutex);
        }
        pthread_mutex_unlock(&fw_mutex);
        if (!fw_finished) {
            log_error(kff2hle_log, "firmware did not return on QUIT.");
            return;     /* thread stays blocked in wait() */
        }
    }
    pthread_join(fw_thread, NULL);
    fw_started = 0;
    /* module without power: next start is a power-on */
    if (fw_alarm != NULL) {
        alarm_unset(fw_alarm);
    }
    act_reset = 0;
    act_mode = -1;
    act_led = -1;
    if (act_crt != NULL) {
        lib_free(act_crt);
        act_crt = NULL;
        act_crt_len = 0;
    }
    kff2_buttons = 0;
    kff2_led = 0;
    kff2_mode = KFF2HLE_CRT_ULTIMAX;
    kff2_sd_release();      /* module off: card free again (USB drive to Windows) */
    log_message(kff2hle_log, "firmware stopped.");
}

/* ------------------------------------------------------------------------- */
/* C64 side                                                                  */

static void kff2_apply_mode(void)
{
    uint8_t cmode;

    if (!kff2_plugged) {
        return;
    }
    switch (kff2_mode) {
        case KFF2HLE_CRT_8K:
            cmode = CMODE_8KGAME;
            break;
        case KFF2HLE_CRT_16K:
            cmode = CMODE_16KGAME;
            break;
        case KFF2HLE_CRT_ULTIMAX:
            cmode = CMODE_ULTIMAX;
            break;
        default:
            cmode = CMODE_RAM;
            break;
    }
    cart_config_changed_slotmain(cmode, cmode, CMODE_READ);
}

static uint16_t kff2_ptr(int off)
{
    return (uint16_t)(kff2_ram[off] | (kff2_ram[off + 1] << 8));
}

static void kff2_set_ptr(int off, uint16_t v)
{
    kff2_ram[off] = (uint8_t)v;
    kff2_ram[off + 1] = (uint8_t)(v >> 8);
}

static uint8_t kff2_io1_read(uint16_t addr)
{
    uint8_t v;

    addr &= 0xff;
    if (addr == 0x00) {
        uint16_t p = kff2_ptr(4);
        v = kff2_buf[p];
        kff2_set_ptr(4, (uint16_t)(p + 1));
        return v;
    }
    return kff2_ram[addr];
}

static uint8_t kff2_io1_peek(uint16_t addr)
{
    addr &= 0xff;
    if (addr == 0x00) {
        return kff2_buf[kff2_ptr(4)];
    }
    return kff2_ram[addr];
}

static void kff2_io1_store(uint16_t addr, uint8_t value)
{
    addr &= 0xff;
    switch (addr) {
        case 0x00: {
            uint16_t p = kff2_ptr(6);
            kff2_buf[p] = value;
            kff2_set_ptr(6, (uint16_t)(p + 1));
            break;
        }
        case 0x02:
            kff2_mode = (value & 1) ? KFF2HLE_CRT_16K : KFF2HLE_CRT_NONE;
            kff2_led = value & 1;
            kff2_apply_mode();
            break;
        case 0x01:
            kff2_ram[1] = value;
            fw_event(KFF2HLE_EV_COMMAND);
            break;
        default:
            kff2_ram[addr] = value;
            break;
    }
}

static int kff2_dump(void)
{
    mon_out("Mode: %s, LED %s, plugged: %s\n",
            kff2_mode == KFF2HLE_CRT_ULTIMAX ? "Ultimax" :
            kff2_mode == KFF2HLE_CRT_16K ? "16K" :
            kff2_mode == KFF2HLE_CRT_8K ? "8K" : "off",
            kff2_led ? "on" : "off", kff2_plugged ? "yes" : "no");
    mon_out("Command $DE01: $%02x, read ptr: $%04x, write ptr: $%04x, ID: $%02x\n",
            kff2_ram[1], kff2_ptr(4), kff2_ptr(6), kff2_ram[9]);
    mon_out("Firmware: %s, waits for $%02x until %llu\n",
            !fw_started ? "not started" : fw_finished ? "ended" : "running",
            fw_wait_mask, (unsigned long long)fw_wait_until);
    return 0;
}

static io_source_t kff2_io1_device = {
    CARTRIDGE_NAME_KFF2HLE, /* name of the device */
    IO_DETACH_CART,         /* use cartridge ID to detach the device when involved in a read-collision */
    IO_DETACH_NO_RESOURCE,  /* does not use a resource for detach */
    0xde00, 0xdeff, 0xff,   /* range for the device, regs:$de00-$deff */
    1,                      /* read is always valid */
    kff2_io1_store,         /* store function */
    NULL,                   /* NO poke function */
    kff2_io1_read,          /* read function */
    kff2_io1_peek,          /* peek function */
    kff2_dump,              /* device state information dump function */
    CARTRIDGE_KFF2HLE,      /* cartridge ID */
    IO_PRIO_NORMAL,         /* normal priority, device read needs to be checked for collisions */
    0,                      /* insertion order, gets filled in by the registration function */
    IO_MIRROR_NONE          /* NO mirroring */
};

static io_source_list_t *kff2_io1_list_item = NULL;

static const export_resource_t export_res = {
    CARTRIDGE_NAME_KFF2HLE, 1, 1, &kff2_io1_device, NULL, CARTRIDGE_KFF2HLE
};

/* attach a CRT the firmware selected: write it to a temporary file */
static void kff2_attach_trap(uint16_t addr, void *data)
{
    char *name = NULL;
    FILE *f;
    uint8_t *crt = act_crt;
    uint32_t len = act_crt_len;
    int rc;

    act_crt = NULL;
    act_crt_len = 0;
    if (crt == NULL) {
        return;
    }
    f = archdep_mkstemp_fd(&name, MODE_WRITE);
    if (f == NULL) {
        log_error(kff2hle_log, "cannot create temporary file for the CRT.");
        lib_free(crt);
        return;
    }
    if (fwrite(crt, 1, len, f) != len) {
        log_error(kff2hle_log, "cannot write temporary CRT file.");
    }
    fclose(f);
    lib_free(crt);
    kff2_launching = 1;
    rc = cartridge_attach_image(CARTRIDGE_CRT, name);
    kff2_launching = 0;
    if (rc < 0) {
        log_error(kff2hle_log, "VICE cannot emulate the selected CRT.");
    } else {
        machine_trigger_reset(MACHINE_RESET_MODE_RESET_CPU);
    }
    archdep_remove(name);
    lib_free(name);
}

/* ------------------------------------------------------------------------- */
/* hooks called by the cartridge system                                      */

int kff2hle_bin_attach(const char *filename, uint8_t *rawcart)
{
    const uint8_t *rom = NULL;

    if (kff2hle_log == LOG_DEFAULT) {
        kff2hle_log = log_open("KFF2HLE");
    }

    /* launcher: file from the resource, else from the firmware library */
    if (kff2_launcher_file != NULL && *kff2_launcher_file != '\0') {
        if (util_file_load(kff2_launcher_file, kff2_launcher, KFF2HLE_LAUNCHER_SIZE,
                           UTIL_FILE_LOAD_RAW) < 0) {
            log_error(kff2hle_log, "cannot load launcher '%s'.", kff2_launcher_file);
            snprintf(kff2_last_error, sizeof kff2_last_error,
                     "cannot load the launcher ROM");
            return -1;
        }
    } else {
        rom = kff2hle_launcher();
        if (rom == NULL) {
            log_error(kff2hle_log, "no launcher ROM (set -kff2launcher).");
            snprintf(kff2_last_error, sizeof kff2_last_error,
                     "no launcher ROM set (VICE without firmware library)");
            return -1;
        }
        memcpy(kff2_launcher, rom, KFF2HLE_LAUNCHER_SIZE);
    }
    memcpy(rawcart, kff2_launcher, KFF2HLE_LAUNCHER_SIZE);

    /* SD card: image file or USB drive; open until the module is removed */
    if (kff2_sd == NULL || kff2_sd_name == NULL || strcmp(kff2_sd_name, filename) != 0) {
        char err[160];

        kff2_sd_release();
        kff2_sd = kff2_sd_open(filename, kff2_sd_write_drive, err, sizeof err);
        if (kff2_sd == NULL) {
            log_error(kff2hle_log, "SD card '%s': %s.", filename, err);
            snprintf(kff2_last_error, sizeof kff2_last_error, "SD card: %s", err);
            return -1;
        }
        if (*err != '\0') {
            log_warning(kff2hle_log, "SD card '%s': %s.", filename, err);
        }
        util_string_set(&kff2_sd_name, filename);
        util_string_set(&kff2_sd_image, filename);
        log_message(kff2hle_log, "SD card '%s', %u sectors%s.", filename,
                    (unsigned int)kff2_sd_sectors(kff2_sd),
                    kff2_sd_readonly(kff2_sd) ? ", read-only" : "");
    }

    if (export_add(&export_res) < 0) {
        return -1;
    }
    kff2_io1_list_item = io_source_register(&kff2_io1_device);
    kff2_plugged = 1;
    return 0;
}

void kff2hle_config_setup(uint8_t *rawcart)
{
    memcpy(roml_banks, rawcart, 0x2000);
    memcpy(romh_banks, &rawcart[0x2000], 0x2000);
    if (!fw_started) {
        kff2_mode = KFF2HLE_CRT_ULTIMAX;   /* power-on of the module */
        /* Plugging in is only done with the C64 switched off: power cycle,
           whatever "reset on cartridge change" says.  The firmware starts
           at that reset; without it the C64 would run on in Ultimax mode. */
        machine_trigger_reset(MACHINE_RESET_MODE_POWER_CYCLE);
    }
    kff2_apply_mode();
}

void kff2hle_config_init(void)
{
    kff2_apply_mode();
}

void kff2hle_reset(void)
{
    if (!fw_started) {
        if (fw_start() < 0) {
            log_error(kff2hle_log, "firmware not running.");
        }
        return;
    }
    kff2_apply_mode();
}

/* Every machine reset, plugged or not (the KFF2 keeps running): the main
   clock restarted, so the alarm is set again; the firmware sees the reset. */
static void kff2_press_reset(void);

void kff2hle_machine_reset(void)
{
    kff2_press_reset();
    if (!fw_started || fw_finished) {
        return;
    }
    kff2_arm_alarm();
    fw_event(KFF2HLE_EV_C64RESET);
}

/* Detach.  If a CRT from the launcher takes the port, the KFF2 is only
   unplugged and the firmware keeps running (no amnesia).  Any other detach
   (user, other cartridge attached) removes the module: firmware stops. */
void kff2hle_detach(void)
{
    export_remove(&export_res);
    io_source_unregister(kff2_io1_list_item);
    kff2_io1_list_item = NULL;
    kff2_plugged = 0;
    if (kff2_launching) {
        fw_event(KFF2HLE_EV_PLUG);
    } else {
        fw_stop();
    }
}

/* Buttons (UI, hotkeys).  The menu button plugs the module in again if
   a CRT started from the launcher is running. */
void kff2hle_button(unsigned int button, int pressed)
{
    unsigned int old = kff2_buttons;

    if (pressed) {
        kff2_buttons |= button;
    } else {
        kff2_buttons &= ~button;
    }
    if (kff2_buttons == old) {
        return;
    }
    if (pressed && button == KFF2HLE_BTN_MENU && !kff2_plugged && kff2_sd_name != NULL) {
        char *name = lib_strdup(kff2_sd_name);
        cartridge_attach_image(CARTRIDGE_KFF2HLE, name);
        lib_free(name);
        fw_event(KFF2HLE_EV_PLUG);
    }
    fw_event(KFF2HLE_EV_BUTTON);
}

int kff2hle_cart_enabled(void)
{
    return kff2_plugged;
}

int kff2hle_led(void)
{
    return kff2_plugged && kff2_led;
}

static int kff2_ui_state(void)
{
    return (fw_started && !fw_finished ? KFF2HLE_UI_ACTIVE : 0)
           | (kff2_plugged ? KFF2HLE_UI_PLUGGED : 0)
           | (kff2_plugged && kff2_led ? KFF2HLE_UI_LED : 0);
}

/* Settings page: insert the KFF2 with the SD image of KFF2SDImage, or
   remove it (also a CRT started from its launcher).  Mainlock held. */
static int kff2_ui_insert(int on)
{
    kff2_last_error[0] = '\0';
    if (on) {
        if (kff2_sd_image == NULL || *kff2_sd_image == '\0') {
            log_error(kff2hle_log, "no SD card image set (KFF2SDImage).");
            snprintf(kff2_last_error, sizeof kff2_last_error, "no SD card image set");
            return -1;
        }
        if (kff2_plugged) {
            return 0;
        }
        if (fw_started) {       /* a CRT from the launcher runs */
            cartridge_detach_image(cart_getid_slotmain());   /* the CRT only, not the REU */
            fw_stop();
        }
        {
            char *name = lib_strdup(kff2_sd_image);
            int rc = cartridge_attach_image(CARTRIDGE_KFF2HLE, name);
            lib_free(name);
            return rc;
        }
    }
    if (kff2_plugged) {
        cartridge_detach_image(CARTRIDGE_KFF2HLE);
    } else if (fw_started) {
        cartridge_detach_image(cart_getid_slotmain());   /* the CRT only, not the REU */
        fw_stop();
    }
    machine_trigger_reset(MACHINE_RESET_MODE_POWER_CYCLE);
    return 0;
}

static const char *kff2_ui_last_error(void)
{
    return kff2_last_error;
}

static int kff2_ui_has_launcher(void)
{
    return kff2hle_launcher() != NULL;
}

static int kff2_ui_usb_list(char paths[][32], char labels[][96], int max)
{
    kff2_usb_info_t list[8];
    int n, i;

    if (max > 8) {
        max = 8;
    }
    n = kff2_sd_list_usb(list, max);
    for (i = 0; i < n; i++) {
        memcpy(paths[i], list[i].path, sizeof list[i].path);
        memcpy(labels[i], list[i].label, sizeof list[i].label);
    }
    return n;
}

static const kff2hle_ui_t kff2_ui = {
    kff2hle_button,
    kff2_ui_state,
    kff2_ui_insert,
    kff2_ui_has_launcher,
    kff2_ui_usb_list,
    kff2_ui_last_error
};

/* ------------------------------------------------------------------------- */
/* resources and command line                                                */

static int set_launcher_file(const char *name, void *param)
{
    util_string_set(&kff2_launcher_file, name);
    return 0;
}

static int set_sd_image(const char *name, void *param)
{
    util_string_set(&kff2_sd_image, name);
    return 0;
}

static int set_sd_write(int val, void *param)
{
    kff2_sd_write_drive = val ? 1 : 0;
    return 0;
}

/* Buttons without the UI (headless, test scripts) - KFF2Press = mask of
   KFF2HLE_BTN_* presses the buttons; they are released by themselves after
   ~0.2 s of emulated time.  From the monitor:
   resourceset "KFF2Press" "1" (menu), "2" (special), "4" (reset). */
#define KFF2_PRESS_CYCLES 200000
static int kff2_press = 0;
static alarm_t *press_alarm = NULL;

static void press_alarm_handler(CLOCK offset, void *data)
{
    unsigned int b;

    alarm_unset(press_alarm);
    for (b = KFF2HLE_BTN_MENU; b <= KFF2HLE_BTN_RESET; b <<= 1) {
        if (kff2_press & b) {
            kff2hle_button(b, 0);
        }
    }
    kff2_press = 0;
}

/* A machine reset restarts the main clock - the release alarm would come far
   too late.  The buttons are released at the reset (a menu or reset button
   press ends there anyway). */
static void kff2_press_reset(void)
{
    if (kff2_press != 0) {
        press_alarm_handler(0, NULL);
    }
}

static int set_press(int val, void *param)
{
    unsigned int b;

    if (val < 0 || val > (KFF2HLE_BTN_MENU | KFF2HLE_BTN_SPECIAL | KFF2HLE_BTN_RESET)) {
        return -1;
    }
    if (val == 0) {
        return 0;               /* (released by the alarm) */
    }
    if (press_alarm == NULL) {
        press_alarm = alarm_new(maincpu_alarm_context, "KFF2Press", press_alarm_handler, NULL);
    }
    kff2_press |= val;
    for (b = KFF2HLE_BTN_MENU; b <= KFF2HLE_BTN_RESET; b <<= 1) {
        if (val & b) {
            kff2hle_button(b, 1);
        }
    }
    alarm_set(press_alarm, maincpu_clk + KFF2_PRESS_CYCLES);
    return 0;
}

static int set_usb_port(int val, void *param)
{
    if (val < 0 || val > 65535) {
        return -1;
    }
    if (val != kff2_usb_port) {
        usb_close();        /* the firmware sees the port at its next start */
    }
    kff2_usb_port = val;
    return 0;
}

static const resource_int_t resources_int[] = {
    { "KFF2SDWrite", 0, RES_EVENT_NO, NULL,
      &kff2_sd_write_drive, set_sd_write, NULL },
    { "KFF2USBPort", 0, RES_EVENT_NO, NULL,
      &kff2_usb_port, set_usb_port, NULL },
    { "KFF2Press", 0, RES_EVENT_NO, NULL,
      &kff2_press, set_press, NULL },
    RESOURCE_INT_LIST_END
};

static const resource_string_t resources_string[] = {
    { "KFF2LauncherFile", "", RES_EVENT_NO, NULL,
      &kff2_launcher_file, set_launcher_file, NULL },
    { "KFF2SDImage", "", RES_EVENT_NO, NULL,
      &kff2_sd_image, set_sd_image, NULL },
    RESOURCE_STRING_LIST_END
};

int kff2hle_resources_init(void)
{
    kff2hle_ui = &kff2_ui;
    if (resources_register_int(resources_int) < 0) {
        return -1;
    }
    return resources_register_string(resources_string);
}

void kff2hle_resources_shutdown(void)
{
    kff2hle_ui = NULL;
    fw_stop();
    usb_close();
    kff2_sd_release();
    lib_free(kff2_launcher_file);
    kff2_launcher_file = NULL;
    lib_free(kff2_sd_image);
    kff2_sd_image = NULL;
}

static const cmdline_option_t cmdline_options[] =
{
    { "-kff2launcher", SET_RESOURCE, CMDLINE_ATTRIB_NEED_ARGS,
      NULL, NULL, "KFF2LauncherFile", NULL,
      "<Name>", "KFF2 (HLE): launcher ROM (16 KiB) instead of the one of the firmware library" },
    { "-kff2sd", SET_RESOURCE, CMDLINE_ATTRIB_NEED_ARGS,
      NULL, NULL, "KFF2SDImage", NULL,
      "<Name>", "KFF2 (HLE): SD card image (used by the settings page; -cartkff2 <Name> inserts directly)" },
    { "-kff2sdwrite", SET_RESOURCE, CMDLINE_ATTRIB_NONE,
      NULL, NULL, "KFF2SDWrite", (resource_value_t)1,
      NULL, "KFF2 (HLE): allow writing to a USB drive used as SD card (Windows, up to 32 GB)" },
    { "+kff2sdwrite", SET_RESOURCE, CMDLINE_ATTRIB_NONE,
      NULL, NULL, "KFF2SDWrite", (resource_value_t)0,
      NULL, "KFF2 (HLE): USB drive used as SD card read-only" },
    { "-kff2usbport", SET_RESOURCE, CMDLINE_ATTRIB_NEED_ARGS,
      NULL, NULL, "KFF2USBPort", NULL,
      "<Port>", "KFF2 (HLE): USB serial of the KFF2 on TCP port 127.0.0.1:<Port> (0 = off), e.g. for ef3usb" },
    { "-kff2press", SET_RESOURCE, CMDLINE_ATTRIB_NEED_ARGS,
      NULL, NULL, "KFF2Press", NULL,
      "<Mask>", "KFF2 (HLE): press buttons for ~0.2 s (1 = menu, 2 = special, 4 = reset), e.g. from the monitor with resourceset" },
    CMDLINE_LIST_END
};

int kff2hle_cmdline_options_init(void)
{
    return cmdline_register_options(cmdline_options);
}
