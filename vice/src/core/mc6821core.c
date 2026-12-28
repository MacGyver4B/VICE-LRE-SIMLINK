/*
 * mc6821core.c - Motorola MC6821 Emulation
 *
 * Written by
 *  groepaz <groepaz@gmx.net>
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

/* define for debug messages */
/* #define MC6821_DEBUG */

#ifdef MC6821_DEBUG
#include <log.h>
#define DBG(x)  log_printf x
#else
#define DBG(x)
#endif

#include <stdlib.h>

#include "mc6821core.h"
#include "snapshot.h"
#include "monitor.h"

/* values for CA2state/CB2state: how C2 behaves in the "strobe" output modes */
#define C2STATE_NONE        0   /* C2 is input or set/reset manually */
#define C2STATE_STROBE_E    1   /* low for one E cycle on port access */
#define C2STATE_STROBE_C    2   /* low on port access, high on active C1 edge */

void mc6821core_reset(mc6821_state *ctx)
{
    ctx->CA2 = 0;
    ctx->CA2state = 0;

    ctx->CB2 = 0;
    ctx->CB2state = 0;

    ctx->ctrlA = 0;
    ctx->dataA = 0;
    ctx->ddrA = 0;

    ctx->ctrlB = 0;
    ctx->dataB = 0;
    ctx->ddrB = 0;

    if (ctx->set_ca2) {
        ctx->set_ca2(ctx);
    }
    if (ctx->set_cb2) {
        ctx->set_cb2(ctx);
    }
    if (ctx->set_pa) {
        ctx->set_pa(ctx);
    }
    if (ctx->set_pb) {
        ctx->set_pb(ctx);
    }
}

uint8_t mc6821core_read(mc6821_state *ctx, int port /* rs1 */, int reg /* rs0 */)
{
    uint8_t data = 0;

    if (port == 0) {
        /* MC6821 Port A */
        if (reg == 1) {
            /* control register */
            data = ctx->ctrlA;
        } else {
            if (ctx->ctrlA & MC6821_CTRL_REG) {
                /* data port */
                data = ctx->dataA & ctx->ddrA;

                /* CA2 read strobe: goes low on a read of the port A data
                   register */
                if ((ctx->CA2state == C2STATE_STROBE_E)
                    || ((ctx->CA2state == C2STATE_STROBE_C) && ctx->CA2)) {
                    ctx->CA2 = 0;
                    if (ctx->set_ca2) {
                        ctx->set_ca2(ctx);
                    }
                }

                /* get input from port */
                if (ctx->get_pa) {
                    data |= ctx->get_pa(ctx) & ~(ctx->ddrA);
                } else {
                    data |= 0xff & ~(ctx->ddrA);
                }

                /* in "pulse" mode CA2 returns high after one E cycle, in
                   "handshake" mode it stays low until the next active
                   transition of CA1 */
                if (ctx->CA2state == C2STATE_STROBE_E) {
                    ctx->CA2 = 1;
                    if (ctx->set_ca2) {
                        ctx->set_ca2(ctx);
                    }
                }

                /* irq flags are cleared when reading output port */
                ctx->ctrlA &= ~(MC6821_CTRL_IRQ1 | MC6821_CTRL_IRQ2);
            } else {
                data = ctx->ddrA;
            }
        }
    } else {
        /* MC6821 Port B */
        if (reg == 1) {
            /* control register */
            data = ctx->ctrlB;
        } else {
            if (ctx->ctrlB & MC6821_CTRL_REG) {
                /* data port */
                data = ctx->dataB & ctx->ddrB;
                if (ctx->get_pb) {
                    data |= ctx->get_pb(ctx) & ~(ctx->ddrB);
                } else {
                    data |= 0xff & ~(ctx->ddrB);
                }

                /* irq flags are cleared when reading output port */
                ctx->ctrlB &= ~(MC6821_CTRL_IRQ1 | MC6821_CTRL_IRQ2);
            } else {
                data = ctx->ddrB;
            }
        }
    }
    return data;
}

uint8_t mc6821core_peek(mc6821_state *ctx, int port /* rs1 */, int reg /* rs0 */)
{
    uint8_t data = 0;

    if (port == 0) {
        /* MC6821 Port A */
        if (reg == 1) {
            /* control register */
            data = ctx->ctrlA;
        } else {
            if (ctx->ctrlA & MC6821_CTRL_REG) {
                data = ctx->dataA;
                if (ctx->get_pa) {
                    data = ctx->get_pa(ctx);
                }
            } else {
                data = ctx->ddrA;
            }
        }
    } else {
        /* MC6821 Port B */
        if (reg == 1) {
            /* control register */
            data = ctx->ctrlB;
        } else {
            if (ctx->ctrlB & MC6821_CTRL_REG) {
                data = ctx->dataB;
                if (ctx->get_pb) {
                    data = ctx->get_pb(ctx);
                }
            } else {
                data = ctx->ddrB;
            }
        }
    }
    return data;
}

void mc6821core_store(mc6821_state *ctx, int port /* rs1 */, int reg /* rs0 */, uint8_t data)
{
    if (port == 0) {
        /* MC6821 Port A */
        if (reg == 1) {
            /* control register */
            /* DBG(("MC6821: PA CTRL %02x", data)); */
            /* bits 7 and 6 are the read-only interrupt flags */
            ctx->ctrlA = (uint8_t)((ctx->ctrlA & (MC6821_CTRL_IRQ1 | MC6821_CTRL_IRQ2))
                                   | (data & ~(MC6821_CTRL_IRQ1 | MC6821_CTRL_IRQ2)));
            if (data & MC6821_CTRL_C2DDR) {
                /* CA2 is output */
                switch (data & MC6821_CTRL_C2MODE) {
                    case MC6821_CTRL_C2_RESET_C2:
                        /* update CA2 immediately only if it changed */
                        if (ctx->set_ca2 && ctx->CA2) {
                            ctx->CA2 = 0;
                            ctx->set_ca2(ctx);
                        }
                        ctx->CA2state = 0;
                        break;
                    case MC6821_CTRL_C2_SET_C2:
                        /* update CA2 immediately only if it changed */
                        if (ctx->set_ca2 && !ctx->CA2) {
                            ctx->CA2 = 1;
                            ctx->set_ca2(ctx);
                        }
                        ctx->CA2state = 0;
                        break;
                    case MC6821_CTRL_C2_STROBE_C:
                        ctx->CA2state = C2STATE_STROBE_C;
                        break;
                    case MC6821_CTRL_C2_STROBE_E:
                        ctx->CA2state = C2STATE_STROBE_E;
                        break;
                }
            } else {
                /* CA2 is input */
                ctx->CA2state = C2STATE_NONE;
                if (data & MC6821_CTRL_C2_IRQEN) {
                    DBG(("MC6821: PA CTRL unimplemented irq mode %02x for CA2", data & MC6821_CTRL_C2MODE));
                }
            }
        } else {
            if (ctx->ctrlA & MC6821_CTRL_REG) {
                /* output register */
                /* DBG(("MC6821: PA DATA %02x",data)); */

                ctx->dataA = data;
                if (ctx->set_pa) {
                    ctx->set_pa(ctx);
                }
            } else {
                /* data direction register */
                /* DBG(("MC6821: PA DDR %02x",data)); */
                ctx->ddrA = data;
                /* update port if ddr changes */
                if (ctx->set_pa) {
                    ctx->set_pa(ctx);
                }
            }
        }
    } else {
        /* MC6821 Port B */
        if (reg == 1) {
            /* control register */
            DBG(("MC6821: PB CTRL %02x", data));
            /* bits 7 and 6 are the read-only interrupt flags */
            ctx->ctrlB = (uint8_t)((ctx->ctrlB & (MC6821_CTRL_IRQ1 | MC6821_CTRL_IRQ2))
                                   | (data & ~(MC6821_CTRL_IRQ1 | MC6821_CTRL_IRQ2)));
            if (data & MC6821_CTRL_C2DDR) {
                /* CB2 is output */
                switch (data & MC6821_CTRL_C2MODE) {
                    case MC6821_CTRL_C2_RESET_C2:
                        ctx->CB2 = 0;
                        /* update CB2 immediately */
                        if (ctx->set_cb2) {
                            ctx->set_cb2(ctx);
                        }
                        break;
                    case MC6821_CTRL_C2_SET_C2:
                        ctx->CB2 = 1;
                        /* update CB2 immediately */
                        if (ctx->set_cb2) {
                            ctx->set_cb2(ctx);
                        }
                        break;
                    case MC6821_CTRL_C2_STROBE_C:
                        DBG(("MC6821: PB CTRL unimplemented output mode %02x for CB2", data & MC6821_CTRL_C2MODE));
                        break;
                    case MC6821_CTRL_C2_STROBE_E:
                        DBG(("MC6821: PB CTRL FIXME output mode %02x for CB2", data & MC6821_CTRL_C2MODE));
                        ctx->CB2state = 1;
                        break;
                }
            } else {
                /* CB2 is input */
                if (data & MC6821_CTRL_C2_IRQEN) {
                    DBG(("MC6821: PB CTRL unimplemented irq mode %02x for CB2", data & MC6821_CTRL_C2MODE));
                }
            }
        } else {
            if (ctx->ctrlB & MC6821_CTRL_REG) {
                /* output register */
                /* DBG(("MC6821: PB DATA %02x\n",data)); */
                ctx->dataB = data;

                /* FIXME: CB2 output mode 0x08 */
                if (ctx->CB2state == 1) {
                    ctx->CB2 = 0;
                    if (ctx->set_cb2) {
                        ctx->set_cb2(ctx);
                    }
                }

                if (ctx->set_pb) {
                    ctx->set_pb(ctx);
                }

                /* FIXME: CB2 output mode 0x08 */
                if (ctx->CB2state == 1) {
                    ctx->CB2 = 1;
                    if (ctx->set_cb2) {
                        ctx->set_cb2(ctx);
                    }
                    ctx->CB2state = 0;
                }
            } else {
                /* data direction register */
                DBG(("MC6821: PB DDR %02x", data));
                ctx->ddrB = data;
                /* update port if ddr changes */
                if (ctx->set_pb) {
                    ctx->set_pb(ctx);
                }
            }
        }
    }
}

void mc6821core_set_signal(mc6821_state *ctx, int line)
{
/*    DBG(("MC6821: SIGNAL %02x\n", line)); */
    switch (line) {
        case MC6821_SIGNAL_CA1:
            ctx->ctrlA = (ctx->ctrlA | MC6821_CTRL_IRQ1);
            break;
        case MC6821_SIGNAL_CA2:
            ctx->ctrlA = (ctx->ctrlA | MC6821_CTRL_IRQ2);
            break;
        case MC6821_SIGNAL_CB1:
            ctx->ctrlB = (ctx->ctrlB | MC6821_CTRL_IRQ1);
            break;
        case MC6821_SIGNAL_CB2:
            ctx->ctrlB = (ctx->ctrlB | MC6821_CTRL_IRQ2);
            break;
    }
}

/* Set the level of the CA1 input line. The active transition (selected by
   bit 1 of control register A) sets the interrupt flag in bit 7, no matter if
   the interrupt is enabled (bit 0) or not. It also ends a CA2 "handshake"
   strobe. */
void mc6821core_set_ca1(mc6821_state *ctx, int level)
{
    int active;

    level = level ? 1 : 0;
    if (level == ctx->CA1) {
        return;
    }
    ctx->CA1 = level;

    /* bit 1 = 0: high-to-low, bit 1 = 1: low-to-high */
    active = (ctx->ctrlA & MC6821_CTRL_C1_IRQLOHI) ? level : !level;
    if (!active) {
        return;
    }

    ctx->ctrlA |= MC6821_CTRL_IRQ1;

    if ((ctx->ctrlA & MC6821_CTRL_C2DDR) && (ctx->CA2state == C2STATE_STROBE_C) && !ctx->CA2) {
        ctx->CA2 = 1;
        if (ctx->set_ca2) {
            ctx->set_ca2(ctx);
        }
    }
}

int mc6821core_snapshot_write_data(mc6821_state *ctx, snapshot_module_t *m)
{
    if (m == NULL) {
        return -1;
    }

    if (0
        || SMW_B(m, (uint8_t)ctx->ctrlA) < 0
        || SMW_B(m, (uint8_t)ctx->ctrlB) < 0
        || SMW_B(m, (uint8_t)ctx->dataA) < 0
        || SMW_B(m, (uint8_t)ctx->dataB) < 0
        || SMW_B(m, (uint8_t)ctx->ddrA) < 0
        || SMW_B(m, (uint8_t)ctx->ddrB) < 0
        || SMW_B(m, (uint8_t)ctx->CA2) < 0
        || SMW_B(m, (uint8_t)ctx->CA2state) < 0
        || SMW_B(m, (uint8_t)ctx->CB2) < 0
        || SMW_B(m, (uint8_t)ctx->CB2state) < 0) {
        return -1;
    }

    return 0;
}

int mc6821core_snapshot_read_data(mc6821_state *ctx, snapshot_module_t *m)
{
    if (m == NULL) {
        return -1;
    }

    if (0
        || SMR_B(m, &ctx->ctrlA) < 0
        || SMR_B(m, &ctx->ctrlB) < 0
        || SMR_B(m, &ctx->dataA) < 0
        || SMR_B(m, &ctx->dataB) < 0
        || SMR_B(m, &ctx->ddrA) < 0
        || SMR_B(m, &ctx->ddrB) < 0
        || SMR_B_INT(m, &ctx->CA2) < 0
        || SMR_B_INT(m, &ctx->CA2state) < 0
        || SMR_B_INT(m, &ctx->CB2) < 0
        || SMR_B_INT(m, &ctx->CB2state) < 0) {
        return -1;
    }

    return 0;
}

int mc6821core_dump(mc6821_state *ctx)
{
    mon_out("Port A: %02x DDR: %02x REG: %02x CTRL: %02x\n",
            mc6821core_peek(ctx, 0, 0), ctx->ddrA, ctx->dataA, ctx->ctrlA);
    mon_out("Port B: %02x DDR: %02x REG: %02x CTRL: %02x\n",
            mc6821core_peek(ctx, 1, 0), ctx->ddrB, ctx->dataB, ctx->ctrlB);

    return 0;
}
