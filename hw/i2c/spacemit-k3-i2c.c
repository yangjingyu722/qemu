/*
 * SpacemiT K3 I2C controller
 *
 * Copyright (c) 2026 Process Mission
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Only master-mode transfers through the IDBR are modelled, and each byte
 * completes within the MMIO write that triggers it.  Slave mode, high-speed
 * mode and the FIFO block at 0x20..0x34 are not implemented yet.
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/i2c/spacemit-k3-i2c.h"
#include "migration/vmstate.h"

#define K3_I2C_ICR              0x00
#define K3_I2C_ISR              0x04
#define K3_I2C_ISAR             0x08
#define K3_I2C_IDBR             0x0c
#define K3_I2C_ILCR             0x10
#define K3_I2C_IWCR             0x14
#define K3_I2C_IRCR             0x18
#define K3_I2C_IBMR             0x1c

#define K3_I2C_ICR_START        BIT(0)
#define K3_I2C_ICR_STOP         BIT(1)
#define K3_I2C_ICR_ACKNAK       BIT(2)
#define K3_I2C_ICR_TB           BIT(3)
#define K3_I2C_ICR_UR           BIT(10)
#define K3_I2C_ICR_RSTREQ       BIT(11)
#define K3_I2C_ICR_MA           BIT(12)
/*
 * SCLE is retained in ICR; physical SCL clock generation is not modelled, so
 * master-mode transfers are gated only on IUE.
 */
#define K3_I2C_ICR_SCLE         BIT(13)
#define K3_I2C_ICR_IUE          BIT(14)
#define K3_I2C_ICR_RSVD         BIT(15)
#define K3_I2C_ICR_ALDIE        BIT(18)
#define K3_I2C_ICR_ITEIE        BIT(19)
#define K3_I2C_ICR_DRFIE        BIT(20)
#define K3_I2C_ICR_BEIE         BIT(22)
#define K3_I2C_ICR_SADIE        BIT(23)
#define K3_I2C_ICR_SSDIE        BIT(24)
#define K3_I2C_ICR_MSDIE        BIT(25)
#define K3_I2C_ICR_MSDE         BIT(26)
#define K3_I2C_ICR_TXDONEIE     BIT(27)
#define K3_I2C_ICR_TXEIE        BIT(28)
#define K3_I2C_ICR_RXHFIE       BIT(29)
#define K3_I2C_ICR_RXFIE        BIT(30)
#define K3_I2C_ICR_RXOVIE       BIT(31)

/* Command bits are dropped while the unit is disabled. */
#define K3_I2C_ICR_CMD_MASK     (K3_I2C_ICR_START | K3_I2C_ICR_STOP | \
                                 K3_I2C_ICR_ACKNAK | K3_I2C_ICR_TB | \
                                 K3_I2C_ICR_MA)

#define K3_I2C_ISR_RWM          BIT(13)
#define K3_I2C_ISR_ACKNAK       BIT(14)
#define K3_I2C_ISR_UB           BIT(15)
/* IBB and EBB report activity of other masters, which are not modelled. */
#define K3_I2C_ISR_ITE          BIT(19)
#define K3_I2C_ISR_IRF          BIT(20)
#define K3_I2C_ISR_GCAD         BIT(21)
#define K3_I2C_ISR_BED          BIT(22)
#define K3_I2C_ISR_MSD          BIT(26)

/* Interrupt enables that pair with the status bit at the same position. */
#define K3_I2C_IRQ_LEVEL_MASK   (K3_I2C_ICR_ALDIE | K3_I2C_ICR_ITEIE | \
                                 K3_I2C_ICR_DRFIE | K3_I2C_ICR_BEIE | \
                                 K3_I2C_ICR_SADIE | K3_I2C_ICR_SSDIE | \
                                 K3_I2C_ICR_TXDONEIE | K3_I2C_ICR_TXEIE | \
                                 K3_I2C_ICR_RXHFIE | K3_I2C_ICR_RXFIE | \
                                 K3_I2C_ICR_RXOVIE)

/*
 * ISR bits 31:18 clear on a write of 1, except for reserved bit 25.  GCAD and
 * MSD have no interrupt enable at the same position, so they are not part of
 * K3_I2C_IRQ_LEVEL_MASK.
 */
#define K3_I2C_ISR_W1C_MASK     (K3_I2C_IRQ_LEVEL_MASK | \
                                 K3_I2C_ISR_GCAD | K3_I2C_ISR_MSD)
#define K3_I2C_ISAR_MASK        0x7f
#define K3_I2C_IDBR_MASK        0xff
#define K3_I2C_IWCR_MASK        0x7fff
#define K3_I2C_IRCR_MASK        0xff

#define K3_I2C_IBMR_SDA         BIT(0)
#define K3_I2C_IBMR_SCL         BIT(1)

/* Reset values from the K3 user manual, section 14.7.4. */
#define K3_I2C_ICR_RESET        0x200
#define K3_I2C_ILCR_RESET       UINT32_C(0x082cbb56)
#define K3_I2C_IWCR_RESET       0x143a
#define K3_I2C_IRCR_RESET       0x9

static void spacemit_k3_i2c_update_irq(SpacemitK3I2CState *s)
{
    uint32_t level = s->icr & s->isr & K3_I2C_IRQ_LEVEL_MASK;

    /* ICR[MSDIE] has no status bit at the same position as ISR[MSD]. */
    if ((s->icr & K3_I2C_ICR_MSDIE) && (s->isr & K3_I2C_ISR_MSD)) {
        level |= K3_I2C_ISR_MSD;
    }

    qemu_set_irq(s->irq, !!level);
}

static void spacemit_k3_i2c_reset_registers(SpacemitK3I2CState *s)
{
    s->icr = K3_I2C_ICR_RESET;
    s->isr = 0;
    s->isar = 0;
    s->idbr = 0;
    s->ilcr = K3_I2C_ILCR_RESET;
    s->iwcr = K3_I2C_IWCR_RESET;
    s->ircr = K3_I2C_IRCR_RESET;
    s->current_addr = 0;
}

static void spacemit_k3_i2c_end_transfer(SpacemitK3I2CState *s)
{
    i2c_end_transfer(s->bus);
    s->isr &= ~(K3_I2C_ISR_UB | K3_I2C_ISR_RWM);
    s->current_addr = 0;
}

/* STOP and master abort release the bus and report the Stop condition. */
static void spacemit_k3_i2c_stop(SpacemitK3I2CState *s)
{
    if (s->isr & K3_I2C_ISR_UB) {
        spacemit_k3_i2c_end_transfer(s);
        if (s->icr & K3_I2C_ICR_MSDE) {
            s->isr |= K3_I2C_ISR_MSD;
        }
    }
}

/*
 * START with TB sends the 7-bit address with the direction in bit 0.
 * Returns false when the address was NAKed.
 */
static bool spacemit_k3_i2c_start(SpacemitK3I2CState *s, uint8_t address)
{
    uint8_t target = address >> 1;
    bool recv = address & 1;

    /* The I2C core requires FINISH before it can select a different target. */
    if ((s->isr & K3_I2C_ISR_UB) && target != s->current_addr) {
        i2c_end_transfer(s->bus);
    }

    if (i2c_start_transfer(s->bus, target, recv)) {
        /*
         * A NAKed address aborts the transaction with a Stop condition.
         * Initial address NAKs (UB == 0) leave MSD clear; repeated-START
         * NAKs abort an active transaction and report MSD when MSDE is set.
         */
        if (s->isr & K3_I2C_ISR_UB) {
            spacemit_k3_i2c_stop(s);
        } else {
            spacemit_k3_i2c_end_transfer(s);
        }
        s->isr |= K3_I2C_ISR_BED | K3_I2C_ISR_ACKNAK;
        return false;
    }

    s->current_addr = target;
    s->isr |= K3_I2C_ISR_UB | K3_I2C_ISR_ITE;
    if (recv) {
        s->isr |= K3_I2C_ISR_RWM;
    } else {
        s->isr &= ~K3_I2C_ISR_RWM;
    }
    s->isr &= ~K3_I2C_ISR_ACKNAK;
    return true;
}

/*
 * TB without START sends one byte, or receives one into IDBR.
 * Returns false when a sent byte was NAKed.
 */
static bool spacemit_k3_i2c_transfer_byte(SpacemitK3I2CState *s, uint8_t data)
{
    if (s->isr & K3_I2C_ISR_RWM) {
        uint8_t byte = i2c_recv(s->bus);

        if (s->icr & K3_I2C_ICR_ACKNAK) {
            i2c_nack(s->bus);
        }
        s->idbr = byte;
        s->isr |= K3_I2C_ISR_IRF;
        /* A master-receive NAK is not a bus error. */
        s->isr &= ~K3_I2C_ISR_ACKNAK;
        if (s->icr & K3_I2C_ICR_ACKNAK) {
            s->isr |= K3_I2C_ISR_ACKNAK;
        }
        return true;
    }

    /*
     * A NAKed byte aborts the transaction with an automatic Stop condition.
     * Only BED (and MSD if enabled) is reported for it, so ITE stays clear.
     */
    if (i2c_send(s->bus, data)) {
        spacemit_k3_i2c_stop(s);
        s->isr |= K3_I2C_ISR_BED | K3_I2C_ISR_ACKNAK;
        return false;
    }
    s->isr |= K3_I2C_ISR_ITE;
    s->isr &= ~K3_I2C_ISR_ACKNAK;
    return true;
}

static void spacemit_k3_i2c_write_icr(SpacemitK3I2CState *s, uint64_t value)
{
    uint32_t val = value & ~K3_I2C_ICR_RSVD;

    if (val & K3_I2C_ICR_UR) {
        /*
         * A software unit reset keeps the slave address in ISAR.  For
         * simplicity the reset completes immediately and returns ICR to its
         * reset value rather than latching UR until software writes 0.
         */
        uint32_t isar = s->isar;

        i2c_end_transfer(s->bus);
        spacemit_k3_i2c_reset_registers(s);
        s->isar = isar;
        spacemit_k3_i2c_update_irq(s);
        return;
    }

    /* ICR[I2C_BUS_RESET_REQ] clears itself once the bus reset is done. */
    s->icr = val & ~K3_I2C_ICR_RSTREQ;
    if (val & K3_I2C_ICR_RSTREQ) {
        spacemit_k3_i2c_end_transfer(s);
    }

    if (!(val & K3_I2C_ICR_IUE)) {
        /* A disabled unit does not master any transaction. */
        s->icr &= ~K3_I2C_ICR_CMD_MASK;
        if (s->isr & K3_I2C_ISR_UB) {
            spacemit_k3_i2c_end_transfer(s);
        }
    } else if (val & K3_I2C_ICR_MA) {
        /* Master abort sends a Stop without transmitting a byte. */
        spacemit_k3_i2c_stop(s);
        /* MA clears once executed, so a later TB does not abort again. */
        s->icr &= ~K3_I2C_ICR_MA;
    } else if (val & K3_I2C_ICR_START) {
        if (val & K3_I2C_ICR_TB) {
            if (spacemit_k3_i2c_start(s, s->idbr) &&
                (val & K3_I2C_ICR_STOP)) {
                spacemit_k3_i2c_stop(s);
            }
        }
    } else if (val & K3_I2C_ICR_TB) {
        if (s->isr & K3_I2C_ISR_UB) {
            if (spacemit_k3_i2c_transfer_byte(s, s->idbr) &&
                (val & K3_I2C_ICR_STOP)) {
                spacemit_k3_i2c_stop(s);
            }
        }
    }

    /*
     * TB clears once the byte is sent or received.  A TB that found no
     * transaction to advance is dropped the same way, so it never reads back
     * as 1.  STOP without TB only takes effect with a subsequent TB; sending
     * a Stop without a byte uses ICR[MA].
     */
    s->icr &= ~K3_I2C_ICR_TB;
    spacemit_k3_i2c_update_irq(s);
}

static uint64_t spacemit_k3_i2c_read(void *opaque, hwaddr addr,
                                     unsigned int size)
{
    SpacemitK3I2CState *s = SPACEMIT_K3_I2C(opaque);

    switch (addr) {
    case K3_I2C_ICR:
        return s->icr;
    case K3_I2C_ISR:
        return s->isr;
    case K3_I2C_ISAR:
        return s->isar;
    case K3_I2C_IDBR:
        return s->idbr;
    case K3_I2C_ILCR:
        return s->ilcr;
    case K3_I2C_IWCR:
        return s->iwcr;
    case K3_I2C_IRCR:
        return s->ircr;
    case K3_I2C_IBMR:
        /*
         * A byte finishes with the write that triggers it, so software never
         * observes the lines driven low and both of them read back high.
         */
        return K3_I2C_IBMR_SCL | K3_I2C_IBMR_SDA;
    default:
        qemu_log_mask(LOG_UNIMP,
                      "%s: unimplemented read at offset 0x%" HWADDR_PRIx "\n",
                      __func__, addr);
        return 0;
    }
}

static void spacemit_k3_i2c_write(void *opaque, hwaddr addr, uint64_t value,
                                  unsigned int size)
{
    SpacemitK3I2CState *s = SPACEMIT_K3_I2C(opaque);

    switch (addr) {
    case K3_I2C_ICR:
        spacemit_k3_i2c_write_icr(s, value);
        break;
    case K3_I2C_ISR:
        /* Interrupt status bits clear on a write of 1. */
        s->isr &= ~(value & K3_I2C_ISR_W1C_MASK);
        spacemit_k3_i2c_update_irq(s);
        break;
    case K3_I2C_ISAR:
        s->isar = value & K3_I2C_ISAR_MASK;
        break;
    case K3_I2C_IDBR:
        s->idbr = value & K3_I2C_IDBR_MASK;
        break;
    case K3_I2C_ILCR:
        s->ilcr = value;
        break;
    case K3_I2C_IWCR:
        s->iwcr = value & K3_I2C_IWCR_MASK;
        break;
    case K3_I2C_IRCR:
        s->ircr = value & K3_I2C_IRCR_MASK;
        break;
    case K3_I2C_IBMR:
        qemu_log_mask(LOG_GUEST_ERROR,
                      "%s: write to read-only IBMR\n", __func__);
        break;
    default:
        qemu_log_mask(LOG_UNIMP,
                      "%s: unimplemented write at offset 0x%" HWADDR_PRIx
                      "\n", __func__, addr);
        break;
    }
}

static const MemoryRegionOps spacemit_k3_i2c_ops = {
    .read = spacemit_k3_i2c_read,
    .write = spacemit_k3_i2c_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

static void spacemit_k3_i2c_reset_hold(Object *obj, ResetType type)
{
    SpacemitK3I2CState *s = SPACEMIT_K3_I2C(obj);

    i2c_end_transfer(s->bus);
    spacemit_k3_i2c_reset_registers(s);
    spacemit_k3_i2c_update_irq(s);
}

/* The interrupt line is not migrated, so drive it again from the registers. */
static int spacemit_k3_i2c_post_load(void *opaque, int version_id)
{
    SpacemitK3I2CState *s = SPACEMIT_K3_I2C(opaque);

    spacemit_k3_i2c_update_irq(s);
    return 0;
}

static const VMStateDescription vmstate_spacemit_k3_i2c = {
    .name = TYPE_SPACEMIT_K3_I2C,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = spacemit_k3_i2c_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(icr, SpacemitK3I2CState),
        VMSTATE_UINT32(isr, SpacemitK3I2CState),
        VMSTATE_UINT32(isar, SpacemitK3I2CState),
        VMSTATE_UINT32(idbr, SpacemitK3I2CState),
        VMSTATE_UINT32(ilcr, SpacemitK3I2CState),
        VMSTATE_UINT32(iwcr, SpacemitK3I2CState),
        VMSTATE_UINT32(ircr, SpacemitK3I2CState),
        VMSTATE_UINT8(current_addr, SpacemitK3I2CState),
        VMSTATE_END_OF_LIST(),
    },
};

static const Property spacemit_k3_i2c_properties[] = {
    DEFINE_PROP_STRING("bus-name", SpacemitK3I2CState, bus_name),
};

static void spacemit_k3_i2c_realize(DeviceState *dev, Error **errp)
{
    SpacemitK3I2CState *s = SPACEMIT_K3_I2C(dev);

    s->bus = i2c_init_bus(dev, s->bus_name ?: "i2c-bus");

    memory_region_init_io(&s->iomem, OBJECT(dev), &spacemit_k3_i2c_ops, s,
                          TYPE_SPACEMIT_K3_I2C,
                          SPACEMIT_K3_I2C_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(dev), &s->irq);
}

static void spacemit_k3_i2c_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    ResettableClass *rc = RESETTABLE_CLASS(oc);

    rc->phases.hold = spacemit_k3_i2c_reset_hold;
    dc->realize = spacemit_k3_i2c_realize;
    dc->vmsd = &vmstate_spacemit_k3_i2c;
    dc->desc = "SpacemiT K3 I2C controller";
    device_class_set_props(dc, spacemit_k3_i2c_properties);
}

static const TypeInfo spacemit_k3_i2c_type_info = {
    .name = TYPE_SPACEMIT_K3_I2C,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(SpacemitK3I2CState),
    .class_init = spacemit_k3_i2c_class_init,
};

static void spacemit_k3_i2c_register_types(void)
{
    type_register_static(&spacemit_k3_i2c_type_info);
}

type_init(spacemit_k3_i2c_register_types)
