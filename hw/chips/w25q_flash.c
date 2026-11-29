/*
 * SPI NOR Flash model (W25Q128JV default; also W25Q256JV / S25FL512S)
 *
 * Models JEDEC ID (0x9F), Status1 (0x05), WREN/WRDI (0x06/0x04),
 * Read (0x03/0x13), Page Program (0x02/0x12) with page-wrap and NOR 1->0
 * physics tracking, Sector Erase (0x20/0x21/0xDC), and Deep Power-Down
 * (0xB9/0xAB).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "hw/core/qdev-properties.h"
#include "hw/chips/w25q_flash.h"

static int w25q_cs(SSIPeripheral *dev, bool select)
{
    W25QFlashState *s = W25Q_FLASH(dev);

    /* ssi.c passes select=true when CS pin matches cs_polarity (active LOW -> cs=0),
     * wait: ssi_cs_default in QEMU sets dev->cs = !level (for SSI_CS_LOW) and calls
     * set_cs(dev, !dev->cs) -> so select == false means SELECTED! Let's check dev->cs. */
    bool now_selected = !select;
    if (now_selected && !s->selected) {
        s->cmd      = 0;
        s->byte_idx = 0;
        s->addr     = 0;
    } else if (!now_selected && s->selected) {
        if (s->cmd == 0x02 || s->cmd == 0x12) {
            s->wel = false;
        }
    }
    s->selected = now_selected;
    return 0;
}

static uint32_t w25q_transfer(SSIPeripheral *dev, uint32_t tx)
{
    W25QFlashState *s = W25Q_FLASH(dev);
    uint8_t b = (uint8_t)(tx & 0xFFu);

    if (!s->selected || !s->storage) {
        return 0xFF;
    }

    if (s->byte_idx == 0) {
        s->cmd = b;
        s->byte_idx = 1;
        if (s->in_dpd) {
            if (s->cmd == 0xAB) {
                s->in_dpd = false;
            }
            return 0xFF;
        }
        if (s->cmd == 0x06) {
            s->wel = true;
        } else if (s->cmd == 0x04) {
            s->wel = false;
        } else if (s->cmd == 0xB9 && s->has_dpd) {
            s->in_dpd = true;
        } else if (s->cmd == 0x02 || s->cmd == 0x12) {
            s->program_count++;
        }
        return 0xFF;
    }

    if (s->in_dpd) {
        s->byte_idx++;
        return 0xFF;
    }

    uint32_t idx = s->byte_idx++;
    uint8_t ret = 0xFF;

    switch (s->cmd) {
    case 0x9F: /* Read JEDEC ID */
        if (idx == 1) ret = s->jedec_mfr;
        else if (idx == 2) ret = s->jedec_type;
        else if (idx == 3) ret = s->jedec_cap;
        break;

    case 0x05: /* Read Status Register 1 (BUSY=0, WEL=bit1) */
        ret = s->wel ? 0x02 : 0x00;
        break;

    case 0x03: /* Read Data (3-byte) */
    case 0x13: /* Read Data (4-byte) */ {
        uint32_t ab = (s->cmd == 0x13) ? 4 : 3;
        if (idx <= ab) {
            s->addr = (s->addr << 8) | b;
        } else {
            uint32_t a = s->addr++;
            if (a < s->size_bytes) {
                ret = s->storage[a];
            }
        }
        break;
    }

    case 0x02: /* Page Program (3-byte) */
    case 0x12: /* Page Program (4-byte) */ {
        uint32_t ab = (s->cmd == 0x12) ? 4 : 3;
        if (idx <= ab) {
            s->addr = (s->addr << 8) | b;
            if (idx == ab) {
                s->page_base = s->addr & ~(s->page_size - 1u);
                s->page_off  = s->addr & (s->page_size - 1u);
            }
        } else if (s->wel) {
            uint32_t a = s->page_base + s->page_off;
            s->page_off = (s->page_off + 1u) & (s->page_size - 1u);
            if (a < s->size_bytes) {
                if ((~s->storage[a] & b) != 0) {
                    s->nor_violations++;
                }
                s->storage[a] &= b;
            }
        }
        break;
    }

    case 0x20: /* 4 KB Sector Erase (3-byte) */
    case 0x21: /* 4 KB Sector Erase (4-byte) */
    case 0xDC: /* 256 KB Sector Erase (4-byte) */ {
        uint32_t ab = (s->cmd == 0x20) ? 3 : 4;
        if (idx <= ab) {
            s->addr = (s->addr << 8) | b;
            if (idx == ab && s->wel) {
                uint32_t base = s->addr & ~(s->sector_size - 1u);
                if (base + s->sector_size <= s->size_bytes) {
                    memset(&s->storage[base], 0xFF, s->sector_size);
                }
                s->erase_count++;
                s->wel = false;
            }
        }
        break;
    }

    default:
        break;
    }

    return ret;
}

static void w25q_reset(DeviceState *dev)
{
    W25QFlashState *s = W25Q_FLASH(dev);
    s->in_dpd   = false;
    s->wel      = false;
    s->selected = false;
    s->cmd      = 0;
    s->byte_idx = 0;
}

static void w25q_realize(SSIPeripheral *dev, Error **errp)
{
    W25QFlashState *s = W25Q_FLASH(dev);
    s->storage = g_malloc(s->size_bytes);
    memset(s->storage, 0xFF, s->size_bytes);
}

static const Property w25q_properties[] = {
    DEFINE_PROP_UINT32("size-bytes",  W25QFlashState, size_bytes,  16u * 1024u * 1024u),
    DEFINE_PROP_UINT32("sector-size", W25QFlashState, sector_size, 4096u),
    DEFINE_PROP_UINT32("page-size",   W25QFlashState, page_size,   256u),
    DEFINE_PROP_UINT8("addr-bytes",   W25QFlashState, addr_bytes,  3),
    DEFINE_PROP_UINT8("jedec-mfr",    W25QFlashState, jedec_mfr,   0xEF),
    DEFINE_PROP_UINT8("jedec-type",   W25QFlashState, jedec_type,  0x40),
    DEFINE_PROP_UINT8("jedec-cap",    W25QFlashState, jedec_cap,   0x18),
    DEFINE_PROP_BOOL("has-dpd",       W25QFlashState, has_dpd,     true),
};

static void w25q_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    SSIPeripheralClass *k = SSI_PERIPHERAL_CLASS(oc);

    k->realize     = w25q_realize;
    k->transfer    = w25q_transfer;
    k->set_cs      = w25q_cs;
    k->cs_polarity = SSI_CS_LOW;
    device_class_set_legacy_reset(dc, w25q_reset);
    device_class_set_props(dc, w25q_properties);
}

static const TypeInfo w25q_info = {
    .name          = TYPE_W25Q_FLASH,
    .parent        = TYPE_SSI_PERIPHERAL,
    .instance_size = sizeof(W25QFlashState),
    .class_init    = w25q_class_init,
};

static void w25q_register_types(void)
{
    type_register_static(&w25q_info);
}

type_init(w25q_register_types)
