/*
 * Nordic Semiconductor nRF52840 USBD (0x40027000) with built-in virtual
 * CDC-ACM host enumerator bridged to a QEMU chardev.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "hw/misc/nrf52_usbd.h"

/* Register offsets */
#define R_TASKS_STARTEPIN_BASE   0x004
#define R_TASKS_STARTEPOUT_BASE  0x028
#define R_TASKS_EP0RCVOUT        0x04C
#define R_TASKS_EP0STATUS        0x050
#define R_TASKS_EP0STALL         0x054

#define R_EVENTS_USBRESET        0x100
#define R_EVENTS_STARTED         0x104
#define R_EVENTS_ENDEPIN_BASE    0x108
#define R_EVENTS_EP0DATADONE     0x128
#define R_EVENTS_ENDEPOUT_BASE   0x130
#define R_EVENTS_USBEVENT        0x158
#define R_EVENTS_EP0SETUP        0x15C
#define R_EVENTS_EPDATA          0x160

#define R_EVENTCAUSE             0x400
#define R_EPDATASTATUS           0x46C
#define R_USBADDR                0x470
#define R_BMREQUESTTYPE          0x480
#define R_BREQUEST               0x484
#define R_WVALUEL                0x488
#define R_WVALUEH                0x48C
#define R_WINDEXL                0x490
#define R_WINDEXH                0x494
#define R_WLENGTHL               0x498
#define R_WLENGTHH               0x49C
#define R_SIZE_EPOUT_BASE        0x4A0

#define R_ENABLE                 0x500
#define R_USBPULLUP              0x504
#define R_EPINEN                 0x510
#define R_EPOUTEN                0x514
#define R_EPSTALL                0x518

#define R_EPIN_BASE              0x600
#define R_EPOUT_BASE             0x700
#define EP_DMA_STRIDE            0x14

#define EVENTCAUSE_READY         (1u << 11)

enum {
    ENUM_IDLE = 0,
    ENUM_GET_DEV_DESC,
    ENUM_GET_CFG_DESC,
    ENUM_SET_ADDR,
    ENUM_SET_CFG,
    ENUM_SET_DTR,
    ENUM_DONE,
};

static void nrf52_usbd_try_deliver_ep2_out(NRF52USBDState *s)
{
    uint32_t sz;

    if (s->enum_step != ENUM_DONE || !(s->epouten & (1u << 2)) ||
        !s->ep2_out_armed || s->rx_count == 0) {
        return;
    }

    sz = (s->rx_count > 64u) ? 64u : s->rx_count;
    s->ep2_out_armed = false;
    s->size_epout[2] = sz;
    s->epdatastatus |= (1u << (16u + 2u));
    s->events_epdata = 1;
}

static void nrf52_usbd_send_setup(NRF52USBDState *s, uint8_t bmReq,
                                  uint8_t bReq, uint16_t wValue,
                                  uint16_t wIndex, uint16_t wLength)
{
    s->bmrequesttype = bmReq;
    s->brequest = bReq;
    s->wvaluel = wValue & 0xFFu;
    s->wvalueh = (wValue >> 8) & 0xFFu;
    s->windexl = wIndex & 0xFFu;
    s->windexh = (wIndex >> 8) & 0xFFu;
    s->wlengthl = wLength & 0xFFu;
    s->wlengthh = (wLength >> 8) & 0xFFu;
    s->events_ep0setup = 1;
}

static void nrf52_usbd_enum_tick(void *opaque)
{
    NRF52USBDState *s = NRF52_USBD(opaque);

    if (!s->enable || !s->usbpullup) {
        return;
    }

    switch (s->enum_step) {
    case ENUM_GET_DEV_DESC:
        nrf52_usbd_send_setup(s, 0x80, 0x06, 0x0100, 0, 18);
        break;
    case ENUM_GET_CFG_DESC:
        nrf52_usbd_send_setup(s, 0x80, 0x06, 0x0200, 0, 75);
        break;
    case ENUM_SET_ADDR:
        nrf52_usbd_send_setup(s, 0x00, 0x05, 1, 0, 0);
        s->usbaddr = 1;
        break;
    case ENUM_SET_CFG:
        nrf52_usbd_send_setup(s, 0x00, 0x09, 1, 0, 0);
        break;
    case ENUM_SET_DTR:
        nrf52_usbd_send_setup(s, 0x21, 0x22, 0x0003, 0, 0);
        break;
    default:
        break;
    }
}

static int nrf52_usbd_chr_can_receive(void *opaque)
{
    NRF52USBDState *s = NRF52_USBD(opaque);

    return (int)(NRF52_USBD_RX_CAP - s->rx_count);
}

static void nrf52_usbd_chr_receive(void *opaque, const uint8_t *buf, int size)
{
    NRF52USBDState *s = NRF52_USBD(opaque);
    int i;

    for (i = 0; i < size && s->rx_count < NRF52_USBD_RX_CAP; i++) {
        s->rx_buf[s->rx_head] = buf[i];
        s->rx_head = (s->rx_head + 1u) % NRF52_USBD_RX_CAP;
        s->rx_count++;
    }
    nrf52_usbd_try_deliver_ep2_out(s);
}

static uint64_t nrf52_usbd_read(void *opaque, hwaddr offset, unsigned int size)
{
    NRF52USBDState *s = NRF52_USBD(opaque);

    if (offset >= R_EVENTS_ENDEPIN_BASE &&
        offset < R_EVENTS_ENDEPIN_BASE + 4 * NRF52_USBD_NUM_EPS) {
        return s->events_endepin[(offset - R_EVENTS_ENDEPIN_BASE) / 4];
    }
    if (offset >= R_EVENTS_ENDEPOUT_BASE &&
        offset < R_EVENTS_ENDEPOUT_BASE + 4 * NRF52_USBD_NUM_EPS) {
        return s->events_endepout[(offset - R_EVENTS_ENDEPOUT_BASE) / 4];
    }
    if (offset >= R_SIZE_EPOUT_BASE &&
        offset < R_SIZE_EPOUT_BASE + 4 * NRF52_USBD_NUM_EPS) {
        return s->size_epout[(offset - R_SIZE_EPOUT_BASE) / 4];
    }
    if (offset >= R_EPIN_BASE &&
        offset < R_EPIN_BASE + EP_DMA_STRIDE * NRF52_USBD_NUM_EPS) {
        unsigned ep = (offset - R_EPIN_BASE) / EP_DMA_STRIDE;
        unsigned reg = (offset - R_EPIN_BASE) % EP_DMA_STRIDE;
        if (reg == 0x0) { return s->epin[ep].ptr; }
        if (reg == 0x4) { return s->epin[ep].maxcnt; }
        if (reg == 0x8) { return s->epin[ep].amount; }
        return 0;
    }
    if (offset >= R_EPOUT_BASE &&
        offset < R_EPOUT_BASE + EP_DMA_STRIDE * NRF52_USBD_NUM_EPS) {
        unsigned ep = (offset - R_EPOUT_BASE) / EP_DMA_STRIDE;
        unsigned reg = (offset - R_EPOUT_BASE) % EP_DMA_STRIDE;
        if (reg == 0x0) { return s->epout[ep].ptr; }
        if (reg == 0x4) { return s->epout[ep].maxcnt; }
        if (reg == 0x8) { return s->epout[ep].amount; }
        return 0;
    }

    switch (offset) {
    case R_EVENTS_USBRESET:    return s->events_usbreset;
    case R_EVENTS_STARTED:     return s->events_started;
    case R_EVENTS_EP0DATADONE: return s->events_ep0datadone;
    case R_EVENTS_USBEVENT:    return s->events_usbevent;
    case R_EVENTS_EP0SETUP:    return s->events_ep0setup;
    case R_EVENTS_EPDATA:      return s->events_epdata;
    case R_EVENTCAUSE:         return s->eventcause;
    case R_EPDATASTATUS:       return s->epdatastatus;
    case R_USBADDR:            return s->usbaddr;
    case R_BMREQUESTTYPE:      return s->bmrequesttype;
    case R_BREQUEST:           return s->brequest;
    case R_WVALUEL:            return s->wvaluel;
    case R_WVALUEH:            return s->wvalueh;
    case R_WINDEXL:            return s->windexl;
    case R_WINDEXH:            return s->windexh;
    case R_WLENGTHL:           return s->wlengthl;
    case R_WLENGTHH:           return s->wlengthh;
    case R_ENABLE:             return s->enable;
    case R_USBPULLUP:          return s->usbpullup;
    case R_EPINEN:             return s->epinen;
    case R_EPOUTEN:            return s->epouten;
    default:
        return 0;
    }
}

static void nrf52_usbd_write(void *opaque, hwaddr offset, uint64_t value,
                             unsigned int size)
{
    NRF52USBDState *s = NRF52_USBD(opaque);
    uint32_t v = (uint32_t)value;

    if (offset >= R_TASKS_STARTEPIN_BASE &&
        offset < R_TASKS_STARTEPIN_BASE + 4 * NRF52_USBD_NUM_EPS) {
        unsigned ep = (offset - R_TASKS_STARTEPIN_BASE) / 4;
        if (v & 1u) {
            uint8_t tmp[64];
            uint32_t n = s->epin[ep].maxcnt;
            if (n > sizeof(tmp)) {
                n = sizeof(tmp);
            }
            if (n > 0) {
                address_space_read(&s->dma_as, s->epin[ep].ptr,
                                   MEMTXATTRS_UNSPECIFIED, tmp, n);
            }
            s->epin[ep].amount = n;
            s->events_started = 1;
            s->events_endepin[ep] = 1;
            if (ep == 0) {
                s->events_ep0datadone = 1;
            } else if (ep == 2) {
                if (n > 0 && qemu_chr_fe_backend_connected(&s->chr)) {
                    qemu_chr_fe_write_all(&s->chr, tmp, n);
                }
                s->epdatastatus |= (1u << 2);
                s->events_epdata = 1;
            }
        }
        return;
    }

    if (offset >= R_TASKS_STARTEPOUT_BASE &&
        offset < R_TASKS_STARTEPOUT_BASE + 4 * NRF52_USBD_NUM_EPS) {
        unsigned ep = (offset - R_TASKS_STARTEPOUT_BASE) / 4;
        if (v & 1u) {
            uint8_t tmp[64];
            uint32_t n = s->epout[ep].maxcnt;
            if (ep == 2) {
                uint32_t avail = s->size_epout[2];
                uint32_t i;
                if (n > avail) {
                    n = avail;
                }
                if (n > s->rx_count) {
                    n = s->rx_count;
                }
                if (n > sizeof(tmp)) {
                    n = sizeof(tmp);
                }
                for (i = 0; i < n; i++) {
                    tmp[i] = s->rx_buf[s->rx_tail];
                    s->rx_tail = (s->rx_tail + 1u) % NRF52_USBD_RX_CAP;
                    s->rx_count--;
                }
                if (n > 0) {
                    address_space_write(&s->dma_as, s->epout[ep].ptr,
                                        MEMTXATTRS_UNSPECIFIED, tmp, n);
                }
                s->epout[ep].amount = n;
                qemu_chr_fe_accept_input(&s->chr);
            } else {
                s->epout[ep].amount = 0;
            }
            s->events_started = 1;
            s->events_endepout[ep] = 1;
        }
        return;
    }

    if (offset >= R_EVENTS_ENDEPIN_BASE &&
        offset < R_EVENTS_ENDEPIN_BASE + 4 * NRF52_USBD_NUM_EPS) {
        s->events_endepin[(offset - R_EVENTS_ENDEPIN_BASE) / 4] = v ? 1u : 0u;
        return;
    }
    if (offset >= R_EVENTS_ENDEPOUT_BASE &&
        offset < R_EVENTS_ENDEPOUT_BASE + 4 * NRF52_USBD_NUM_EPS) {
        s->events_endepout[(offset - R_EVENTS_ENDEPOUT_BASE) / 4] = v ? 1u : 0u;
        return;
    }
    if (offset >= R_SIZE_EPOUT_BASE &&
        offset < R_SIZE_EPOUT_BASE + 4 * NRF52_USBD_NUM_EPS) {
        unsigned ep = (offset - R_SIZE_EPOUT_BASE) / 4;
        if (ep == 2 && v == 0) {
            s->size_epout[2] = 0;
            s->ep2_out_armed = true;
            nrf52_usbd_try_deliver_ep2_out(s);
        }
        return;
    }
    if (offset >= R_EPIN_BASE &&
        offset < R_EPIN_BASE + EP_DMA_STRIDE * NRF52_USBD_NUM_EPS) {
        unsigned ep = (offset - R_EPIN_BASE) / EP_DMA_STRIDE;
        unsigned reg = (offset - R_EPIN_BASE) % EP_DMA_STRIDE;
        if (reg == 0x0) { s->epin[ep].ptr = v; }
        else if (reg == 0x4) { s->epin[ep].maxcnt = v; }
        return;
    }
    if (offset >= R_EPOUT_BASE &&
        offset < R_EPOUT_BASE + EP_DMA_STRIDE * NRF52_USBD_NUM_EPS) {
        unsigned ep = (offset - R_EPOUT_BASE) / EP_DMA_STRIDE;
        unsigned reg = (offset - R_EPOUT_BASE) % EP_DMA_STRIDE;
        if (reg == 0x0) { s->epout[ep].ptr = v; }
        else if (reg == 0x4) { s->epout[ep].maxcnt = v; }
        return;
    }

    switch (offset) {
    case R_TASKS_EP0RCVOUT:
        if (v & 1u) {
            s->events_ep0datadone = 1;
        }
        break;
    case R_TASKS_EP0STATUS:
        if (v & 1u && s->enum_step >= ENUM_GET_DEV_DESC &&
            s->enum_step < ENUM_DONE) {
            s->enum_step++;
            if (s->enum_step < ENUM_DONE) {
                timer_mod_ns(&s->enum_timer,
                             qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 1000000);
            } else {
                nrf52_usbd_try_deliver_ep2_out(s);
            }
        }
        break;
    case R_TASKS_EP0STALL:
        break;
    case R_EVENTS_USBRESET:    s->events_usbreset = v ? 1u : 0u; break;
    case R_EVENTS_STARTED:     s->events_started = v ? 1u : 0u; break;
    case R_EVENTS_EP0DATADONE: s->events_ep0datadone = v ? 1u : 0u; break;
    case R_EVENTS_USBEVENT:    s->events_usbevent = v ? 1u : 0u; break;
    case R_EVENTS_EP0SETUP:    s->events_ep0setup = v ? 1u : 0u; break;
    case R_EVENTS_EPDATA:      s->events_epdata = v ? 1u : 0u; break;
    case R_EVENTCAUSE:         s->eventcause &= ~v; break;
    case R_EPDATASTATUS:       s->epdatastatus &= ~v; break;
    case R_ENABLE:
        s->enable = v & 1u;
        if (s->enable) {
            s->eventcause |= EVENTCAUSE_READY;
        } else {
            timer_del(&s->enum_timer);
            s->enum_step = ENUM_IDLE;
            s->ep2_out_armed = false;
        }
        break;
    case R_USBPULLUP:
        s->usbpullup = v & 1u;
        if (s->usbpullup && s->enable && s->enum_step == ENUM_IDLE) {
            s->enum_step = ENUM_GET_DEV_DESC;
            timer_mod_ns(&s->enum_timer,
                         qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 5000000);
        } else if (!s->usbpullup) {
            timer_del(&s->enum_timer);
            s->enum_step = ENUM_IDLE;
            s->ep2_out_armed = false;
        }
        break;
    case R_EPINEN:  s->epinen = v; break;
    case R_EPOUTEN: s->epouten = v; break;
    case R_EPSTALL: break;
    default:
        qemu_log_mask(LOG_UNIMP,
                      "nrf52_usbd: write 0x%" HWADDR_PRIx " <- 0x%x\n",
                      offset, v);
        break;
    }
}

static const MemoryRegionOps nrf52_usbd_ops = {
    .read = nrf52_usbd_read,
    .write = nrf52_usbd_write,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

static void nrf52_usbd_reset(DeviceState *dev)
{
    NRF52USBDState *s = NRF52_USBD(dev);

    timer_del(&s->enum_timer);
    s->enable = 0;
    s->usbpullup = 0;
    s->epinen = 1;
    s->epouten = 1;
    s->eventcause = 0;
    s->epdatastatus = 0;
    s->usbaddr = 0;
    s->events_usbreset = 0;
    s->events_started = 0;
    memset(s->events_endepin, 0, sizeof(s->events_endepin));
    s->events_ep0datadone = 0;
    memset(s->events_endepout, 0, sizeof(s->events_endepout));
    s->events_usbevent = 0;
    s->events_ep0setup = 0;
    s->events_epdata = 0;
    memset(s->size_epout, 0, sizeof(s->size_epout));
    memset(s->epin, 0, sizeof(s->epin));
    memset(s->epout, 0, sizeof(s->epout));
    s->enum_step = ENUM_IDLE;
    s->ep2_out_armed = false;
    s->rx_head = s->rx_tail = s->rx_count = 0;
}

void nrf52_usbd_set_chardev(NRF52USBDState *s, Chardev *chr, Error **errp)
{
    if (!qemu_chr_fe_init(&s->chr, chr, errp)) {
        return;
    }
    qemu_chr_fe_set_handlers(&s->chr, nrf52_usbd_chr_can_receive,
                             nrf52_usbd_chr_receive, NULL, NULL,
                             s, NULL, true);
}

static void nrf52_usbd_realize(DeviceState *dev, Error **errp)
{
    NRF52USBDState *s = NRF52_USBD(dev);

    if (!s->dma_memory) {
        error_setg(errp, "nrf52_usbd: memory link property must be set");
        return;
    }
    address_space_init(&s->dma_as, s->dma_memory, "nrf52_usbd.dma");
    qemu_chr_fe_set_handlers(&s->chr, nrf52_usbd_chr_can_receive,
                             nrf52_usbd_chr_receive, NULL, NULL,
                             s, NULL, true);
}

static void nrf52_usbd_init(Object *obj)
{
    NRF52USBDState *s = NRF52_USBD(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->mmio, obj, &nrf52_usbd_ops, s,
                          "nrf52_soc.usbd", NRF52_USBD_SIZE);
    sysbus_init_mmio(sbd, &s->mmio);
    sysbus_init_irq(sbd, &s->irq);
    timer_init_ns(&s->enum_timer, QEMU_CLOCK_VIRTUAL, nrf52_usbd_enum_tick, s);
}

static void nrf52_usbd_finalize(Object *obj)
{
    NRF52USBDState *s = NRF52_USBD(obj);

    timer_del(&s->enum_timer);
}

static const Property nrf52_usbd_properties[] = {
    DEFINE_PROP_CHR("chardev", NRF52USBDState, chr),
    DEFINE_PROP_LINK("memory", NRF52USBDState, dma_memory,
                     TYPE_MEMORY_REGION, MemoryRegion *),
};

static void nrf52_usbd_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = nrf52_usbd_realize;
    device_class_set_legacy_reset(dc, nrf52_usbd_reset);
    device_class_set_props(dc, nrf52_usbd_properties);
}

static const TypeInfo nrf52_usbd_info = {
    .name = TYPE_NRF52_USBD,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(NRF52USBDState),
    .instance_init = nrf52_usbd_init,
    .instance_finalize = nrf52_usbd_finalize,
    .class_init = nrf52_usbd_class_init,
};

static void nrf52_usbd_register_types(void)
{
    type_register_static(&nrf52_usbd_info);
}

type_init(nrf52_usbd_register_types)
