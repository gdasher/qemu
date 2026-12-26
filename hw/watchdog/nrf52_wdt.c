/*
 * Nordic Semiconductor nRF52 Watchdog Timer (WDT, 0x40010000)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/watchdog/nrf52_wdt.h"
#include "system/runstate.h"

#define R_TASKS_START       0x000
#define R_EVENTS_TIMEOUT    0x100
#define R_INTENSET          0x304
#define R_INTENCLR          0x308
#define R_RUNSTATUS         0x400
#define R_REQSTATUS         0x404
#define R_CRV               0x504
#define R_RREN              0x508
#define R_CONFIG            0x50C
#define R_RR_START          0x600
#define R_RR_END            0x61C

#define WDT_RELOAD_MAGIC    0x6E524635u
#define WDT_LFCLK_HZ        32768u

static void nrf52_wdt_rearm(NRF52WDTState *s)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    int64_t period_ns = muldiv64((uint64_t)s->crv + 1u,
                                 NANOSECONDS_PER_SECOND, WDT_LFCLK_HZ);
    s->reqstatus = s->rren;
    timer_mod_ns(&s->timer, now + period_ns);
}

static void nrf52_wdt_update_irq(NRF52WDTState *s)
{
    qemu_set_irq(s->irq, (s->events_timeout && (s->inten & 1u)) ? 1 : 0);
}

static void nrf52_wdt_expire(void *opaque)
{
    NRF52WDTState *s = NRF52_WDT(opaque);

    s->events_timeout = 1;
    nrf52_wdt_update_irq(s);
    qemu_system_reset_request(SHUTDOWN_CAUSE_GUEST_RESET);
}

static uint64_t nrf52_wdt_read(void *opaque, hwaddr offset, unsigned int size)
{
    NRF52WDTState *s = NRF52_WDT(opaque);

    switch (offset) {
    case R_EVENTS_TIMEOUT:
        return s->events_timeout;
    case R_INTENSET:
    case R_INTENCLR:
        return s->inten;
    case R_RUNSTATUS:
        return s->running ? 1u : 0u;
    case R_REQSTATUS:
        return s->reqstatus;
    case R_CRV:
        return s->crv;
    case R_RREN:
        return s->rren;
    case R_CONFIG:
        return s->config;
    default:
        qemu_log_mask(LOG_UNIMP,
                      "nrf52_wdt: read 0x%" HWADDR_PRIx "\n", offset);
        return 0;
    }
}

static void nrf52_wdt_write(void *opaque, hwaddr offset, uint64_t value,
                            unsigned int size)
{
    NRF52WDTState *s = NRF52_WDT(opaque);

    switch (offset) {
    case R_TASKS_START:
        if ((value & 1u) && !s->running) {
            s->running = true;
            nrf52_wdt_rearm(s);
        }
        break;
    case R_EVENTS_TIMEOUT:
        s->events_timeout = value ? 1u : 0u;
        nrf52_wdt_update_irq(s);
        break;
    case R_INTENSET:
        s->inten |= (uint32_t)value & 1u;
        nrf52_wdt_update_irq(s);
        break;
    case R_INTENCLR:
        s->inten &= ~((uint32_t)value & 1u);
        nrf52_wdt_update_irq(s);
        break;
    case R_CRV:
        if (!s->running) {
            s->crv = (uint32_t)value;
        }
        break;
    case R_RREN:
        if (!s->running) {
            s->rren = (uint32_t)value & 0xFFu;
        }
        break;
    case R_CONFIG:
        if (!s->running) {
            s->config = (uint32_t)value;
        }
        break;
    case R_RR_START ... R_RR_END:
        if (s->running && value == WDT_RELOAD_MAGIC) {
            unsigned idx = (offset - R_RR_START) / 4u;
            if (s->rren & (1u << idx)) {
                s->reqstatus &= ~(1u << idx);
                if (s->reqstatus == 0) {
                    nrf52_wdt_rearm(s);
                }
            }
        }
        break;
    default:
        qemu_log_mask(LOG_UNIMP,
                      "nrf52_wdt: write 0x%" HWADDR_PRIx " <- 0x%"
                      PRIx64 "\n", offset, value);
        break;
    }
}

static const MemoryRegionOps nrf52_wdt_ops = {
    .read = nrf52_wdt_read,
    .write = nrf52_wdt_write,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

static void nrf52_wdt_reset(DeviceState *dev)
{
    NRF52WDTState *s = NRF52_WDT(dev);

    timer_del(&s->timer);
    s->running = false;
    s->events_timeout = 0;
    s->inten = 0;
    s->crv = 0xFFFFFFFFu;
    s->rren = 1u;
    s->config = 1u;
    s->reqstatus = 1u;
}

static void nrf52_wdt_init(Object *obj)
{
    NRF52WDTState *s = NRF52_WDT(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->mmio, obj, &nrf52_wdt_ops, s,
                          "nrf52_soc.wdt", NRF52_WDT_SIZE);
    sysbus_init_mmio(sbd, &s->mmio);
    sysbus_init_irq(sbd, &s->irq);
    timer_init_ns(&s->timer, QEMU_CLOCK_VIRTUAL, nrf52_wdt_expire, s);
}

static void nrf52_wdt_finalize(Object *obj)
{
    NRF52WDTState *s = NRF52_WDT(obj);

    timer_del(&s->timer);
}

static void nrf52_wdt_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, nrf52_wdt_reset);
}

static const TypeInfo nrf52_wdt_info = {
    .name = TYPE_NRF52_WDT,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(NRF52WDTState),
    .instance_init = nrf52_wdt_init,
    .instance_finalize = nrf52_wdt_finalize,
    .class_init = nrf52_wdt_class_init,
};

static void nrf52_wdt_register_types(void)
{
    type_register_static(&nrf52_wdt_info);
}

type_init(nrf52_wdt_register_types)
