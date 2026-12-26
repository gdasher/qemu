/*
 * Nordic Semiconductor nRF52 CLOCK + POWER + APPROTECT (0x40000000)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/nrf52_clock_power.h"

#define R_TASKS_HFCLKSTART      0x000
#define R_TASKS_HFCLKSTOP       0x004
#define R_TASKS_LFCLKSTART      0x008
#define R_TASKS_LFCLKSTOP       0x00C
#define R_EVENTS_HFCLKSTARTED   0x100
#define R_EVENTS_LFCLKSTARTED   0x104
#define R_POWER_RESETREAS       0x400
#define R_CLOCK_HFCLKSTAT       0x40C
#define R_CLOCK_LFCLKSTAT       0x418
#define R_POWER_USBREGSTATUS    0x438
#define R_CLOCK_LFCLKSRC        0x518
#define R_POWER_GPREGRET        0x51C
#define R_POWER_GPREGRET2       0x520
#define R_APPROTECT_DISABLE     0x558

static uint64_t nrf52_cp_read(void *opaque, hwaddr offset, unsigned int size)
{
    NRF52ClockPowerState *s = NRF52_CLOCK_POWER(opaque);

    switch (offset) {
    case R_EVENTS_HFCLKSTARTED:
        return s->events_hfclkstarted;
    case R_EVENTS_LFCLKSTARTED:
        return s->events_lfclkstarted;
    case R_POWER_RESETREAS:
        return s->resetreas;
    case R_CLOCK_HFCLKSTAT:
        /* bit 16 = STATE (running), bit 0 = SRC (1 = Xtal) */
        return s->hfclk_running ? ((1u << 16) | 1u) : 0u;
    case R_CLOCK_LFCLKSTAT:
        return s->lfclk_running ? ((1u << 16) | (s->lfclksrc & 3u)) : 0u;
    case R_POWER_USBREGSTATUS:
        return s->vbus_present ? 0x3u : 0u;
    case R_CLOCK_LFCLKSRC:
        return s->lfclksrc;
    case R_POWER_GPREGRET:
        return s->gpregret;
    case R_POWER_GPREGRET2:
        return s->gpregret2;
    case R_APPROTECT_DISABLE:
        return s->approtect_disable;
    default:
        qemu_log_mask(LOG_UNIMP,
                      "nrf52_clock_power: read 0x%" HWADDR_PRIx "\n", offset);
        return 0;
    }
}

static void nrf52_cp_write(void *opaque, hwaddr offset, uint64_t value,
                           unsigned int size)
{
    NRF52ClockPowerState *s = NRF52_CLOCK_POWER(opaque);

    switch (offset) {
    case R_TASKS_HFCLKSTART:
        if (value & 1u) {
            s->hfclk_running = true;
            s->events_hfclkstarted = 1;
        }
        break;
    case R_TASKS_HFCLKSTOP:
        if (value & 1u) {
            s->hfclk_running = false;
        }
        break;
    case R_TASKS_LFCLKSTART:
        if (value & 1u) {
            s->lfclk_running = true;
            s->events_lfclkstarted = 1;
        }
        break;
    case R_TASKS_LFCLKSTOP:
        if (value & 1u) {
            s->lfclk_running = false;
        }
        break;
    case R_EVENTS_HFCLKSTARTED:
        s->events_hfclkstarted = value ? 1u : 0u;
        break;
    case R_EVENTS_LFCLKSTARTED:
        s->events_lfclkstarted = value ? 1u : 0u;
        break;
    case R_POWER_RESETREAS:
        s->resetreas &= ~(uint32_t)value;
        break;
    case R_CLOCK_LFCLKSRC:
        s->lfclksrc = (uint32_t)value & 0x3u;
        break;
    case R_POWER_GPREGRET:
        s->gpregret = (uint32_t)value & 0xFFu;
        break;
    case R_POWER_GPREGRET2:
        s->gpregret2 = (uint32_t)value & 0xFFu;
        break;
    case R_APPROTECT_DISABLE:
        s->approtect_disable = (uint32_t)value;
        break;
    default:
        qemu_log_mask(LOG_UNIMP,
                      "nrf52_clock_power: write 0x%" HWADDR_PRIx " <- 0x%"
                      PRIx64 "\n", offset, value);
        break;
    }
}

static const MemoryRegionOps nrf52_cp_ops = {
    .read = nrf52_cp_read,
    .write = nrf52_cp_write,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

static void nrf52_cp_reset(DeviceState *dev)
{
    NRF52ClockPowerState *s = NRF52_CLOCK_POWER(dev);

    s->hfclk_running = false;
    s->lfclk_running = false;
    s->events_hfclkstarted = 0;
    s->events_lfclkstarted = 0;
    s->lfclksrc = 0;
    s->approtect_disable = 0;
    /* Keep gpregret/gpregret2 across soft resets */
}

static void nrf52_cp_init(Object *obj)
{
    NRF52ClockPowerState *s = NRF52_CLOCK_POWER(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->mmio, obj, &nrf52_cp_ops, s,
                          "nrf52_soc.clock_power", NRF52_CLOCK_POWER_SIZE);
    sysbus_init_mmio(sbd, &s->mmio);
    sysbus_init_irq(sbd, &s->irq);
}

static const Property nrf52_cp_properties[] = {
    DEFINE_PROP_BOOL("vbus-present", NRF52ClockPowerState, vbus_present, true),
};

static void nrf52_cp_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_props(dc, nrf52_cp_properties);
    device_class_set_legacy_reset(dc, nrf52_cp_reset);
}

static const TypeInfo nrf52_cp_info = {
    .name = TYPE_NRF52_CLOCK_POWER,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(NRF52ClockPowerState),
    .instance_init = nrf52_cp_init,
    .class_init = nrf52_cp_class_init,
};

static void nrf52_cp_register_types(void)
{
    type_register_static(&nrf52_cp_info);
}

type_init(nrf52_cp_register_types)
