/*
 * Nordic Semiconductor nRF52 CLOCK + POWER + APPROTECT (0x40000000)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef NRF52_CLOCK_POWER_H
#define NRF52_CLOCK_POWER_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_NRF52_CLOCK_POWER "nrf52_soc.clock_power"
OBJECT_DECLARE_SIMPLE_TYPE(NRF52ClockPowerState, NRF52_CLOCK_POWER)

#define NRF52_CLOCK_POWER_SIZE 0x1000

struct NRF52ClockPowerState {
    SysBusDevice parent_obj;

    MemoryRegion mmio;
    qemu_irq irq;

    bool vbus_present;
    bool hfclk_running;
    bool lfclk_running;

    uint32_t events_hfclkstarted;
    uint32_t events_lfclkstarted;
    uint32_t lfclksrc;
    uint32_t resetreas;
    uint32_t gpregret;
    uint32_t gpregret2;
    uint32_t approtect_disable;
};

#endif
