/*
 * Nordic Semiconductor nRF52 Watchdog Timer (WDT, 0x40010000)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef NRF52_WDT_H
#define NRF52_WDT_H

#include "hw/core/sysbus.h"
#include "qemu/timer.h"
#include "qom/object.h"

#define TYPE_NRF52_WDT "nrf52_soc.wdt"
OBJECT_DECLARE_SIMPLE_TYPE(NRF52WDTState, NRF52_WDT)

#define NRF52_WDT_SIZE 0x1000

struct NRF52WDTState {
    SysBusDevice parent_obj;

    MemoryRegion mmio;
    qemu_irq irq;
    QEMUTimer timer;

    bool running;
    uint32_t events_timeout;
    uint32_t inten;
    uint32_t crv;
    uint32_t rren;
    uint32_t config;
    uint32_t reqstatus;
};

#endif
