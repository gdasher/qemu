/*
 * Nordic Semiconductor nRF52840 USBD (0x40027000) with built-in virtual
 * CDC-ACM host enumerator bridged to a QEMU chardev.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef NRF52_USBD_H
#define NRF52_USBD_H

#include "hw/core/sysbus.h"
#include "chardev/char-fe.h"
#include "system/memory.h"
#include "qemu/timer.h"
#include "qom/object.h"

#define TYPE_NRF52_USBD "nrf52_soc.usbd"
OBJECT_DECLARE_SIMPLE_TYPE(NRF52USBDState, NRF52_USBD)

#define NRF52_USBD_SIZE     0x1000
#define NRF52_USBD_NUM_EPS  8
#define NRF52_USBD_RX_CAP   2048

typedef struct {
    uint32_t ptr;
    uint32_t maxcnt;
    uint32_t amount;
} NRF52USBDEpDma;

struct NRF52USBDState {
    SysBusDevice parent_obj;

    MemoryRegion mmio;
    qemu_irq irq;

    CharFrontend chr;
    MemoryRegion *dma_memory;
    AddressSpace dma_as;
    QEMUTimer enum_timer;

    /* State & events */
    uint32_t enable;
    uint32_t usbpullup;
    uint32_t epinen;
    uint32_t epouten;
    uint32_t eventcause;
    uint32_t epdatastatus;
    uint32_t usbaddr;

    uint32_t events_usbreset;
    uint32_t events_started;
    uint32_t events_endepin[NRF52_USBD_NUM_EPS];
    uint32_t events_ep0datadone;
    uint32_t events_endepout[NRF52_USBD_NUM_EPS];
    uint32_t events_usbevent;
    uint32_t events_ep0setup;
    uint32_t events_epdata;

    /* Setup packet bytes */
    uint32_t bmrequesttype;
    uint32_t brequest;
    uint32_t wvaluel;
    uint32_t wvalueh;
    uint32_t windexl;
    uint32_t windexh;
    uint32_t wlengthl;
    uint32_t wlengthh;

    uint32_t size_epout[NRF52_USBD_NUM_EPS];
    NRF52USBDEpDma epin[NRF52_USBD_NUM_EPS];
    NRF52USBDEpDma epout[NRF52_USBD_NUM_EPS];

    /* Virtual CDC-ACM host enumerator */
    int enum_step;
    bool ep2_out_armed;

    /* Incoming serial byte ring from chardev -> EP2 OUT */
    uint8_t rx_buf[NRF52_USBD_RX_CAP];
    uint32_t rx_head;
    uint32_t rx_tail;
    uint32_t rx_count;
};

void nrf52_usbd_set_chardev(NRF52USBDState *s, Chardev *chr, Error **errp);

#endif
