/*
 * Nordic Semiconductor nRF52 2.4 GHz RADIO (0x40001000) with chardev RF ether
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef NRF52_RADIO_H
#define NRF52_RADIO_H

#include "hw/core/sysbus.h"
#include "chardev/char-fe.h"
#include "system/memory.h"
#include "qemu/timer.h"
#include "qom/object.h"

#define TYPE_NRF52_RADIO "nrf52_soc.radio"
OBJECT_DECLARE_SIMPLE_TYPE(NRF52RadioState, NRF52_RADIO)

#define NRF52_RADIO_SIZE        0x1000
#define NRF52_RADIO_MAX_PKT     255
#define NRF52_RADIO_FIFO_DEPTH  32
#define NRF52_RADIO_LINE_MAX    768

typedef struct {
    uint8_t ch;
    uint8_t mode;
    uint32_t base0;
    uint8_t pfx0;
    uint8_t crc_ok;
    uint8_t len;
    uint8_t data[NRF52_RADIO_MAX_PKT];
} NRF52RadioFrame;

struct NRF52RadioState {
    SysBusDevice parent_obj;

    MemoryRegion mmio;
    qemu_irq irq;

    CharFrontend chr;
    MemoryRegion *dma_memory;
    AddressSpace dma_as;

    QEMUTimer tx_timer;
    QEMUTimer rx_deliver_timer;

    /* Registers */
    uint32_t state;
    uint32_t events_ready;
    uint32_t events_address;
    uint32_t events_payload;
    uint32_t events_end;
    uint32_t events_disabled;
    uint32_t shorts;
    uint32_t inten;
    uint32_t crcstatus;
    uint32_t packetptr;
    uint32_t frequency;
    uint32_t txpower;
    uint32_t mode;
    uint32_t pcnf0;
    uint32_t pcnf1;
    uint32_t base0;
    uint32_t base1;
    uint32_t prefix0;
    uint32_t prefix1;
    uint32_t txaddress;
    uint32_t rxaddresses;
    uint32_t crccnf;
    uint32_t crcpoly;
    uint32_t crcinit;
    uint32_t modecnf0;
    uint32_t power;

    /* RX packet FIFO */
    NRF52RadioFrame rx_fifo[NRF52_RADIO_FIFO_DEPTH];
    uint32_t rx_head;
    uint32_t rx_tail;
    uint32_t rx_count;

    /* Chardev line buffer */
    char line_buf[NRF52_RADIO_LINE_MAX];
    size_t line_len;
};

#endif
