/*
 * Native USB/IP v1.1.1 server for PIC18F27J53 Full-Speed USB 2.0 SIE.
 *
 * Exposes the emulated PIC18 USB peripheral as a standard USB/IP device
 * ("1-1") over a QEMU socket chardev, supporting both standard OS clients
 * (Linux vhci-hcd / usbip, Windows usbip-win2) and direct TCP test clients.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_PIC18_PIC18_USBIP_H
#define HW_PIC18_PIC18_USBIP_H

#include "chardev/char-fe.h"
#include "qemu/queue.h"
#include "qemu/timer.h"
#include "pic18j53_soc.h"

#define PIC18_USBIP_MAX_IFACES 16

typedef struct Pic18UsbIpIface {
    uint8_t iface_class;
    uint8_t iface_subclass;
    uint8_t iface_protocol;
} Pic18UsbIpIface;

typedef struct Pic18UsbIpUrb Pic18UsbIpUrb;

typedef enum {
    PIC18_USBIP_HANDSHAKE = 0,
    PIC18_USBIP_PROBING,
    PIC18_USBIP_URB,
} Pic18UsbIpConnState;

typedef struct Pic18UsbIpState {
    PIC18J53SocState *soc;
    CharFrontend chr;

    Pic18UsbIpConnState conn_state;
    uint16_t pending_op; /* OP_REQ_DEVLIST or OP_REQ_IMPORT while probing */

    /* Dynamically sized incoming byte stream buffer */
    uint8_t *rx_buf;
    size_t rx_len;
    size_t rx_cap;

    /* Probed device metadata (populated lazily from live firmware on USBEN=1) */
    bool desc_valid;
    uint16_t id_vendor;
    uint16_t id_product;
    uint16_t bcd_device;
    uint8_t dev_class;
    uint8_t dev_subclass;
    uint8_t dev_protocol;
    uint8_t config_value;
    uint8_t num_configs;
    uint8_t num_ifaces;
    Pic18UsbIpIface ifaces[PIC18_USBIP_MAX_IFACES];

    /* Async probe / URB execution queue */
    QSIMPLEQ_HEAD(, Pic18UsbIpUrb) urb_queue;
    Pic18UsbIpUrb *active_urb;
    int probe_step;

    QEMUBH *step_bh;
    QEMUTimer *poll_timer;
} Pic18UsbIpState;

void pic18_usbip_init(Pic18UsbIpState *s, PIC18J53SocState *soc, Chardev *chr);

#endif /* HW_PIC18_PIC18_USBIP_H */
