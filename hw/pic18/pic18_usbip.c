/*
 * Native USB/IP v1.1.1 server for PIC18F27J53 Full-Speed USB 2.0 SIE.
 *
 * Implements:
 *   - OP_REQ_DEVLIST (0x8005) / OP_REP_DEVLIST (0x0005)
 *   - OP_REQ_IMPORT  (0x8003) / OP_REP_IMPORT  (0x0003)
 *   - USBIP_CMD_SUBMIT (0x0001) / USBIP_RET_SUBMIT (0x0003)
 *   - USBIP_CMD_UNLINK (0x0002) / USBIP_RET_UNLINK (0x0004)
 *
 * Drives PIC18J53 USB SIE transactions asynchronously inside QEMU's main loop,
 * woken immediately via QEMUBH on UCON/UIR writes with a 100 us QEMUTimer
 * fallback while an URB is awaiting a NAK'd endpoint BD.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/main-loop.h"
#include "qemu/timer.h"
#include "qapi/error.h"
#include "pic18_usbip.h"

#define USBIP_VERSION           0x0111u
#define OP_REQ_DEVLIST          0x8005u
#define OP_REP_DEVLIST          0x0005u
#define OP_REQ_IMPORT           0x8003u
#define OP_REP_IMPORT           0x0003u

#define USBIP_CMD_SUBMIT        0x00000001u
#define USBIP_CMD_UNLINK        0x00000002u
#define USBIP_RET_SUBMIT        0x00000003u
#define USBIP_RET_UNLINK        0x00000004u

#define USBIP_DIR_OUT           0u
#define USBIP_DIR_IN            1u

#define USB_SPEED_FULL          2u
#define USB_MAX_PACKET_SIZE     64u

/* Linux wire-protocol errno values (portable across Windows/macOS/Linux hosts) */
#define USBIP_STATUS_OK          0
#define USBIP_STATUS_ENODEV    (-19)
#define USBIP_STATUS_EPIPE     (-32)
#define USBIP_STATUS_EPROTO    (-71)
#define USBIP_STATUS_ECONNRESET (-104)
#define USBIP_STATUS_ETIMEDOUT (-110)

#define USBIP_BUSID             "1-1"
#define USBIP_SYSFS_PATH        "/sys/devices/pic18/usb1/1-1"

#define USBIP_MAX_XFER_LEN      (1024u * 1024u)
#define USBIP_MAX_RX_BUF        (USBIP_MAX_XFER_LEN + 64u)
#define USBIP_POLL_INTERVAL_NS  (100 * 1000LL)             /* 100 us */
#define USBIP_URB_TIMEOUT_NS    (5LL * 1000 * 1000 * 1000) /* 5 s */

typedef enum {
    URB_STAGE_SETUP = 0,
    URB_STAGE_DATA_IN,
    URB_STAGE_DATA_OUT,
    URB_STAGE_STATUS_IN,
    URB_STAGE_STATUS_OUT,
    URB_STAGE_BULK_IN,
    URB_STAGE_BULK_OUT,
} UsbIpUrbStage;

enum {
    PROBE_IDLE = 0,
    PROBE_DEV_DESC,
    PROBE_CFG_HDR,
    PROBE_CFG_FULL,
};

struct Pic18UsbIpUrb {
    QSIMPLEQ_ENTRY(Pic18UsbIpUrb) next;
    bool internal_probe;
    uint32_t seqnum;
    uint32_t direction;
    uint8_t ep;
    uint8_t setup[8];
    uint32_t buflen;
    uint32_t offset;
    uint8_t *buf;
    UsbIpUrbStage stage;
    int64_t deadline_ns;
};

static void usbip_free_urb(Pic18UsbIpUrb *u)
{
    if (!u) {
        return;
    }
    g_free(u->buf);
    g_free(u);
}

static void usbip_clear_urbs(Pic18UsbIpState *s)
{
    if (s->poll_timer) {
        timer_del(s->poll_timer);
    }
    usbip_free_urb(s->active_urb);
    s->active_urb = NULL;
    while (!QSIMPLEQ_EMPTY(&s->urb_queue)) {
        Pic18UsbIpUrb *u = QSIMPLEQ_FIRST(&s->urb_queue);
        QSIMPLEQ_REMOVE_HEAD(&s->urb_queue, next);
        usbip_free_urb(u);
    }
    s->probe_step = PROBE_IDLE;
}

static void usbip_write_device_struct(const Pic18UsbIpState *s, uint8_t out[312])
{
    memset(out, 0, 312);
    snprintf((char *)out, 256, "%s", USBIP_SYSFS_PATH);
    snprintf((char *)(out + 256), 32, "%s", USBIP_BUSID);
    stl_be_p(out + 288, 1u);                /* busnum */
    stl_be_p(out + 292, 1u);                /* devnum */
    stl_be_p(out + 296, USB_SPEED_FULL);    /* speed */
    stw_be_p(out + 300, s->id_vendor);
    stw_be_p(out + 302, s->id_product);
    stw_be_p(out + 304, s->bcd_device);
    out[306] = s->dev_class;
    out[307] = s->dev_subclass;
    out[308] = s->dev_protocol;
    out[309] = s->config_value;
    out[310] = s->num_configs;
    out[311] = s->num_ifaces;
}

static void usbip_send_rep_devlist(Pic18UsbIpState *s, bool has_dev)
{
    uint8_t n_if = has_dev ? MIN(s->num_ifaces, (uint8_t)PIC18_USBIP_MAX_IFACES) : 0;
    size_t total = 12u + (has_dev ? (312u + (size_t)n_if * 4u) : 0u);
    g_autofree uint8_t *pkt = g_malloc0(total);

    stw_be_p(pkt + 0, USBIP_VERSION);
    stw_be_p(pkt + 2, OP_REP_DEVLIST);
    stl_be_p(pkt + 4, 0u);
    stl_be_p(pkt + 8, has_dev ? 1u : 0u);

    if (has_dev) {
        usbip_write_device_struct(s, pkt + 12);
        for (uint8_t i = 0; i < n_if; i++) {
            uint8_t *dst = pkt + 12 + 312 + (size_t)i * 4u;
            dst[0] = s->ifaces[i].iface_class;
            dst[1] = s->ifaces[i].iface_subclass;
            dst[2] = s->ifaces[i].iface_protocol;
            dst[3] = 0u;
        }
    }
    qemu_chr_fe_write_all(&s->chr, pkt, total);
}

static void usbip_send_rep_import(Pic18UsbIpState *s, uint32_t status)
{
    uint8_t pkt[8 + 312];
    stw_be_p(pkt + 0, USBIP_VERSION);
    stw_be_p(pkt + 2, OP_REP_IMPORT);
    stl_be_p(pkt + 4, status);

    if (status == 0u) {
        usbip_write_device_struct(s, pkt + 8);
        qemu_chr_fe_write_all(&s->chr, pkt, sizeof(pkt));
    } else {
        qemu_chr_fe_write_all(&s->chr, pkt, 8);
    }
}

static void usbip_send_ret_submit(Pic18UsbIpState *s, const Pic18UsbIpUrb *u,
                                  int32_t status, uint32_t actual_len)
{
    uint32_t data_len = (u->direction == USBIP_DIR_IN && actual_len > 0 && u->buf)
                      ? actual_len : 0u;
    uint8_t stack_buf[48 + 512];
    uint8_t *pkt = (data_len <= 512u) ? stack_buf : g_malloc(48u + data_len);

    memset(pkt, 0, 48);
    stl_be_p(pkt + 0, USBIP_RET_SUBMIT);
    stl_be_p(pkt + 4, u->seqnum);
    stl_be_p(pkt + 20, (uint32_t)status);
    stl_be_p(pkt + 24, actual_len);
    if (data_len > 0) {
        memcpy(pkt + 48, u->buf, data_len);
    }
    qemu_chr_fe_write_all(&s->chr, pkt, 48u + data_len);

    if (pkt != stack_buf) {
        g_free(pkt);
    }
}

static void usbip_send_ret_unlink(Pic18UsbIpState *s, uint32_t seqnum, int32_t status)
{
    uint8_t hdr[48];
    memset(hdr, 0, sizeof(hdr));
    stl_be_p(hdr + 0, USBIP_RET_UNLINK);
    stl_be_p(hdr + 4, seqnum);
    stl_be_p(hdr + 20, (uint32_t)status);
    qemu_chr_fe_write_all(&s->chr, hdr, sizeof(hdr));
}

static Pic18UsbIpUrb *usbip_new_probe_urb(const uint8_t setup[8], uint32_t buflen)
{
    Pic18UsbIpUrb *u = g_new0(Pic18UsbIpUrb, 1);
    u->internal_probe = true;
    u->direction = USBIP_DIR_IN;
    u->ep = 0;
    memcpy(u->setup, setup, 8);
    u->buflen = buflen;
    u->buf = g_malloc0(buflen);
    u->stage = URB_STAGE_SETUP;
    u->deadline_ns = qemu_clock_get_ns(QEMU_CLOCK_REALTIME) + USBIP_URB_TIMEOUT_NS;
    return u;
}

static void usbip_parse_config_desc(Pic18UsbIpState *s, const uint8_t *buf, uint32_t len)
{
    s->config_value = (len >= 6) ? buf[5] : 1u;
    s->num_ifaces = 0;

    uint32_t off = 0;
    while (off + 2 <= len) {
        uint8_t blen = buf[off];
        uint8_t btype = buf[off + 1];
        if (blen < 2 || off + blen > len) {
            break;
        }
        if (btype == 0x04u && blen >= 9 && s->num_ifaces < PIC18_USBIP_MAX_IFACES) {
            /* Interface Descriptor: bAlternateSetting == 0 */
            if (buf[off + 3] == 0u) {
                Pic18UsbIpIface *iface = &s->ifaces[s->num_ifaces++];
                iface->iface_class = buf[off + 5];
                iface->iface_subclass = buf[off + 6];
                iface->iface_protocol = buf[off + 7];
            }
        }
        off += blen;
    }
}

static void usbip_parse_rx(Pic18UsbIpState *s);

static void usbip_finish_probe(Pic18UsbIpState *s, bool ok)
{
    uint16_t op = s->pending_op;
    s->pending_op = 0;
    s->probe_step = PROBE_IDLE;

    if (ok) {
        s->desc_valid = true;
        /* Leave firmware freshly reset for the real host USB enumeration */
        pic18j53_usb_bus_reset(s->soc);
    }

    if (op == OP_REQ_DEVLIST) {
        usbip_send_rep_devlist(s, ok);
        s->conn_state = PIC18_USBIP_HANDSHAKE;
    } else if (op == OP_REQ_IMPORT) {
        if (ok) {
            usbip_send_rep_import(s, 0u);
            s->conn_state = PIC18_USBIP_URB;
        } else {
            usbip_send_rep_import(s, 1u);
            s->conn_state = PIC18_USBIP_HANDSHAKE;
        }
    } else {
        s->conn_state = PIC18_USBIP_HANDSHAKE;
    }

    usbip_parse_rx(s);
}

static void usbip_on_probe_urb_done(Pic18UsbIpState *s, Pic18UsbIpUrb *u,
                                    int32_t status, uint32_t actual_len)
{
    if (status != USBIP_STATUS_OK) {
        usbip_finish_probe(s, false);
        return;
    }

    if (s->probe_step == PROBE_DEV_DESC) {
        if (actual_len < 18) {
            usbip_finish_probe(s, false);
            return;
        }
        s->dev_class = u->buf[4];
        s->dev_subclass = u->buf[5];
        s->dev_protocol = u->buf[6];
        s->id_vendor = (uint16_t)u->buf[8] | ((uint16_t)u->buf[9] << 8);
        s->id_product = (uint16_t)u->buf[10] | ((uint16_t)u->buf[11] << 8);
        s->bcd_device = (uint16_t)u->buf[12] | ((uint16_t)u->buf[13] << 8);
        s->num_configs = u->buf[17];

        static const uint8_t cfg_hdr_setup[8] = {
            0x80, 0x06, 0x00, 0x02, 0x00, 0x00, 0x09, 0x00
        };
        s->probe_step = PROBE_CFG_HDR;
        QSIMPLEQ_INSERT_TAIL(&s->urb_queue, usbip_new_probe_urb(cfg_hdr_setup, 9), next);
    } else if (s->probe_step == PROBE_CFG_HDR) {
        if (actual_len < 9) {
            usbip_finish_probe(s, false);
            return;
        }
        uint16_t total_len = (uint16_t)u->buf[2] | ((uint16_t)u->buf[3] << 8);
        if (total_len < 9) {
            total_len = 9;
        }
        if (total_len > 512) {
            total_len = 512;
        }
        uint8_t cfg_full_setup[8] = {
            0x80, 0x06, 0x00, 0x02, 0x00, 0x00,
            (uint8_t)(total_len & 0xFFu), (uint8_t)(total_len >> 8)
        };
        s->probe_step = PROBE_CFG_FULL;
        QSIMPLEQ_INSERT_TAIL(&s->urb_queue,
                             usbip_new_probe_urb(cfg_full_setup, total_len), next);
    } else if (s->probe_step == PROBE_CFG_FULL) {
        usbip_parse_config_desc(s, u->buf, actual_len);
        usbip_finish_probe(s, true);
    }
}

static void usbip_start_probe(Pic18UsbIpState *s, uint16_t op)
{
    s->conn_state = PIC18_USBIP_PROBING;
    s->pending_op = op;
    pic18j53_usb_bus_reset(s->soc);

    static const uint8_t dev_desc_setup[8] = {
        0x80, 0x06, 0x00, 0x01, 0x00, 0x00, 0x12, 0x00
    };
    s->probe_step = PROBE_DEV_DESC;
    QSIMPLEQ_INSERT_TAIL(&s->urb_queue, usbip_new_probe_urb(dev_desc_setup, 18), next);
    qemu_bh_schedule(s->step_bh);
}

static void usbip_complete_active(Pic18UsbIpState *s, int32_t status, uint32_t actual_len)
{
    Pic18UsbIpUrb *u = s->active_urb;
    s->active_urb = NULL;

    if (u->internal_probe) {
        usbip_on_probe_urb_done(s, u, status, actual_len);
    } else {
        usbip_send_ret_submit(s, u, status, actual_len);
    }
    usbip_free_urb(u);
}

static void usbip_arm_poll(Pic18UsbIpState *s)
{
    timer_mod_ns(s->poll_timer,
                 qemu_clock_get_ns(QEMU_CLOCK_REALTIME) + USBIP_POLL_INTERVAL_NS);
}

static void usbip_step_urbs(Pic18UsbIpState *s)
{
    timer_del(s->poll_timer);

    for (;;) {
        if (!s->active_urb) {
            if (QSIMPLEQ_EMPTY(&s->urb_queue)) {
                return;
            }
            s->active_urb = QSIMPLEQ_FIRST(&s->urb_queue);
            QSIMPLEQ_REMOVE_HEAD(&s->urb_queue, next);
        }

        Pic18UsbIpUrb *u = s->active_urb;

        if (!pic18j53_usb_is_enabled(s->soc)) {
            usbip_complete_active(s, USBIP_STATUS_ENODEV, 0);
            continue;
        }
        if (qemu_clock_get_ns(QEMU_CLOCK_REALTIME) > u->deadline_ns) {
            usbip_complete_active(s, USBIP_STATUS_ETIMEDOUT, 0);
            continue;
        }

        uint8_t pkt[USB_MAX_PACKET_SIZE];
        uint8_t plen = 0;
        int r;

        switch (u->stage) {
        case URB_STAGE_SETUP:
            r = pic18j53_usb_setup(s->soc, u->setup);
            if (r == PIC18J53_USB_NAK) {
                usbip_arm_poll(s);
                return;
            }
            if (r == PIC18J53_USB_STALL) {
                usbip_complete_active(s, USBIP_STATUS_EPIPE, 0);
                continue;
            }
            if (u->direction == USBIP_DIR_IN) {
                u->stage = (u->buflen > 0) ? URB_STAGE_DATA_IN : URB_STAGE_STATUS_OUT;
            } else {
                u->stage = (u->buflen > 0) ? URB_STAGE_DATA_OUT : URB_STAGE_STATUS_IN;
            }
            break;

        case URB_STAGE_DATA_IN:
            r = pic18j53_usb_host_in(s->soc, 0, pkt, &plen);
            if (r == PIC18J53_USB_NAK) {
                usbip_arm_poll(s);
                return;
            }
            if (r == PIC18J53_USB_STALL) {
                usbip_complete_active(s, USBIP_STATUS_EPIPE, 0);
                continue;
            }
            if (plen > 0 && u->offset < u->buflen) {
                uint32_t copy = MIN((uint32_t)plen, u->buflen - u->offset);
                memcpy(u->buf + u->offset, pkt, copy);
                u->offset += copy;
            }
            if (u->offset >= u->buflen || plen < USB_MAX_PACKET_SIZE) {
                u->stage = URB_STAGE_STATUS_OUT;
            }
            break;

        case URB_STAGE_DATA_OUT: {
            uint8_t chunk = (uint8_t)MIN((uint32_t)USB_MAX_PACKET_SIZE,
                                         u->buflen - u->offset);
            r = pic18j53_usb_host_out(s->soc, 0, u->buf + u->offset, chunk);
            if (r == PIC18J53_USB_NAK) {
                usbip_arm_poll(s);
                return;
            }
            if (r == PIC18J53_USB_STALL) {
                usbip_complete_active(s, USBIP_STATUS_EPIPE, 0);
                continue;
            }
            u->offset += chunk;
            if (u->offset >= u->buflen) {
                u->stage = URB_STAGE_STATUS_IN;
            }
            break;
        }

        case URB_STAGE_STATUS_OUT:
            r = pic18j53_usb_host_out(s->soc, 0, NULL, 0);
            if (r == PIC18J53_USB_NAK) {
                usbip_arm_poll(s);
                return;
            }
            if (r == PIC18J53_USB_STALL) {
                usbip_complete_active(s, USBIP_STATUS_EPIPE, 0);
                continue;
            }
            usbip_complete_active(s, USBIP_STATUS_OK, u->offset);
            break;

        case URB_STAGE_STATUS_IN:
            r = pic18j53_usb_host_in(s->soc, 0, pkt, &plen);
            if (r == PIC18J53_USB_NAK) {
                usbip_arm_poll(s);
                return;
            }
            if (r == PIC18J53_USB_STALL) {
                usbip_complete_active(s, USBIP_STATUS_EPIPE, 0);
                continue;
            }
            usbip_complete_active(s, USBIP_STATUS_OK, u->buflen);
            break;

        case URB_STAGE_BULK_IN:
            r = pic18j53_usb_host_in(s->soc, u->ep, pkt, &plen);
            if (r == PIC18J53_USB_NAK) {
                usbip_arm_poll(s);
                return;
            }
            if (r == PIC18J53_USB_STALL) {
                usbip_complete_active(s, USBIP_STATUS_EPIPE, 0);
                continue;
            }
            if (plen > 0 && u->offset < u->buflen) {
                uint32_t copy = MIN((uint32_t)plen, u->buflen - u->offset);
                memcpy(u->buf + u->offset, pkt, copy);
                u->offset += copy;
            }
            if (u->offset >= u->buflen || plen < USB_MAX_PACKET_SIZE) {
                usbip_complete_active(s, USBIP_STATUS_OK, u->offset);
            }
            break;

        case URB_STAGE_BULK_OUT: {
            if (u->buflen == 0) {
                r = pic18j53_usb_host_out(s->soc, u->ep, NULL, 0);
                if (r == PIC18J53_USB_NAK) {
                    usbip_arm_poll(s);
                    return;
                }
                if (r == PIC18J53_USB_STALL) {
                    usbip_complete_active(s, USBIP_STATUS_EPIPE, 0);
                    continue;
                }
                usbip_complete_active(s, USBIP_STATUS_OK, 0);
                break;
            }
            uint8_t chunk = (uint8_t)MIN((uint32_t)USB_MAX_PACKET_SIZE,
                                         u->buflen - u->offset);
            r = pic18j53_usb_host_out(s->soc, u->ep, u->buf + u->offset, chunk);
            if (r == PIC18J53_USB_NAK) {
                usbip_arm_poll(s);
                return;
            }
            if (r == PIC18J53_USB_STALL) {
                usbip_complete_active(s, USBIP_STATUS_EPIPE, 0);
                continue;
            }
            u->offset += chunk;
            if (u->offset >= u->buflen) {
                usbip_complete_active(s, USBIP_STATUS_OK, u->buflen);
            }
            break;
        }
        }
    }
}

static void usbip_step_bh_cb(void *opaque)
{
    usbip_step_urbs(opaque);
}

static void usbip_poll_timer_cb(void *opaque)
{
    usbip_step_urbs(opaque);
}

static void usbip_soc_notify(void *opaque)
{
    Pic18UsbIpState *s = opaque;

    if (!pic18j53_usb_is_enabled(s->soc)) {
        s->desc_valid = false;
    }
    if (s->active_urb || !QSIMPLEQ_EMPTY(&s->urb_queue)) {
        qemu_bh_schedule(s->step_bh);
    }
}

static void usbip_consume_rx(Pic18UsbIpState *s, size_t n)
{
    if (n >= s->rx_len) {
        s->rx_len = 0;
    } else {
        memmove(s->rx_buf, s->rx_buf + n, s->rx_len - n);
        s->rx_len -= n;
    }
}

static void usbip_handle_unlink(Pic18UsbIpState *s, uint32_t seqnum, uint32_t target_seq)
{
    if (s->active_urb && !s->active_urb->internal_probe &&
        s->active_urb->seqnum == target_seq) {
        usbip_free_urb(s->active_urb);
        s->active_urb = NULL;
        usbip_send_ret_unlink(s, seqnum, USBIP_STATUS_ECONNRESET);
        qemu_bh_schedule(s->step_bh);
        return;
    }

    Pic18UsbIpUrb *cur;
    QSIMPLEQ_FOREACH(cur, &s->urb_queue, next) {
        if (!cur->internal_probe && cur->seqnum == target_seq) {
            QSIMPLEQ_REMOVE(&s->urb_queue, cur, Pic18UsbIpUrb, next);
            usbip_free_urb(cur);
            usbip_send_ret_unlink(s, seqnum, USBIP_STATUS_ECONNRESET);
            return;
        }
    }

    /* Target URB already completed */
    usbip_send_ret_unlink(s, seqnum, USBIP_STATUS_OK);
}

static void usbip_parse_rx(Pic18UsbIpState *s)
{
    while (s->rx_len > 0) {
        if (s->conn_state == PIC18_USBIP_PROBING) {
            return;
        }

        if (s->conn_state == PIC18_USBIP_HANDSHAKE) {
            if (s->rx_len < 8) {
                return;
            }
            uint16_t ver = lduw_be_p(s->rx_buf + 0);
            uint16_t code = lduw_be_p(s->rx_buf + 2);
            if (ver != USBIP_VERSION) {
                s->rx_len = 0;
                return;
            }

            if (code == OP_REQ_DEVLIST) {
                usbip_consume_rx(s, 8);
                if (!pic18j53_usb_is_enabled(s->soc)) {
                    usbip_send_rep_devlist(s, false);
                } else if (s->desc_valid) {
                    usbip_send_rep_devlist(s, true);
                } else {
                    usbip_start_probe(s, OP_REQ_DEVLIST);
                    return;
                }
            } else if (code == OP_REQ_IMPORT) {
                if (s->rx_len < 40) {
                    return;
                }
                char busid[33];
                memcpy(busid, s->rx_buf + 8, 32);
                busid[32] = '\0';
                usbip_consume_rx(s, 40);

                if (strcmp(busid, USBIP_BUSID) != 0 ||
                    !pic18j53_usb_is_enabled(s->soc)) {
                    usbip_send_rep_import(s, 1u);
                } else if (s->desc_valid) {
                    pic18j53_usb_bus_reset(s->soc);
                    usbip_send_rep_import(s, 0u);
                    s->conn_state = PIC18_USBIP_URB;
                } else {
                    usbip_start_probe(s, OP_REQ_IMPORT);
                    return;
                }
            } else {
                usbip_consume_rx(s, 8);
            }
            continue;
        }

        /* PIC18_USBIP_URB state */
        if (s->rx_len < 48) {
            return;
        }
        uint32_t cmd = ldl_be_p(s->rx_buf + 0);
        uint32_t seqnum = ldl_be_p(s->rx_buf + 4);
        uint32_t dir = ldl_be_p(s->rx_buf + 12);
        uint32_t ep = ldl_be_p(s->rx_buf + 16);

        if (cmd == USBIP_CMD_SUBMIT) {
            uint32_t buflen = ldl_be_p(s->rx_buf + 24);
            if (buflen > USBIP_MAX_XFER_LEN) {
                s->rx_len = 0;
                return;
            }
            size_t total = 48u + ((dir == USBIP_DIR_OUT) ? buflen : 0u);
            if (s->rx_len < total) {
                return;
            }

            Pic18UsbIpUrb *u = g_new0(Pic18UsbIpUrb, 1);
            u->seqnum = seqnum;
            u->direction = dir;
            u->ep = (uint8_t)(ep & 0x0Fu);
            u->buflen = buflen;
            memcpy(u->setup, s->rx_buf + 40, 8);
            if (buflen > 0) {
                u->buf = g_malloc0(buflen);
                if (dir == USBIP_DIR_OUT) {
                    memcpy(u->buf, s->rx_buf + 48, buflen);
                }
            }
            if (u->ep == 0) {
                u->stage = URB_STAGE_SETUP;
            } else {
                u->stage = (dir == USBIP_DIR_IN) ? URB_STAGE_BULK_IN : URB_STAGE_BULK_OUT;
            }
            u->deadline_ns = qemu_clock_get_ns(QEMU_CLOCK_REALTIME) + USBIP_URB_TIMEOUT_NS;

            usbip_consume_rx(s, total);
            QSIMPLEQ_INSERT_TAIL(&s->urb_queue, u, next);
            qemu_bh_schedule(s->step_bh);
        } else if (cmd == USBIP_CMD_UNLINK) {
            uint32_t target_seq = ldl_be_p(s->rx_buf + 20);
            usbip_consume_rx(s, 48);
            usbip_handle_unlink(s, seqnum, target_seq);
        } else {
            s->rx_len = 0;
            return;
        }
    }
}

static int usbip_can_read(void *opaque)
{
    Pic18UsbIpState *s = opaque;
    if (s->rx_len >= USBIP_MAX_RX_BUF) {
        return 0;
    }
    return (int)MIN((size_t)65536u, USBIP_MAX_RX_BUF - s->rx_len);
}

static void usbip_read(void *opaque, const uint8_t *buf, int size)
{
    Pic18UsbIpState *s = opaque;
    if (size <= 0) {
        return;
    }
    size_t need = s->rx_len + (size_t)size;
    if (need > s->rx_cap) {
        size_t new_cap = MAX(s->rx_cap * 2u, MAX(need, (size_t)4096u));
        s->rx_buf = g_realloc(s->rx_buf, new_cap);
        s->rx_cap = new_cap;
    }
    memcpy(s->rx_buf + s->rx_len, buf, (size_t)size);
    s->rx_len = need;
    usbip_parse_rx(s);
}

static void usbip_event(void *opaque, QEMUChrEvent event)
{
    Pic18UsbIpState *s = opaque;
    if (event == CHR_EVENT_OPENED) {
        usbip_clear_urbs(s);
        s->rx_len = 0;
        s->pending_op = 0;
        s->conn_state = PIC18_USBIP_HANDSHAKE;
    } else if (event == CHR_EVENT_CLOSED) {
        usbip_clear_urbs(s);
        s->rx_len = 0;
        s->pending_op = 0;
        s->conn_state = PIC18_USBIP_HANDSHAKE;
    }
}

void pic18_usbip_init(Pic18UsbIpState *s, PIC18J53SocState *soc, Chardev *chr)
{
    memset(s, 0, sizeof(*s));
    s->soc = soc;
    s->conn_state = PIC18_USBIP_HANDSHAKE;
    QSIMPLEQ_INIT(&s->urb_queue);

    s->step_bh = qemu_bh_new(usbip_step_bh_cb, s);
    s->poll_timer = timer_new_ns(QEMU_CLOCK_REALTIME, usbip_poll_timer_cb, s);

    pic18j53_soc_set_usb_notify(soc, usbip_soc_notify, s);

    if (chr) {
        qemu_chr_fe_init(&s->chr, chr, &error_abort);
        qemu_chr_fe_set_handlers(&s->chr, usbip_can_read, usbip_read,
                                 usbip_event, NULL, s, NULL, true);
    }
}
