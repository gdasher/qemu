/*
 * Nordic Semiconductor nRF52 2.4 GHz RADIO (0x40001000) with chardev RF ether
 *
 * Line protocol (newline-terminated ASCII over chardev):
 *   RF ch=<u8> mode=<u8> base0=<08x> pfx0=<02x> crc=<0|1> len=<u8> data=<hex>\n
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
#include "hw/misc/nrf52_radio.h"

/* Register offsets */
#define R_TASKS_TXEN        0x000
#define R_TASKS_RXEN        0x004
#define R_TASKS_START       0x008
#define R_TASKS_STOP        0x00C
#define R_TASKS_DISABLE     0x010

#define R_EVENTS_READY      0x100
#define R_EVENTS_ADDRESS    0x104
#define R_EVENTS_PAYLOAD    0x108
#define R_EVENTS_END        0x10C
#define R_EVENTS_DISABLED   0x110

#define R_SHORTS            0x200
#define R_INTENSET          0x304
#define R_INTENCLR          0x308
#define R_CRCSTATUS         0x400
#define R_PACKETPTR         0x504
#define R_FREQUENCY         0x508
#define R_TXPOWER           0x50C
#define R_MODE              0x510
#define R_PCNF0             0x514
#define R_PCNF1             0x518
#define R_BASE0             0x51C
#define R_BASE1             0x520
#define R_PREFIX0           0x524
#define R_PREFIX1           0x528
#define R_TXADDRESS         0x52C
#define R_RXADDRESSES       0x530
#define R_CRCCNF            0x534
#define R_CRCPOLY           0x538
#define R_CRCINIT           0x53C
#define R_STATE             0x550
#define R_MODECNF0          0x650
#define R_POWER             0xFFC

/* SHORTS bits */
#define SHORT_READY_START   (1u << 0)
#define SHORT_END_DISABLE   (1u << 1)
#define SHORT_END_START     (1u << 5)

/* INTEN bits */
#define INTEN_READY         (1u << 0)
#define INTEN_ADDRESS       (1u << 1)
#define INTEN_PAYLOAD       (1u << 2)
#define INTEN_END           (1u << 3)
#define INTEN_DISABLED      (1u << 4)

/* RADIO.STATE values */
#define RADIO_STATE_DISABLED  0u
#define RADIO_STATE_RXRU      1u
#define RADIO_STATE_RXIDLE    2u
#define RADIO_STATE_RX        3u
#define RADIO_STATE_TXRU      9u
#define RADIO_STATE_TXIDLE    10u
#define RADIO_STATE_TX        11u

static void nrf52_radio_update_irq(NRF52RadioState *s)
{
    bool flag = false;

    flag |= s->events_ready && (s->inten & INTEN_READY);
    flag |= s->events_address && (s->inten & INTEN_ADDRESS);
    flag |= s->events_payload && (s->inten & INTEN_PAYLOAD);
    flag |= s->events_end && (s->inten & INTEN_END);
    flag |= s->events_disabled && (s->inten & INTEN_DISABLED);
    qemu_set_irq(s->irq, flag ? 1 : 0);
}

static uint32_t nrf52_radio_tx_len(NRF52RadioState *s)
{
    uint32_t statlen = (s->pcnf1 >> 8) & 0xFFu;
    uint32_t maxlen = s->pcnf1 & 0xFFu;
    uint32_t lflen = s->pcnf0 & 0x0Fu;

    if (lflen == 0 && statlen > 0) {
        return statlen;
    }
    if (lflen > 0) {
        uint8_t lbyte = 0;
        uint32_t s0len = (s->pcnf0 >> 8) & 0x1u;
        uint32_t s1len = (s->pcnf0 >> 16) & 0x0Fu;
        address_space_read(&s->dma_as, s->packetptr + s0len,
                           MEMTXATTRS_UNSPECIFIED, &lbyte, 1);
        uint32_t pay = lbyte & ((1u << lflen) - 1u);
        if (pay > maxlen) {
            pay = maxlen;
        }
        return s0len + 1u + (s1len ? 1u : 0u) + pay;
    }
    return maxlen;
}

static void nrf52_radio_emit_tx(NRF52RadioState *s)
{
    uint8_t buf[NRF52_RADIO_MAX_PKT];
    char line[NRF52_RADIO_LINE_MAX];
    uint32_t len = nrf52_radio_tx_len(s);
    int pos;
    uint32_t i;

    if (len > NRF52_RADIO_MAX_PKT) {
        len = NRF52_RADIO_MAX_PKT;
    }
    if (len > 0) {
        address_space_read(&s->dma_as, s->packetptr, MEMTXATTRS_UNSPECIFIED,
                           buf, len);
    }

    if (!qemu_chr_fe_backend_connected(&s->chr)) {
        return;
    }

    pos = snprintf(line, sizeof(line),
                   "RF ch=%u mode=%u base0=%08x pfx0=%02x crc=1 len=%u data=",
                   s->frequency & 0x7Fu,
                   s->mode & 0x0Fu,
                   s->base0,
                   s->prefix0 & 0xFFu,
                   len);
    for (i = 0; i < len && (size_t)pos + 4 < sizeof(line); i++) {
        pos += snprintf(line + pos, sizeof(line) - pos, "%02x", buf[i]);
    }
    if ((size_t)pos + 2 < sizeof(line)) {
        line[pos++] = '\n';
        line[pos] = '\0';
        qemu_chr_fe_write_all(&s->chr, (const uint8_t *)line, pos);
    }
}

static void nrf52_radio_flush_rx(NRF52RadioState *s)
{
    s->rx_head = 0;
    s->rx_tail = 0;
    s->rx_count = 0;
}

static void nrf52_radio_deliver_one(NRF52RadioState *s)
{
    NRF52RadioFrame *f;
    uint32_t copy_len;

    if (s->rx_count == 0 || s->state != RADIO_STATE_RX || !s->power) {
        return;
    }

    f = &s->rx_fifo[s->rx_tail];
    s->rx_tail = (s->rx_tail + 1u) % NRF52_RADIO_FIFO_DEPTH;
    s->rx_count--;

    copy_len = f->len;
    if (s->pcnf1 & 0xFFu) {
        uint32_t maxlen = s->pcnf1 & 0xFFu;
        uint32_t statlen = (s->pcnf1 >> 8) & 0xFFu;
        uint32_t cap = (statlen > maxlen) ? statlen : maxlen;
        if (copy_len > cap) {
            copy_len = cap;
        }
    }
    if (copy_len > 0) {
        address_space_write(&s->dma_as, s->packetptr, MEMTXATTRS_UNSPECIFIED,
                            f->data, copy_len);
    }

    s->crcstatus = f->crc_ok ? 1u : 0u;
    s->events_address = 1;
    s->events_payload = 1;
    s->events_end = 1;

    if (s->shorts & SHORT_END_DISABLE) {
        s->state = RADIO_STATE_DISABLED;
        s->events_disabled = 1;
    } else if (s->shorts & SHORT_END_START) {
        s->state = RADIO_STATE_RX;
        if (s->rx_count > 0) {
            timer_mod_ns(&s->rx_deliver_timer,
                         qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 10000);
        }
    } else {
        s->state = RADIO_STATE_RXIDLE;
    }
    nrf52_radio_update_irq(s);
}

static void nrf52_radio_tx_done(void *opaque)
{
    NRF52RadioState *s = NRF52_RADIO(opaque);

    if (s->state != RADIO_STATE_TX) {
        return;
    }
    s->events_address = 1;
    s->events_payload = 1;
    s->events_end = 1;
    if (s->shorts & SHORT_END_DISABLE) {
        s->state = RADIO_STATE_DISABLED;
        s->events_disabled = 1;
    } else {
        s->state = RADIO_STATE_TXIDLE;
    }
    nrf52_radio_update_irq(s);
}

static void nrf52_radio_rx_deliver_cb(void *opaque)
{
    NRF52RadioState *s = NRF52_RADIO(opaque);

    nrf52_radio_deliver_one(s);
}

static void nrf52_radio_start_tx(NRF52RadioState *s)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    s->state = RADIO_STATE_TX;
    nrf52_radio_emit_tx(s);
    /* ~200 us airtime at 1 Mbps for 16-byte framed packet */
    timer_mod_ns(&s->tx_timer, now + 200000);
}

static void nrf52_radio_start_rx(NRF52RadioState *s)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    s->state = RADIO_STATE_RX;
    if (s->rx_count > 0) {
        /* Deliver cleanly after current CPU write/ISR returns */
        timer_mod_ns(&s->rx_deliver_timer, now + 10000);
    }
}

static int hex_nibble(char c)
{
    if (c >= '0' && c <= '9') {
        return c - '0';
    }
    if (c >= 'a' && c <= 'f') {
        return c - 'a' + 10;
    }
    if (c >= 'A' && c <= 'F') {
        return c - 'A' + 10;
    }
    return -1;
}

static void nrf52_radio_handle_line(NRF52RadioState *s, const char *line)
{
    unsigned ch, mode, base0, pfx0, crc, len;
    const char *dp;
    NRF52RadioFrame f;
    unsigned i;

    if (!s->power) {
        return;
    }
    if (s->state != RADIO_STATE_RX &&
        !(s->state == RADIO_STATE_RXIDLE && s->events_end)) {
        return;
    }

    if (sscanf(line, "RF ch=%u mode=%u base0=%x pfx0=%x crc=%u len=%u data=",
               &ch, &mode, &base0, &pfx0, &crc, &len) != 6) {
        return;
    }
    dp = strstr(line, "data=");
    if (!dp) {
        return;
    }
    dp += 5;

    if (ch != (s->frequency & 0x7Fu) ||
        mode != (s->mode & 0x0Fu) ||
        !(s->rxaddresses & 1u) ||
        base0 != s->base0 ||
        (pfx0 & 0xFFu) != (s->prefix0 & 0xFFu)) {
        return;
    }

    if (len > NRF52_RADIO_MAX_PKT) {
        return;
    }

    memset(&f, 0, sizeof(f));
    f.ch = (uint8_t)ch;
    f.mode = (uint8_t)mode;
    f.base0 = base0;
    f.pfx0 = (uint8_t)(pfx0 & 0xFFu);
    f.crc_ok = crc ? 1 : 0;
    f.len = (uint8_t)len;

    for (i = 0; i < len; i++) {
        int hi = hex_nibble(dp[i * 2]);
        int lo = hex_nibble(dp[i * 2 + 1]);
        if (hi < 0 || lo < 0) {
            return;
        }
        f.data[i] = (uint8_t)((hi << 4) | lo);
    }

    if (s->rx_count < NRF52_RADIO_FIFO_DEPTH) {
        s->rx_fifo[s->rx_head] = f;
        s->rx_head = (s->rx_head + 1u) % NRF52_RADIO_FIFO_DEPTH;
        s->rx_count++;
    }

    if (s->state == RADIO_STATE_RX) {
        nrf52_radio_deliver_one(s);
    }
}

static int nrf52_radio_chr_can_receive(void *opaque)
{
    return NRF52_RADIO_LINE_MAX;
}

static void nrf52_radio_chr_receive(void *opaque, const uint8_t *buf, int size)
{
    NRF52RadioState *s = NRF52_RADIO(opaque);
    int i;

    for (i = 0; i < size; i++) {
        char c = (char)buf[i];
        if (c == '\r') {
            continue;
        }
        if (c == '\n') {
            if (s->line_len > 0) {
                s->line_buf[s->line_len] = '\0';
                nrf52_radio_handle_line(s, s->line_buf);
                s->line_len = 0;
            }
        } else if (s->line_len + 1 < sizeof(s->line_buf)) {
            s->line_buf[s->line_len++] = c;
        }
    }
}

static uint64_t nrf52_radio_read(void *opaque, hwaddr offset, unsigned int size)
{
    NRF52RadioState *s = NRF52_RADIO(opaque);

    switch (offset) {
    case R_EVENTS_READY:    return s->events_ready;
    case R_EVENTS_ADDRESS:  return s->events_address;
    case R_EVENTS_PAYLOAD:  return s->events_payload;
    case R_EVENTS_END:      return s->events_end;
    case R_EVENTS_DISABLED: return s->events_disabled;
    case R_SHORTS:          return s->shorts;
    case R_INTENSET:
    case R_INTENCLR:        return s->inten;
    case R_CRCSTATUS:       return s->crcstatus;
    case R_PACKETPTR:       return s->packetptr;
    case R_FREQUENCY:       return s->frequency;
    case R_TXPOWER:         return s->txpower;
    case R_MODE:            return s->mode;
    case R_PCNF0:           return s->pcnf0;
    case R_PCNF1:           return s->pcnf1;
    case R_BASE0:           return s->base0;
    case R_BASE1:           return s->base1;
    case R_PREFIX0:         return s->prefix0;
    case R_PREFIX1:         return s->prefix1;
    case R_TXADDRESS:       return s->txaddress;
    case R_RXADDRESSES:     return s->rxaddresses;
    case R_CRCCNF:          return s->crccnf;
    case R_CRCPOLY:         return s->crcpoly;
    case R_CRCINIT:         return s->crcinit;
    case R_STATE:           return s->state;
    case R_MODECNF0:        return s->modecnf0;
    case R_POWER:           return s->power;
    default:
        qemu_log_mask(LOG_UNIMP,
                      "nrf52_radio: read 0x%" HWADDR_PRIx "\n", offset);
        return 0;
    }
}

static void nrf52_radio_write(void *opaque, hwaddr offset, uint64_t value,
                              unsigned int size)
{
    NRF52RadioState *s = NRF52_RADIO(opaque);
    uint32_t v = (uint32_t)value;

    if (offset != R_POWER && !s->power) {
        return;
    }

    switch (offset) {
    case R_TASKS_TXEN:
        if (v & 1u) {
            timer_del(&s->rx_deliver_timer);
            nrf52_radio_flush_rx(s);
            s->events_ready = 1;
            if (s->shorts & SHORT_READY_START) {
                nrf52_radio_start_tx(s);
            } else {
                s->state = RADIO_STATE_TXIDLE;
            }
            nrf52_radio_update_irq(s);
        }
        break;
    case R_TASKS_RXEN:
        if (v & 1u) {
            timer_del(&s->tx_timer);
            s->events_ready = 1;
            if (s->shorts & SHORT_READY_START) {
                nrf52_radio_start_rx(s);
            } else {
                s->state = RADIO_STATE_RXIDLE;
            }
            nrf52_radio_update_irq(s);
        }
        break;
    case R_TASKS_START:
        if (v & 1u) {
            if (s->state == RADIO_STATE_TXIDLE) {
                nrf52_radio_start_tx(s);
            } else if (s->state == RADIO_STATE_RXIDLE) {
                nrf52_radio_start_rx(s);
            }
        }
        break;
    case R_TASKS_STOP:
        if (v & 1u) {
            timer_del(&s->tx_timer);
            timer_del(&s->rx_deliver_timer);
            if (s->state == RADIO_STATE_TX) {
                s->state = RADIO_STATE_TXIDLE;
            } else if (s->state == RADIO_STATE_RX) {
                s->state = RADIO_STATE_RXIDLE;
            }
        }
        break;
    case R_TASKS_DISABLE:
        if (v & 1u) {
            timer_del(&s->tx_timer);
            timer_del(&s->rx_deliver_timer);
            nrf52_radio_flush_rx(s);
            s->state = RADIO_STATE_DISABLED;
            s->events_disabled = 1;
            nrf52_radio_update_irq(s);
        }
        break;
    case R_EVENTS_READY:
        s->events_ready = v ? 1u : 0u;
        nrf52_radio_update_irq(s);
        break;
    case R_EVENTS_ADDRESS:
        s->events_address = v ? 1u : 0u;
        nrf52_radio_update_irq(s);
        break;
    case R_EVENTS_PAYLOAD:
        s->events_payload = v ? 1u : 0u;
        nrf52_radio_update_irq(s);
        break;
    case R_EVENTS_END:
        s->events_end = v ? 1u : 0u;
        nrf52_radio_update_irq(s);
        break;
    case R_EVENTS_DISABLED:
        s->events_disabled = v ? 1u : 0u;
        nrf52_radio_update_irq(s);
        break;
    case R_SHORTS:      s->shorts = v; break;
    case R_INTENSET:    s->inten |= v; nrf52_radio_update_irq(s); break;
    case R_INTENCLR:    s->inten &= ~v; nrf52_radio_update_irq(s); break;
    case R_PACKETPTR:   s->packetptr = v; break;
    case R_FREQUENCY:   s->frequency = v; break;
    case R_TXPOWER:     s->txpower = v; break;
    case R_MODE:        s->mode = v; break;
    case R_PCNF0:       s->pcnf0 = v; break;
    case R_PCNF1:       s->pcnf1 = v; break;
    case R_BASE0:       s->base0 = v; break;
    case R_BASE1:       s->base1 = v; break;
    case R_PREFIX0:     s->prefix0 = v; break;
    case R_PREFIX1:     s->prefix1 = v; break;
    case R_TXADDRESS:   s->txaddress = v; break;
    case R_RXADDRESSES: s->rxaddresses = v; break;
    case R_CRCCNF:      s->crccnf = v; break;
    case R_CRCPOLY:     s->crcpoly = v; break;
    case R_CRCINIT:     s->crcinit = v; break;
    case R_MODECNF0:    s->modecnf0 = v; break;
    case R_POWER:
        s->power = v & 1u;
        if (!s->power) {
            timer_del(&s->tx_timer);
            timer_del(&s->rx_deliver_timer);
            nrf52_radio_flush_rx(s);
            s->state = RADIO_STATE_DISABLED;
            s->events_ready = s->events_address = s->events_payload = 0;
            s->events_end = s->events_disabled = 0;
            nrf52_radio_update_irq(s);
        }
        break;
    default:
        qemu_log_mask(LOG_UNIMP,
                      "nrf52_radio: write 0x%" HWADDR_PRIx " <- 0x%x\n",
                      offset, v);
        break;
    }
}

static const MemoryRegionOps nrf52_radio_ops = {
    .read = nrf52_radio_read,
    .write = nrf52_radio_write,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

static void nrf52_radio_reset(DeviceState *dev)
{
    NRF52RadioState *s = NRF52_RADIO(dev);

    timer_del(&s->tx_timer);
    timer_del(&s->rx_deliver_timer);
    nrf52_radio_flush_rx(s);

    s->state = RADIO_STATE_DISABLED;
    s->events_ready = 0;
    s->events_address = 0;
    s->events_payload = 0;
    s->events_end = 0;
    s->events_disabled = 0;
    s->shorts = 0;
    s->inten = 0;
    s->crcstatus = 0;
    s->packetptr = 0;
    s->frequency = 2;
    s->txpower = 0;
    s->mode = 0;
    s->pcnf0 = 0;
    s->pcnf1 = 0;
    s->base0 = 0;
    s->base1 = 0;
    s->prefix0 = 0;
    s->prefix1 = 0;
    s->txaddress = 0;
    s->rxaddresses = 0;
    s->crccnf = 0;
    s->crcpoly = 0;
    s->crcinit = 0;
    s->modecnf0 = 0;
    s->power = 1;
    s->line_len = 0;
}

static void nrf52_radio_realize(DeviceState *dev, Error **errp)
{
    NRF52RadioState *s = NRF52_RADIO(dev);

    if (!s->dma_memory) {
        error_setg(errp, "nrf52_radio: memory link property must be set");
        return;
    }
    address_space_init(&s->dma_as, s->dma_memory, "nrf52_radio.dma");
    qemu_chr_fe_set_handlers(&s->chr, nrf52_radio_chr_can_receive,
                             nrf52_radio_chr_receive, NULL, NULL,
                             s, NULL, true);
}

static void nrf52_radio_init(Object *obj)
{
    NRF52RadioState *s = NRF52_RADIO(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->mmio, obj, &nrf52_radio_ops, s,
                          "nrf52_soc.radio", NRF52_RADIO_SIZE);
    sysbus_init_mmio(sbd, &s->mmio);
    sysbus_init_irq(sbd, &s->irq);

    timer_init_ns(&s->tx_timer, QEMU_CLOCK_VIRTUAL, nrf52_radio_tx_done, s);
    timer_init_ns(&s->rx_deliver_timer, QEMU_CLOCK_VIRTUAL,
                  nrf52_radio_rx_deliver_cb, s);
}

static void nrf52_radio_finalize(Object *obj)
{
    NRF52RadioState *s = NRF52_RADIO(obj);

    timer_del(&s->tx_timer);
    timer_del(&s->rx_deliver_timer);
}

static const Property nrf52_radio_properties[] = {
    DEFINE_PROP_CHR("chardev", NRF52RadioState, chr),
    DEFINE_PROP_LINK("memory", NRF52RadioState, dma_memory,
                     TYPE_MEMORY_REGION, MemoryRegion *),
};

static void nrf52_radio_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = nrf52_radio_realize;
    device_class_set_legacy_reset(dc, nrf52_radio_reset);
    device_class_set_props(dc, nrf52_radio_properties);
}

static const TypeInfo nrf52_radio_info = {
    .name = TYPE_NRF52_RADIO,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(NRF52RadioState),
    .instance_init = nrf52_radio_init,
    .instance_finalize = nrf52_radio_finalize,
    .class_init = nrf52_radio_class_init,
};

static void nrf52_radio_register_types(void)
{
    type_register_static(&nrf52_radio_info);
}

type_init(nrf52_radio_register_types)
