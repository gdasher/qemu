/*
 * PIC18F27J53 SoC implementation
 *
 * Models the PIC18F27J53 SFR map (verified against XC8 v2.50 pic18f27j53.h):
 *   - 128 KB Flash (0x00000..0x1FFFF), 3760 B RAM (0x000..0xEAF incl. Bank 13 USB)
 *   - GPIO Ports A/B/C with RB0/INT0 edge interrupt & Sleep wake
 *   - Hardware RTCC with EECON2 0x55/0xAA unlock, BCD calendar & alarm (PIR3.RTCCIF)
 *   - MSSP1 I2C Master (PIR1.SSP1IF) & MSSP2 SPI Master (PIR3.SSP2IF, SSIBus)
 *   - 12-bit ADC with ADCAL calibration
 *   - Full-Speed USB 2.0 SIE with Bank 13 BDT DMA & 4-deep USTAT FIFO
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/log.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "system/address-spaces.h"
#include "system/memory.h"
#include "pic18j53_soc.h"

/* Exact PIC18F27J53 SFR addresses (from Microchip pic18f27j53.h) */
#define REG_PPSCON      0xEBF
#define REG_UEP0        0xF26
#define REG_UEP15       0xF35
#define REG_UIE         0xF36
#define REG_UEIE        0xF37
#define REG_UADDR       0xF38
#define REG_UCFG        0xF39
#define REG_RTCVALL     0xF3A
#define REG_RTCVALH     0xF3B
#define REG_RTCCAL      0xF3E
#define REG_RTCCFG      0xF3F
#define REG_ALRMVALL    0xF44
#define REG_ALRMVALH    0xF45
#define REG_ALRMRPT     0xF46
#define REG_ALRMCFG     0xF47
#define REG_ANCON0      0xF48
#define REG_ANCON1      0xF49
#define REG_UIR         0xF62
#define REG_UEIR        0xF63
#define REG_USTAT       0xF64
#define REG_UCON        0xF65
#define REG_SSP2CON2    0xF71
#define REG_SSP2CON1    0xF72
#define REG_SSP2STAT    0xF73
#define REG_SSP2ADD     0xF74
#define REG_SSP2BUF     0xF75
#define REG_PORTA       0xF80
#define REG_PORTB       0xF81
#define REG_PORTC       0xF82
#define REG_LATA        0xF89
#define REG_LATB        0xF8A
#define REG_LATC        0xF8B
#define REG_TRISA       0xF92
#define REG_TRISB       0xF93
#define REG_TRISC       0xF94
#define REG_OSCTUNE     0xF9B
#define REG_PIE1        0xF9D
#define REG_PIR1        0xF9E
#define REG_IPR1        0xF9F
#define REG_PIE2        0xFA0
#define REG_PIR2        0xFA1
#define REG_IPR2        0xFA2
#define REG_PIE3        0xFA3
#define REG_PIR3        0xFA4
#define REG_IPR3        0xFA5
#define REG_EECON2      0xFA7
#define REG_ADCON1      0xFC1
#define REG_ADCON0      0xFC2
#define REG_ADRESL      0xFC3
#define REG_ADRESH      0xFC4
#define REG_SSP1CON2    0xFC5
#define REG_SSP1CON1    0xFC6
#define REG_SSP1STAT    0xFC7
#define REG_SSP1ADD     0xFC8
#define REG_SSP1BUF     0xFC9
#define REG_T1CON       0xFCD
#define REG_RCON        0xFD0
#define REG_OSCCON      0xFD3
#define REG_INTCON3     0xFF0
#define REG_INTCON2     0xFF1
#define REG_INTCON      0xFF2

/* Key bit masks */
#define PIR1_SSP1IF     (1u << 3)
#define PIR3_RTCCIF     (1u << 0)
#define PIR3_SSP2IF     (1u << 7)

#define INTCON_INT0IF   (1u << 1)
#define INTCON_INT0IE   (1u << 4)
#define INTCON_PEIE     (1u << 6)
#define INTCON_GIE      (1u << 7)
#define INTCON2_INTEDG0 (1u << 6)

#define UIR_URSTIF      (1u << 0)
#define UIR_ACTVIF      (1u << 2)
#define UIR_TRNIF       (1u << 3)
#define UIR_IDLEIF      (1u << 4)
#define UIR_STALLIF     (1u << 5)

#define UCON_USBEN      (1u << 3)
#define UCON_PKTDIS     (1u << 4)
#define UCON_SE0        (1u << 5)
#define UCFG_UPUEN      (1u << 4)

#define BD_BASE_ADDR    0x0D00u
#define BD_UOWN         0x80u
#define BD_BSTALL       0x04u

/* =========================================================================
 * Interrupt Fan-In
 * ========================================================================= */
static void pic18j53_update_irq(PIC18J53SocState *s)
{
    bool ipen = (s->rcon & 0x80u) != 0;
    bool peie = (s->cpu.env.intcon0 & INTCON_PEIE) != 0;
    bool high = false, low = false;

    /* INT0 is always high priority when INT0IE && INT0IF */
    if ((s->intcon_lo & INTCON_INT0IE) && (s->intcon_lo & INTCON_INT0IF)) {
        high = true;
    }

    /* Peripheral interrupts (PIR1..3 & PIE1..3) */
    for (int i = 0; i < 3; i++) {
        uint8_t pend = s->pir[i] & s->pie[i];
        if (!pend) {
            continue;
        }
        if (!ipen) {
            if (peie) {
                high = true;
            }
        } else {
            if (pend & s->ipr[i]) {
                high = true;
            }
            if (pend & ~s->ipr[i]) {
                low = true;
            }
        }
    }

    qemu_set_irq(s->cpu_irq_high, high);
    qemu_set_irq(s->cpu_irq_low, low);
}

/* =========================================================================
 * BCD & RTCC Calendar Helpers
 * ========================================================================= */
static uint8_t bcd2bin(uint8_t b) { return (uint8_t)(((b >> 4) * 10u) + (b & 0x0Fu)); }
static uint8_t bin2bcd(uint8_t v) { return (uint8_t)(((v / 10u) << 4) | (v % 10u)); }

static uint8_t days_in_mo(uint16_t yr, uint8_t mo)
{
    static const uint8_t k_dim[12] = { 31,28,31,30,31,30,31,31,30,31,30,31 };
    if (mo < 1 || mo > 12) return 30;
    uint8_t d = k_dim[mo - 1];
    if (mo == 2 && ((yr % 4 == 0 && yr % 100 != 0) || yr % 400 == 0)) {
        d = 29;
    }
    return d;
}

static void rtcc_tick_one_second(PIC18J53SocState *s)
{
    if (!(s->rtccfg & 0x80u)) {
        return; /* RTCEN == 0 */
    }

    uint8_t sc = bcd2bin(s->rtc_sc) + 1;
    uint8_t mn = bcd2bin(s->rtc_mn);
    uint8_t hr = bcd2bin(s->rtc_hr);
    uint8_t dy = bcd2bin(s->rtc_dy);
    uint8_t mo = bcd2bin(s->rtc_mo);
    uint8_t yr = bcd2bin(s->rtc_yr);
    uint8_t wd = s->rtc_wd & 0x07u;

    if (sc >= 60) {
        sc = 0; mn++;
        if (mn >= 60) {
            mn = 0; hr++;
            if (hr >= 24) {
                hr = 0;
                wd = (wd + 1) % 7;
                dy++;
                if (dy > days_in_mo(2000u + yr, mo)) {
                    dy = 1; mo++;
                    if (mo > 12) {
                        mo = 1;
                        yr = (yr + 1) % 100;
                    }
                }
            }
        }
    }

    s->rtc_sc = bin2bcd(sc);
    s->rtc_mn = bin2bcd(mn);
    s->rtc_hr = bin2bcd(hr);
    s->rtc_dy = bin2bcd(dy);
    s->rtc_mo = bin2bcd(mo);
    s->rtc_yr = bin2bcd(yr);
    s->rtc_wd = wd;

    /* Check hardware alarm match */
    if (s->alrmcfg & 0x80u) {
        uint8_t amask = (s->alrmcfg >> 2) & 0x0Fu;
        bool match = false;
        switch (amask) {
        case 0x01: /* every second */
            match = true;
            break;
        case 0x03: /* every minute */
            match = (s->rtc_sc == s->alrm_sc);
            break;
        case 0x05: /* every hour */
            match = (s->rtc_mn == s->alrm_mn && s->rtc_sc == s->alrm_sc);
            break;
        case 0x06: /* once a day (HH:MM:SS) */
        default:
            match = (s->rtc_hr == s->alrm_hr && s->rtc_mn == s->alrm_mn &&
                     s->rtc_sc == s->alrm_sc);
            break;
        }
        if (match) {
            s->pir[2] |= PIR3_RTCCIF;
            if (!(s->alrmcfg & 0x40u)) { /* CHIME == 0 */
                if (s->alrmrpt == 0) {
                    s->alrmcfg &= ~0x80u; /* disable ALRMEN */
                } else {
                    s->alrmrpt--;
                }
            }
            pic18j53_update_irq(s);
        }
    }
}

void pic18j53_soc_rtcc_advance(PIC18J53SocState *s, uint32_t seconds)
{
    for (uint32_t i = 0; i < seconds; i++) {
        rtcc_tick_one_second(s);
    }
}

void pic18j53_soc_rtcc_format(const PIC18J53SocState *s, char *buf, size_t len)
{
    snprintf(buf, len, "20%02u-%02u-%02u %02u:%02u:%02u",
             bcd2bin(s->rtc_yr), bcd2bin(s->rtc_mo), bcd2bin(s->rtc_dy),
             bcd2bin(s->rtc_hr), bcd2bin(s->rtc_mn), bcd2bin(s->rtc_sc));
}

/* =========================================================================
 * USB SIE Helpers (Direct DMA into Bank 13 RAM 0x0D00..0x0EAF)
 * ========================================================================= */
static void usb_push_ustat(PIC18J53SocState *s, uint8_t ustat_val)
{
    if (s->ustat_count < 4) {
        uint8_t tail = (s->ustat_head + s->ustat_count) & 3u;
        s->ustat_fifo[tail] = ustat_val;
        s->ustat_count++;
    }
    s->uir |= UIR_TRNIF;
}

bool pic18j53_usb_is_enabled(const PIC18J53SocState *s)
{
    return (s->ucon & UCON_USBEN) != 0;
}

bool pic18j53_usb_pullup_enabled(const PIC18J53SocState *s)
{
    return ((s->ucon & UCON_USBEN) != 0) && ((s->ucfg & UCFG_UPUEN) != 0);
}

void pic18j53_usb_bus_reset(PIC18J53SocState *s)
{
    if (!(s->ucon & UCON_USBEN)) {
        return;
    }
    s->uaddr = 0;
    s->ucon &= ~UCON_PKTDIS;
    s->ustat_head = 0;
    s->ustat_count = 0;
    s->uir &= ~UIR_TRNIF;
    s->uir |= UIR_URSTIF;
    /* Disarm all endpoints/BDs on USB bus reset until firmware's URSTIF
     * handler finishes re-initializing UEP0 and re-arms BD_EP0_OUT. */
    memset(s->uep, 0, sizeof(s->uep));
    if (s->ram_ptr) {
        for (unsigned i = 0; i < 32; i++) {
            s->ram_ptr[BD_BASE_ADDR + i * 4u] &= ~BD_UOWN;
        }
    }
}

int pic18j53_usb_setup(PIC18J53SocState *s, const uint8_t pkt[8])
{
    if (!(s->ucon & UCON_USBEN) || !s->ram_ptr) {
        return PIC18J53_USB_NAK;
    }
    if ((s->uir & UIR_URSTIF) || (s->ucon & UCON_PKTDIS) || !(s->uep[0] & 0x04u)) {
        return PIC18J53_USB_NAK;
    }
    /* EP0 OUT BD is at 0x0D00 */
    uint8_t *bd = &s->ram_ptr[BD_BASE_ADDR];
    if (!(bd[0] & BD_UOWN)) {
        return PIC18J53_USB_NAK;
    }
    uint16_t buf_addr = (uint16_t)bd[2] | ((uint16_t)bd[3] << 8);
    if (buf_addr + 8u > PIC18J53_RAM_SIZE) {
        return PIC18J53_USB_STALL;
    }
    memcpy(&s->ram_ptr[buf_addr], pkt, 8);
    bd[1] = 8;
    /* Return BD to CPU: clear UOWN, set PID = 0x0D (SETUP) in bits [5:2] */
    bd[0] = (0x0Du << 2);
    s->ucon |= UCON_PKTDIS;
    usb_push_ustat(s, 0x00); /* EP0 OUT */
    return PIC18J53_USB_OK;
}

int pic18j53_usb_host_in(PIC18J53SocState *s, uint8_t ep, uint8_t *out, uint8_t *len)
{
    if (!(s->ucon & UCON_USBEN) || !s->ram_ptr || ep > 15) {
        return PIC18J53_USB_NAK;
    }
    if ((s->uir & UIR_URSTIF) || (ep == 0 && (s->ucon & UCON_PKTDIS))) {
        return PIC18J53_USB_NAK;
    }
    if (s->uep[ep] & 0x01u) { /* EPSTALL */
        s->uir |= UIR_STALLIF;
        return PIC18J53_USB_STALL;
    }
    uint8_t *bd = &s->ram_ptr[BD_BASE_ADDR + (ep * 2u + 1u) * 4u];
    if (!(bd[0] & BD_UOWN)) {
        return PIC18J53_USB_NAK;
    }
    if (bd[0] & BD_BSTALL) {
        s->uir |= UIR_STALLIF;
        return PIC18J53_USB_STALL;
    }
    uint8_t cnt = bd[1];
    uint16_t buf_addr = (uint16_t)bd[2] | ((uint16_t)bd[3] << 8);
    if (buf_addr + cnt > PIC18J53_RAM_SIZE) {
        return PIC18J53_USB_STALL;
    }
    if (cnt > 0 && out) {
        memcpy(out, &s->ram_ptr[buf_addr], cnt);
    }
    if (len) {
        *len = cnt;
    }
    bd[0] = (0x09u << 2); /* PID = IN, UOWN = 0 */
    usb_push_ustat(s, (uint8_t)((ep << 3) | 0x04u)); /* EPn IN */
    return PIC18J53_USB_OK;
}

int pic18j53_usb_host_out(PIC18J53SocState *s, uint8_t ep, const uint8_t *data, uint8_t len)
{
    if (!(s->ucon & UCON_USBEN) || !s->ram_ptr || ep > 15) {
        return PIC18J53_USB_NAK;
    }
    if ((s->uir & UIR_URSTIF) || (ep == 0 && (s->ucon & UCON_PKTDIS))) {
        return PIC18J53_USB_NAK;
    }
    if (s->uep[ep] & 0x01u) {
        s->uir |= UIR_STALLIF;
        return PIC18J53_USB_STALL;
    }
    uint8_t *bd = &s->ram_ptr[BD_BASE_ADDR + (ep * 2u) * 4u];
    if (!(bd[0] & BD_UOWN)) {
        return PIC18J53_USB_NAK;
    }
    if (bd[0] & BD_BSTALL) {
        s->uir |= UIR_STALLIF;
        return PIC18J53_USB_STALL;
    }
    uint16_t buf_addr = (uint16_t)bd[2] | ((uint16_t)bd[3] << 8);
    uint8_t max_cnt = bd[1];
    uint8_t copy = (len <= max_cnt) ? len : max_cnt;
    if (buf_addr + copy > PIC18J53_RAM_SIZE) {
        return PIC18J53_USB_STALL;
    }
    if (copy > 0 && data) {
        memcpy(&s->ram_ptr[buf_addr], data, copy);
    }
    bd[1] = copy;
    bd[0] = (0x01u << 2); /* PID = OUT, UOWN = 0 */
    usb_push_ustat(s, (uint8_t)(ep << 3)); /* EPn OUT */
    return PIC18J53_USB_OK;
}

/* =========================================================================
 * GPIO Helpers
 * ========================================================================= */
static void notify_port_outputs(PIC18J53SocState *s, uint8_t port, uint8_t old_out)
{
    uint8_t new_out = s->lat[port] & ~s->tris[port];
    if (!s->pin_change_fn) {
        return;
    }
    uint8_t diff = old_out ^ new_out;
    for (uint8_t pin = 0; pin < 8; pin++) {
        if (diff & (1u << pin)) {
            s->pin_change_fn(s->pin_change_opaque, port, pin,
                             (new_out & (1u << pin)) != 0);
        }
    }
}

void pic18j53_soc_set_pin(PIC18J53SocState *s, uint8_t port, uint8_t pin, bool level)
{
    if (port >= 3 || pin >= 8) {
        return;
    }
    uint8_t mask = (uint8_t)(1u << pin);
    bool old_lvl = (s->ext_in[port] & mask) != 0;
    if (level) {
        s->ext_in[port] |= mask;
    } else {
        s->ext_in[port] &= ~mask;
    }

    /* RB0 / INT0 edge detection */
    if (port == 1 && pin == 0 && (old_lvl != level)) {
        bool want_rising = (s->intcon2 & INTCON2_INTEDG0) != 0;
        if ((want_rising && level) || (!want_rising && !level)) {
            s->intcon_lo |= INTCON_INT0IF;
            pic18j53_update_irq(s);
        }
    }
}

bool pic18j53_soc_get_pin(const PIC18J53SocState *s, uint8_t port, uint8_t pin)
{
    if (port >= 3 || pin >= 8) {
        return false;
    }
    uint8_t mask = (uint8_t)(1u << pin);
    uint8_t val = (s->lat[port] & ~s->tris[port]) | (s->ext_in[port] & s->tris[port]);
    return (val & mask) != 0;
}

/* =========================================================================
 * Unified SFR Read / Write (0xEB0..0xFFF)
 * ========================================================================= */
static uint64_t pic18j53_sfr_read(void *opaque, hwaddr offset, unsigned size)
{
    PIC18J53SocState *s = opaque;
    uint32_t addr = PIC18J53_SFR_BASE + (uint32_t)offset;

    switch (addr) {
    case REG_PORTA ... REG_PORTC: {
        uint8_t p = (uint8_t)(addr - REG_PORTA);
        return (s->lat[p] & ~s->tris[p]) | (s->ext_in[p] & s->tris[p]);
    }
    case REG_LATA ... REG_LATC:
        return s->lat[addr - REG_LATA];
    case REG_TRISA ... REG_TRISC:
        return s->tris[addr - REG_TRISA];

    /* Interrupts */
    case REG_INTCON:
        return (s->intcon_lo & 0x3Fu) | (s->cpu.env.intcon0 & 0xC0u);
    case REG_INTCON2:
        return s->intcon2;
    case REG_INTCON3:
        return s->intcon3;
    case REG_RCON:
        return s->rcon;
    case REG_PIE1: return s->pie[0];
    case REG_PIR1: return s->pir[0];
    case REG_IPR1: return s->ipr[0];
    case REG_PIE2: return s->pie[1];
    case REG_PIR2: return s->pir[1];
    case REG_IPR2: return s->ipr[1];
    case REG_PIE3: return s->pie[2];
    case REG_PIR3: return s->pir[2];
    case REG_IPR3: return s->ipr[2];

    /* Hardware RTCC */
    case REG_RTCCFG:
        return s->rtccfg & ~0x10u; /* RTCSYNC = 0 (safe window) */
    case REG_RTCCAL:
        return s->rtccal;
    case REG_RTCVALL:
        switch (s->rtccfg & 0x03u) {
        case 3: return s->rtc_yr;
        case 2: return s->rtc_dy;
        case 1: return s->rtc_hr;
        default: return s->rtc_sc;
        }
    case REG_RTCVALH: {
        uint8_t ptr = s->rtccfg & 0x03u;
        uint8_t v = 0;
        switch (ptr) {
        case 3: v = 0; break;
        case 2: v = s->rtc_mo; break;
        case 1: v = s->rtc_wd; break;
        default: v = s->rtc_mn; break;
        }
        if (ptr > 0) {
            s->rtccfg = (s->rtccfg & ~0x03u) | (ptr - 1u);
        }
        return v;
    }
    case REG_ALRMCFG:
        return s->alrmcfg;
    case REG_ALRMRPT:
        return s->alrmrpt;
    case REG_ALRMVALL:
        switch (s->alrmcfg & 0x03u) {
        case 2: return s->alrm_dy;
        case 1: return s->alrm_hr;
        default: return s->alrm_sc;
        }
    case REG_ALRMVALH: {
        uint8_t ptr = s->alrmcfg & 0x03u;
        uint8_t v = 0;
        switch (ptr) {
        case 2: v = s->alrm_mo; break;
        case 1: v = s->alrm_wd; break;
        default: v = s->alrm_mn; break;
        }
        if (ptr > 0) {
            s->alrmcfg = (s->alrmcfg & ~0x03u) | (ptr - 1u);
        }
        return v;
    }

    /* MSSP1 I2C1 */
    case REG_SSP1CON1: return s->ssp1con1;
    case REG_SSP1CON2: return s->ssp1con2;
    case REG_SSP1STAT: return s->ssp1stat;
    case REG_SSP1ADD:  return s->ssp1add;
    case REG_SSP1BUF:
        s->ssp1stat &= ~0x01u;
        return s->ssp1buf;

    /* MSSP2 SPI2 */
    case REG_SSP2CON1: return s->ssp2con1;
    case REG_SSP2CON2: return s->ssp2con2;
    case REG_SSP2STAT: return s->ssp2stat;
    case REG_SSP2ADD:  return s->ssp2add;
    case REG_SSP2BUF:
        s->ssp2stat &= ~0x01u;
        return s->ssp2buf;

    /* 12-bit ADC */
    case REG_ADCON0: return s->adcon0;
    case REG_ADCON1: return s->adcon1;
    case REG_ADRESL: return s->adresl;
    case REG_ADRESH: return s->adresh;

    /* USB SIE */
    case REG_UCON:  return s->ucon & ~UCON_SE0;
    case REG_UCFG:  return s->ucfg;
    case REG_UIR:   return s->uir;
    case REG_UIE:   return s->uie;
    case REG_UEIR:  return s->ueir;
    case REG_UEIE:  return s->ueie;
    case REG_UADDR: return s->uaddr;
    case REG_USTAT:
        return (s->ustat_count > 0) ? s->ustat_fifo[s->ustat_head] : 0;
    case REG_UEP0 ... REG_UEP15:
        return s->uep[addr - REG_UEP0];

    default:
        return s->sfr_raw[offset];
    }
}

static void pic18j53_sfr_write(void *opaque, hwaddr offset, uint64_t val64,
                               unsigned size)
{
    PIC18J53SocState *s = opaque;
    uint32_t addr = PIC18J53_SFR_BASE + (uint32_t)offset;
    uint8_t val = (uint8_t)(val64 & 0xFFu);

    /* EECON2 unlock state machine */
    if (addr == REG_EECON2) {
        if (val == 0x55u) {
            s->eecon2_state = 1;
        } else if (val == 0xAAu && s->eecon2_state == 1) {
            s->eecon2_state = 2;
        } else {
            s->eecon2_state = 0;
        }
        return;
    }
    bool unlocked = (s->eecon2_state == 2);
    s->eecon2_state = 0;

    switch (addr) {
    case REG_PORTA ... REG_PORTC: {
        uint8_t p = (uint8_t)(addr - REG_PORTA);
        uint8_t old = s->lat[p] & ~s->tris[p];
        s->lat[p] = val;
        notify_port_outputs(s, p, old);
        break;
    }
    case REG_LATA ... REG_LATC: {
        uint8_t p = (uint8_t)(addr - REG_LATA);
        uint8_t old = s->lat[p] & ~s->tris[p];
        s->lat[p] = val;
        notify_port_outputs(s, p, old);
        break;
    }
    case REG_TRISA ... REG_TRISC: {
        uint8_t p = (uint8_t)(addr - REG_TRISA);
        uint8_t old = s->lat[p] & ~s->tris[p];
        s->tris[p] = val;
        notify_port_outputs(s, p, old);
        break;
    }

    /* Interrupts */
    case REG_INTCON:
        s->intcon_lo = val & 0x3Fu;
        s->cpu.env.intcon0 = (s->cpu.env.intcon0 & ~0xC0u) | (val & 0xC0u);
        pic18j53_update_irq(s);
        if (s->cpu.env.intreq) {
            cpu_interrupt(CPU(&s->cpu), CPU_INTERRUPT_HARD);
        }
        break;
    case REG_INTCON2:
        s->intcon2 = val;
        break;
    case REG_INTCON3:
        s->intcon3 = val;
        break;
    case REG_RCON:
        s->rcon = val;
        if (val & 0x80u) {
            s->cpu.env.intcon0 |= (1u << PIC18_INTCON0_IPEN);
        } else {
            s->cpu.env.intcon0 &= ~(1u << PIC18_INTCON0_IPEN);
        }
        pic18j53_update_irq(s);
        break;
    case REG_PIE1: s->pie[0] = val; pic18j53_update_irq(s); break;
    case REG_PIR1: s->pir[0] = val; pic18j53_update_irq(s); break;
    case REG_IPR1: s->ipr[0] = val; pic18j53_update_irq(s); break;
    case REG_PIE2: s->pie[1] = val; pic18j53_update_irq(s); break;
    case REG_PIR2: s->pir[1] = val; pic18j53_update_irq(s); break;
    case REG_IPR2: s->ipr[1] = val; pic18j53_update_irq(s); break;
    case REG_PIE3: s->pie[2] = val; pic18j53_update_irq(s); break;
    case REG_PIR3: s->pir[2] = val; pic18j53_update_irq(s); break;
    case REG_IPR3: s->ipr[2] = val; pic18j53_update_irq(s); break;

    /* Hardware RTCC */
    case REG_RTCCFG: {
        uint8_t cur = s->rtccfg;
        if (unlocked) {
            cur = (cur & ~0x20u) | (val & 0x20u); /* RTCWREN */
        }
        if (cur & 0x20u) {
            cur = (cur & ~0x80u) | (val & 0x80u); /* RTCEN writable when RTCWREN=1 */
        }
        /* RTCOE (bit 2) and RTCPTR (bits 1:0) always writable */
        cur = (cur & ~0x07u) | (val & 0x07u);
        s->rtccfg = cur;
        break;
    }
    case REG_RTCCAL:
        s->rtccal = val;
        break;
    case REG_RTCVALL:
        if (s->rtccfg & 0x20u) {
            switch (s->rtccfg & 0x03u) {
            case 3: s->rtc_yr = val; break;
            case 2: s->rtc_dy = val; break;
            case 1: s->rtc_hr = val; break;
            default: s->rtc_sc = val; break;
            }
        }
        break;
    case REG_RTCVALH: {
        uint8_t ptr = s->rtccfg & 0x03u;
        if (s->rtccfg & 0x20u) {
            switch (ptr) {
            case 2: s->rtc_mo = val; break;
            case 1: s->rtc_wd = val & 0x07u; break;
            case 0: s->rtc_mn = val; break;
            default: break;
            }
        }
        if (ptr > 0) {
            s->rtccfg = (s->rtccfg & ~0x03u) | (ptr - 1u);
        }
        break;
    }
    case REG_ALRMCFG:
        s->alrmcfg = val;
        break;
    case REG_ALRMRPT:
        s->alrmrpt = val;
        break;
    case REG_ALRMVALL:
        switch (s->alrmcfg & 0x03u) {
        case 2: s->alrm_dy = val; break;
        case 1: s->alrm_hr = val; break;
        default: s->alrm_sc = val; break;
        }
        break;
    case REG_ALRMVALH: {
        uint8_t ptr = s->alrmcfg & 0x03u;
        switch (ptr) {
        case 2: s->alrm_mo = val; break;
        case 1: s->alrm_wd = val & 0x07u; break;
        case 0: s->alrm_mn = val; break;
        default: break;
        }
        if (ptr > 0) {
            s->alrmcfg = (s->alrmcfg & ~0x03u) | (ptr - 1u);
        }
        break;
    }

    /* MSSP1 I2C Master */
    case REG_SSP1CON1: s->ssp1con1 = val; break;
    case REG_SSP1STAT: s->ssp1stat = (s->ssp1stat & 0x3Fu) | (val & 0xC0u); break;
    case REG_SSP1ADD:  s->ssp1add = val; break;
    case REG_SSP1CON2:
        s->ssp1con2 = val;
        if (s->ssp1con1 & 0x20u) { /* SSPEN */
            if ((val & 0x01u) || (val & 0x02u)) { /* SEN or RSEN */
                if (s->i2c1_ops.start) {
                    s->i2c1_ops.start(s->i2c1_opaque);
                }
                s->ssp1con2 &= ~0x03u;
                s->pir[0] |= PIR1_SSP1IF;
                pic18j53_update_irq(s);
            } else if (val & 0x04u) { /* PEN */
                if (s->i2c1_ops.stop) {
                    s->i2c1_ops.stop(s->i2c1_opaque);
                }
                s->ssp1con2 &= ~0x04u;
                s->pir[0] |= PIR1_SSP1IF;
                pic18j53_update_irq(s);
            } else if (val & 0x08u) { /* RCEN */
                s->ssp1buf = s->i2c1_ops.recv_byte
                           ? s->i2c1_ops.recv_byte(s->i2c1_opaque) : 0xFFu;
                s->ssp1stat |= 0x01u;
                s->ssp1con2 &= ~0x08u;
                s->pir[0] |= PIR1_SSP1IF;
                pic18j53_update_irq(s);
            } else if (val & 0x10u) { /* ACKEN */
                if (s->i2c1_ops.send_ack) {
                    s->i2c1_ops.send_ack(s->i2c1_opaque, (val & 0x20u) == 0);
                }
                s->ssp1con2 &= ~0x10u;
                s->pir[0] |= PIR1_SSP1IF;
                pic18j53_update_irq(s);
            }
        }
        break;
    case REG_SSP1BUF:
        s->ssp1buf = val;
        if (s->ssp1con1 & 0x20u) {
            bool ack = s->i2c1_ops.send_byte
                     ? s->i2c1_ops.send_byte(s->i2c1_opaque, val) : false;
            if (ack) {
                s->ssp1con2 &= ~0x40u; /* ACKSTAT = 0 (ACK) */
            } else {
                s->ssp1con2 |= 0x40u;  /* ACKSTAT = 1 (NACK) */
            }
            s->ssp1stat &= ~0x04u;     /* R_nW = 0 (transfer complete) */
            s->pir[0] |= PIR1_SSP1IF;
            pic18j53_update_irq(s);
        }
        break;

    /* MSSP2 SPI Master */
    case REG_SSP2CON1: s->ssp2con1 = val; break;
    case REG_SSP2CON2: s->ssp2con2 = val; break;
    case REG_SSP2STAT: s->ssp2stat = (s->ssp2stat & 0x3Fu) | (val & 0xC0u); break;
    case REG_SSP2ADD:  s->ssp2add = val; break;
    case REG_SSP2BUF:
        if (s->ssp2con1 & 0x20u) {
            uint32_t rx = ssi_transfer(s->spi2_bus, val);
            s->ssp2buf = (uint8_t)(rx & 0xFFu);
            s->ssp2stat |= 0x01u;
            s->pir[2] |= PIR3_SSP2IF;
            pic18j53_update_irq(s);
        } else {
            s->ssp2buf = val;
        }
        break;

    /* 12-bit ADC */
    case REG_ADCON1:
        s->adcon1 = val;
        break;
    case REG_ADCON0:
        s->adcon0 = val;
        if ((val & 0x01u) && (val & 0x02u)) { /* ADON && GO_nDONE */
            if (!(s->adcon1 & 0x40u)) { /* not ADCAL */
                uint8_t ch = (val >> 2) & 0x0Fu;
                uint16_t raw = s->adc_read_fn
                             ? (s->adc_read_fn(s->adc_opaque, ch) & 0x0FFFu) : 0;
                if (s->adcon1 & 0x80u) { /* ADFM = 1 right-justified */
                    s->adresl = (uint8_t)(raw & 0xFFu);
                    s->adresh = (uint8_t)((raw >> 8) & 0x0Fu);
                } else {
                    s->adresh = (uint8_t)(raw >> 4);
                    s->adresl = (uint8_t)((raw & 0x0Fu) << 4);
                }
            }
            s->adcon0 &= ~0x02u; /* Conversion completes immediately */
        }
        break;

    /* USB SIE */
    case REG_UCON: {
        uint8_t prev = s->ucon;
        bool old_pu = pic18j53_usb_pullup_enabled(s);
        s->ucon = val & ~UCON_SE0;
        bool new_pu = pic18j53_usb_pullup_enabled(s);
        if (s->usb_pullup_fn && old_pu != new_pu) {
            s->usb_pullup_fn(s->usb_pullup_opaque, new_pu);
        }
        if (s->usb_notify_fn &&
            (((prev ^ s->ucon) & UCON_USBEN) ||
             ((prev & UCON_PKTDIS) && !(s->ucon & UCON_PKTDIS)))) {
            s->usb_notify_fn(s->usb_notify_opaque);
        }
        break;
    }
    case REG_UCFG: {
        bool old_pu = pic18j53_usb_pullup_enabled(s);
        s->ucfg = val;
        bool new_pu = pic18j53_usb_pullup_enabled(s);
        if (s->usb_pullup_fn && old_pu != new_pu) {
            s->usb_pullup_fn(s->usb_pullup_opaque, new_pu);
        }
        break;
    }
    case REG_UIE:   s->uie  = val; break;
    case REG_UEIR:  s->ueir &= val; break;
    case REG_UEIE:  s->ueie = val; break;
    case REG_UADDR: s->uaddr = val & 0x7Fu; break;
    case REG_UIR: {
        uint8_t prev = s->uir;
        /* Clearing TRNIF pops the 4-deep USTAT FIFO */
        if ((s->uir & UIR_TRNIF) && !(val & UIR_TRNIF)) {
            if (s->ustat_count > 0) {
                s->ustat_head = (s->ustat_head + 1u) & 3u;
                s->ustat_count--;
            }
        }
        s->uir = val & ~UIR_TRNIF;
        if (s->ustat_count > 0) {
            s->uir |= UIR_TRNIF;
        }
        if (s->usb_notify_fn &&
            (((prev & UIR_URSTIF) && !(s->uir & UIR_URSTIF)) ||
             ((prev & UIR_TRNIF) && !(val & UIR_TRNIF)))) {
            s->usb_notify_fn(s->usb_notify_opaque);
        }
        break;
    }
    case REG_UEP0 ... REG_UEP15:
        s->uep[addr - REG_UEP0] = val;
        break;

    case REG_PPSCON:
        if (unlocked) {
            s->sfr_raw[offset] = val & 0x01u;
        }
        break;

    default:
        s->sfr_raw[offset] = val;
        break;
    }
}

static uint64_t pic18j53_bdt_read(void *opaque, hwaddr offset, unsigned size)
{
    PIC18J53SocState *s = opaque;
    return s->ram_ptr[BD_BASE_ADDR + offset];
}

static void pic18j53_bdt_write(void *opaque, hwaddr offset, uint64_t val64,
                               unsigned size)
{
    PIC18J53SocState *s = opaque;
    uint8_t val = (uint8_t)(val64 & 0xFFu);

    s->ram_ptr[BD_BASE_ADDR + offset] = val;
    /* Notify USB host transport immediately when firmware hands a BD to the SIE */
    if ((s->ucon & UCON_USBEN) && (offset & 3u) == 0 &&
        (val & BD_UOWN) && s->usb_notify_fn) {
        s->usb_notify_fn(s->usb_notify_opaque);
    }
}

static const MemoryRegionOps pic18j53_bdt_ops = {
    .read = pic18j53_bdt_read,
    .write = pic18j53_bdt_write,
    .endianness = DEVICE_NATIVE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 1,
};

static const MemoryRegionOps pic18j53_sfr_ops = {
    .read = pic18j53_sfr_read,
    .write = pic18j53_sfr_write,
    .endianness = DEVICE_NATIVE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 1,
};

/* =========================================================================
 * Board Wiring Setters
 * ========================================================================= */
void pic18j53_soc_set_i2c1(PIC18J53SocState *s, const PIC18J53I2COps *ops, void *opaque)
{
    if (ops) {
        s->i2c1_ops = *ops;
    } else {
        memset(&s->i2c1_ops, 0, sizeof(s->i2c1_ops));
    }
    s->i2c1_opaque = opaque;
}

void pic18j53_soc_set_adc(PIC18J53SocState *s, PIC18J53AdcReadFn fn, void *opaque)
{
    s->adc_read_fn = fn;
    s->adc_opaque = opaque;
}

void pic18j53_soc_set_pin_cb(PIC18J53SocState *s, PIC18J53PinChangeFn fn, void *opaque)
{
    s->pin_change_fn = fn;
    s->pin_change_opaque = opaque;
}

void pic18j53_soc_set_usb_notify(PIC18J53SocState *s, PIC18J53UsbNotifyFn fn, void *opaque)
{
    s->usb_notify_fn = fn;
    s->usb_notify_opaque = opaque;
}

void pic18j53_soc_set_usb_pullup_cb(PIC18J53SocState *s, PIC18J53UsbPullupFn fn, void *opaque)
{
    s->usb_pullup_fn = fn;
    s->usb_pullup_opaque = opaque;
}

/* =========================================================================
 * QOM Lifecycle
 * ========================================================================= */
static void pic18j53_soc_reset(DeviceState *dev)
{
    PIC18J53SocState *s = PIC18F27J53_SOC(dev);

    memset(s->sfr_raw, 0, sizeof(s->sfr_raw));
    memset(s->lat, 0, sizeof(s->lat));
    memset(s->tris, 0xFF, sizeof(s->tris));
    memset(s->pir, 0, sizeof(s->pir));
    memset(s->pie, 0, sizeof(s->pie));
    memset(s->ipr, 0xFF, sizeof(s->ipr));
    s->intcon_lo = 0;
    s->intcon2 = 0xFF; /* INTEDG0..2 = 1 on reset */
    s->intcon3 = 0;
    s->rcon = 0x1C;
    s->eecon2_state = 0;

    /* Fresh POR RTCC reads year=00, month=01, day=01 */
    s->rtccfg = 0;
    s->rtccal = 0;
    s->rtc_yr = 0x00; s->rtc_mo = 0x01; s->rtc_dy = 0x01;
    s->rtc_wd = 0x06; s->rtc_hr = 0x00; s->rtc_mn = 0x00; s->rtc_sc = 0x00;
    s->alrmcfg = 0;
    s->alrmrpt = 0;
    s->alrm_mo = 0x01; s->alrm_dy = 0x01; s->alrm_wd = 0;
    s->alrm_hr = 0; s->alrm_mn = 0; s->alrm_sc = 0;

    s->ssp1con1 = s->ssp1con2 = s->ssp1stat = s->ssp1add = s->ssp1buf = 0;
    s->ssp2con1 = s->ssp2con2 = s->ssp2stat = s->ssp2add = s->ssp2buf = 0;
    s->adcon0 = s->adcon1 = s->adresl = s->adresh = 0;

    s->ucon = s->ucfg = s->uir = s->uie = s->ueir = s->ueie = s->uaddr = 0;
    memset(s->uep, 0, sizeof(s->uep));
    s->ustat_head = 0;
    s->ustat_count = 0;

    pic18j53_update_irq(s);
}

static void pic18j53_soc_init(Object *obj)
{
    PIC18J53SocState *s = PIC18F27J53_SOC(obj);

    object_initialize_child(obj, "cpu", &s->cpu, PIC18_CPU_TYPE_NAME("pic18j"));
    s->spi2_bus = ssi_create_bus(DEVICE(obj), "spi2");
}

static void pic18j53_soc_realize(DeviceState *dev, Error **errp)
{
    PIC18J53SocState *s = PIC18F27J53_SOC(dev);
    MemoryRegion *sysmem = get_system_memory();

    if (!qdev_realize(DEVICE(&s->cpu), NULL, errp)) {
        return;
    }

    s->cpu_irq_high = qdev_get_gpio_in(DEVICE(&s->cpu), PIC18_IRQ_HIGH);
    s->cpu_irq_low  = qdev_get_gpio_in(DEVICE(&s->cpu), PIC18_IRQ_LOW);

    /* 128 KB Program Flash (0x00000..0x1FFFF, erased to 0xFF) */
    memory_region_init_rom(&s->flash, OBJECT(dev), "pic18j53.flash",
                           PIC18J53_FLASH_SIZE, &error_abort);
    memset(memory_region_get_ram_ptr(&s->flash), 0xFF, PIC18J53_FLASH_SIZE);
    memory_region_add_subregion(sysmem, OFFSET_CODE, &s->flash);

    /* 3,760 B Data RAM (0x000..0xEAF, includes Bank 13 USB BDT + buffers) */
    memory_region_init_ram(&s->ram, OBJECT(dev), "pic18j53.ram",
                           PIC18J53_RAM_SIZE, &error_abort);
    s->ram_ptr = memory_region_get_ram_ptr(&s->ram);
    memory_region_add_subregion(sysmem, OFFSET_DATA, &s->ram);

    /* Event-driven USB BDT overlay (0x0D00..0x0D7F: EP0..EP15 OUT/IN BDs) */
    memory_region_init_io(&s->bdt, OBJECT(dev), &pic18j53_bdt_ops, s,
                          "pic18j53.bdt", 128);
    memory_region_add_subregion_overlap(sysmem, OFFSET_DATA + BD_BASE_ADDR,
                                        &s->bdt, 1);

    /* SFRs (0xEB0..0xFFF) */
    memory_region_init_io(&s->sfr, OBJECT(dev), &pic18j53_sfr_ops, s,
                          "pic18j53.sfr", PIC18J53_SFR_SIZE);
    memory_region_add_subregion(sysmem, OFFSET_DATA + PIC18J53_SFR_BASE, &s->sfr);
}

static void pic18j53_soc_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = pic18j53_soc_realize;
    device_class_set_legacy_reset(dc, pic18j53_soc_reset);
}

static const TypeInfo pic18j53_soc_info = {
    .name = TYPE_PIC18F27J53_SOC,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(PIC18J53SocState),
    .instance_init = pic18j53_soc_init,
    .class_init = pic18j53_soc_class_init,
};

static void pic18j53_soc_register_types(void)
{
    type_register_static(&pic18j53_soc_info);
}

type_init(pic18j53_soc_register_types)
