/*
 * PIC18F27J53 SoC (classic PIC18J core, 128 KB Flash, 3.8 KB RAM, USB 2.0 FS,
 * RTCC, MSSP1 I2C, MSSP2 SPI, 12-bit ADC, GPIO Ports A/B/C)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_PIC18_PIC18J53_SOC_H
#define HW_PIC18_PIC18J53_SOC_H

#include "hw/core/sysbus.h"
#include "hw/ssi/ssi.h"
#include "target/pic18/cpu.h"
#include "qom/object.h"

#define TYPE_PIC18F27J53_SOC "pic18f27j53-soc"
OBJECT_DECLARE_SIMPLE_TYPE(PIC18J53SocState, PIC18F27J53_SOC)

#define PIC18J53_FLASH_SIZE  0x20000  /* 128 KB program flash */
#define PIC18J53_RAM_SIZE    0x0EB0   /* 0x000..0xEAF (3760 bytes incl. Bank 13 USB RAM) */
#define PIC18J53_SFR_BASE    0x0EB0
#define PIC18J53_SFR_SIZE    0x0150   /* 0xEB0..0xFFF */

/* I2C1 Master callbacks wired by board to attached I2C slave(s) */
typedef struct PIC18J53I2COps {
    void (*start)(void *opaque);
    void (*stop)(void *opaque);
    bool (*send_byte)(void *opaque, uint8_t byte); /* returns true on ACK */
    uint8_t (*recv_byte)(void *opaque);
    void (*send_ack)(void *opaque, bool ack);
} PIC18J53I2COps;

/* Board-level callbacks */
typedef uint16_t (*PIC18J53AdcReadFn)(void *opaque, uint8_t channel);
typedef void (*PIC18J53PinChangeFn)(void *opaque, uint8_t port, uint8_t pin, bool level);
typedef void (*PIC18J53UsbNotifyFn)(void *opaque);
typedef void (*PIC18J53UsbPullupFn)(void *opaque, bool pullup_enabled);

/* USB SIE host transaction results */
#define PIC18J53_USB_OK     0
#define PIC18J53_USB_NAK   -1
#define PIC18J53_USB_STALL -2

struct PIC18J53SocState {
    SysBusDevice parent_obj;

    PIC18CPU cpu;

    MemoryRegion flash;
    MemoryRegion ram;
    MemoryRegion bdt;
    MemoryRegion sfr;

    /* Pointer to guest RAM (0x000..0xEAF) for USB SIE DMA into Bank 13 */
    uint8_t *ram_ptr;

    /* SPI2 SSI bus (MSSP2) */
    SSIBus *spi2_bus;

    /* Board callbacks */
    PIC18J53I2COps i2c1_ops;
    void *i2c1_opaque;
    PIC18J53AdcReadFn adc_read_fn;
    void *adc_opaque;
    PIC18J53PinChangeFn pin_change_fn;
    void *pin_change_opaque;
    PIC18J53UsbNotifyFn usb_notify_fn;
    void *usb_notify_opaque;
    PIC18J53UsbPullupFn usb_pullup_fn;
    void *usb_pullup_opaque;

    /* Raw SFR storage for unhandled/storage registers (0xEB0..0xFFF) */
    uint8_t sfr_raw[PIC18J53_SFR_SIZE];

    /* GPIO Ports A(0), B(1), C(2) */
    uint8_t lat[3];
    uint8_t tris[3];
    uint8_t ext_in[3];

    /* Interrupts */
    uint8_t intcon_lo;   /* INTCON bits [5:0] (bits [7:6] live in cpu.env.intcon0) */
    uint8_t intcon2;
    uint8_t intcon3;
    uint8_t pir[3];      /* PIR1..PIR3 */
    uint8_t pie[3];      /* PIE1..PIE3 */
    uint8_t ipr[3];      /* IPR1..IPR3 */
    uint8_t rcon;

    /* EECON2 unlock state machine (0 = idle, 1 = saw 0x55, 2 = unlocked for next write) */
    uint8_t eecon2_state;

    /* Hardware RTCC (BCD fields matching PIC18F27J53 silicon) */
    uint8_t rtccfg;
    uint8_t rtccal;
    uint8_t rtc_yr, rtc_mo, rtc_dy, rtc_wd, rtc_hr, rtc_mn, rtc_sc;
    uint8_t alrmcfg;
    uint8_t alrmrpt;
    uint8_t alrm_mo, alrm_dy, alrm_wd, alrm_hr, alrm_mn, alrm_sc;

    /* MSSP1 I2C1 & MSSP2 SPI2 */
    uint8_t ssp1con1, ssp1con2, ssp1stat, ssp1add, ssp1buf;
    uint8_t ssp2con1, ssp2con2, ssp2stat, ssp2add, ssp2buf;

    /* 12-bit ADC */
    uint8_t adcon0, adcon1, adresl, adresh;

    /* Full-Speed USB 2.0 SIE */
    uint8_t ucon, ucfg, uir, uie, ueir, ueie, uaddr;
    uint8_t uep[16];
    uint8_t ustat_fifo[4];
    uint8_t ustat_head;
    uint8_t ustat_count;

    qemu_irq cpu_irq_high;
    qemu_irq cpu_irq_low;
};

/* Board integration API */
void pic18j53_soc_set_i2c1(PIC18J53SocState *s, const PIC18J53I2COps *ops, void *opaque);
void pic18j53_soc_set_adc(PIC18J53SocState *s, PIC18J53AdcReadFn fn, void *opaque);
void pic18j53_soc_set_pin_cb(PIC18J53SocState *s, PIC18J53PinChangeFn fn, void *opaque);
void pic18j53_soc_set_usb_notify(PIC18J53SocState *s, PIC18J53UsbNotifyFn fn, void *opaque);
void pic18j53_soc_set_usb_pullup_cb(PIC18J53SocState *s, PIC18J53UsbPullupFn fn, void *opaque);
bool pic18j53_usb_is_enabled(const PIC18J53SocState *s);
bool pic18j53_usb_pullup_enabled(const PIC18J53SocState *s);

/** Drive an external input level onto port (0=A,1=B,2=C), pin (0..7). */
void pic18j53_soc_set_pin(PIC18J53SocState *s, uint8_t port, uint8_t pin, bool level);

/** Read current output/input level of a pin. */
bool pic18j53_soc_get_pin(const PIC18J53SocState *s, uint8_t port, uint8_t pin);

/** Advance hardware RTCC by `seconds`, checking alarm match each second. */
void pic18j53_soc_rtcc_advance(PIC18J53SocState *s, uint32_t seconds);

/** Format current RTCC BCD date/time as "YYYY-MM-DD HH:MM:SS". */
void pic18j53_soc_rtcc_format(const PIC18J53SocState *s, char *buf, size_t len);

/* USB Host -> SIE transaction helpers */
void pic18j53_usb_bus_reset(PIC18J53SocState *s);
int  pic18j53_usb_setup(PIC18J53SocState *s, const uint8_t pkt[8]);
int  pic18j53_usb_host_in(PIC18J53SocState *s, uint8_t ep, uint8_t *out, uint8_t *len);
int  pic18j53_usb_host_out(PIC18J53SocState *s, uint8_t ep, const uint8_t *data, uint8_t len);

#endif /* HW_PIC18_PIC18J53_SOC_H */
