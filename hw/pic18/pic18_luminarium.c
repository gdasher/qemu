/*
 * Luminarium Ambient Light Logger board (-M luminarium)
 *
 * Wires a PIC18F27J53 SoC to:
 *   - W25Q128JV SPI NOR Flash on MSSP2 (SPI2), /CS on RA5
 *   - LTR-329ALS-01 ambient light sensor on MSSP1 (I2C1, 7-bit addr 0x29)
 *   - Switched 2:1 Li-ion battery divider (enable RA1 -> ADC channel AN0)
 *   - USB 5V VBUS sense on RB0 / INT0 (optional `-M luminarium,vbus=on`)
 *   - Status LED on RA2
 *   - Line-oriented environment control channel on -serial 0
 *   - Standard USB/IP v1.1.1 server on -serial 1
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "qemu/error-report.h"
#include "hw/core/boards.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/ssi/ssi.h"
#include "chardev/char-fe.h"
#include "system/system.h"
#include "pic18j53_soc.h"
#include "pic18_usbip.h"
#include "hw/chips/w25q_flash.h"
#include "hw/chips/ltr329.h"
#include "boot.h"

#define TYPE_LUMINARIUM_MACHINE MACHINE_TYPE_NAME("luminarium")
OBJECT_DECLARE_SIMPLE_TYPE(LuminariumMachineState, LUMINARIUM_MACHINE)

struct LuminariumMachineState {
    MachineState parent_obj;

    PIC18J53SocState soc;
    W25QFlashState  *flash;
    qemu_irq         flash_cs;
    LTR329Model      ltr329;

    /* Simulated Li-ion battery voltage (mV), gated by RA1 (VBAT_MEAS_EN) */
    uint32_t         vbat_mv;
    bool             initial_vbus;
    bool             vbus_plugged;

    /* Environment control chardev on -serial 0 */
    CharFrontend     ctrl_chr;
    char             rx_line[512];
    size_t           rx_len;

    /* Native USB/IP v1.1.1 server on -serial 1 */
    Pic18UsbIpState  usbip;
};

/* =========================================================================
 * Board Hardware Wiring Callbacks
 * ========================================================================= */
static void luminarium_pin_change(void *opaque, uint8_t port, uint8_t pin, bool level)
{
    LuminariumMachineState *m = opaque;

    /* RA5 (port 0, pin 5) = W25Q128JV /CS (active LOW) */
    if (port == 0 && pin == 5 && m->flash_cs) {
        qemu_set_irq(m->flash_cs, level ? 1 : 0);
    }
}

static uint32_t luminarium_vbus_mv(const LuminariumMachineState *m)
{
    if (m->vbus_plugged) {
        return 5000u; /* Nominal 5.0V USB VBUS */
    }
    /* Model Rev 1 PCB U5 (USBLC6-2SC6) upper steering diode back-feed:
     * when USB cable is unplugged while UCON.USBEN=1 & UCFG.UPUEN=1, the
     * internal 1.5k D+ pull-up to 3.3V holds VBUS_5V at ~2.74V (~1.64V on RB0). */
    if (pic18j53_usb_pullup_enabled(&m->soc)) {
        return 2740u;
    }
    return 0u;
}

static void luminarium_update_vbus_pin(LuminariumMachineState *m)
{
    uint32_t v_rb0_mv = (luminarium_vbus_mv(m) * 3u) / 5u; /* R6=100k, R7=150k */
    pic18j53_soc_set_pin(&m->soc, 1, 0, v_rb0_mv >= 1500u); /* RB0/INT0 */
}

static void luminarium_usb_pullup_change(void *opaque, bool pullup_enabled)
{
    (void)pullup_enabled;
    luminarium_update_vbus_pin(opaque);
}

static uint16_t luminarium_adc_read(void *opaque, uint8_t channel)
{
    LuminariumMachineState *m = opaque;

    /* AN0 = switched 2:1 Li-ion battery divider, enabled when RA1 == HIGH */
    if (channel == 0) {
        if (!pic18j53_soc_get_pin(&m->soc, 0, 1)) {
            return 0; /* Divider switch OFF -> 0 V */
        }
        /* V_adc = VBAT / 2; raw = V_adc * 4095 / 3300 */
        uint32_t raw = (m->vbat_mv * 4095u + 3300u) / 6600u;
        return (raw > 4095u) ? 4095u : (uint16_t)raw;
    }
    /* AN12 (RB0) = VBUS sense divider (R6=100k top, R7=150k bottom -> 3/5 ratio) */
    if (channel == 12) {
        uint32_t v_an12_mv = (luminarium_vbus_mv(m) * 3u) / 5u;
        uint32_t raw = (v_an12_mv * 4095u + 1650u) / 3300u;
        return (raw > 4095u) ? 4095u : (uint16_t)raw;
    }
    return 0;
}

/* =========================================================================
 * Environment Control Protocol Helpers (-serial 0)
 * ========================================================================= */
static void G_GNUC_PRINTF(2, 3) ctrl_reply(LuminariumMachineState *m, const char *fmt, ...)
{
    char buf[512];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n > 0) {
        qemu_chr_fe_write_all(&m->ctrl_chr, (const uint8_t *)buf, n);
    }
}

static void handle_ctrl_line(LuminariumMachineState *m, char *line)
{
    /* Strip trailing CR/LF/spaces */
    size_t len = strlen(line);
    while (len > 0 && (line[len - 1] == '\r' || line[len - 1] == '\n' ||
                       line[len - 1] == ' ')) {
        line[--len] = '\0';
    }
    if (len == 0) {
        return;
    }

    if (strcmp(line, "PING") == 0) {
        ctrl_reply(m, "PONG\n");
    } else if (strncmp(line, "LIGHT ", 6) == 0) {
        unsigned ch0 = 0, ch1 = 0;
        if (sscanf(line + 6, "%u %u", &ch0, &ch1) == 2) {
            ltr329_model_set_light(&m->ltr329, ch0, ch1);
            ctrl_reply(m, "OK\n");
        } else {
            ctrl_reply(m, "ERR\n");
        }
    } else if (strncmp(line, "VBAT ", 5) == 0) {
        unsigned mv = 0;
        if (sscanf(line + 5, "%u", &mv) == 1) {
            m->vbat_mv = mv;
            ctrl_reply(m, "OK\n");
        } else {
            ctrl_reply(m, "ERR\n");
        }
    } else if (strncmp(line, "VBUS ", 5) == 0) {
        int lvl = 0;
        if (sscanf(line + 5, "%d", &lvl) == 1) {
            m->vbus_plugged = (lvl != 0);
            luminarium_update_vbus_pin(m);
            ctrl_reply(m, "OK\n");
        } else {
            ctrl_reply(m, "ERR\n");
        }
    } else if (strncmp(line, "RTCC_STEP ", 10) == 0) {
        unsigned sec = 0;
        if (sscanf(line + 10, "%u", &sec) == 1) {
            pic18j53_soc_rtcc_advance(&m->soc, sec);
            char ts[32];
            pic18j53_soc_rtcc_format(&m->soc, ts, sizeof(ts));
            ctrl_reply(m, "OK %s\n", ts);
        } else {
            ctrl_reply(m, "ERR\n");
        }
    } else if (strcmp(line, "STATUS") == 0) {
        char ts[32];
        pic18j53_soc_rtcc_format(&m->soc, ts, sizeof(ts));
        for (char *p = ts; *p; p++) {
            if (*p == ' ') *p = '_';
        }
        CPUState *cs = CPU(&m->soc.cpu);
        ctrl_reply(m,
            "STATUS halted=%d usb_en=%d uaddr=%u dpd=%d erases=%u progs=%u "
            "nor_err=%u ltr_stby=%d ltr_reads=%u led=%d vbat_en=%d rtcc=%s\n",
            cs->halted ? 1 : 0,
            (m->soc.ucon & 0x08u) ? 1 : 0,
            m->soc.uaddr,
            m->flash->in_dpd ? 1 : 0,
            m->flash->erase_count,
            m->flash->program_count,
            m->flash->nor_violations,
            ltr329_model_is_standby(&m->ltr329) ? 1 : 0,
            m->ltr329.read_count,
            pic18j53_soc_get_pin(&m->soc, 0, 2) ? 1 : 0,
            pic18j53_soc_get_pin(&m->soc, 0, 1) ? 1 : 0,
            ts);
    } else {
        ctrl_reply(m, "ERR unknown\n");
    }
}

static int ctrl_can_read(void *opaque)
{
    return 256;
}

static void ctrl_read(void *opaque, const uint8_t *buf, int size)
{
    LuminariumMachineState *m = opaque;

    for (int i = 0; i < size; i++) {
        char c = (char)buf[i];
        if (c == '\n') {
            m->rx_line[m->rx_len] = '\0';
            handle_ctrl_line(m, m->rx_line);
            m->rx_len = 0;
        } else if (m->rx_len + 1 < sizeof(m->rx_line)) {
            m->rx_line[m->rx_len++] = c;
        }
    }
}

/* =========================================================================
 * Machine Initialization
 * ========================================================================= */
static void luminarium_init(MachineState *machine)
{
    LuminariumMachineState *m = LUMINARIUM_MACHINE(machine);

    object_initialize_child(OBJECT(m), "soc", &m->soc, TYPE_PIC18F27J53_SOC);
    sysbus_realize(SYS_BUS_DEVICE(&m->soc), &error_fatal);

    /* Attach W25Q128JV SPI NOR Flash to MSSP2 (SPI2), /CS on RA5 */
    DeviceState *fdev = ssi_create_peripheral(m->soc.spi2_bus, TYPE_W25Q_FLASH);
    m->flash = W25Q_FLASH(fdev);
    m->flash_cs = qdev_get_gpio_in_named(fdev, SSI_GPIO_CS, 0);
    qemu_set_irq(m->flash_cs, 1); /* /CS idle HIGH */

    /* Attach LTR-329ALS-01 to MSSP1 (I2C1) */
    ltr329_model_init(&m->ltr329);
    static const PIC18J53I2COps k_ltr_ops = {
        .start     = ltr329_i2c_start,
        .stop      = ltr329_i2c_stop,
        .send_byte = ltr329_i2c_send_byte,
        .recv_byte = ltr329_i2c_recv_byte,
        .send_ack  = ltr329_i2c_send_ack,
    };
    pic18j53_soc_set_i2c1(&m->soc, &k_ltr_ops, &m->ltr329);

    /* Default battery voltage: 4.00 V */
    m->vbat_mv = 4000;
    pic18j53_soc_set_adc(&m->soc, luminarium_adc_read, m);
    pic18j53_soc_set_pin_cb(&m->soc, luminarium_pin_change, m);
    pic18j53_soc_set_usb_pullup_cb(&m->soc, luminarium_usb_pullup_change, m);

    /* Wire -serial 0 to environment control protocol */
    Chardev *chr = serial_hd(0);
    if (chr) {
        qemu_chr_fe_init(&m->ctrl_chr, chr, &error_abort);
        qemu_chr_fe_set_handlers(&m->ctrl_chr, ctrl_can_read, ctrl_read,
                                 NULL, NULL, m, NULL, true);
    }

    /* Wire -serial 1 to standard USB/IP v1.1.1 server */
    pic18_usbip_init(&m->usbip, &m->soc, serial_hd(1));

    if (m->initial_vbus) {
        m->vbus_plugged = true;
        luminarium_update_vbus_pin(m);
    }

    if (machine->firmware) {
        if (!pic18_load_firmware(machine->firmware, &m->soc.flash)) {
            exit(1);
        }
    }
}

static bool luminarium_get_vbus(Object *obj, Error **errp)
{
    return LUMINARIUM_MACHINE(obj)->initial_vbus;
}

static void luminarium_set_vbus(Object *obj, bool value, Error **errp)
{
    LUMINARIUM_MACHINE(obj)->initial_vbus = value;
}

static void luminarium_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);

    mc->desc = "Luminarium ambient light logger (PIC18F27J53 + W25Q128JV + LTR-329ALS-01)";
    mc->init = luminarium_init;
    mc->default_cpu_type = PIC18_CPU_TYPE_NAME("pic18j");

    object_class_property_add_bool(oc, "vbus", luminarium_get_vbus, luminarium_set_vbus);
    object_class_property_set_description(oc, "vbus",
        "Start with USB VBUS present (RB0/INT0 HIGH)");
}

static const TypeInfo luminarium_machine_info = {
    .name          = TYPE_LUMINARIUM_MACHINE,
    .parent        = TYPE_MACHINE,
    .instance_size = sizeof(LuminariumMachineState),
    .class_init    = luminarium_class_init,
};

static void luminarium_register_types(void)
{
    type_register_static(&luminarium_machine_info);
}

type_init(luminarium_register_types)
