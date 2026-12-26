/*
 * AcSwitch Nordic nRF52 boards:
 *   - acswitch-rx        : nRF52810 receiver (192 KB Flash, 24 KB SRAM)
 *   - acswitch-tx-dongle : nRF52840 PCA10059 TX dongle (1 MB Flash, 256 KB SRAM)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "qemu/error-report.h"
#include "qemu/timer.h"
#include "hw/core/boards.h"
#include "hw/core/irq.h"
#include "hw/core/loader.h"
#include "hw/core/qdev-properties.h"
#include "hw/arm/boot.h"
#include "hw/arm/nrf52_soc.h"
#include "cpu.h"
#include "chardev/char.h"
#include "system/address-spaces.h"
#include "system/reset.h"
#include "system/system.h"
#include "elf.h"
#include "qom/object.h"

#define TYPE_ACSWITCH_RX_MACHINE        MACHINE_TYPE_NAME("acswitch-rx")
#define TYPE_ACSWITCH_TX_DONGLE_MACHINE MACHINE_TYPE_NAME("acswitch-tx-dongle")

OBJECT_DECLARE_SIMPLE_TYPE(AcSwitchRxState, ACSWITCH_RX_MACHINE)
OBJECT_DECLARE_SIMPLE_TYPE(AcSwitchTxDongleState, ACSWITCH_TX_DONGLE_MACHINE)

#define ACS_PIN_SSR_CTRL    6
#define ACS_PIN_ID0         12
#define ACS_PIN_ID1         14
#define ACS_PIN_ID2         15
#define ACS_PIN_ID3         16

#define DONGLE_LD1_PIN      6   /* P0.06 Green LED1 */
#define DONGLE_LD2_R_PIN    8   /* P0.08 RGB Red */
#define DONGLE_LD2_G_PIN    9   /* P1.09 RGB Green */
#define DONGLE_LD2_B_PIN    12  /* P0.12 RGB Blue */

struct AcSwitchRxState {
    MachineState parent;

    NRF52SoCState soc;
    uint32_t node_id;
    char *radio_chr_id;
    char *uicr_file;
    char *flash_file;
    char *pin_dump;

    FILE *pin_file;
    int last_ssr;
    QEMUTimer strap_timer;
};

struct AcSwitchTxDongleState {
    MachineState parent;

    NRF52SoCState soc;
    char *radio_chr_id;
    char *usbd_chr_id;
    char *flash_file;
    char *pin_dump;

    FILE *pin_file;
    int last_pin[4];
};

static void load_firmware_file(AddressSpace *as, const char *path,
                               hwaddr bin_base, uint32_t flash_size)
{
    uint64_t entry = 0;
    ssize_t sz;

    if (!path || !*path) {
        return;
    }

    sz = load_elf_as(path, NULL, NULL, NULL, &entry, NULL, NULL,
                     NULL, ELFDATA2LSB, EM_ARM, 1, 0, as);
    if (sz < 0) {
        sz = load_targphys_hex_as(path, &entry, as);
    }
    if (sz < 0) {
        sz = load_image_targphys_as(path, bin_base, flash_size, as, NULL);
    }
    if (sz < 0) {
        error_report("acswitch: could not load firmware '%s'", path);
        exit(1);
    }
}

static void acswitch_rx_ssr_cb(void *opaque, int n, int level)
{
    AcSwitchRxState *s = opaque;

    if (!s->pin_file || s->last_ssr == level) {
        return;
    }
    s->last_ssr = level;
    fprintf(s->pin_file, "%" PRId64 " SSR %d\n",
            qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL), level);
    fflush(s->pin_file);
}

static void acswitch_rx_strap_cb(void *opaque)
{
    AcSwitchRxState *s = opaque;
    static const int id_pins[4] = {
        ACS_PIN_ID0, ACS_PIN_ID1, ACS_PIN_ID2, ACS_PIN_ID3,
    };
    int i;

    for (i = 0; i < 4; i++) {
        /* Active-LOW solder jumpers: bit=1 drives pin LOW (0), bit=0 floats (-1) */
        int val = (s->node_id & (1u << i)) ? 0 : -1;
        qemu_set_irq(qdev_get_gpio_in(DEVICE(&s->soc.gpio0), id_pins[i]), val);
    }
}

static void acswitch_rx_apply_straps(void *opaque)
{
    AcSwitchRxState *s = opaque;

    /* Defer to t=0 virtual timer so straps always run after nrf51_gpio_reset() */
    timer_mod_ns(&s->strap_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
}

static void acswitch_rx_init(MachineState *machine)
{
    AcSwitchRxState *s = ACSWITCH_RX_MACHINE(machine);
    MemoryRegion *sysmem = get_system_memory();
    AddressSpace *as;
    Chardev *radio_chr = NULL;
    uint64_t entry = 0;

    s->last_ssr = -2;

    if (s->pin_dump && *s->pin_dump) {
        s->pin_file = fopen(s->pin_dump, "w");
        if (!s->pin_file) {
            error_report("acswitch-rx: cannot open pin-dump '%s'", s->pin_dump);
            exit(1);
        }
    }

    object_initialize_child(OBJECT(machine), "nrf52", &s->soc, TYPE_NRF52_SOC);
    object_property_set_link(OBJECT(&s->soc), "memory",
                             OBJECT(sysmem), &error_fatal);
    object_property_set_uint(OBJECT(&s->soc), "flash-size",
                             0x30000, &error_fatal);
    object_property_set_uint(OBJECT(&s->soc), "sram-size",
                             0x6000, &error_fatal);
    object_property_set_uint(OBJECT(&s->soc), "page-size",
                             4096, &error_fatal);
    object_property_set_uint(OBJECT(&s->soc), "num-irq",
                             30, &error_fatal);
    if (s->flash_file && *s->flash_file) {
        object_property_set_str(OBJECT(&s->soc), "flash-file",
                                s->flash_file, &error_fatal);
    }

    if (s->radio_chr_id && *s->radio_chr_id) {
        radio_chr = qemu_chr_find(s->radio_chr_id);
        if (!radio_chr) {
            error_report("acswitch-rx: chardev '%s' not found",
                         s->radio_chr_id);
            exit(1);
        }
    } else {
        radio_chr = serial_hd(0);
    }
    if (radio_chr) {
        qdev_prop_set_chr(DEVICE(&s->soc.radio), "chardev", radio_chr);
    }

    sysbus_realize(SYS_BUS_DEVICE(&s->soc), &error_fatal);

    /* Observe SSR_CTRL (P0.06) */
    if (s->pin_file) {
        qdev_connect_gpio_out(DEVICE(&s->soc.gpio0), ACS_PIN_SSR_CTRL,
                              qemu_allocate_irq(acswitch_rx_ssr_cb, s, 0));
    }

    /* Re-apply active-LOW SJ0..SJ3 straps after every reset */
    timer_init_ns(&s->strap_timer, QEMU_CLOCK_VIRTUAL,
                  acswitch_rx_strap_cb, s);
    qemu_register_reset(acswitch_rx_apply_straps, s);

    /* Load firmware (ELF, merged Intel HEX, or raw bin) + optional UICR HEX */
    as = cpu_get_address_space(CPU(s->soc.armv7m.cpu), ARMASIdx_NS);
    load_firmware_file(as, machine->kernel_filename, 0x00000000, 0x30000);
    if (s->uicr_file && *s->uicr_file) {
        if (load_targphys_hex_as(s->uicr_file, &entry, as) < 0) {
            error_report("acswitch-rx: could not load uicr '%s'", s->uicr_file);
            exit(1);
        }
    }

    /* Register ARMv7-M CPU reset handler after ROM blobs are registered */
    armv7m_load_kernel(s->soc.armv7m.cpu, NULL, 0, 0);
}

static char *rx_get_radio(Object *obj, Error **errp)
{
    return g_strdup(ACSWITCH_RX_MACHINE(obj)->radio_chr_id);
}

static void rx_set_radio(Object *obj, const char *val, Error **errp)
{
    g_free(ACSWITCH_RX_MACHINE(obj)->radio_chr_id);
    ACSWITCH_RX_MACHINE(obj)->radio_chr_id = g_strdup(val);
}

static char *rx_get_uicr(Object *obj, Error **errp)
{
    return g_strdup(ACSWITCH_RX_MACHINE(obj)->uicr_file);
}

static void rx_set_uicr(Object *obj, const char *val, Error **errp)
{
    g_free(ACSWITCH_RX_MACHINE(obj)->uicr_file);
    ACSWITCH_RX_MACHINE(obj)->uicr_file = g_strdup(val);
}

static char *rx_get_flash_file(Object *obj, Error **errp)
{
    return g_strdup(ACSWITCH_RX_MACHINE(obj)->flash_file);
}

static void rx_set_flash_file(Object *obj, const char *val, Error **errp)
{
    g_free(ACSWITCH_RX_MACHINE(obj)->flash_file);
    ACSWITCH_RX_MACHINE(obj)->flash_file = g_strdup(val);
}

static char *rx_get_pin_dump(Object *obj, Error **errp)
{
    return g_strdup(ACSWITCH_RX_MACHINE(obj)->pin_dump);
}

static void rx_set_pin_dump(Object *obj, const char *val, Error **errp)
{
    g_free(ACSWITCH_RX_MACHINE(obj)->pin_dump);
    ACSWITCH_RX_MACHINE(obj)->pin_dump = g_strdup(val);
}

static void rx_get_node_id(Object *obj, Visitor *v, const char *name,
                           void *opaque, Error **errp)
{
    uint32_t val = ACSWITCH_RX_MACHINE(obj)->node_id;
    visit_type_uint32(v, name, &val, errp);
}

static void rx_set_node_id(Object *obj, Visitor *v, const char *name,
                           void *opaque, Error **errp)
{
    uint32_t val;
    if (!visit_type_uint32(v, name, &val, errp)) {
        return;
    }
    if (val > 15) {
        error_setg(errp, "node-id must be 0..15");
        return;
    }
    ACSWITCH_RX_MACHINE(obj)->node_id = val;
}

static void acswitch_rx_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);

    mc->desc = "AcSwitchRx (Nordic nRF52810, Cortex-M4)";
    mc->init = acswitch_rx_init;
    mc->max_cpus = 1;

    object_class_property_add(oc, "node-id", "uint32",
                              rx_get_node_id, rx_set_node_id, NULL, NULL);
    object_class_property_set_description(oc, "node-id",
                                          "SJ0..SJ3 active-LOW node ID (0..15)");
    object_class_property_add_str(oc, "radio", rx_get_radio, rx_set_radio);
    object_class_property_add_str(oc, "uicr", rx_get_uicr, rx_set_uicr);
    object_class_property_add_str(oc, "flash-file",
                                  rx_get_flash_file, rx_set_flash_file);
    object_class_property_add_str(oc, "pin-dump",
                                  rx_get_pin_dump, rx_set_pin_dump);
}

static void acswitch_rx_instance_init(Object *obj)
{
    ACSWITCH_RX_MACHINE(obj)->node_id = 0;
}

static const TypeInfo acswitch_rx_info = {
    .name = TYPE_ACSWITCH_RX_MACHINE,
    .parent = TYPE_MACHINE,
    .instance_size = sizeof(AcSwitchRxState),
    .instance_init = acswitch_rx_instance_init,
    .class_init = acswitch_rx_class_init,
};

/* -------------------------------------------------------------------------
 * acswitch-tx-dongle (nRF52840 PCA10059)
 * ------------------------------------------------------------------------- */
static void acswitch_tx_led_cb(void *opaque, int n, int level)
{
    static const char *names[4] = { "LD1", "LD2_R", "LD2_G", "LD2_B" };
    AcSwitchTxDongleState *s = opaque;

    if (!s->pin_file || n < 0 || n >= 4 || s->last_pin[n] == level) {
        return;
    }
    s->last_pin[n] = level;
    fprintf(s->pin_file, "%" PRId64 " %s %d\n",
            qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL), names[n], level);
    fflush(s->pin_file);
}

static void acswitch_tx_init(MachineState *machine)
{
    AcSwitchTxDongleState *s = ACSWITCH_TX_DONGLE_MACHINE(machine);
    MemoryRegion *sysmem = get_system_memory();
    AddressSpace *as;
    Chardev *radio_chr = NULL;
    Chardev *usbd_chr = NULL;
    int i;

    for (i = 0; i < 4; i++) {
        s->last_pin[i] = -2;
    }

    if (s->pin_dump && *s->pin_dump) {
        s->pin_file = fopen(s->pin_dump, "w");
        if (!s->pin_file) {
            error_report("acswitch-tx-dongle: cannot open pin-dump '%s'",
                         s->pin_dump);
            exit(1);
        }
    }

    object_initialize_child(OBJECT(machine), "nrf52", &s->soc, TYPE_NRF52_SOC);
    object_property_set_link(OBJECT(&s->soc), "memory",
                             OBJECT(sysmem), &error_fatal);
    object_property_set_uint(OBJECT(&s->soc), "flash-size",
                             0x100000, &error_fatal);
    object_property_set_uint(OBJECT(&s->soc), "sram-size",
                             0x40000, &error_fatal);
    object_property_set_uint(OBJECT(&s->soc), "page-size",
                             4096, &error_fatal);
    object_property_set_uint(OBJECT(&s->soc), "num-irq",
                             48, &error_fatal);
    object_property_set_uint(OBJECT(&s->soc), "init-vtor",
                             0x1000, &error_fatal);
    object_property_set_bool(OBJECT(&s->soc), "has-gpio1",
                             true, &error_fatal);
    object_property_set_bool(OBJECT(&s->soc), "has-usbd",
                             true, &error_fatal);
    object_property_set_bool(OBJECT(&s->soc), "vbus-present",
                             true, &error_fatal);
    if (s->flash_file && *s->flash_file) {
        object_property_set_str(OBJECT(&s->soc), "flash-file",
                                s->flash_file, &error_fatal);
    }

    if (s->radio_chr_id && *s->radio_chr_id) {
        radio_chr = qemu_chr_find(s->radio_chr_id);
        if (!radio_chr) {
            error_report("acswitch-tx-dongle: radio chardev '%s' not found",
                         s->radio_chr_id);
            exit(1);
        }
    }
    if (radio_chr) {
        qdev_prop_set_chr(DEVICE(&s->soc.radio), "chardev", radio_chr);
    }

    if (s->usbd_chr_id && *s->usbd_chr_id) {
        usbd_chr = qemu_chr_find(s->usbd_chr_id);
        if (!usbd_chr) {
            error_report("acswitch-tx-dongle: usbd chardev '%s' not found",
                         s->usbd_chr_id);
            exit(1);
        }
    } else {
        usbd_chr = serial_hd(0);
    }

    sysbus_realize(SYS_BUS_DEVICE(&s->soc), &error_fatal);

    if (usbd_chr) {
        nrf52_usbd_set_chardev(&s->soc.usbd, usbd_chr, &error_fatal);
    }

    if (s->pin_file) {
        qdev_connect_gpio_out(DEVICE(&s->soc.gpio0), DONGLE_LD1_PIN,
                              qemu_allocate_irq(acswitch_tx_led_cb, s, 0));
        qdev_connect_gpio_out(DEVICE(&s->soc.gpio0), DONGLE_LD2_R_PIN,
                              qemu_allocate_irq(acswitch_tx_led_cb, s, 1));
        qdev_connect_gpio_out(DEVICE(&s->soc.gpio1), DONGLE_LD2_G_PIN,
                              qemu_allocate_irq(acswitch_tx_led_cb, s, 2));
        qdev_connect_gpio_out(DEVICE(&s->soc.gpio0), DONGLE_LD2_B_PIN,
                              qemu_allocate_irq(acswitch_tx_led_cb, s, 3));
    }

    as = cpu_get_address_space(CPU(s->soc.armv7m.cpu), ARMASIdx_NS);
    load_firmware_file(as, machine->kernel_filename, 0x00001000, 0x100000);

    armv7m_load_kernel(s->soc.armv7m.cpu, NULL, 0, 0);
}

static char *tx_get_radio(Object *obj, Error **errp)
{
    return g_strdup(ACSWITCH_TX_DONGLE_MACHINE(obj)->radio_chr_id);
}

static void tx_set_radio(Object *obj, const char *val, Error **errp)
{
    g_free(ACSWITCH_TX_DONGLE_MACHINE(obj)->radio_chr_id);
    ACSWITCH_TX_DONGLE_MACHINE(obj)->radio_chr_id = g_strdup(val);
}

static char *tx_get_usbd(Object *obj, Error **errp)
{
    return g_strdup(ACSWITCH_TX_DONGLE_MACHINE(obj)->usbd_chr_id);
}

static void tx_set_usbd(Object *obj, const char *val, Error **errp)
{
    g_free(ACSWITCH_TX_DONGLE_MACHINE(obj)->usbd_chr_id);
    ACSWITCH_TX_DONGLE_MACHINE(obj)->usbd_chr_id = g_strdup(val);
}

static char *tx_get_flash_file(Object *obj, Error **errp)
{
    return g_strdup(ACSWITCH_TX_DONGLE_MACHINE(obj)->flash_file);
}

static void tx_set_flash_file(Object *obj, const char *val, Error **errp)
{
    g_free(ACSWITCH_TX_DONGLE_MACHINE(obj)->flash_file);
    ACSWITCH_TX_DONGLE_MACHINE(obj)->flash_file = g_strdup(val);
}

static char *tx_get_pin_dump(Object *obj, Error **errp)
{
    return g_strdup(ACSWITCH_TX_DONGLE_MACHINE(obj)->pin_dump);
}

static void tx_set_pin_dump(Object *obj, const char *val, Error **errp)
{
    g_free(ACSWITCH_TX_DONGLE_MACHINE(obj)->pin_dump);
    ACSWITCH_TX_DONGLE_MACHINE(obj)->pin_dump = g_strdup(val);
}

static void acswitch_tx_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);

    mc->desc = "AcSwitch TX Dongle (Nordic nRF52840 PCA10059, Cortex-M4)";
    mc->init = acswitch_tx_init;
    mc->max_cpus = 1;

    object_class_property_add_str(oc, "radio", tx_get_radio, tx_set_radio);
    object_class_property_add_str(oc, "usbd", tx_get_usbd, tx_set_usbd);
    object_class_property_add_str(oc, "flash-file",
                                  tx_get_flash_file, tx_set_flash_file);
    object_class_property_add_str(oc, "pin-dump",
                                  tx_get_pin_dump, tx_set_pin_dump);
}

static const TypeInfo acswitch_tx_info = {
    .name = TYPE_ACSWITCH_TX_DONGLE_MACHINE,
    .parent = TYPE_MACHINE,
    .instance_size = sizeof(AcSwitchTxDongleState),
    .class_init = acswitch_tx_class_init,
};

static void acswitch_boards_register_types(void)
{
    type_register_static(&acswitch_rx_info);
    type_register_static(&acswitch_tx_info);
}

type_init(acswitch_boards_register_types)
