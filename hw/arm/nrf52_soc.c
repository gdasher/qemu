/*
 * Nordic Semiconductor nRF52 SoC (nRF52810 / nRF52840 subset)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/core/sysbus.h"
#include "hw/core/qdev-clock.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/unimp.h"
#include "hw/arm/nrf52_soc.h"

#define NRF52_HCLK_HZ 64000000

static uint64_t nrf52_errata_read(void *opaque, hwaddr offset,
                                  unsigned int size)
{
    return 0;
}

static void nrf52_errata_write(void *opaque, hwaddr offset, uint64_t value,
                               unsigned int size)
{
    /* Silently absorb nRF52840 USBD Errata 187 / 199 trim writes. */
}

static const MemoryRegionOps nrf52_errata_ops = {
    .read = nrf52_errata_read,
    .write = nrf52_errata_write,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

static void nrf52_soc_realize(DeviceState *dev_soc, Error **errp)
{
    NRF52SoCState *s = NRF52_SOC(dev_soc);
    MemoryRegion *mr;
    int i;

    if (!s->board_memory) {
        error_setg(errp, "nrf52-soc: memory link property was not set");
        return;
    }

    clock_set_hz(s->sysclk, NRF52_HCLK_HZ);
    qdev_connect_clock_in(DEVICE(&s->armv7m), "cpuclk", s->sysclk);

    if (!object_property_set_uint(OBJECT(&s->armv7m), "num-irq",
                                  s->num_irq, errp) ||
        !object_property_set_uint(OBJECT(&s->armv7m), "init-nsvtor",
                                  s->init_vtor, errp) ||
        !object_property_set_uint(OBJECT(&s->armv7m), "init-svtor",
                                  s->init_vtor, errp)) {
        return;
    }
    object_property_set_link(OBJECT(&s->armv7m), "memory",
                             OBJECT(&s->container), &error_abort);
    if (!sysbus_realize(SYS_BUS_DEVICE(&s->armv7m), errp)) {
        return;
    }

    memory_region_add_subregion_overlap(&s->container, 0, s->board_memory, -1);

    /* SRAM */
    if (!memory_region_init_ram(&s->sram, OBJECT(s), "nrf52.sram",
                                s->sram_size, errp)) {
        return;
    }
    memory_region_add_subregion(&s->container, NRF52_SRAM_BASE, &s->sram);

    /* NVMC, FICR, UICR, FLASH */
    if (!object_property_set_uint(OBJECT(&s->nvm), "flash-size",
                                  s->flash_size, errp) ||
        !object_property_set_uint(OBJECT(&s->nvm), "page-size",
                                  s->page_size, errp)) {
        return;
    }
    if (s->flash_file && *s->flash_file) {
        if (!object_property_set_str(OBJECT(&s->nvm), "flash-file",
                                     s->flash_file, errp)) {
            return;
        }
    }
    if (!sysbus_realize(SYS_BUS_DEVICE(&s->nvm), errp)) {
        return;
    }
    mr = sysbus_mmio_get_region(SYS_BUS_DEVICE(&s->nvm), 0);
    memory_region_add_subregion_overlap(&s->container, NRF52_NVMC_BASE, mr, 0);
    mr = sysbus_mmio_get_region(SYS_BUS_DEVICE(&s->nvm), 1);
    memory_region_add_subregion_overlap(&s->container, NRF52_FICR_BASE, mr, 0);
    mr = sysbus_mmio_get_region(SYS_BUS_DEVICE(&s->nvm), 2);
    memory_region_add_subregion_overlap(&s->container, NRF52_UICR_BASE, mr, 0);
    mr = sysbus_mmio_get_region(SYS_BUS_DEVICE(&s->nvm), 3);
    memory_region_add_subregion_overlap(&s->container, NRF52_FLASH_BASE, mr, 0);

    /* CLOCK + POWER + APPROTECT */
    object_property_set_bool(OBJECT(&s->clock_power), "vbus-present",
                             s->vbus_present, &error_abort);
    if (!sysbus_realize(SYS_BUS_DEVICE(&s->clock_power), errp)) {
        return;
    }
    mr = sysbus_mmio_get_region(SYS_BUS_DEVICE(&s->clock_power), 0);
    memory_region_add_subregion_overlap(&s->container,
                                        NRF52_CLOCK_POWER_BASE, mr, 0);
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->clock_power), 0,
                       qdev_get_gpio_in(DEVICE(&s->armv7m),
                                        NRF52_IRQ_POWER_CLOCK));

    /* RADIO */
    object_property_set_link(OBJECT(&s->radio), "memory",
                             OBJECT(&s->container), &error_abort);
    if (!sysbus_realize(SYS_BUS_DEVICE(&s->radio), errp)) {
        return;
    }
    mr = sysbus_mmio_get_region(SYS_BUS_DEVICE(&s->radio), 0);
    memory_region_add_subregion_overlap(&s->container, NRF52_RADIO_BASE, mr, 0);
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->radio), 0,
                       qdev_get_gpio_in(DEVICE(&s->armv7m), NRF52_IRQ_RADIO));

    /* UART0 (reused from nRF51) */
    if (!sysbus_realize(SYS_BUS_DEVICE(&s->uart), errp)) {
        return;
    }
    mr = sysbus_mmio_get_region(SYS_BUS_DEVICE(&s->uart), 0);
    memory_region_add_subregion_overlap(&s->container, NRF52_UART0_BASE, mr, 0);
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->uart), 0,
                       qdev_get_gpio_in(DEVICE(&s->armv7m), NRF52_IRQ_UART0));

    /* RNG (reused from nRF51) */
    if (!sysbus_realize(SYS_BUS_DEVICE(&s->rng), errp)) {
        return;
    }
    mr = sysbus_mmio_get_region(SYS_BUS_DEVICE(&s->rng), 0);
    memory_region_add_subregion_overlap(&s->container, NRF52_RNG_BASE, mr, 0);
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->rng), 0,
                       qdev_get_gpio_in(DEVICE(&s->armv7m), NRF52_IRQ_RNG));

    /* TIMER0..2 (reused from nRF51) */
    for (i = 0; i < NRF52_NUM_TIMERS; i++) {
        hwaddr base = NRF52_TIMER0_BASE + i * NRF52_PERIPHERAL_SIZE;

        if (!object_property_set_uint(OBJECT(&s->timer[i]), "id", i, errp) ||
            !sysbus_realize(SYS_BUS_DEVICE(&s->timer[i]), errp)) {
            return;
        }
        mr = sysbus_mmio_get_region(SYS_BUS_DEVICE(&s->timer[i]), 0);
        memory_region_add_subregion_overlap(&s->container, base, mr, 0);
        sysbus_connect_irq(SYS_BUS_DEVICE(&s->timer[i]), 0,
                           qdev_get_gpio_in(DEVICE(&s->armv7m),
                                            NRF52_IRQ_TIMER0 + i));
    }

    /* WDT */
    if (!sysbus_realize(SYS_BUS_DEVICE(&s->wdt), errp)) {
        return;
    }
    mr = sysbus_mmio_get_region(SYS_BUS_DEVICE(&s->wdt), 0);
    memory_region_add_subregion_overlap(&s->container, NRF52_WDT_BASE, mr, 0);
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->wdt), 0,
                       qdev_get_gpio_in(DEVICE(&s->armv7m), NRF52_IRQ_WDT));

    /* GPIO P0 (reused from nRF51) */
    if (!sysbus_realize(SYS_BUS_DEVICE(&s->gpio0), errp)) {
        return;
    }
    mr = sysbus_mmio_get_region(SYS_BUS_DEVICE(&s->gpio0), 0);
    memory_region_add_subregion_overlap(&s->container, NRF52_GPIO0_BASE, mr, 0);

    /* Optional GPIO P1 (nRF52840) */
    if (s->has_gpio1) {
        object_initialize_child(OBJECT(dev_soc), "gpio1", &s->gpio1,
                                TYPE_NRF51_GPIO);
        if (!sysbus_realize(SYS_BUS_DEVICE(&s->gpio1), errp)) {
            return;
        }
        mr = sysbus_mmio_get_region(SYS_BUS_DEVICE(&s->gpio1), 0);
        memory_region_add_subregion_overlap(&s->container,
                                            NRF52_GPIO1_BASE, mr, 0);
    }

    /* Optional USBD (nRF52840) */
    if (s->has_usbd) {
        object_initialize_child(OBJECT(dev_soc), "usbd", &s->usbd,
                                TYPE_NRF52_USBD);
        object_property_set_link(OBJECT(&s->usbd), "memory",
                                 OBJECT(&s->container), &error_abort);
        if (!sysbus_realize(SYS_BUS_DEVICE(&s->usbd), errp)) {
            return;
        }
        mr = sysbus_mmio_get_region(SYS_BUS_DEVICE(&s->usbd), 0);
        memory_region_add_subregion_overlap(&s->container,
                                            NRF52_USBD_BASE, mr, 0);
        sysbus_connect_irq(SYS_BUS_DEVICE(&s->usbd), 0,
                           qdev_get_gpio_in(DEVICE(&s->armv7m),
                                            NRF52_IRQ_USBD));

        /* Absorb Errata 187/199 trim writes cleanly */
        memory_region_init_io(&s->errata_mr, OBJECT(dev_soc),
                              &nrf52_errata_ops, NULL,
                              "nrf52_soc.errata", NRF52_ERRATA_SIZE);
        memory_region_add_subregion_overlap(&s->container,
                                            NRF52_ERRATA_BASE,
                                            &s->errata_mr, 0);
    }
}

static void nrf52_soc_init(Object *obj)
{
    NRF52SoCState *s = NRF52_SOC(obj);
    int i;

    memory_region_init(&s->container, obj, "nrf52-container", UINT64_MAX);

    object_initialize_child(obj, "armv7m", &s->armv7m, TYPE_ARMV7M);
    qdev_prop_set_string(DEVICE(&s->armv7m), "cpu-type",
                         ARM_CPU_TYPE_NAME("cortex-m4"));

    object_initialize_child(obj, "clock_power", &s->clock_power,
                            TYPE_NRF52_CLOCK_POWER);
    object_initialize_child(obj, "radio", &s->radio, TYPE_NRF52_RADIO);
    object_initialize_child(obj, "uart", &s->uart, TYPE_NRF51_UART);
    object_initialize_child(obj, "rng", &s->rng, TYPE_NRF51_RNG);
    object_initialize_child(obj, "wdt", &s->wdt, TYPE_NRF52_WDT);
    object_initialize_child(obj, "nvm", &s->nvm, TYPE_NRF52_NVM);
    object_initialize_child(obj, "gpio0", &s->gpio0, TYPE_NRF51_GPIO);

    for (i = 0; i < NRF52_NUM_TIMERS; i++) {
        object_initialize_child(obj, "timer[*]", &s->timer[i],
                                TYPE_NRF51_TIMER);
    }

    s->sysclk = qdev_init_clock_in(DEVICE(s), "sysclk", NULL, NULL, 0);
}

static const Property nrf52_soc_properties[] = {
    DEFINE_PROP_LINK("memory", NRF52SoCState, board_memory,
                     TYPE_MEMORY_REGION, MemoryRegion *),
    DEFINE_PROP_UINT32("sram-size", NRF52SoCState, sram_size, 0x6000),
    DEFINE_PROP_UINT32("flash-size", NRF52SoCState, flash_size, 0x30000),
    DEFINE_PROP_UINT32("page-size", NRF52SoCState, page_size, 4096),
    DEFINE_PROP_UINT32("num-irq", NRF52SoCState, num_irq, 32),
    DEFINE_PROP_UINT32("init-vtor", NRF52SoCState, init_vtor, 0),
    DEFINE_PROP_BOOL("has-gpio1", NRF52SoCState, has_gpio1, false),
    DEFINE_PROP_BOOL("has-usbd", NRF52SoCState, has_usbd, false),
    DEFINE_PROP_BOOL("vbus-present", NRF52SoCState, vbus_present, true),
    DEFINE_PROP_STRING("flash-file", NRF52SoCState, flash_file),
};

static void nrf52_soc_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = nrf52_soc_realize;
    device_class_set_props(dc, nrf52_soc_properties);
}

static const TypeInfo nrf52_soc_info = {
    .name = TYPE_NRF52_SOC,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(NRF52SoCState),
    .instance_init = nrf52_soc_init,
    .class_init = nrf52_soc_class_init,
};

static void nrf52_soc_register_types(void)
{
    type_register_static(&nrf52_soc_info);
}

type_init(nrf52_soc_register_types)
