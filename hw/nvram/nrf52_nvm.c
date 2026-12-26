/*
 * Nordic Semiconductor nRF52 non-volatile memory (NVMC, FICR, UICR, FLASH)
 *
 * Supports 4 KB flash pages, full 1 KB UICR (CUSTOMER[0..31], PSELRESET,
 * APPROTECT, REGOUT0), optional backing file persistence across restarts,
 * and preserves FLASH/UICR across soft and WDT resets.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/core/qdev-properties.h"
#include "hw/nvram/nrf52_nvm.h"
#include "migration/vmstate.h"

static void nrf52_nvm_persist(NRF52NVMState *s)
{
    FILE *fp;

    if (!s->flash_file || !*s->flash_file) {
        return;
    }
    fp = fopen(s->flash_file, "wb");
    if (!fp) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "nrf52_nvm: failed to write backing file '%s'\n",
                      s->flash_file);
        return;
    }
    fwrite(s->storage, 1, s->flash_size, fp);
    fwrite(s->uicr_storage, 1, NRF52_UICR_SIZE, fp);
    fclose(fp);
}

static void nrf52_nvm_load_backing(NRF52NVMState *s)
{
    FILE *fp;
    size_t expected = (size_t)s->flash_size + NRF52_UICR_SIZE;
    long sz;

    if (!s->flash_file || !*s->flash_file) {
        return;
    }
    fp = fopen(s->flash_file, "rb");
    if (!fp) {
        return;
    }
    fseek(fp, 0, SEEK_END);
    sz = ftell(fp);
    fseek(fp, 0, SEEK_SET);
    if (sz == (long)expected) {
        size_t n1 = fread(s->storage, 1, s->flash_size, fp);
        size_t n2 = fread(s->uicr_storage, 1, NRF52_UICR_SIZE, fp);
        if (n1 == s->flash_size && n2 == NRF52_UICR_SIZE) {
            memory_region_flush_rom_device(&s->flash, 0, s->flash_size);
            memory_region_flush_rom_device(&s->uicr, 0, NRF52_UICR_SIZE);
        }
    }
    fclose(fp);
}

static uint64_t nrf52_ficr_read(void *opaque, hwaddr offset, unsigned int size)
{
    NRF52NVMState *s = NRF52_NVM(opaque);

    switch (offset) {
    case 0x010: /* CODEPAGESIZE */
        return s->page_size;
    case 0x014: /* CODESIZE (number of pages) */
        return s->flash_size / s->page_size;
    case 0x060: /* DEVICEID[0] */
        return 0xAC520001u;
    case 0x064: /* DEVICEID[1] */
        return 0x12345678u;
    case 0x0A0: /* DEVICEADDRTYPE */
        return 1;
    case 0x0A4: /* DEVICEADDR[0] */
        return 0xAABBCCDDu;
    case 0x0A8: /* DEVICEADDR[1] */
        return 0x0000EEFFu;
    default:
        return 0xFFFFFFFFu;
    }
}

static void nrf52_ficr_write(void *opaque, hwaddr offset, uint64_t value,
                             unsigned int size)
{
    /* FICR is read-only. */
}

static const MemoryRegionOps nrf52_ficr_ops = {
    .read = nrf52_ficr_read,
    .write = nrf52_ficr_write,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

static uint64_t nrf52_uicr_read(void *opaque, hwaddr offset, unsigned int size)
{
    /* Always in romd_mode, reads go directly to RAM backing store. */
    g_assert_not_reached();
}

static void nrf52_uicr_write(void *opaque, hwaddr offset, uint64_t value,
                             unsigned int size)
{
    NRF52NVMState *s = NRF52_NVM(opaque);

    if (s->config & NRF52_NVMC_CONFIG_WEN) {
        uint32_t oldval;

        if (offset + size > NRF52_UICR_SIZE) {
            return;
        }
        oldval = ldl_le_p(s->uicr_storage + offset);
        oldval &= (uint32_t)value;
        stl_le_p(s->uicr_storage + offset, oldval);
        memory_region_flush_rom_device(&s->uicr, offset, size);
        nrf52_nvm_persist(s);
    } else {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "%s: UICR write at 0x%" HWADDR_PRIx " while not WEN\n",
                      __func__, offset);
    }
}

static const MemoryRegionOps nrf52_uicr_ops = {
    .read = nrf52_uicr_read,
    .write = nrf52_uicr_write,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

static uint64_t nrf52_nvmc_read(void *opaque, hwaddr offset, unsigned int size)
{
    NRF52NVMState *s = NRF52_NVM(opaque);

    switch (offset) {
    case NRF52_NVMC_READY:
    case NRF52_NVMC_READYNEXT:
        return 1;
    case NRF52_NVMC_CONFIG:
        return s->config;
    default:
        qemu_log_mask(LOG_GUEST_ERROR,
                      "%s: bad read offset 0x%" HWADDR_PRIx "\n",
                      __func__, offset);
        return 0;
    }
}

static void nrf52_nvmc_write(void *opaque, hwaddr offset, uint64_t value,
                             unsigned int size)
{
    NRF52NVMState *s = NRF52_NVM(opaque);

    switch (offset) {
    case NRF52_NVMC_CONFIG:
        s->config = value & NRF52_NVMC_CONFIG_MASK;
        break;
    case NRF52_NVMC_ERASEPAGE:
    case NRF52_NVMC_ERASEPCR0:
        if (s->config & NRF52_NVMC_CONFIG_EEN) {
            hwaddr addr = value & ~(hwaddr)(s->page_size - 1);
            if (addr + s->page_size <= s->flash_size) {
                memset(s->storage + addr, 0xFF, s->page_size);
                memory_region_flush_rom_device(&s->flash, addr, s->page_size);
                nrf52_nvm_persist(s);
            }
        } else {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "%s: ERASEPAGE at 0x%" PRIx64 " while not EEN\n",
                          __func__, value);
        }
        break;
    case NRF52_NVMC_ERASEALL:
        if (value == NRF52_NVMC_ERASE && (s->config & NRF52_NVMC_CONFIG_EEN)) {
            memset(s->storage, 0xFF, s->flash_size);
            memory_region_flush_rom_device(&s->flash, 0, s->flash_size);
            memset(s->uicr_storage, 0xFF, NRF52_UICR_SIZE);
            memory_region_flush_rom_device(&s->uicr, 0, NRF52_UICR_SIZE);
            nrf52_nvm_persist(s);
        }
        break;
    case NRF52_NVMC_ERASEUICR:
        if (value == NRF52_NVMC_ERASE && (s->config & NRF52_NVMC_CONFIG_EEN)) {
            memset(s->uicr_storage, 0xFF, NRF52_UICR_SIZE);
            memory_region_flush_rom_device(&s->uicr, 0, NRF52_UICR_SIZE);
            nrf52_nvm_persist(s);
        }
        break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR,
                      "%s: bad write offset 0x%" HWADDR_PRIx "\n",
                      __func__, offset);
        break;
    }
}

static const MemoryRegionOps nrf52_nvmc_ops = {
    .read = nrf52_nvmc_read,
    .write = nrf52_nvmc_write,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

static uint64_t nrf52_flash_read(void *opaque, hwaddr offset, unsigned int size)
{
    /* Always in romd_mode, reads go directly to RAM backing store. */
    g_assert_not_reached();
}

static void nrf52_flash_write(void *opaque, hwaddr offset, uint64_t value,
                              unsigned int size)
{
    NRF52NVMState *s = NRF52_NVM(opaque);

    if (s->config & NRF52_NVMC_CONFIG_WEN) {
        uint32_t oldval;

        if (offset + size > s->flash_size) {
            return;
        }
        /* NOR flash only allows 1 -> 0 bit transitions on write */
        oldval = ldl_le_p(s->storage + offset);
        oldval &= (uint32_t)value;
        stl_le_p(s->storage + offset, oldval);
        memory_region_flush_rom_device(&s->flash, offset, size);
        nrf52_nvm_persist(s);
    } else {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "%s: Flash write at 0x%" HWADDR_PRIx " while not WEN\n",
                      __func__, offset);
    }
}

static const MemoryRegionOps nrf52_flash_ops = {
    .read = nrf52_flash_read,
    .write = nrf52_flash_write,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

static void nrf52_nvm_init(Object *obj)
{
    NRF52NVMState *s = NRF52_NVM(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->mmio, obj, &nrf52_nvmc_ops, s,
                          "nrf52_soc.nvmc", NRF52_NVMC_SIZE);
    sysbus_init_mmio(sbd, &s->mmio);

    memory_region_init_io(&s->ficr, obj, &nrf52_ficr_ops, s,
                          "nrf52_soc.ficr", NRF52_FICR_SIZE);
    sysbus_init_mmio(sbd, &s->ficr);
}

static void nrf52_nvm_realize(DeviceState *dev, Error **errp)
{
    NRF52NVMState *s = NRF52_NVM(dev);
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);

    if (!s->page_size || (s->page_size & (s->page_size - 1))) {
        error_setg(errp, "page-size must be a non-zero power of 2");
        return;
    }

    if (!memory_region_init_rom_device(&s->uicr, OBJECT(dev), &nrf52_uicr_ops,
                                       s, "nrf52_soc.uicr",
                                       NRF52_UICR_SIZE, errp)) {
        return;
    }
    s->uicr_storage = memory_region_get_ram_ptr(&s->uicr);
    memset(s->uicr_storage, 0xFF, NRF52_UICR_SIZE);
    sysbus_init_mmio(sbd, &s->uicr);

    if (!memory_region_init_rom_device(&s->flash, OBJECT(dev), &nrf52_flash_ops,
                                       s, "nrf52_soc.flash",
                                       s->flash_size, errp)) {
        return;
    }
    s->storage = memory_region_get_ram_ptr(&s->flash);
    memset(s->storage, 0xFF, s->flash_size);
    sysbus_init_mmio(sbd, &s->flash);

    nrf52_nvm_load_backing(s);
}

static void nrf52_nvm_reset(DeviceState *dev)
{
    NRF52NVMState *s = NRF52_NVM(dev);

    /* Preserve FLASH and UICR contents across soft / WDT resets. */
    s->config = 0;
}

static const Property nrf52_nvm_properties[] = {
    DEFINE_PROP_UINT32("flash-size", NRF52NVMState, flash_size, 0x30000),
    DEFINE_PROP_UINT32("page-size", NRF52NVMState, page_size, 4096),
    DEFINE_PROP_STRING("flash-file", NRF52NVMState, flash_file),
};

static const VMStateDescription vmstate_nrf52_nvm = {
    .name = "nrf52_soc.nvm",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(config, NRF52NVMState),
        VMSTATE_END_OF_LIST()
    }
};

static void nrf52_nvm_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_props(dc, nrf52_nvm_properties);
    dc->vmsd = &vmstate_nrf52_nvm;
    dc->realize = nrf52_nvm_realize;
    device_class_set_legacy_reset(dc, nrf52_nvm_reset);
}

static const TypeInfo nrf52_nvm_info = {
    .name = TYPE_NRF52_NVM,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(NRF52NVMState),
    .instance_init = nrf52_nvm_init,
    .class_init = nrf52_nvm_class_init,
};

static void nrf52_nvm_register_types(void)
{
    type_register_static(&nrf52_nvm_info);
}

type_init(nrf52_nvm_register_types)
