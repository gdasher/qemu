/*
 * Nordic Semiconductor nRF52 non-volatile memory (NVMC, FICR, UICR, FLASH)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef NRF52_NVM_H
#define NRF52_NVM_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_NRF52_NVM "nrf52_soc.nvm"
OBJECT_DECLARE_SIMPLE_TYPE(NRF52NVMState, NRF52_NVM)

#define NRF52_NVMC_SIZE         0x1000
#define NRF52_FICR_SIZE         0x0400
#define NRF52_UICR_SIZE         0x0400

#define NRF52_NVMC_READY        0x400
#define NRF52_NVMC_READYNEXT    0x408
#define NRF52_NVMC_CONFIG       0x504
#define NRF52_NVMC_CONFIG_REN   0x00
#define NRF52_NVMC_CONFIG_WEN   0x01
#define NRF52_NVMC_CONFIG_EEN   0x02
#define NRF52_NVMC_CONFIG_MASK  0x03
#define NRF52_NVMC_ERASEPAGE    0x508
#define NRF52_NVMC_ERASEALL     0x50C
#define NRF52_NVMC_ERASEPCR0    0x510
#define NRF52_NVMC_ERASEUICR    0x514
#define NRF52_NVMC_ERASE        0x01

struct NRF52NVMState {
    SysBusDevice parent_obj;

    MemoryRegion mmio;
    MemoryRegion ficr;
    MemoryRegion uicr;
    MemoryRegion flash;

    uint32_t flash_size;
    uint32_t page_size;
    char *flash_file;

    uint8_t *storage;
    uint8_t *uicr_storage;
    uint32_t config;
};

#endif
