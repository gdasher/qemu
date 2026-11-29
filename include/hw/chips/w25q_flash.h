/*
 * SPI NOR Flash model (W25Q128JV / W25Q256JV / S25FL512S)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_CHIPS_W25Q_FLASH_H
#define HW_CHIPS_W25Q_FLASH_H

#include "hw/ssi/ssi.h"
#include "qom/object.h"

#define TYPE_W25Q_FLASH "w25q-flash"
OBJECT_DECLARE_SIMPLE_TYPE(W25QFlashState, W25Q_FLASH)

struct W25QFlashState {
    SSIPeripheral parent_obj;

    uint32_t size_bytes;
    uint32_t sector_size;
    uint32_t page_size;
    uint8_t  addr_bytes;
    uint8_t  jedec_mfr;
    uint8_t  jedec_type;
    uint8_t  jedec_cap;
    bool     has_dpd;

    uint8_t *storage;

    /* Chip state */
    bool     in_dpd;
    bool     wel;
    uint32_t erase_count;
    uint32_t program_count;
    uint32_t nor_violations;

    /* Active SPI transaction */
    bool     selected;
    uint8_t  cmd;
    uint32_t byte_idx;
    uint32_t addr;
    uint32_t page_base;
    uint32_t page_off;
};

#endif /* HW_CHIPS_W25Q_FLASH_H */
