/*
 * Nordic Semiconductor nRF52 SoC (nRF52810 / nRF52840 subset)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef NRF52_SOC_H
#define NRF52_SOC_H

#include "hw/core/sysbus.h"
#include "hw/core/clock.h"
#include "hw/arm/armv7m.h"
#include "hw/char/nrf51_uart.h"
#include "hw/misc/nrf51_rng.h"
#include "hw/gpio/nrf51_gpio.h"
#include "hw/timer/nrf51_timer.h"
#include "hw/nvram/nrf52_nvm.h"
#include "hw/misc/nrf52_clock_power.h"
#include "hw/misc/nrf52_radio.h"
#include "hw/misc/nrf52_usbd.h"
#include "hw/watchdog/nrf52_wdt.h"
#include "qom/object.h"

#define TYPE_NRF52_SOC "nrf52-soc"
OBJECT_DECLARE_SIMPLE_TYPE(NRF52SoCState, NRF52_SOC)

#define NRF52_FLASH_BASE        0x00000000
#define NRF52_FICR_BASE         0x10000000
#define NRF52_UICR_BASE         0x10001000
#define NRF52_SRAM_BASE         0x20000000
#define NRF52_CLOCK_POWER_BASE  0x40000000
#define NRF52_RADIO_BASE        0x40001000
#define NRF52_UART0_BASE        0x40002000
#define NRF52_TIMER0_BASE       0x40008000
#define NRF52_RNG_BASE          0x4000D000
#define NRF52_WDT_BASE          0x40010000
#define NRF52_NVMC_BASE         0x4001E000
#define NRF52_USBD_BASE         0x40027000
#define NRF52_ERRATA_BASE       0x4006EC00
#define NRF52_ERRATA_SIZE       0x00000200
#define NRF52_GPIO0_BASE        0x50000000
#define NRF52_GPIO1_BASE        0x50000300

#define NRF52_PERIPHERAL_SIZE   0x00001000
#define NRF52_NUM_TIMERS        3

/* IRQ numbers (shared across nRF52810 / nRF52840) */
#define NRF52_IRQ_POWER_CLOCK   0
#define NRF52_IRQ_RADIO         1
#define NRF52_IRQ_UART0         2
#define NRF52_IRQ_TIMER0        8
#define NRF52_IRQ_RNG           13
#define NRF52_IRQ_WDT           16
#define NRF52_IRQ_USBD          39

struct NRF52SoCState {
    SysBusDevice parent_obj;

    ARMv7MState armv7m;
    NRF52ClockPowerState clock_power;
    NRF52RadioState radio;
    NRF51UARTState uart;
    NRF51RNGState rng;
    NRF52WDTState wdt;
    NRF52NVMState nvm;
    NRF51GPIOState gpio0;
    NRF51GPIOState gpio1;
    NRF52USBDState usbd;
    NRF51TimerState timer[NRF52_NUM_TIMERS];

    MemoryRegion sram;
    MemoryRegion errata_mr;
    MemoryRegion container;
    MemoryRegion *board_memory;

    uint32_t sram_size;
    uint32_t flash_size;
    uint32_t page_size;
    uint32_t num_irq;
    uint32_t init_vtor;
    bool has_gpio1;
    bool has_usbd;
    bool vbus_present;
    char *flash_file;

    Clock *sysclk;
};

#endif
