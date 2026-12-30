/*
 * XMASNGFMv2 Unified TX board (PIC32MK0512GPG048)
 *
 * Models the Unified TX extension board combining:
 *   - PIC32MK0512GPG048 SoC (24 MHz EC XO -> 57 MHz or 114 MHz SPLL)
 *   - SPI1 slave host interface (serial 0): RB7=SCK1, RC7=SDI1, RC8=SDO1, RC6=SS1
 *   - SPI2 master internal bus (bus-timed): RB6=SCK2, RB5=SDO2
 *       - ADF4002 PLL: LE=RC1, CE=RB4, MUXOUT=RA4
 *       - AD9834 DDS:  FSYNC=RC2 (64 MHz MCLK)
 *       - MCP4822 DAC: CS=RC0, LDAC=RB14
 *   - Output enables: RA8=PA_EN, RB15=AUDIO_EN, RA7=LED_STATUS
 *   - Attenuator: RA0=C1, RA1=C2, RB0=C4, RB1=C8, RA12=C16, RA11=LE
 *   - Level lines: RC10=LVL0, RD8=LVL1
 *   - Simulation bridge (serial 1) emitting ADF4002, DDS, DAC, and pin EDGE events.
 *
 * Enforces real silicon bring-up constraints so firmware bugs fail loudly:
 *   - DEVCFG0.POSCAGC=Automatic with DEVCFG1.POSCMOD=EC stalls the oscillator
 *   - SPI2 transfers require RPB6R=4 (SCK2) and RPB5R=4 (SDO2) PPS mapping
 *   - SPI2 (CKP, CKE) mode must match the selected target chip's sampling edge
 *   - SPI2 is bus-timed at SPI2BRG so unguarded main-loop vs Timer2 ISR races
 *     preempt mid-transfer and corrupt ADF4002/AD9834 traffic just like silicon.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/error-report.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "hw/core/boards.h"
#include "hw/core/irq.h"
#include "hw/core/loader.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "hw/core/resettable.h"
#include "hw/core/split-irq.h"
#include "hw/core/sysbus.h"
#include "qom/object.h"
#include "system/address-spaces.h"
#include "system/reset.h"
#include "system/runstate.h"
#include "system/system.h"
#include "hw/pic16/pic16_sim_bridge.h"
#include "hw/pic32/pic32_pps.h"
#include "hw/pic32/pic32_spi.h"
#include "hw/chips/adf4002.h"
#include "hw/chips/ad9834.h"
#include "hw/chips/mcp4822.h"
#include "boot.h"
#include "pic32mk_soc.h"

#define PIN_LINE(port, pin) (((port) - 'A') * PIC32_GPIO_PINS + (pin))

#define UNIFIED_DEVCFG2_PHYS 0x1FC03FC4u
#define UNIFIED_DEVCFG1_PHYS 0x1FC03FC8u
#define UNIFIED_DEVCFG0_PHYS 0x1FC03FCCu

#define UNIFIED_POSC_HZ      24000000ULL

#define SPI2_CON_CKP (1u << 6)
#define SPI2_CON_CKE (1u << 8)

static const struct {
    const char *name;
    int line;
} unified_pins[] = {
    { "RA0",  PIN_LINE('A', 0) },
    { "RA1",  PIN_LINE('A', 1) },
    { "RA4",  PIN_LINE('A', 4) },
    { "RA7",  PIN_LINE('A', 7) },
    { "RA8",  PIN_LINE('A', 8) },
    { "RA11", PIN_LINE('A', 11) },
    { "RA12", PIN_LINE('A', 12) },
    { "RB0",  PIN_LINE('B', 0) },
    { "RB1",  PIN_LINE('B', 1) },
    { "RB4",  PIN_LINE('B', 4) },
    { "RB14", PIN_LINE('B', 14) },
    { "RB15", PIN_LINE('B', 15) },
    { "RC0",  PIN_LINE('C', 0) },
    { "RC1",  PIN_LINE('C', 1) },
    { "RC2",  PIN_LINE('C', 2) },
    { "RC6",  PIN_LINE('C', 6) },
    { "RC9",  PIN_LINE('C', 9) },
    { "RC10", PIN_LINE('C', 10) },
    { "RD8",  PIN_LINE('D', 8) },
};

struct PIC32UnifiedState {
    MachineState parent_obj;

    PIC32MKSocState soc;
    PIC16SimBridge bridge;

    ADF4002State *pll;
    AD9834State *dds;
    MCP4822State *dac;
    uint32_t dds_prev_ctrl;

    bool dds_fsync_high;
    bool dac_cs_high;
    bool pps_err_logged;
    bool mode_err_logged;
    bool osc_stalled;

    qemu_irq extra[PIC32_GPIO_LINES];
};
typedef struct PIC32UnifiedState PIC32UnifiedState;

#define TYPE_PIC32_UNIFIED_MACHINE MACHINE_TYPE_NAME("xmasunified")
DECLARE_INSTANCE_CHECKER(PIC32UnifiedState, PIC32_UNIFIED_MACHINE,
                         TYPE_PIC32_UNIFIED_MACHINE)

static void unified_drive(PIC32UnifiedState *m, int line, qemu_irq sink)
{
    DeviceState *gpio = DEVICE(&m->soc.gpio);
    DeviceState *split;

    if (!m->extra[line]) {
        qdev_connect_gpio_out_named(gpio, PIC32_GPIO_OUT_GPIO, line, sink);
        m->extra[line] = sink;
        return;
    }

    split = qdev_new(TYPE_SPLIT_IRQ);
    qdev_prop_set_uint32(split, "num-lines", 2);
    qdev_realize_and_unref(split, NULL, &error_abort);
    qdev_connect_gpio_out(split, 0, m->extra[line]);
    qdev_connect_gpio_out(split, 1, sink);
    qdev_connect_gpio_out_named(gpio, PIC32_GPIO_OUT_GPIO, line,
                                qdev_get_gpio_in(split, 0));
    m->extra[line] = qdev_get_gpio_in(split, 0);
}

static qemu_irq unified_fan_in(qemu_irq a, qemu_irq b)
{
    DeviceState *split = qdev_new(TYPE_SPLIT_IRQ);

    qdev_prop_set_uint32(split, "num-lines", 2);
    qdev_realize_and_unref(split, NULL, &error_abort);
    qdev_connect_gpio_out(split, 0, a);
    qdev_connect_gpio_out(split, 1, b);
    return qdev_get_gpio_in(split, 0);
}

static void unified_track_dds_cs(void *opaque, int line, int level)
{
    PIC32UnifiedState *m = opaque;
    m->dds_fsync_high = (level != 0);
}

static void unified_track_dac_cs(void *opaque, int line, int level)
{
    PIC32UnifiedState *m = opaque;
    m->dac_cs_high = (level != 0);
}

static void unified_dds_emit(PIC32UnifiedState *m, uint32_t ftw)
{
    g_autofree char *str = g_strdup_printf("%07X", ftw);
    pic16_sim_bridge_send_event(&m->bridge, "DDS", str);
}

static void unified_dds_latch(void *opaque, uint32_t ftw, unsigned reg,
                              uint32_t control)
{
    PIC32UnifiedState *m = opaque;

    switch (reg) {
    case AD9834_REG_FREQ0:
    case AD9834_REG_FREQ1:
        if (reg != ((control & AD9834_CTRL_FSEL) ? 1 : 0)) {
            return;
        }
        unified_dds_emit(m, ftw);
        break;
    case AD9834_REG_CONTROL: {
        bool fsel_changed =
            ((control ^ m->dds_prev_ctrl) & AD9834_CTRL_FSEL) != 0;
        m->dds_prev_ctrl = control;
        if (fsel_changed && !(control & AD9834_CTRL_RESET)) {
            unified_dds_emit(m, ftw);
        }
        break;
    }
    default:
        break;
    }
}

static void unified_adf4002_latch(void *opaque, uint16_t r, uint16_t n,
                                  uint32_t func, bool locked)
{
    PIC32UnifiedState *m = opaque;
    uint32_t lo = (uint32_t)n * 100000u;
    g_autofree char *str =
        g_strdup_printf("lo=%u r=%u n=%u func=%06X locked=%u",
                        lo, (unsigned)r, (unsigned)n, (unsigned)func,
                        (unsigned)locked);

    pic16_sim_bridge_send_event(&m->bridge, "ADF4002", str);
}

static void unified_dac_output(void *opaque, const uint16_t code[2],
                               const bool gain1x[2], const bool active[2])
{
    PIC32UnifiedState *m = opaque;
    g_autofree char *str =
        g_strdup_printf("A=%u B=%u ga=%s%s on=%u%u", code[0], code[1],
                        gain1x[0] ? "1" : "2", gain1x[1] ? "1" : "2",
                        active[0], active[1]);

    pic16_sim_bridge_send_event(&m->bridge, "DAC", str);
}

/*
 * Enforces real hardware constraints on SPI2 (RB6=SCK2, RB5=SDO2):
 *   1. Both RPB6R and RPB5R must be mapped to SPI2 (0b00100 = 4).
 *   2. SPI2 (CKP, CKE) mode must match the selected target's sampling edge:
 *      - AD9834 (FSYNC low): falling-edge sample -> CKP == CKE (Mode 0/2)
 *        (specifically CKP=1, CKE=1 or CKP=0, CKE=0 on PIC32)
 *      - MCP4822 (CS low) / ADF4002: rising-edge sample -> CKP != CKE
 */
static uint32_t unified_spi2_tx_hook(void *opaque, uint32_t con,
                                     uint32_t word, bool *drop)
{
    PIC32UnifiedState *m = opaque;
    unsigned rpb5 = pic32_pps_out_get(&m->soc.pps, PIC32_PPS_OUT_RPB5);
    unsigned rpb6 = pic32_pps_out_get(&m->soc.pps, PIC32_PPS_OUT_RPB6);
    bool ckp = (con & SPI2_CON_CKP) != 0;
    bool cke = (con & SPI2_CON_CKE) != 0;

    if (rpb6 != 4u || rpb5 != 4u) {
        if (!m->pps_err_logged) {
            m->pps_err_logged = true;
            qemu_log_mask(LOG_GUEST_ERROR,
                          "xmasunified: SPI2 PPS unmapped (RPB5R=%u RPB6R=%u, "
                          "expected 4 for SDO2/SCK2); transfer dropped\n",
                          rpb5, rpb6);
        }
        *drop = true;
        return word;
    }

    if (!m->dds_fsync_high) {
        /* AD9834 samples SDATA on falling SCK edge -> PIC32 needs CKP == CKE. */
        if (ckp != cke) {
            if (!m->mode_err_logged) {
                m->mode_err_logged = true;
                qemu_log_mask(LOG_GUEST_ERROR,
                              "xmasunified: AD9834 wrong SPI2 mode "
                              "(CKP=%d CKE=%d); data transitions on sampling edge\n",
                              ckp, cke);
            }
            *drop = true;
        }
    } else if (!m->dac_cs_high) {
        /* MCP4822 samples SDI on rising SCK edge -> PIC32 needs CKP != CKE. */
        if (ckp == cke) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "xmasunified: MCP4822 wrong SPI2 mode (CKP=%d CKE=%d)\n",
                          ckp, cke);
            *drop = true;
        }
    } else {
        /* ADF4002 shifts on rising SCK edge -> PIC32 needs CKP != CKE. */
        if (ckp == cke) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "xmasunified: ADF4002 wrong SPI2 mode (CKP=%d CKE=%d)\n",
                          ckp, cke);
            *drop = true;
        }
    }

    return word;
}

static bool unified_read_rom_u32(hwaddr phys, uint32_t *out)
{
    const uint8_t *p = rom_ptr(phys, 4);

    if (p) {
        *out = ldl_le_p(p);
        return true;
    }
    MemTxResult r;
    *out = address_space_ldl(&address_space_memory, phys,
                             MEMTXATTRS_UNSPECIFIED, &r);
    return r == MEMTX_OK;
}

static void unified_check_devcfg(void *opaque)
{
    PIC32UnifiedState *m = opaque;
    uint32_t devcfg0 = 0, devcfg1 = 0, devcfg2 = 0;

    if (!unified_read_rom_u32(UNIFIED_DEVCFG2_PHYS, &devcfg2) ||
        !unified_read_rom_u32(UNIFIED_DEVCFG1_PHYS, &devcfg1) ||
        !unified_read_rom_u32(UNIFIED_DEVCFG0_PHYS, &devcfg0)) {
        return;
    }

    /* Decode SYSCLK when running SPLL from 24 MHz EC POSC. */
    uint32_t fnosc = devcfg1 & 0x7u;
    uint32_t poscmod = (devcfg1 >> 8) & 0x3u;
    uint32_t poscagc = (devcfg0 >> 27) & 0x1u;
    bool pll_posc = ((devcfg2 >> 7) & 0x1u) == 0u;
    bool uses_posc = (fnosc == 2u) || (fnosc == 1u && pll_posc);

    /*
     * Datasheet rule: DEVCFG0.POSCAGC=1 (Automatic) with DEVCFG1.POSCMOD=EC
     * is not permitted and results in no oscillation.
     */
    if (uses_posc && poscmod == 0u && poscagc != 0u) {
        m->osc_stalled = true;
        error_report("xmasunified: DEVCFG0.POSCAGC=Automatic (0x%08x) is not "
                     "permitted with POSCMOD=EC (DEVCFG1=0x%08x); oscillator "
                     "stalled — set #pragma config POSCAGC = Manual",
                     devcfg0, devcfg1);
        CPU(m->soc.cpu)->halted = 1;
        CPU(m->soc.cpu)->exit_request = 1;
        qemu_system_shutdown_request(SHUTDOWN_CAUSE_GUEST_SHUTDOWN);
        return;
    }

    if (fnosc == 1u && pll_posc) {
        static const unsigned odiv_table[8] = { 1, 2, 4, 8, 16, 32, 32, 32 };
        unsigned idiv = (devcfg2 & 0x7u) + 1u;
        unsigned mult = ((devcfg2 >> 8) & 0x7Fu) + 1u;
        unsigned odiv = odiv_table[(devcfg2 >> 16) & 0x7u];
        uint64_t sysclk = (UNIFIED_POSC_HZ / idiv) * mult / odiv;

        pic32mk_soc_set_sysclk(&m->soc, sysclk);
    }
}

static void unified_init(MachineState *machine)
{
    PIC32UnifiedState *m = PIC32_UNIFIED_MACHINE(machine);
    DeviceState *bridge, *pll, *dds, *dac;
    unsigned i;

    m->dds_fsync_high = true;
    m->dac_cs_high = true;

    object_initialize_child(OBJECT(machine), "soc", &m->soc,
                            TYPE_PIC32MK0512GPG048_SOC);
    qdev_prop_set_bit(DEVICE(&m->soc), "spi1-slave", true);
    sysbus_realize(SYS_BUS_DEVICE(&m->soc), &error_abort);

    /*
     * SPI2 (index 1) is the internal master bus (bus-timed for real ISR races).
     * Attach our PPS + SPI-mode validator hook to SPI2.
     */
    pic32_spi_set_tx_hook(&m->soc.spi[1], unified_spi2_tx_hook, m);

    /* ADF4002 PLL on SPI2: LE=RC1, CE=RB4, MUXOUT=RA4 */
    pll = qdev_new(TYPE_ADF4002);
    qdev_realize_and_unref(pll, BUS(m->soc.spi[1].ssi), &error_fatal);
    m->pll = ADF4002(pll);
    unified_drive(m, PIN_LINE('C', 1),
                  qdev_get_gpio_in_named(pll, ADF4002_LE_GPIO, 0));
    unified_drive(m, PIN_LINE('B', 4),
                  qdev_get_gpio_in_named(pll, ADF4002_CE_GPIO, 0));

    /* AD9834 DDS on SPI2: FSYNC=RC2, 64 MHz MCLK */
    dds = qdev_new(TYPE_AD9834);
    qdev_prop_set_uint8(dds, "cs", 1);
    qdev_prop_set_uint32(dds, "mclk-hz", 64000000);
    qdev_realize_and_unref(dds, BUS(m->soc.spi[1].ssi), &error_fatal);
    m->dds = AD9834(dds);
    unified_drive(m, PIN_LINE('C', 2),
                  unified_fan_in(qdev_get_gpio_in_named(dds, SSI_GPIO_CS, 0),
                                 qemu_allocate_irq(unified_track_dds_cs, m, 0)));

    /* MCP4822 DAC on SPI2: CS=RC0, LDAC=RB14 */
    dac = qdev_new(TYPE_MCP4822);
    qdev_prop_set_uint8(dac, "cs", 2);
    qdev_realize_and_unref(dac, BUS(m->soc.spi[1].ssi), &error_fatal);
    m->dac = MCP4822(dac);
    unified_drive(m, PIN_LINE('C', 0),
                  unified_fan_in(qdev_get_gpio_in_named(dac, SSI_GPIO_CS, 0),
                                 qemu_allocate_irq(unified_track_dac_cs, m, 0)));
    unified_drive(m, PIN_LINE('B', 14),
                  qdev_get_gpio_in_named(dac, MCP4822_LDAC_GPIO, 0));

    /* Simulation bridge on serial 1 */
    object_initialize_child(OBJECT(machine), "bridge", &m->bridge,
                            TYPE_PIC16_SIM_BRIDGE);
    bridge = DEVICE(&m->bridge);
    qdev_prop_set_chr(bridge, "chardev", serial_hd(1));
    for (i = 0; i < ARRAY_SIZE(unified_pins); i++) {
        g_autofree char *name = g_strdup_printf("soc.%s", unified_pins[i].name);
        pic16_sim_bridge_add_line(&m->bridge, name);
    }
    sysbus_realize(SYS_BUS_DEVICE(bridge), &error_fatal);

    for (i = 0; i < ARRAY_SIZE(unified_pins); i++) {
        int line = unified_pins[i].line;
        qemu_irq to_gpio = qdev_get_gpio_in_named(DEVICE(&m->soc.gpio),
                                                  PIC32_GPIO_IN_GPIO, line);
        unified_drive(m, line, qdev_get_gpio_in(bridge, i));
        if (line == PIN_LINE('C', 6)) {
            /* SS1 drives both GPIO RC6 input and SPI1's hardware ss-in. */
            qdev_connect_gpio_out(
                bridge, i,
                unified_fan_in(
                    to_gpio,
                    qdev_get_gpio_in_named(DEVICE(&m->soc.spi[0]),
                                           PIC32_SPI_SS_IN_GPIO, 0)));
        } else if (line == PIN_LINE('A', 4)) {
            /* ADF4002 MUXOUT drives both GPIO RA4 input and the bridge monitor. */
            qdev_connect_gpio_out_named(
                pll, ADF4002_MUX_OUT_GPIO, 0,
                unified_fan_in(to_gpio, qdev_get_gpio_in(bridge, i)));
        } else {
            qdev_connect_gpio_out(bridge, i, to_gpio);
        }
    }

    adf4002_set_latch_sink(m->pll, unified_adf4002_latch, m);
    ad9834_set_latch_sink(m->dds, unified_dds_latch, m);
    mcp4822_set_output_sink(m->dac, unified_dac_output, m);

    if (machine->firmware && !pic32_load_firmware(machine->firmware)) {
        exit(1);
    }

    qemu_register_reset(unified_check_devcfg, m);
}

static void pic32_unified_machine_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);

    mc->desc = "XMASNGFMv2 Unified TX board (PIC32MK0512GPG048 + PLL/DDS/DAC)";
    mc->init = unified_init;
    mc->default_cpu_type = MIPS_CPU_TYPE_NAME("microAptiv-MCU");
    mc->no_floppy = 1;
    mc->no_cdrom = 1;
    mc->no_parallel = 1;
    mc->min_cpus = 1;
    mc->max_cpus = 1;
    mc->default_ram_id = NULL;
}

static const TypeInfo pic32_unified_machine_types[] = {
    {
        .name = TYPE_PIC32_UNIFIED_MACHINE,
        .parent = TYPE_MACHINE,
        .instance_size = sizeof(PIC32UnifiedState),
        .class_init = pic32_unified_machine_class_init,
    },
};

DEFINE_TYPES(pic32_unified_machine_types)
