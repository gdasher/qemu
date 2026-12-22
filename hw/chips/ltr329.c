/*
 * Lite-On LTR-329ALS-01 I2C Digital Ambient Light Sensor model
 *
 * Models register map (0x80 ALS_CONTR, 0x85 ALS_MEAS_RATE, 0x86 PART_ID=0xA0,
 * 0x87 MANUF_ID=0x05, 0x88..0x8B CH1/CH0 data, 0x8C ALS_STATUS), gain scaling
 * (1x/2x/4x/8x/48x/96x), saturation at 65535, and sequential read locking.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "hw/chips/ltr329.h"

enum {
    I2C_IDLE = 0,
    I2C_EXPECT_ADDR,
    I2C_EXPECT_REG,
    I2C_WRITE_DATA,
    I2C_READ_DATA,
};

static uint32_t gain_mult(uint8_t contr)
{
    switch ((contr >> 2) & 0x07u) {
    case 0: return 1;
    case 1: return 2;
    case 2: return 4;
    case 3: return 8;
    case 6: return 48;
    case 7: return 96;
    default: return 1;
    }
}

void ltr329_model_init(LTR329Model *m)
{
    memset(m, 0, sizeof(*m));
    m->als_meas_rate = 0x03;
    m->present       = true;
    m->base_ch0_1x   = 1000;
    m->base_ch1_1x   = 200;
}

static void ltr329_latch_measurement(LTR329Model *m)
{
    uint32_t gm = gain_mult(m->als_contr);
    uint32_t c0 = m->base_ch0_1x * gm;
    uint32_t c1 = m->base_ch1_1x * gm;
    m->new_data     = true;
    /* Real LTR-329 sets ALS_STATUS bit 7 (DATA_INVALID) on photodiode/ADC saturation
     * and keeps NEW_DATA + DATA_INVALID latched until 0x8B is read (or SW reset). */
    m->data_invalid = (c0 > 65535u || c1 > 65535u);
}

void ltr329_model_set_light(LTR329Model *m, uint32_t ch0_1x, uint32_t ch1_1x)
{
    m->base_ch0_1x = ch0_1x;
    m->base_ch1_1x = ch1_1x;
    if (m->als_contr & 0x01u) {
        ltr329_latch_measurement(m);
    }
}

bool ltr329_model_is_standby(const LTR329Model *m)
{
    return (m->als_contr & 0x01u) == 0;
}

void ltr329_i2c_start(void *opaque)
{
    LTR329Model *m = opaque;
    m->i2c_state = I2C_EXPECT_ADDR;
}

void ltr329_i2c_stop(void *opaque)
{
    LTR329Model *m = opaque;
    m->i2c_state = I2C_IDLE;
}

bool ltr329_i2c_send_byte(void *opaque, uint8_t byte)
{
    LTR329Model *m = opaque;

    if (!m->present) {
        return false;
    }

    switch (m->i2c_state) {
    case I2C_EXPECT_ADDR: {
        uint8_t addr7 = byte >> 1;
        bool is_read  = (byte & 0x01u) != 0;
        if (addr7 != LTR329_I2C_ADDR) {
            m->i2c_state = I2C_IDLE;
            return false;
        }
        m->i2c_state = is_read ? I2C_READ_DATA : I2C_EXPECT_REG;
        return true;
    }

    case I2C_EXPECT_REG:
        m->cur_reg   = byte;
        m->i2c_state = I2C_WRITE_DATA;
        return true;

    case I2C_WRITE_DATA:
        if (m->cur_reg == 0x80) {
            if (byte & 0x02u) {
                /* SW reset clears control, status flags, and measurement rate */
                m->als_contr     = 0x00;
                m->als_meas_rate = 0x03;
                m->new_data      = false;
                m->data_invalid  = false;
                m->data_locked   = false;
            } else {
                m->als_contr = byte & ~0x02u;
                if (m->als_contr & 0x01u) {
                    ltr329_latch_measurement(m);
                }
            }
        } else if (m->cur_reg == 0x85) {
            m->als_meas_rate = byte;
        }
        m->cur_reg++;
        return true;

    default:
        return false;
    }
}

uint8_t ltr329_i2c_recv_byte(void *opaque)
{
    LTR329Model *m = opaque;
    uint8_t val = 0x00;

    if (!m->present || m->i2c_state != I2C_READ_DATA) {
        return 0xFF;
    }

    uint8_t reg = m->cur_reg++;
    switch (reg) {
    case 0x80: val = m->als_contr; break;
    case 0x85: val = m->als_meas_rate; break;
    case 0x86: val = 0xA0; break; /* PART_ID */
    case 0x87: val = 0x05; break; /* MANUF_ID (Lite-On) */
    case 0x88: {
        /* Start of sequential 0x88..0x8B read: latch scaled counts */
        uint32_t gm = gain_mult(m->als_contr);
        uint32_t c0 = m->base_ch0_1x * gm;
        uint32_t c1 = m->base_ch1_1x * gm;
        m->locked_ch0 = (c0 > 65535u) ? 65535u : (uint16_t)c0;
        m->locked_ch1 = (c1 > 65535u) ? 65535u : (uint16_t)c1;
        m->data_locked = true;
        val = (uint8_t)(m->locked_ch1 & 0xFFu);
        break;
    }
    case 0x89:
        val = (uint8_t)(m->locked_ch1 >> 8);
        break;
    case 0x8A:
        val = (uint8_t)(m->locked_ch0 & 0xFFu);
        break;
    case 0x8B:
        val = (uint8_t)(m->locked_ch0 >> 8);
        m->data_locked  = false;
        m->new_data     = false;
        m->data_invalid = false;
        m->read_count++;
        break;
    case 0x8C:
        val = (uint8_t)((m->als_contr & 0x1Cu) << 2)
            | (m->new_data ? 0x04u : 0x00u)
            | (m->data_invalid ? 0x80u : 0x00u);
        break;
    default:
        val = 0x00;
        break;
    }

    return val;
}

void ltr329_i2c_send_ack(void *opaque, bool ack)
{
    (void)opaque;
    (void)ack;
}
