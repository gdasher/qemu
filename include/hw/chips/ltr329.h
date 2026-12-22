/*
 * Lite-On LTR-329ALS-01 I2C Digital Ambient Light Sensor model
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_CHIPS_LTR329_H
#define HW_CHIPS_LTR329_H

#include <stdint.h>
#include <stdbool.h>

#define LTR329_I2C_ADDR 0x29

typedef struct LTR329Model {
    uint8_t  als_contr;
    uint8_t  als_meas_rate;
    uint32_t base_ch0_1x;
    uint32_t base_ch1_1x;
    bool     new_data;
    bool     data_invalid;
    bool     present;

    /* Locked snapshot during sequential 0x88..0x8B read */
    bool     data_locked;
    uint16_t locked_ch0;
    uint16_t locked_ch1;

    /* Active I2C transaction state */
    uint8_t  i2c_state;   /* 0=idle, 1=expect_addr, 2=expect_reg, 3=write_data, 4=read_data */
    uint8_t  cur_reg;
    uint32_t read_count;
} LTR329Model;

void    ltr329_model_init(LTR329Model *m);
void    ltr329_model_set_light(LTR329Model *m, uint32_t ch0_1x, uint32_t ch1_1x);
bool    ltr329_model_is_standby(const LTR329Model *m);

/* I2C bus hooks matching PIC18J53I2COps */
void    ltr329_i2c_start(void *opaque);
void    ltr329_i2c_stop(void *opaque);
bool    ltr329_i2c_send_byte(void *opaque, uint8_t byte);
uint8_t ltr329_i2c_recv_byte(void *opaque);
void    ltr329_i2c_send_ack(void *opaque, bool ack);

#endif /* HW_CHIPS_LTR329_H */
