/*
 * STM32 HAL port for slave_i2c.
 *
 * Uses the HAL slave listen / sequential API and implements the weak HAL
 * callbacks (HAL_I2C_AddrCallback, HAL_I2C_SlaveRxCpltCallback,
 * HAL_I2C_SlaveTxCpltCallback, HAL_I2C_ListenCpltCallback,
 * HAL_I2C_ErrorCallback). Nothing needs to be added to stm32xx_it.c,
 * just enable the I2C event and error interrupts in CubeMX.
 *
 * Callbacks for I2C handles that are not started as a slave port are
 * ignored, so other I2C peripherals can be used normally (blocking).
 */
#ifndef SLAVE_PORT_I2C_H
#define SLAVE_PORT_I2C_H

#include "main.h"
#include "slave_i2c.h"

#define SLAVE_PORT_I2C_MAX  4   /* max number of slave ports */

typedef struct {
    I2C_HandleTypeDef *hi2c;
    slave_i2c_t *slave;
    uint8_t rx_byte;
    uint8_t tx_byte;
    uint8_t unsent;
    uint32_t primask;
} slave_port_i2c_t;

/*
 * Set own 7 bit address (re-inits the handle if it differs from the
 * CubeMX setting) and start listening.
 */
HAL_StatusTypeDef slave_port_i2c_start(slave_port_i2c_t *port, I2C_HandleTypeDef *hi2c,
                                       slave_i2c_t *slave, uint8_t addr7);

/* For slave_config_t.lock / .unlock, ctx = slave_port_i2c_t *. */
void slave_port_i2c_lock(void *ctx);
void slave_port_i2c_unlock(void *ctx);

#endif /* SLAVE_PORT_I2C_H */
