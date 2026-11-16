/*
 * STM32 HAL port for slave_i2c.
 *
 * Uses the HAL slave listen / sequential API. The port does NOT define the
 * HAL_I2C_*Callback functions, so the application stays free to use them
 * for its other I2C peripherals. Instead the application forwards the five
 * callbacks below from its own HAL callbacks (in main.c, USER CODE 4):
 *
 *   void HAL_I2C_AddrCallback(I2C_HandleTypeDef *hi2c, uint8_t dir, uint16_t match)
 *   {
 *       if (slave_port_i2c_addr(hi2c, dir, match)) return;
 *       ... own handling of other I2C handles ...
 *   }
 *
 *   HAL_I2C_AddrCallback        -> slave_port_i2c_addr
 *   HAL_I2C_SlaveRxCpltCallback -> slave_port_i2c_rx_cplt
 *   HAL_I2C_SlaveTxCpltCallback -> slave_port_i2c_tx_cplt
 *   HAL_I2C_ListenCpltCallback  -> slave_port_i2c_listen_cplt
 *   HAL_I2C_ErrorCallback       -> slave_port_i2c_error
 *
 * Each returns true if hi2c belongs to a started slave port (call handled),
 * false otherwise. All five must be forwarded. Several slaves on different
 * I2C peripherals are supported (up to SLAVE_PORT_I2C_MAX).
 *
 * Nothing needs to be added to stm32xx_it.c, just enable the I2C event and
 * error interrupts in CubeMX.
 */
#ifndef SLAVE_PORT_I2C_H
#define SLAVE_PORT_I2C_H

#include "main.h"
#include <stdbool.h>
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

/* Forward from the HAL callbacks, see above. true = handled. */
bool slave_port_i2c_addr(I2C_HandleTypeDef *hi2c, uint8_t direction, uint16_t addr_match);
bool slave_port_i2c_rx_cplt(I2C_HandleTypeDef *hi2c);
bool slave_port_i2c_tx_cplt(I2C_HandleTypeDef *hi2c);
bool slave_port_i2c_listen_cplt(I2C_HandleTypeDef *hi2c);
bool slave_port_i2c_error(I2C_HandleTypeDef *hi2c);

#endif /* SLAVE_PORT_I2C_H */
