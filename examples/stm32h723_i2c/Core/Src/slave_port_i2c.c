/*
 * STM32 HAL port for slave_i2c.
 *
 * Bytes are moved one at a time with HAL_I2C_Slave_Seq_xx_IT() using
 * I2C_NEXT_FRAME, so the transfer length is decided by the master.
 */
#include "slave_port_i2c.h"

static slave_port_i2c_t *ports[SLAVE_PORT_I2C_MAX];

static slave_port_i2c_t *find_port(I2C_HandleTypeDef *hi2c)
{
    for (int i = 0; i < SLAVE_PORT_I2C_MAX; ++i) {
        if (ports[i] && ports[i]->hi2c == hi2c) {
            return ports[i];
        }
    }
    return NULL;
}

HAL_StatusTypeDef slave_port_i2c_start(slave_port_i2c_t *port, I2C_HandleTypeDef *hi2c,
                                       slave_i2c_t *slave, uint8_t addr7)
{
    int slot = -1;

    for (int i = 0; i < SLAVE_PORT_I2C_MAX; ++i) {
        if (ports[i] == port || (!ports[i] && slot < 0)) {
            slot = i;
        }
    }
    if (slot < 0) {
        return HAL_ERROR;
    }

    port->hi2c = hi2c;
    port->slave = slave;
    port->unsent = 0;
    ports[slot] = port;

    if (hi2c->Init.OwnAddress1 != ((uint32_t)addr7 << 1)) {
        hi2c->Init.OwnAddress1 = (uint32_t)addr7 << 1;
        if (HAL_I2C_Init(hi2c) != HAL_OK) {
            return HAL_ERROR;
        }
    }
    return HAL_I2C_EnableListen_IT(hi2c);
}

void slave_port_i2c_lock(void *ctx)
{
    slave_port_i2c_t *port = ctx;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    port->primask = primask;
}

void slave_port_i2c_unlock(void *ctx)
{
    slave_port_i2c_t *port = ctx;
    __set_PRIMASK(port->primask);
}

/* --- HAL callbacks ------------------------------------------------------ */

void HAL_I2C_AddrCallback(I2C_HandleTypeDef *hi2c, uint8_t direction, uint16_t addr_match)
{
    slave_port_i2c_t *port = find_port(hi2c);
    (void)addr_match;

    if (!port) {
        return;
    }

    /* direction is seen from the master: RECEIVE = master reads */
    bool is_read = direction == I2C_DIRECTION_RECEIVE;

    port->unsent = 0;
    slave_i2c_on_start(port->slave, is_read);
    if (is_read) {
        port->tx_byte = slave_i2c_on_tx(port->slave);
        HAL_I2C_Slave_Seq_Transmit_IT(hi2c, &port->tx_byte, 1, I2C_NEXT_FRAME);
    } else {
        HAL_I2C_Slave_Seq_Receive_IT(hi2c, &port->rx_byte, 1, I2C_NEXT_FRAME);
    }
}

void HAL_I2C_SlaveRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    slave_port_i2c_t *port = find_port(hi2c);

    if (!port) {
        return;
    }
    slave_i2c_on_rx(port->slave, port->rx_byte);

    /* the last byte can be delivered together with STOP: don't re-arm then */
    if (__HAL_I2C_GET_FLAG(hi2c, I2C_FLAG_BUSY)) {
        HAL_I2C_Slave_Seq_Receive_IT(hi2c, &port->rx_byte, 1, I2C_NEXT_FRAME);
    }
}

void HAL_I2C_SlaveTxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    slave_port_i2c_t *port = find_port(hi2c);

    if (!port) {
        return;
    }

    if (__HAL_I2C_GET_FLAG(hi2c, I2C_FLAG_TXIS)) {
        /* master wants another byte */
        port->tx_byte = slave_i2c_on_tx(port->slave);
        HAL_I2C_Slave_Seq_Transmit_IT(hi2c, &port->tx_byte, 1, I2C_NEXT_FRAME);
    } else {
        /*
         * Called by the HAL on the master's NACK: the byte loaded in TXDR
         * (hardware prefetch) has been flushed and was never sent.
         */
        port->unsent = 1;
    }
}

void HAL_I2C_ListenCpltCallback(I2C_HandleTypeDef *hi2c)
{
    slave_port_i2c_t *port = find_port(hi2c);

    if (!port) {
        return;
    }
    slave_i2c_on_stop(port->slave, port->unsent);
    port->unsent = 0;
    HAL_I2C_EnableListen_IT(hi2c);
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
    slave_port_i2c_t *port = find_port(hi2c);

    if (!port) {
        return;
    }

    /*
     * AF alone is the normal end of a master write (STOP while a receive is
     * armed); HAL_I2C_ListenCpltCallback follows. Anything else is a bus error.
     */
    if (HAL_I2C_GetError(hi2c) & ~HAL_I2C_ERROR_AF) {
        slave_i2c_on_error(port->slave);
        port->unsent = 0;
    }
    if (HAL_I2C_GetState(hi2c) == HAL_I2C_STATE_READY) {
        HAL_I2C_EnableListen_IT(hi2c);
    }
}
