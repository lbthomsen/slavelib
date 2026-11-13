/*
 * slave_i2c - I2C register protocol on top of the slave core
 */
#include "slave_i2c.h"

#define STATE_IDLE  0
#define STATE_ADDR  1   /* collecting register address */
#define STATE_DATA  2   /* master writing data         */
#define STATE_READ  3   /* master reading data         */

void slave_i2c_init(slave_i2c_t *i2c, slave_t *core)
{
    i2c->core = core;
    i2c->state = STATE_IDLE;
    i2c->addr_count = 0;
    i2c->addr_acc = 0;
}

void slave_i2c_on_start(slave_i2c_t *i2c, bool is_read)
{
    /* repeated start: finish whatever was going on */
    slave_end(i2c->core, 0);

    if (is_read) {
        i2c->state = STATE_READ;
    } else {
        i2c->state = STATE_ADDR;
        i2c->addr_count = 0;
        i2c->addr_acc = 0;
    }
}

void slave_i2c_on_rx(slave_i2c_t *i2c, uint8_t byte)
{
    switch (i2c->state) {
    case STATE_ADDR:
        i2c->addr_acc = (uint16_t)((i2c->addr_acc << 8) | byte);
        if (++i2c->addr_count >= i2c->core->cfg->addr_width) {
            slave_set_addr(i2c->core, i2c->addr_acc);
            i2c->state = STATE_DATA;
        }
        break;
    case STATE_DATA:
        slave_write_byte(i2c->core, byte);
        break;
    default:
        break;
    }
}

uint8_t slave_i2c_on_tx(slave_i2c_t *i2c)
{
    return slave_read_byte(i2c->core);
}

void slave_i2c_on_stop(slave_i2c_t *i2c, uint8_t unsent)
{
    /* an incomplete register address is ignored */
    slave_end(i2c->core, i2c->state == STATE_READ ? unsent : 0);
    i2c->state = STATE_IDLE;
}

void slave_i2c_on_error(slave_i2c_t *i2c)
{
    slave_abort(i2c->core);
    i2c->state = STATE_IDLE;
}
