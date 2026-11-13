/*
 * slave_i2c - I2C register protocol on top of the slave core
 *
 * Protocol (same as common I2C sensors / eeproms):
 *
 *   write:  S addr+W  reg[0..w-1]  data...  P
 *   read:   S addr+W  reg[0..w-1]  Sr addr+R  data...  P
 *   read:   S addr+R  data...  P             (continues at current pointer)
 *
 * w is the address width of the map (1 or 2 bytes, MSB first).
 *
 * The port (outside the library) calls the slave_i2c_on_xx() functions
 * from the I2C peripheral interrupt. Clock stretching must be enabled.
 */
#ifndef SLAVE_I2C_H
#define SLAVE_I2C_H

#include "slave.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    slave_t *core;
    uint8_t state;
    uint8_t addr_count;     /* register address bytes received */
    uint16_t addr_acc;
} slave_i2c_t;

void slave_i2c_init(slave_i2c_t *i2c, slave_t *core);

/* Own address matched (start or repeated start). */
void slave_i2c_on_start(slave_i2c_t *i2c, bool is_read);

/* Byte received from the master. */
void slave_i2c_on_rx(slave_i2c_t *i2c, uint8_t byte);

/* Master needs a byte. */
uint8_t slave_i2c_on_tx(slave_i2c_t *i2c);

/*
 * Stop condition. unsent = bytes handed out by slave_i2c_on_tx() that
 * were never clocked out (still in the transmit register when the master
 * NACKed), normally 0 or 1.
 */
void slave_i2c_on_stop(slave_i2c_t *i2c, uint8_t unsent);

/* Bus error, arbitration loss, overrun. */
void slave_i2c_on_error(slave_i2c_t *i2c);

#ifdef __cplusplus
}
#endif

#endif /* SLAVE_I2C_H */
