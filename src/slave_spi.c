/*
 * slave_spi - SPI register protocol on top of the slave core
 */
#include <string.h>

#include "slave_spi.h"

void slave_spi_init(slave_spi_t *spi, slave_t *core)
{
    spi->core = core;
    spi->prepared = 0;
    spi->error = false;
}

void slave_spi_on_error(slave_spi_t *spi)
{
    spi->error = true;
}

static uint16_t get_addr(const uint8_t *p, uint8_t width)
{
    if (width == 2) {
        return (uint16_t)((p[0] << 8) | p[1]);
    }
    return p[0];
}

uint16_t slave_spi_frame(slave_spi_t *spi, const uint8_t *rx, uint16_t count,
                         uint8_t *tx, uint16_t tx_size)
{
    slave_t *core = spi->core;
    uint8_t width = core->cfg->addr_width;
    uint16_t n = 0;

    /* data prepared for this frame: what was not clocked out goes back */
    if (spi->error) {
        spi->error = false;
        spi->prepared = 0;
        slave_abort(core);
        ++core->errors;
        count = 0;
    } else if (spi->prepared) {
        uint16_t sent = count < spi->prepared ? count : spi->prepared;
        slave_end(core, (uint16_t)(spi->prepared - sent));
        spi->prepared = 0;
    }

    if (count > 0) {
        uint8_t cmd = rx[0];

        if (cmd == SLAVE_SPI_CMD_WRITE && count >= SLAVE_SPI_WRITE_HEADER(width)) {
            slave_set_addr(core, get_addr(&rx[1], width));
            for (uint16_t i = SLAVE_SPI_WRITE_HEADER(width); i < count; ++i) {
                slave_write_byte(core, rx[i]);
            }
            slave_end(core, 0);
        } else if (cmd == SLAVE_SPI_CMD_READ && count >= SLAVE_SPI_READ_HEADER(width)) {
            const uint8_t *p = &rx[1 + width];
            uint16_t len = (uint16_t)((p[0] << 8) | p[1]);

            slave_set_addr(core, get_addr(&rx[1], width));
            if (len > tx_size) {
                len = tx_size;
                ++core->errors;
            }
            for (n = 0; n < len; ++n) {
                tx[n] = slave_read_byte(core);
            }
            spi->prepared = n;
        } else if (cmd != 0x00 && cmd != 0xff) {
            /* unknown command or truncated header */
            ++core->errors;
        }
    }

    memset(&tx[n], core->cfg->fill, (size_t)(tx_size - n));
    return n;
}
