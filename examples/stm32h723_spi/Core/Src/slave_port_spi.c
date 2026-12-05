/*
 * STM32 HAL port for slave_spi.
 */
#include <string.h>

#include "slave_port_spi.h"

static slave_port_spi_t *ports[SLAVE_PORT_SPI_MAX];

static slave_port_spi_t *find_port(SPI_HandleTypeDef *hspi)
{
    for (int i = 0; i < SLAVE_PORT_SPI_MAX; ++i) {
        if (ports[i] && ports[i]->hspi == hspi) {
            return ports[i];
        }
    }
    return NULL;
}

/* Cache maintenance for the DMA buffers (no-op without a D-cache). */
static void cache_clean(void *p, uint32_t n)
{
#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
    SCB_CleanDCache_by_Addr((uint32_t*) p, (int32_t) n);
#else
    (void) p; (void) n;
#endif
}

static void cache_invalidate(void *p, uint32_t n)
{
#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
    SCB_InvalidateDCache_by_Addr((uint32_t*) p, (int32_t) n);
#else
    (void) p; (void) n;
#endif
}

/* Can the DMA reach this address? On the H7, DMA1/2 can't reach DTCM. */
static bool dma_reachable(const void *p)
{
#if defined(D1_DTCMRAM_BASE)
    uint32_t a = (uint32_t) p;
    return !(a >= D1_DTCMRAM_BASE && a < D1_DTCMRAM_BASE + 0x20000UL);
#else
    (void) p;
    return true;
#endif
}

static HAL_StatusTypeDef arm(slave_port_spi_t *port)
{
    if (port->dma) {
        cache_clean(port->tx, SLAVE_PORT_SPI_XFER);
        return HAL_SPI_TransmitReceive_DMA(port->hspi, port->tx, port->rx,
                                           SLAVE_PORT_SPI_XFER);
    }
    return HAL_SPI_TransmitReceive_IT(port->hspi, port->tx, port->rx,
                                      SLAVE_PORT_SPI_XFER);
}

HAL_StatusTypeDef slave_port_spi_start(slave_port_spi_t *port, SPI_HandleTypeDef *hspi,
                                       GPIO_TypeDef *ss_port, uint16_t ss_pin,
                                       slave_spi_t *slave)
{
    int slot = -1;

    for (int i = 0; i < SLAVE_PORT_SPI_MAX; ++i) {
        if (ports[i] == port || (!ports[i] && slot < 0)) {
            slot = i;
        }
    }
    if (slot < 0) {
        return HAL_ERROR;
    }

    port->hspi = hspi;
    port->ss_port = ss_port;
    port->ss_pin = ss_pin;
    port->slave = slave;
    port->dma = hspi->hdmarx != NULL && hspi->hdmatx != NULL;
    port->frames = 0;
    port->last_count = 0;
    if (port->dma && !dma_reachable(port)) {
        return HAL_ERROR;
    }
    ports[slot] = port;

    /* the margin after the buffer is never written by the protocol layer */
    memset(&port->tx[SLAVE_PORT_SPI_BUF], slave->core->cfg->fill, SLAVE_PORT_SPI_FIFO);
    slave_spi_frame(slave, port->rx, 0, port->tx, SLAVE_PORT_SPI_BUF);
    return arm(port);
}

void slave_port_spi_lock(void *ctx)
{
    slave_port_spi_t *port = ctx;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    port->primask = primask;
}

void slave_port_spi_unlock(void *ctx)
{
    slave_port_spi_t *port = ctx;
    __set_PRIMASK(port->primask);
}

/* SS high: end of frame. */
static void frame_end(slave_port_spi_t *port)
{
    SPI_HandleTypeDef *hspi = port->hspi;
    uint16_t count;

    if (port->dma) {
        /* let the DMA take what is left in the receive fifo */
        for (int i = 0; i < 1000 && __HAL_SPI_GET_FLAG(hspi, SPI_FLAG_RXP); ++i) {
        }
        count = (uint16_t)(SLAVE_PORT_SPI_XFER - __HAL_DMA_GET_COUNTER(hspi->hdmarx));
        if (hspi->State != HAL_SPI_STATE_READY) {
            HAL_SPI_Abort(hspi);
        }
        cache_invalidate(port->rx, SLAVE_PORT_SPI_XFER);
    } else {
        if (hspi->State == HAL_SPI_STATE_BUSY_TX_RX) {
            /* take bytes still waiting in the receive fifo */
            for (int i = 0; i < SLAVE_PORT_SPI_BUF && __HAL_SPI_GET_FLAG(hspi, SPI_FLAG_RXP)
                    && hspi->State == HAL_SPI_STATE_BUSY_TX_RX; ++i) {
                HAL_SPI_IRQHandler(hspi);
            }
        }
        /* read the count before the abort, which clears it */
        count = (uint16_t)(hspi->RxXferSize - hspi->RxXferCount);
        if (hspi->State != HAL_SPI_STATE_READY) {
            HAL_SPI_Abort(hspi);
        }
    }

    if (count > SLAVE_PORT_SPI_BUF) {
        count = SLAVE_PORT_SPI_BUF;     /* frame too long: tail dropped */
    }
    port->last_count = count;
    ++port->frames;
    slave_spi_frame(port->slave, port->rx, count, port->tx, SLAVE_PORT_SPI_BUF);
    if (arm(port) != HAL_OK) {
        slave_spi_on_error(port->slave);
    }
}

/* --- called from the application's HAL callbacks ----------------------- */

bool slave_port_spi_exti(uint16_t pin)
{
    bool handled = false;

    for (int i = 0; i < SLAVE_PORT_SPI_MAX; ++i) {
        slave_port_spi_t *port = ports[i];
        if (port && port->ss_pin == pin) {
            /* only the rising edge matters, the transfer is always armed */
            if (HAL_GPIO_ReadPin(port->ss_port, pin) == GPIO_PIN_SET) {
                frame_end(port);
            }
            handled = true;
        }
    }
    return handled;
}

bool slave_port_spi_txrx_cplt(SPI_HandleTypeDef *hspi)
{
    /* buffer full before SS high: frame_end() takes it from here */
    return find_port(hspi) != NULL;
}

bool slave_port_spi_error(SPI_HandleTypeDef *hspi)
{
    slave_port_spi_t *port = find_port(hspi);

    if (!port) {
        return false;
    }
    slave_spi_on_error(port->slave);
    return true;
}
