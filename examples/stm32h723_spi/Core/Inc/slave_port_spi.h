/*
 * STM32 HAL port for slave_spi.
 *
 * Keeps a transfer of SLAVE_PORT_SPI_BUF (+ margin) armed all the time, so
 * the slave is ready before SS goes low. Two modes, picked at start:
 *
 *   interrupt  HAL_SPI_TransmitReceive_IT(). Every byte goes through the
 *              SPI interrupt; on an STM32H723 at 550 MHz this keeps up to
 *              16 Mbit/s, at 32 Mbit/s the receiver overruns.
 *   DMA        HAL_SPI_TransmitReceive_DMA(), used when CubeMX linked rx
 *              and tx DMA streams to the handle (hdmarx and hdmatx). One
 *              interrupt per frame (SS). The port struct holds the DMA
 *              buffers, so it must be in memory the DMA can reach (on the
 *              H7 not DTCM; start fails if it is). With the D-cache on,
 *              the port does the cache maintenance.
 *
 * In both modes SS is a GPIO
 * with EXTI on both edges (CubeMX: GPIO_EXTIx, rising/falling, pull-up);
 * on the rising edge (end of frame) the port stops the transfer, passes
 * the received bytes to slave_spi_frame() and re-arms with the prepared
 * transmit buffer. The SPI is configured as full duplex slave, 8 bit,
 * software NSS.
 *
 * The port does NOT define the HAL callbacks. The application forwards
 * them (in main.c, USER CODE 4):
 *
 *   HAL_GPIO_EXTI_Callback    -> slave_port_spi_exti
 *   HAL_SPI_TxRxCpltCallback  -> slave_port_spi_txrx_cplt
 *   HAL_SPI_ErrorCallback     -> slave_port_spi_error
 *
 * Each returns true if the call belonged to a started slave port.
 *
 * Give the SS EXTI a lower priority (higher number) than the SPI
 * interrupt, so received bytes are always taken before end of frame.
 */
#ifndef SLAVE_PORT_SPI_H
#define SLAVE_PORT_SPI_H

#include "main.h"
#include <stdbool.h>
#include "slave_spi.h"

#define SLAVE_PORT_SPI_MAX  4       /* max number of slave ports         */
#define SLAVE_PORT_SPI_BUF  264     /* max frame length: 256 data + header */

/*
 * Extra bytes armed beyond SLAVE_PORT_SPI_BUF, >= the SPI FIFO depth
 * (16 on SPI1-3, 8 on SPI4-6). The HAL keeps the transmit side a FIFO
 * ahead and only services receive together with transmit (DXP); once all
 * transmit data is queued, received bytes wait for the end of transfer,
 * which never comes when the frame is ended by SS. With the margin the
 * transmit side never runs out inside a frame. 24 makes the armed size
 * (288) whole 32 byte cache lines for the DMA mode.
 */
#define SLAVE_PORT_SPI_FIFO 24
#define SLAVE_PORT_SPI_XFER (SLAVE_PORT_SPI_BUF + SLAVE_PORT_SPI_FIFO)

typedef struct {
    SPI_HandleTypeDef *hspi;
    GPIO_TypeDef *ss_port;
    uint16_t ss_pin;
    slave_spi_t *slave;
    uint32_t primask;
    bool dma;                   /* DMA mode, else interrupt          */
    uint32_t frames;            /* statistics: frames seen          */
    uint16_t last_count;        /* bytes clocked in the last frame  */
    /* cache line aligned for DMA; XFER is whole lines, rx is last */
    uint8_t tx[SLAVE_PORT_SPI_XFER] __attribute__((aligned(32)));
    uint8_t rx[SLAVE_PORT_SPI_XFER] __attribute__((aligned(32)));
} slave_port_spi_t;

/*
 * Prepare the first frame and arm the transfer. Fails (HAL_ERROR) if all
 * ports are in use or, in DMA mode, if port is in memory the DMA can't
 * reach.
 */
HAL_StatusTypeDef slave_port_spi_start(slave_port_spi_t *port, SPI_HandleTypeDef *hspi,
                                       GPIO_TypeDef *ss_port, uint16_t ss_pin,
                                       slave_spi_t *slave);

/* For slave_config_t.lock / .unlock, ctx = slave_port_spi_t *. */
void slave_port_spi_lock(void *ctx);
void slave_port_spi_unlock(void *ctx);

/* Forward from the HAL callbacks, see above. true = handled. */
bool slave_port_spi_exti(uint16_t pin);
bool slave_port_spi_txrx_cplt(SPI_HandleTypeDef *hspi);
bool slave_port_spi_error(SPI_HandleTypeDef *hspi);

#endif /* SLAVE_PORT_SPI_H */
