/*
 * slave_spi - SPI register protocol on top of the slave core
 *
 * Frame based: a frame is everything between SS low and SS high. The
 * port keeps a full duplex transfer of a fixed buffer size armed all the
 * time. When SS goes high it hands the received bytes to
 * slave_spi_frame(), which processes them and prepares the transmit
 * buffer for the next frame. Nothing is computed while a frame is being
 * clocked, so this works with any SPI driver that can do buffered
 * transfers (interrupt or DMA) at any clock rate.
 *
 * Frames (bytes from the master on MOSI, MSB first):
 *
 *   write:  0x02  addr[w]  data...            writes data from addr
 *   read:   0x03  addr[w]  len_hi len_lo      requests len bytes from addr
 *   nop:    0x00 or 0xff (or an empty frame)
 *
 * w is the address width of the map (1 or 2 bytes, MSB first).
 *
 * A read takes two frames: the request, then a frame in which the slave
 * sends the len requested bytes on MISO. MOSI of that second frame may
 * carry the next command (pipelining), or nop bytes. If the master
 * clocks fewer than len bytes, the register pointer is moved back so the
 * next read continues where the master stopped (fifo registers: see
 * slave_end()). Bytes beyond the prepared data are sent as fill.
 *
 * The master must give the slave time to prepare between frames (SS high
 * time): one interrupt plus reading len bytes from the map.
 *
 * Unknown commands and truncated headers are ignored and counted as
 * errors (slave_errors()). A read longer than the port's buffer is cut
 * to the buffer size and counted as error.
 */
#ifndef SLAVE_SPI_H
#define SLAVE_SPI_H

#include "slave.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SLAVE_SPI_CMD_WRITE 0x02u
#define SLAVE_SPI_CMD_READ  0x03u

/* Bytes before the data: command + address (+ length for a read). */
#define SLAVE_SPI_WRITE_HEADER(w)   (1u + (w))
#define SLAVE_SPI_READ_HEADER(w)    (3u + (w))

typedef struct {
    slave_t *core;
    uint16_t prepared;      /* data bytes put in tx for the current frame */
    bool error;             /* transport error during the current frame  */
} slave_spi_t;

void slave_spi_init(slave_spi_t *spi, slave_t *core);

/*
 * End of frame (SS high). rx holds the count bytes clocked in this frame
 * (count may be 0). Prepares tx (tx_size bytes, all written) for the next
 * frame and returns the number of data bytes in it; the rest is fill.
 * Also call once at start with count 0 to set up the first tx buffer.
 */
uint16_t slave_spi_frame(slave_spi_t *spi, const uint8_t *rx, uint16_t count,
                         uint8_t *tx, uint16_t tx_size);

/*
 * Transport error during the current frame (overrun, underrun, ...).
 * The frame is dropped at the next slave_spi_frame().
 */
void slave_spi_on_error(slave_spi_t *spi);

#ifdef __cplusplus
}
#endif

#endif /* SLAVE_SPI_H */
