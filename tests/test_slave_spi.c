/*
 * Host test for the SPI protocol layer.
 * Simulates a port: every frame goes through slave_spi_frame(), MISO of
 * a frame is the tx buffer prepared at the end of the previous frame.
 */
#include <stdio.h>
#include <string.h>

#include "slave.h"
#include "slave_spi.h"

static int failures;

#define CHECK(c) do { \
    if (!(c)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); ++failures; } \
} while (0)

/* --- register map ------------------------------------------------------ */

static const uint8_t who_am_i = 0x5a;
static uint16_t version = 0x0102;
static uint8_t ctrl;
static uint32_t be32;
static uint8_t memory[300];
static uint8_t fifo_next;
static int ctrl_notified;

static void ctrl_written(slave_t *s, const slave_reg_t *reg, uint16_t off, uint16_t len)
{
    (void)s; (void)reg; (void)off; (void)len;
    ++ctrl_notified;
}

static int fifo_read(slave_t *s, const slave_reg_t *reg, uint16_t off, uint8_t *buf, uint16_t len)
{
    (void)s; (void)reg; (void)off;
    for (uint16_t i = 0; i < len; ++i) {
        buf[i] = fifo_next++;
    }
    return 0;
}

static const slave_reg_t map[] = {
    SLAVE_REG_VAR(0x0000, who_am_i, SLAVE_RO),
    SLAVE_REG_VAR(0x0001, version, SLAVE_RO | SLAVE_BE),
    SLAVE_REG_VAR_NOTIFY(0x0010, ctrl, SLAVE_RW, ctrl_written),
    SLAVE_REG_FN(0x0030, 1, fifo_read, NULL, SLAVE_RO | SLAVE_NOINC),
    SLAVE_REG_VAR(0x0064, be32, SLAVE_RW | SLAVE_BE),
    SLAVE_REG_MEM(0x1000, memory, SLAVE_RW, NULL),
};

static uint8_t shadow[8];

static const slave_config_t config = {
    .regs = map,
    .reg_count = sizeof(map) / sizeof(map[0]),
    .addr_width = 2,
    .fill = 0xff,
    .shadow = shadow,
    .shadow_size = sizeof(shadow),
};

/* --- simulated port and master ------------------------------------------ */

#define BUF 264

static slave_t core;
static slave_spi_t spi;
static uint8_t tx[BUF];         /* what the slave sends in the next frame */

/* One frame: n bytes on MOSI, returns MISO in miso (may be NULL). */
static void frame(const uint8_t *mosi, uint16_t n, uint8_t *miso)
{
    uint8_t rx[BUF];

    if (n > BUF) {
        n = BUF;    /* port: transfer ends at the buffer size */
    }
    memcpy(rx, mosi, n);
    if (miso) {
        memcpy(miso, tx, n);
    }
    slave_spi_frame(&spi, rx, n, tx, BUF);
}

static void spi_write(uint16_t addr, const uint8_t *data, uint16_t n)
{
    uint8_t f[BUF + 8] = { SLAVE_SPI_CMD_WRITE, (uint8_t)(addr >> 8), (uint8_t)addr };
    memcpy(&f[3], data, n);
    frame(f, (uint16_t)(n + 3), NULL);
}

static void spi_request(uint16_t addr, uint16_t len)
{
    uint8_t f[] = { SLAVE_SPI_CMD_READ, (uint8_t)(addr >> 8), (uint8_t)addr,
                    (uint8_t)(len >> 8), (uint8_t)len };
    frame(f, sizeof(f), NULL);
}

/* Data frame: clocks n bytes with nop on MOSI. */
static void spi_clock(uint8_t *data, uint16_t n)
{
    uint8_t nop[BUF];
    memset(nop, 0x00, sizeof(nop));
    frame(nop, n, data);
}

static void spi_read(uint16_t addr, uint8_t *data, uint16_t n)
{
    spi_request(addr, n);
    spi_clock(data, n);
}

/* --- tests -------------------------------------------------------------- */

static void setup(void)
{
    CHECK(slave_init(&core, &config) == SLAVE_OK);
    slave_spi_init(&spi, &core);
    CHECK(slave_spi_frame(&spi, NULL, 0, tx, BUF) == 0);
    CHECK(tx[0] == 0xff && tx[BUF - 1] == 0xff);
}

static void test_basic(void)
{
    uint8_t buf[8];

    setup();
    spi_read(0x0000, buf, 3);
    CHECK(buf[0] == 0x5a && buf[1] == 0x01 && buf[2] == 0x02);

    uint8_t v = 0x37;
    spi_write(0x0010, &v, 1);
    CHECK(ctrl == 0x37 && ctrl_notified == 1);

    uint8_t d[4] = { 0x11, 0x22, 0x33, 0x44 };
    spi_write(0x0064, d, 4);
    CHECK(be32 == 0x11223344);
    memset(buf, 0, sizeof(buf));
    spi_read(0x0064, buf, 4);
    CHECK(memcmp(buf, d, 4) == 0);

    /* gap: fill */
    spi_read(0x0003, buf, 2);
    CHECK(buf[0] == 0xff && buf[1] == 0xff);
    CHECK(slave_errors(&core) == 0);
}

static void test_fill_after_data(void)
{
    uint8_t buf[6];

    setup();
    spi_request(0x0000, 1);
    spi_clock(buf, 3);              /* master clocks more than requested */
    CHECK(buf[0] == 0x5a && buf[1] == 0xff && buf[2] == 0xff);
    CHECK(slave_errors(&core) == 0);
}

static void test_short_read_rewinds(void)
{
    uint8_t buf[4];

    setup();
    spi_request(0x0000, 3);
    spi_clock(buf, 1);              /* stops after one byte */
    CHECK(buf[0] == 0x5a);
    /* next read continues at the pointer: 0x0001 */
    CHECK(slave_get_addr(&core) == 0x0001);
}

static void test_fifo(void)
{
    uint8_t a[3], b[3];

    setup();
    fifo_next = 10;
    spi_read(0x0030, a, 3);
    spi_read(0x0030, b, 3);
    CHECK(a[0] == 10 && a[1] == 11 && a[2] == 12);
    CHECK(b[0] == 13 && b[1] == 14 && b[2] == 15);

    /* one byte short: it is kept and comes first next time */
    spi_request(0x0030, 2);
    spi_clock(a, 1);
    CHECK(a[0] == 16);
    spi_read(0x0030, b, 1);
    CHECK(b[0] == 17);
    CHECK(slave_errors(&core) == 0);

    /* more than one byte short: lost, counted */
    spi_request(0x0030, 3);
    spi_clock(a, 1);
    CHECK(a[0] == 18);
    CHECK(slave_errors(&core) == 1);
}

static void test_pipelined(void)
{
    uint8_t f1[] = { SLAVE_SPI_CMD_READ, 0x00, 0x00, 0x00, 0x01 };
    uint8_t f2[] = { SLAVE_SPI_CMD_READ, 0x00, 0x01, 0x00, 0x02 };
    uint8_t f3[5] = { 0 };
    uint8_t miso[5];

    setup();
    frame(f1, sizeof(f1), NULL);
    frame(f2, sizeof(f2), miso);    /* data of f1 while sending f2 */
    CHECK(miso[0] == 0x5a);
    frame(f3, sizeof(f3), miso);
    CHECK(miso[0] == 0x01 && miso[1] == 0x02 && miso[2] == 0xff);
    CHECK(slave_errors(&core) == 0);
}

static void test_write_while_reading(void)
{
    /* data frame carrying a write: rewind first, then the write */
    uint8_t w[] = { SLAVE_SPI_CMD_WRITE, 0x00, 0x10, 0x99 };
    uint8_t miso[4];

    setup();
    memory[0] = 0xab;
    memory[1] = 0xcd;
    spi_request(0x1000, 2);
    memory[0] = 0x00;   /* data was taken at the request */
    frame(w, sizeof(w), miso);
    CHECK(miso[0] == 0xab && miso[1] == 0xcd && miso[2] == 0xff);
    CHECK(ctrl == 0x99);
}

static void test_memory_full(void)
{
    static uint8_t data[256], buf[256];

    setup();
    for (unsigned i = 0; i < sizeof(data); ++i) {
        data[i] = (uint8_t)(i * 7 + 1);
    }
    spi_write(0x1000, data, sizeof(data));
    CHECK(memcmp(memory, data, sizeof(data)) == 0);
    spi_read(0x1000, buf, sizeof(buf));
    CHECK(memcmp(buf, data, sizeof(buf)) == 0);
    CHECK(slave_errors(&core) == 0);
}

static void test_errors(void)
{
    uint8_t buf[4];

    setup();
    /* nop frames: no error */
    uint8_t nop0[3] = { 0x00, 0x00, 0x00 }, nopf[2] = { 0xff, 0xff };
    frame(nop0, sizeof(nop0), NULL);
    frame(nopf, sizeof(nopf), NULL);
    frame(nop0, 0, NULL);
    CHECK(slave_errors(&core) == 0);

    /* unknown command */
    uint8_t bad[] = { 0x42, 0x00, 0x10, 0x55 };
    frame(bad, sizeof(bad), NULL);
    CHECK(slave_errors(&core) == 1 && ctrl != 0x55);

    /* truncated headers */
    uint8_t tw[] = { SLAVE_SPI_CMD_WRITE, 0x00 };
    uint8_t tr[] = { SLAVE_SPI_CMD_READ, 0x00, 0x00, 0x00 };
    frame(tw, sizeof(tw), NULL);
    frame(tr, sizeof(tr), NULL);
    CHECK(slave_errors(&core) == 3);

    /* read longer than the buffer: cut, counted */
    spi_request(0x1000, BUF + 10);
    CHECK(slave_errors(&core) == 4);
    spi_clock(buf, 0);

    /* write to read only register */
    uint8_t v = 0;
    spi_write(0x0000, &v, 1);
    CHECK(slave_errors(&core) == 5);

    /* transport error: frame dropped, prepared data rewound */
    spi_request(0x0000, 2);
    slave_spi_on_error(&spi);
    uint8_t w[] = { SLAVE_SPI_CMD_WRITE, 0x00, 0x10, 0x77 };
    ctrl = 0;
    frame(w, sizeof(w), NULL);
    CHECK(ctrl == 0);
    CHECK(slave_errors(&core) == 6);
    spi_read(0x0000, buf, 1);
    CHECK(buf[0] == 0x5a);
}

static void test_map8(void)
{
    static const slave_reg_t map8[] = {
        SLAVE_REG_VAR(0x00, who_am_i, SLAVE_RO),
        SLAVE_REG_VAR(0x10, ctrl, SLAVE_RW),
    };
    static const slave_config_t cfg8 = {
        .regs = map8, .reg_count = 2, .addr_width = 1, .fill = 0x00,
        .shadow = shadow, .shadow_size = sizeof(shadow),
    };
    uint8_t w[] = { SLAVE_SPI_CMD_WRITE, 0x10, 0x42 };
    uint8_t r[] = { SLAVE_SPI_CMD_READ, 0x0f, 0x00, 0x02 };
    uint8_t miso[3];

    CHECK(slave_init(&core, &cfg8) == SLAVE_OK);
    slave_spi_init(&spi, &core);
    slave_spi_frame(&spi, NULL, 0, tx, BUF);
    CHECK(tx[0] == 0x00);
    frame(w, sizeof(w), NULL);
    CHECK(ctrl == 0x42);
    frame(r, sizeof(r), NULL);
    spi_clock(miso, 3);
    CHECK(miso[0] == 0x00 && miso[1] == 0x42 && miso[2] == 0x00);
    CHECK(slave_errors(&core) == 0);
}

int main(void)
{
    test_basic();
    test_fill_after_data();
    test_short_read_rewinds();
    test_fifo();
    test_pipelined();
    test_write_while_reading();
    test_memory_full();
    test_errors();
    test_map8();
    printf("%s (%d failures)\n", failures ? "FAILED" : "OK", failures);
    return failures ? 1 : 0;
}
