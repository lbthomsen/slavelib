/*
 * Host test for the slave core and the I2C protocol layer.
 * Simulates an I2C master by calling the slave_i2c_on_xx() hooks.
 */
#include <stdio.h>
#include <string.h>

#include "slave.h"
#include "slave_i2c.h"

static int failures;

#define CHECK(c) do { \
    if (!(c)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); ++failures; } \
} while (0)

/* --- register map ------------------------------------------------------ */

static const uint8_t who_am_i = 0x5a;
static uint16_t version = 0x0102;
static uint8_t ctrl;
static uint32_t counter = 0x11223344;
static uint8_t memory[64];
static uint8_t fifo_next;

static int ctrl_notified;
static uint16_t mem_notify_off, mem_notify_len;
static int mem_notified;

static void ctrl_written(slave_t *s, const slave_reg_t *reg, uint16_t off, uint16_t len)
{
    (void)s; (void)reg; (void)off; (void)len;
    ++ctrl_notified;
}

static void mem_written(slave_t *s, const slave_reg_t *reg, uint16_t off, uint16_t len)
{
    (void)s; (void)reg;
    mem_notify_off = off;
    mem_notify_len = len;
    ++mem_notified;
}

static int fifo_read(slave_t *s, const slave_reg_t *reg, uint16_t off, uint8_t *buf, uint16_t len)
{
    (void)s; (void)reg; (void)off;
    for (uint16_t i = 0; i < len; ++i) {
        buf[i] = fifo_next++;
    }
    return 0;
}

static uint8_t big_store[40];

static int big_read(slave_t *s, const slave_reg_t *reg, uint16_t off, uint8_t *buf, uint16_t len)
{
    (void)s; (void)reg;
    memcpy(buf, &big_store[off], len);
    return 0;
}

static int big_write(slave_t *s, const slave_reg_t *reg, uint16_t off, const uint8_t *buf, uint16_t len)
{
    (void)s; (void)reg;
    memcpy(&big_store[off], buf, len);
    return 0;
}

static const slave_reg_t map16[] = {
    SLAVE_REG_VAR(0x0000, who_am_i, SLAVE_RO),
    SLAVE_REG_VAR(0x0001, version, SLAVE_RO | SLAVE_BE),
    SLAVE_REG_VAR_NOTIFY(0x0010, ctrl, SLAVE_RW, ctrl_written),
    SLAVE_REG_VAR(0x0020, counter, SLAVE_RW),
    SLAVE_REG_FN(0x0030, 1, fifo_read, NULL, SLAVE_RO | SLAVE_NOINC),
    SLAVE_REG_FN(0x0040, sizeof(big_store), big_read, big_write, SLAVE_RW),
    SLAVE_REG_MEM(0x1000, memory, SLAVE_RW, mem_written),
};

static uint8_t shadow[16];

/* --- simulated master --------------------------------------------------- */

static slave_t core;
static slave_i2c_t i2c;

static void send_reg(uint16_t reg)
{
    slave_i2c_on_start(&i2c, false);
    if (core.cfg->addr_width == 2) {
        slave_i2c_on_rx(&i2c, (uint8_t)(reg >> 8));
    }
    slave_i2c_on_rx(&i2c, (uint8_t)reg);
}

static void mem_write(uint16_t reg, const uint8_t *data, uint16_t n)
{
    send_reg(reg);
    for (uint16_t i = 0; i < n; ++i) {
        slave_i2c_on_rx(&i2c, data[i]);
    }
    slave_i2c_on_stop(&i2c, 0);
}

/* Read with prefetch like real hardware: one extra byte fetched, unsent. */
static void mem_read(uint16_t reg, uint8_t *data, uint16_t n)
{
    send_reg(reg);
    slave_i2c_on_start(&i2c, true);
    for (uint16_t i = 0; i < n; ++i) {
        data[i] = slave_i2c_on_tx(&i2c);
    }
    (void)slave_i2c_on_tx(&i2c);    /* prefetched, never sent */
    slave_i2c_on_stop(&i2c, 1);
}

static void cur_read(uint8_t *data, uint16_t n)
{
    slave_i2c_on_start(&i2c, true);
    for (uint16_t i = 0; i < n; ++i) {
        data[i] = slave_i2c_on_tx(&i2c);
    }
    (void)slave_i2c_on_tx(&i2c);
    slave_i2c_on_stop(&i2c, 1);
}

/* --- tests -------------------------------------------------------------- */

static void test_init_checks(void)
{
    static const slave_reg_t unsorted[] = {
        SLAVE_REG_VAR(0x10, ctrl, SLAVE_RW),
        SLAVE_REG_VAR(0x00, ctrl, SLAVE_RW),
    };
    static const slave_reg_t overlap[] = {
        SLAVE_REG_VAR(0x00, counter, SLAVE_RW),
        SLAVE_REG_VAR(0x03, ctrl, SLAVE_RW),
    };
    static const slave_reg_t too_far[] = {
        SLAVE_REG_VAR(0xfe, counter, SLAVE_RW),
    };
    static const slave_reg_t too_big[] = {
        SLAVE_REG_VAR(0x00, big_store, SLAVE_RW),   /* 40 > shadow 16 */
    };
    slave_t s;
    slave_config_t c = { .addr_width = 1, .shadow = shadow, .shadow_size = sizeof(shadow) };

    c.regs = unsorted; c.reg_count = 2;
    CHECK(slave_init(&s, &c) == SLAVE_ERR_ORDER);
    c.regs = overlap; c.reg_count = 2;
    CHECK(slave_init(&s, &c) == SLAVE_ERR_ORDER);
    c.regs = too_far; c.reg_count = 1;
    CHECK(slave_init(&s, &c) == SLAVE_ERR_SIZE);
    c.regs = too_big; c.reg_count = 1;
    CHECK(slave_init(&s, &c) == SLAVE_ERR_SIZE);
    c.regs = map16; c.reg_count = sizeof(map16) / sizeof(map16[0]);
    CHECK(slave_init(&s, &c) == SLAVE_ERR_SIZE);    /* 0x1000 + 64 > 8 bit */
}

static void test_map16(void)
{
    static const slave_config_t cfg = {
        .regs = map16,
        .reg_count = sizeof(map16) / sizeof(map16[0]),
        .addr_width = 2,
        .fill = 0xee,
        .shadow = shadow,
        .shadow_size = sizeof(shadow),
    };
    uint8_t buf[64];

    CHECK(slave_init(&core, &cfg) == SLAVE_OK);
    slave_i2c_init(&i2c, &core);

    /* burst across registers, big endian version */
    mem_read(0x0000, buf, 3);
    CHECK(buf[0] == 0x5a && buf[1] == 0x01 && buf[2] == 0x02);

    /* prefetch rewind: plain read continues right after the last sent byte */
    mem_read(0x0000, buf, 1);
    cur_read(buf, 2);
    CHECK(buf[0] == 0x01 && buf[1] == 0x02);

    /* write + notify */
    uint8_t v = 0x7f;
    mem_write(0x0010, &v, 1);
    CHECK(ctrl == 0x7f && ctrl_notified == 1);

    /* read only register is not written */
    v = 0;
    uint32_t e = slave_errors(&core);
    mem_write(0x0000, &v, 1);
    CHECK(slave_errors(&core) == e + 1);

    /* gap reads give fill */
    mem_read(0x0011, buf, 2);
    CHECK(buf[0] == 0xee && buf[1] == 0xee);

    /* little endian 32 bit, written fully, committed once at the end */
    uint8_t c4[4] = { 0xaa, 0xbb, 0xcc, 0xdd };
    mem_write(0x0020, c4, 4);
    CHECK(counter == 0xddccbbaa);

    /* partial write into the middle of a register */
    v = 0x99;
    mem_write(0x0022, &v, 1);
    CHECK(counter == 0xdd99bbaa);

    /* fifo: address does not advance, unsent prefetched byte is kept */
    fifo_next = 0;
    mem_read(0x0030, buf, 3);
    CHECK(buf[0] == 0 && buf[1] == 1 && buf[2] == 2);
    mem_read(0x0030, buf, 2);
    CHECK(buf[0] == 3 && buf[1] == 4);

    /* function register larger than shadow: handled in chunks */
    for (unsigned i = 0; i < sizeof(big_store); ++i) {
        buf[i] = (uint8_t)(i + 1);
    }
    mem_write(0x0040, buf, sizeof(big_store));
    CHECK(memcmp(big_store, buf, sizeof(big_store)) == 0);
    memset(buf, 0, sizeof(buf));
    mem_read(0x0045, buf, 30);
    CHECK(buf[0] == 6 && buf[29] == 35);

    /* memory region */
    for (unsigned i = 0; i < 20; ++i) {
        buf[i] = (uint8_t)(0xa0 + i);
    }
    mem_notified = 0;
    mem_write(0x1005, buf, 20);
    CHECK(memory[5] == 0xa0 && memory[24] == 0xb3 && memory[25] == 0);
    CHECK(mem_notified == 1 && mem_notify_off == 5 && mem_notify_len == 20);
    memset(buf, 0, sizeof(buf));
    mem_read(0x1004, buf, 22);
    CHECK(buf[0] == 0 && buf[1] == 0xa0 && buf[20] == 0xb3 && buf[21] == 0);

    /* run off the end of the region into unmapped space */
    mem_read(0x103e, buf, 4);
    CHECK(buf[2] == 0xee && buf[3] == 0xee);

    /* repeated start after data write commits the write */
    send_reg(0x0010);
    slave_i2c_on_rx(&i2c, 0x42);
    slave_i2c_on_start(&i2c, false);
    CHECK(ctrl == 0x42);
    slave_i2c_on_stop(&i2c, 0);

    /* bus error drops a pending register write */
    send_reg(0x0020);
    slave_i2c_on_rx(&i2c, 0x00);
    slave_i2c_on_error(&i2c);
    CHECK(counter == 0xdd99bbaa);
}

static uint8_t regs8[256];

static void test_map8(void)
{
    static const slave_reg_t map8[] = {
        SLAVE_REG_MEM(0x00, regs8, SLAVE_RW, NULL),
    };
    static const slave_config_t cfg = {
        .regs = map8, .reg_count = 1, .addr_width = 1,
    };
    uint8_t buf[4] = { 1, 2, 3, 4 };

    CHECK(slave_init(&core, &cfg) == SLAVE_OK);
    slave_i2c_init(&i2c, &core);

    /* 8 bit address wraps at 0xff */
    mem_write(0xfe, buf, 4);
    CHECK(regs8[0xfe] == 1 && regs8[0xff] == 2 && regs8[0x00] == 3 && regs8[0x01] == 4);
    memset(buf, 0, sizeof(buf));
    mem_read(0xff, buf, 2);
    CHECK(buf[0] == 2 && buf[1] == 3);
}

/* --- more edge cases ---------------------------------------------------- */

static void test_init_params(void)
{
    static uint8_t three[3];
    static uint8_t mem[8];
    static const slave_reg_t be_odd[] = {
        SLAVE_REG_VAR(0x00, three, SLAVE_RW | SLAVE_BE),
    };
    static const slave_reg_t mem_noinc[] = {
        SLAVE_REG_MEM(0x00, mem, SLAVE_RW | SLAVE_NOINC, NULL),
    };
    static const slave_reg_t no_source[] = {
        SLAVE_REG_FN(0x00, 2, NULL, NULL, SLAVE_RW),
    };
    static const slave_reg_t zero_size[] = {
        SLAVE_REG_FN(0x00, 0, fifo_read, NULL, SLAVE_RO),
    };
    static const slave_reg_t mem_only[] = {
        SLAVE_REG_MEM(0x00, mem, SLAVE_RW, NULL),
    };
    slave_t s;
    slave_config_t c = { .addr_width = 1, .shadow = shadow, .shadow_size = sizeof(shadow) };

    c.regs = be_odd; c.reg_count = 1;
    CHECK(slave_init(&s, &c) == SLAVE_ERR_PARAM);
    c.regs = mem_noinc;
    CHECK(slave_init(&s, &c) == SLAVE_ERR_PARAM);
    c.regs = no_source;
    CHECK(slave_init(&s, &c) == SLAVE_ERR_PARAM);
    c.regs = zero_size;
    CHECK(slave_init(&s, &c) == SLAVE_ERR_PARAM);
    c.addr_width = 3; c.regs = mem_only;
    CHECK(slave_init(&s, &c) == SLAVE_ERR_PARAM);

    /* memory regions need no shadow buffer, other registers do */
    c.addr_width = 1; c.shadow = NULL; c.shadow_size = 0;
    CHECK(slave_init(&s, &c) == SLAVE_OK);
    c.regs = be_odd;
    CHECK(slave_init(&s, &c) == SLAVE_ERR_PARAM);

    /* empty map is fine, everything reads as fill */
    c.regs = NULL; c.reg_count = 0;
    CHECK(slave_init(&s, &c) == SLAVE_OK);
}

static uint32_t be32;
static uint8_t fifo_in[8];
static uint8_t fifo_in_count;
static int cmd_calls;
static uint8_t cmd_buf[4];
static uint16_t cmd_off, cmd_len;
static int fail_reads;

static int fifo_write(slave_t *s, const slave_reg_t *reg, uint16_t off, const uint8_t *buf, uint16_t len)
{
    (void)s; (void)reg; (void)off;
    for (uint16_t i = 0; i < len && fifo_in_count < sizeof(fifo_in); ++i) {
        fifo_in[fifo_in_count++] = buf[i];
    }
    return 0;
}

static int cmd_write(slave_t *s, const slave_reg_t *reg, uint16_t off, const uint8_t *buf, uint16_t len)
{
    (void)s; (void)reg;
    memcpy(&cmd_buf[off], buf, len);
    cmd_off = off;
    cmd_len = len;
    ++cmd_calls;
    return 0;
}

static int failing_read(slave_t *s, const slave_reg_t *reg, uint16_t off, uint8_t *buf, uint16_t len)
{
    (void)s; (void)reg; (void)off; (void)buf; (void)len;
    ++fail_reads;
    return -1;
}

static uint8_t top_mem[4];

static void test_edge_cases(void)
{
    static const slave_reg_t map[] = {
        SLAVE_REG_VAR(0x0000, be32, SLAVE_RW | SLAVE_BE),
        SLAVE_REG_FN(0x0010, 1, NULL, fifo_write, SLAVE_WO | SLAVE_NOINC),
        SLAVE_REG_FN(0x0020, 4, NULL, cmd_write, SLAVE_WO),
        SLAVE_REG_FN(0x0030, 2, failing_read, NULL, SLAVE_RO),
        SLAVE_REG_MEM(0xfffc, top_mem, SLAVE_RW, mem_written),
    };
    static const slave_config_t cfg = {
        .regs = map,
        .reg_count = sizeof(map) / sizeof(map[0]),
        .addr_width = 2,
        .fill = 0xee,
        .shadow = shadow,
        .shadow_size = sizeof(shadow),
    };
    uint8_t buf[8];

    CHECK(slave_init(&core, &cfg) == SLAVE_OK);
    slave_i2c_init(&i2c, &core);

    /* big endian: partial write keeps the other bytes */
    be32 = 0x11223344;
    uint8_t b = 0xaa;
    mem_write(0x0001, &b, 1);
    CHECK(be32 == 0x11aa3344);
    mem_read(0x0000, buf, 4);
    CHECK(buf[0] == 0x11 && buf[1] == 0xaa && buf[2] == 0x33 && buf[3] == 0x44);

    /* fifo write: every byte reaches the function, address stays */
    uint8_t in[5] = { 1, 2, 3, 4, 5 };
    mem_write(0x0010, in, 5);
    CHECK(fifo_in_count == 5 && memcmp(fifo_in, in, 5) == 0);
    CHECK(slave_get_addr(&core) == 0x0010);

    /* write only register: one call with the whole register */
    uint8_t cmd[4] = { 0xc0, 0xc1, 0xc2, 0xc3 };
    mem_write(0x0020, cmd, 4);
    CHECK(cmd_calls == 1 && cmd_off == 0 && cmd_len == 4 && memcmp(cmd_buf, cmd, 4) == 0);

    /* partial write to a function register: only the bytes written */
    cmd_calls = 0;
    mem_write(0x0022, cmd, 1);
    CHECK(cmd_calls == 1 && cmd_off == 2 && cmd_len == 1);

    /* reading a write only register gives fill and counts errors */
    uint32_t e = slave_errors(&core);
    mem_read(0x0020, buf, 2);
    CHECK(buf[0] == 0xee && buf[1] == 0xee);
    CHECK(slave_errors(&core) > e);

    /* failing read function gives fill */
    e = slave_errors(&core);
    mem_read(0x0030, buf, 2);
    CHECK(buf[0] == 0xee && buf[1] == 0xee && fail_reads == 1);
    CHECK(slave_errors(&core) == e + 1);

    /* region at the very top of the address space, pointer wraps to 0 */
    memset(top_mem, 0, sizeof(top_mem));
    mem_notified = 0;
    uint8_t top[4] = { 0xd0, 0xd1, 0xd2, 0xd3 };
    mem_write(0xfffe, top, 2);
    CHECK(top_mem[2] == 0xd0 && top_mem[3] == 0xd1);
    CHECK(mem_notified == 1 && mem_notify_off == 2 && mem_notify_len == 2);
    be32 = 0x01020304;
    mem_read(0xffff, buf, 3);
    CHECK(buf[0] == 0xd1 && buf[1] == 0x01 && buf[2] == 0x02);

    /* write then read in one transaction without new address (Sr + R) */
    send_reg(0x0000);
    slave_i2c_on_rx(&i2c, 0x55);
    slave_i2c_on_start(&i2c, true);
    buf[0] = slave_i2c_on_tx(&i2c);
    (void)slave_i2c_on_tx(&i2c);
    slave_i2c_on_stop(&i2c, 1);
    CHECK(be32 == 0x55020304 && buf[0] == 0x02);

    /* incomplete register address (1 of 2 bytes) is ignored */
    slave_set_addr(&core, 0x0000);
    slave_i2c_on_start(&i2c, false);
    slave_i2c_on_rx(&i2c, 0x00);
    slave_i2c_on_stop(&i2c, 0);
    CHECK(slave_get_addr(&core) == 0x0000);

    /* bus error during a memory write still reports what changed */
    mem_notified = 0;
    send_reg(0xfffc);
    slave_i2c_on_rx(&i2c, 0x99);
    slave_i2c_on_error(&i2c);
    CHECK(top_mem[0] == 0x99 && mem_notified == 1 && mem_notify_off == 0 && mem_notify_len == 1);
}

/* application side value changes are seen by the next read, not mid read */
static void test_snapshot(void)
{
    static uint32_t value;
    static const slave_reg_t map[] = {
        SLAVE_REG_VAR(0x00, value, SLAVE_RW),
    };
    static const slave_config_t cfg = {
        .regs = map, .reg_count = 1, .addr_width = 1,
        .shadow = shadow, .shadow_size = sizeof(shadow),
    };
    uint8_t buf[4];

    CHECK(slave_init(&core, &cfg) == SLAVE_OK);
    slave_i2c_init(&i2c, &core);

    value = 0x000000ff;
    send_reg(0x00);
    slave_i2c_on_start(&i2c, true);
    buf[0] = slave_i2c_on_tx(&i2c);
    value = 0x01020300;            /* changes while the master reads */
    buf[1] = slave_i2c_on_tx(&i2c);
    buf[2] = slave_i2c_on_tx(&i2c);
    buf[3] = slave_i2c_on_tx(&i2c);
    slave_i2c_on_stop(&i2c, 0);
    CHECK(buf[0] == 0xff && buf[1] == 0 && buf[2] == 0 && buf[3] == 0);

    mem_read(0x00, buf, 4);
    CHECK(buf[0] == 0x00 && buf[1] == 0x03 && buf[2] == 0x02 && buf[3] == 0x01);

    /* a write is only visible to the application once complete */
    value = 0;
    send_reg(0x00);
    slave_i2c_on_rx(&i2c, 0x11);
    slave_i2c_on_rx(&i2c, 0x22);
    CHECK(value == 0);
    slave_i2c_on_rx(&i2c, 0x33);
    slave_i2c_on_rx(&i2c, 0x44);
    CHECK(value == 0x44332211);
    slave_i2c_on_stop(&i2c, 0);
}

int main(void)
{
    test_init_checks();
    test_init_params();
    test_map16();
    test_map8();
    test_edge_cases();
    test_snapshot();
    printf("%s (%d failures)\n", failures ? "FAILED" : "OK", failures);
    return failures ? 1 : 0;
}
