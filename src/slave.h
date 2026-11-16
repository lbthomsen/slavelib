/*
 * slave - generic register map slave core
 *
 * Transport independent. A transport layer (slave_i2c, slave_spi, ...)
 * sets the register pointer and moves bytes in and out with
 * slave_read_byte()/slave_write_byte(). The core takes care of the
 * register map: lookup, access rights, auto increment, snapshots of
 * multi byte registers and calling user functions.
 *
 * Nothing in here touches hardware.
 */
#ifndef SLAVE_H
#define SLAVE_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Register flags */
#define SLAVE_R         0x01u   /* master may read                         */
#define SLAVE_W         0x02u   /* master may write                        */
#define SLAVE_RO        SLAVE_R
#define SLAVE_WO        SLAVE_W
#define SLAVE_RW        (SLAVE_R | SLAVE_W)
#define SLAVE_BE        0x04u   /* big endian on the wire (var, size 2/4/8) */
#define SLAVE_NOINC     0x08u   /* address does not advance (fifo style)   */
#define SLAVE_MEM       0x10u   /* memory region: direct buffer access     */

typedef enum {
    SLAVE_OK = 0,
    SLAVE_ERR_PARAM = -1,       /* bad config or register entry            */
    SLAVE_ERR_ORDER = -2,       /* map not sorted or registers overlap     */
    SLAVE_ERR_SIZE = -3,        /* register does not fit address space     */
} slave_status_t;

typedef struct slave slave_t;
typedef struct slave_reg slave_reg_t;

/*
 * Register functions. offset is the byte offset inside the register,
 * len the number of bytes. Return 0 on success, < 0 on error (a failed
 * read is sent as fill bytes, a failed write is dropped, both counted).
 * Called from the transport context - usually an interrupt.
 */
typedef int (*slave_read_fn_t)(slave_t *s, const slave_reg_t *reg,
                               uint16_t offset, uint8_t *buf, uint16_t len);
typedef int (*slave_write_fn_t)(slave_t *s, const slave_reg_t *reg,
                                uint16_t offset, const uint8_t *buf, uint16_t len);
/*
 * Called after a write has been committed. offset/len is the range that
 * was written (for plain registers normally the whole register).
 */
typedef void (*slave_notify_fn_t)(slave_t *s, const slave_reg_t *reg,
                                  uint16_t offset, uint16_t len);

struct slave_reg {
    uint16_t addr;              /* first address                           */
    uint16_t size;              /* size in bytes                           */
    uint8_t flags;              /* SLAVE_xx flags                          */
    void *var;                  /* backing variable, or NULL               */
    slave_read_fn_t read;       /* if set, used instead of var on read     */
    slave_write_fn_t write;     /* if set, used instead of var on write    */
    slave_notify_fn_t on_write; /* optional, after a committed write       */
};

/* Register pointing to a variable. Size is taken from the variable. */
#define SLAVE_REG_VAR(a, v, f) \
    { .addr = (a), .size = sizeof(v), .flags = (f), .var = (void *)&(v) }

/* Register pointing to a variable, with a notify function on write. */
#define SLAVE_REG_VAR_NOTIFY(a, v, f, n) \
    { .addr = (a), .size = sizeof(v), .flags = (f), .var = (void *)&(v), .on_write = (n) }

/*
 * Memory region: a buffer mapped at an address range. Bytes are read and
 * written directly in the buffer (no snapshot), so any size is fine.
 * n is an optional notify function, called with the written range when
 * the master leaves the region or ends the transaction.
 */
#define SLAVE_REG_MEM(a, buf, f, n) \
    { .addr = (a), .size = sizeof(buf), .flags = (f) | SLAVE_MEM, .var = (void *)(buf), .on_write = (n) }

/*
 * Register handled by functions. rd or wr may be NULL. Registers larger
 * than the shadow buffer are passed to the functions in chunks.
 */
#define SLAVE_REG_FN(a, sz, rd, wr, f) \
    { .addr = (a), .size = (sz), .flags = (f), .read = (rd), .write = (wr) }

typedef struct {
    const slave_reg_t *regs;    /* map, sorted by address                  */
    uint16_t reg_count;
    uint8_t addr_width;         /* register address width: 1 or 2 bytes   */
    uint8_t fill;               /* sent for unmapped / unreadable bytes    */
    uint8_t *shadow;            /* scratch buffer for snapshots            */
    uint16_t shadow_size;       /* >= largest variable register            */
    void (*lock)(void *ctx);    /* optional, see slave_lock()              */
    void (*unlock)(void *ctx);
    void *ctx;                  /* user context, see slave_ctx()           */
} slave_config_t;

/* Internal state. Treat as opaque. */
struct slave {
    const slave_config_t *cfg;
    uint16_t addr;              /* register pointer                        */
    uint16_t addr_mask;
    int16_t cur;                /* current register index, < 0 = none      */
    uint16_t off;               /* offset inside current register          */
    uint16_t win_base;          /* window: register offset of shadow[0]    */
    uint16_t win_len;
    uint16_t dirty_lo;          /* pending write range (register offsets)  */
    uint16_t dirty_hi;
    uint8_t mode;
    bool win_valid;
    bool pushback_valid;
    bool last_noinc;
    uint8_t last_byte;
    uint8_t pushback;
    uint32_t errors;
};

/* Validates the map and resets state. */
slave_status_t slave_init(slave_t *s, const slave_config_t *cfg);

/* --- used by transport layers ------------------------------------------ */

/* Set the register pointer. Commits any pending write. */
void slave_set_addr(slave_t *s, uint16_t addr);
uint16_t slave_get_addr(const slave_t *s);

/* Next byte for the master. Advances the register pointer. */
uint8_t slave_read_byte(slave_t *s);

/* Byte from the master. Advances the register pointer. */
void slave_write_byte(slave_t *s, uint8_t byte);

/*
 * End of transaction. Commits pending writes. unsent is the number of
 * bytes fetched with slave_read_byte() that never left the device
 * (transmit prefetch); the register pointer is moved back accordingly.
 * A fifo (SLAVE_NOINC) register can keep one unsent byte; if more than
 * one fifo byte was fetched and not sent, they are lost (counted as error).
 */
void slave_end(slave_t *s, uint16_t unsent);

/* Bus error: drop pending writes. */
void slave_abort(slave_t *s);

/* --- used by the application ------------------------------------------- */

/* Wrap application access to multi byte variables that are in the map. */
void slave_lock(slave_t *s);
void slave_unlock(slave_t *s);

void *slave_ctx(const slave_t *s);
uint32_t slave_errors(const slave_t *s);

#ifdef __cplusplus
}
#endif

#endif /* SLAVE_H */
