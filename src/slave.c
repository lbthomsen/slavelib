/*
 * slave - generic register map slave core
 */
#include <string.h>

#include "slave.h"

#define MODE_IDLE   0
#define MODE_READ   1
#define MODE_WRITE  2

#define CUR_LOOKUP  (-2)    /* register pointer moved, look it up */

static void swap_copy(uint8_t *dst, const uint8_t *src, uint16_t n)
{
    for (uint16_t i = 0; i < n; ++i) {
        dst[i] = src[n - 1 - i];
    }
}

/* Index of the register containing addr, or -1. Map is sorted. */
static int16_t find_reg(const slave_t *s, uint16_t addr)
{
    const slave_reg_t *regs = s->cfg->regs;
    int32_t lo = 0, hi = (int32_t)s->cfg->reg_count - 1, res = -1;

    while (lo <= hi) {
        int32_t mid = (lo + hi) / 2;
        if (regs[mid].addr <= addr) {
            res = mid;
            lo = mid + 1;
        } else {
            hi = mid - 1;
        }
    }
    if (res >= 0 && (uint32_t)addr < (uint32_t)regs[res].addr + regs[res].size) {
        return (int16_t)res;
    }
    return -1;
}

static const slave_reg_t *current_reg(slave_t *s)
{
    if (s->cur == CUR_LOOKUP) {
        s->cur = find_reg(s, s->addr);
        s->off = s->cur >= 0 ? (uint16_t)(s->addr - s->cfg->regs[s->cur].addr) : 0;
        s->win_valid = false;
    }
    return s->cur >= 0 ? &s->cfg->regs[s->cur] : NULL;
}

static void commit(slave_t *s, const slave_reg_t *r)
{
    uint16_t lo = s->dirty_lo;
    uint16_t n = (uint16_t)(s->dirty_hi - s->dirty_lo);

    if (r->flags & SLAVE_MEM) {
        /* bytes already in the buffer */
    } else if (r->write) {
        if (r->write(s, r, lo, &s->cfg->shadow[lo - s->win_base], n) < 0) {
            ++s->errors;
            return;
        }
    } else if (r->flags & SLAVE_BE) {
        swap_copy((uint8_t *)r->var, s->cfg->shadow, r->size);
    } else {
        memcpy((uint8_t *)r->var + lo, &s->cfg->shadow[lo - s->win_base], n);
    }
    if (r->on_write) {
        r->on_write(s, r, lo, n);
    }
}

/* Leave the current window: commit pending write, drop snapshot. */
static void flush(slave_t *s)
{
    if (s->mode == MODE_WRITE && s->cur >= 0 && s->dirty_hi > s->dirty_lo) {
        commit(s, &s->cfg->regs[s->cur]);
    }
    s->win_valid = false;
    s->dirty_lo = s->dirty_hi = 0;
}

static void open_window(slave_t *s, const slave_reg_t *r, bool write)
{
    const slave_config_t *cfg = s->cfg;

    if (r->size <= cfg->shadow_size) {
        s->win_base = 0;
        s->win_len = r->size;
    } else {
        /* only function registers get here, see slave_init() */
        uint16_t left = (uint16_t)(r->size - s->off);
        s->win_base = s->off;
        s->win_len = left < cfg->shadow_size ? left : cfg->shadow_size;
    }

    if (!write) {
        if (r->read) {
            if (r->read(s, r, s->win_base, cfg->shadow, s->win_len) < 0) {
                memset(cfg->shadow, cfg->fill, s->win_len);
                ++s->errors;
            }
        } else if (r->flags & SLAVE_BE) {
            swap_copy(cfg->shadow, (const uint8_t *)r->var, r->size);
        } else {
            memcpy(cfg->shadow, (const uint8_t *)r->var + s->win_base, s->win_len);
        }
    } else {
        /* big endian is committed as a whole, so start from current value */
        if (!r->write && (r->flags & SLAVE_BE)) {
            swap_copy(cfg->shadow, (const uint8_t *)r->var, r->size);
        }
        s->dirty_lo = s->dirty_hi = s->off;
    }
    s->win_valid = true;
}

static void advance(slave_t *s)
{
    const slave_reg_t *r = s->cur >= 0 ? &s->cfg->regs[s->cur] : NULL;

    if (!r) {
        s->addr = (uint16_t)((s->addr + 1u) & s->addr_mask);
        s->cur = CUR_LOOKUP;
        return;
    }

    ++s->off;
    if (s->win_valid && s->off >= s->win_base + s->win_len) {
        flush(s);
    }

    if (r->flags & SLAVE_NOINC) {
        if (s->off >= r->size) {
            flush(s);
            s->off = 0;
        }
        return;
    }

    s->addr = (uint16_t)((s->addr + 1u) & s->addr_mask);
    if (s->off >= r->size) {
        flush(s);
        int16_t next = (int16_t)(s->cur + 1);
        if (next < (int16_t)s->cfg->reg_count && s->cfg->regs[next].addr == s->addr) {
            s->cur = next;
            s->off = 0;
        } else {
            s->cur = CUR_LOOKUP;
        }
    }
}

static void set_mode(slave_t *s, uint8_t mode)
{
    if (s->mode != mode) {
        flush(s);
        s->mode = mode;
    }
}

slave_status_t slave_init(slave_t *s, const slave_config_t *cfg)
{
    if (!s || !cfg || (cfg->reg_count && !cfg->regs) || cfg->reg_count > INT16_MAX) {
        return SLAVE_ERR_PARAM;
    }
    if (cfg->addr_width != 1 && cfg->addr_width != 2) {
        return SLAVE_ERR_PARAM;
    }

    uint32_t space = cfg->addr_width == 1 ? 0x100u : 0x10000u;

    for (uint16_t i = 0; i < cfg->reg_count; ++i) {
        const slave_reg_t *r = &cfg->regs[i];

        if (r->size == 0) {
            return SLAVE_ERR_PARAM;
        }
        if ((uint32_t)r->addr + r->size > space) {
            return SLAVE_ERR_SIZE;
        }
        if (i > 0 && (uint32_t)cfg->regs[i - 1].addr + cfg->regs[i - 1].size > r->addr) {
            return SLAVE_ERR_ORDER;
        }

        if (r->flags & SLAVE_MEM) {
            if (!r->var || r->read || r->write || (r->flags & (SLAVE_BE | SLAVE_NOINC))) {
                return SLAVE_ERR_PARAM;
            }
            continue;
        }

        /* everything else goes through the shadow buffer */
        if (!cfg->shadow || cfg->shadow_size == 0) {
            return SLAVE_ERR_PARAM;
        }
        if ((r->flags & SLAVE_R) && !r->read && !r->var) {
            return SLAVE_ERR_PARAM;
        }
        if ((r->flags & SLAVE_W) && !r->write && !r->var) {
            return SLAVE_ERR_PARAM;
        }
        /* variables are always snapshotted as a whole */
        bool var_read = (r->flags & SLAVE_R) && !r->read;
        bool var_write = (r->flags & SLAVE_W) && !r->write;
        if ((var_read || var_write) && r->size > cfg->shadow_size) {
            return SLAVE_ERR_SIZE;
        }
        if (r->flags & SLAVE_BE) {
            if (!r->var || (r->size != 2 && r->size != 4 && r->size != 8)) {
                return SLAVE_ERR_PARAM;
            }
        }
    }

    memset(s, 0, sizeof(*s));
    s->cfg = cfg;
    s->addr_mask = (uint16_t)(space - 1u);
    s->cur = CUR_LOOKUP;
    s->mode = MODE_IDLE;
    return SLAVE_OK;
}

void slave_set_addr(slave_t *s, uint16_t addr)
{
    flush(s);
    s->mode = MODE_IDLE;
    addr = (uint16_t)(addr & s->addr_mask);
    if (addr != s->addr) {
        s->pushback_valid = false;  /* only valid for the same fifo */
    }
    s->addr = addr;
    s->cur = CUR_LOOKUP;
}

uint16_t slave_get_addr(const slave_t *s)
{
    return s->addr;
}

uint8_t slave_read_byte(slave_t *s)
{
    set_mode(s, MODE_READ);

    if (s->pushback_valid) {
        s->pushback_valid = false;
        s->last_byte = s->pushback;
        return s->pushback;
    }

    const slave_reg_t *r = current_reg(s);
    uint8_t b;

    if (!r) {
        b = s->cfg->fill;
    } else if (!(r->flags & SLAVE_R)) {
        b = s->cfg->fill;
        ++s->errors;
    } else if (r->flags & SLAVE_MEM) {
        b = ((const uint8_t *)r->var)[s->off];
    } else {
        if (!s->win_valid) {
            open_window(s, r, false);
        }
        b = s->cfg->shadow[s->off - s->win_base];
    }

    s->last_noinc = r && (r->flags & SLAVE_NOINC);
    s->last_byte = b;
    advance(s);
    return b;
}

void slave_write_byte(slave_t *s, uint8_t byte)
{
    set_mode(s, MODE_WRITE);
    s->pushback_valid = false;

    const slave_reg_t *r = current_reg(s);

    if (!r || !(r->flags & SLAVE_W)) {
        ++s->errors;
    } else if (r->flags & SLAVE_MEM) {
        ((uint8_t *)r->var)[s->off] = byte;
        if (s->dirty_hi == s->dirty_lo) {
            s->dirty_lo = s->off;
        }
        s->dirty_hi = (uint16_t)(s->off + 1u);
    } else {
        if (!s->win_valid) {
            open_window(s, r, true);
        }
        s->cfg->shadow[s->off - s->win_base] = byte;
        s->dirty_hi = (uint16_t)(s->off + 1u);
    }
    advance(s);
}

void slave_end(slave_t *s, uint16_t unsent)
{
    bool was_read = s->mode == MODE_READ;

    flush(s);
    if (was_read && unsent) {
        if (s->last_noinc) {
            /* fifo style: the byte is gone from the source, keep one */
            if (unsent == 1) {
                s->pushback = s->last_byte;
                s->pushback_valid = true;
            } else {
                ++s->errors;
            }
        } else {
            s->addr = (uint16_t)((s->addr - unsent) & s->addr_mask);
        }
    }
    s->mode = MODE_IDLE;
    s->cur = CUR_LOOKUP;
}

void slave_abort(slave_t *s)
{
    /* memory regions are written in place, report what changed */
    if (s->mode == MODE_WRITE && s->cur >= 0 && (s->cfg->regs[s->cur].flags & SLAVE_MEM)) {
        flush(s);
    }
    s->win_valid = false;
    s->dirty_lo = s->dirty_hi = 0;
    s->mode = MODE_IDLE;
    s->cur = CUR_LOOKUP;
    s->pushback_valid = false;
}

void slave_lock(slave_t *s)
{
    if (s->cfg->lock) {
        s->cfg->lock(s->cfg->ctx);
    }
}

void slave_unlock(slave_t *s)
{
    if (s->cfg->unlock) {
        s->cfg->unlock(s->cfg->ctx);
    }
}

void *slave_ctx(const slave_t *s)
{
    return s->cfg->ctx;
}

uint32_t slave_errors(const slave_t *s)
{
    return s->errors;
}
