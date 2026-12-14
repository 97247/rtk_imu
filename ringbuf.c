#include "ringbuf.h"
#include <string.h>

#define RB_MASK (RB_SIZE - 1u)

void rb_init(RingBuf *r) {
    r->head = r->tail = 0;
    r->overflow_bytes = 0;
}

size_t rb_used(const RingBuf *r) {
    return (r->head - r->tail) & RB_MASK;
}

size_t rb_free(const RingBuf *r) {
    /* 留一格：满 = (head+1)&MASK == tail */
    return RB_SIZE - 1u - rb_used(r);
}

size_t rb_write(RingBuf *r, const uint8_t *src, size_t n) {
    size_t space = rb_free(r);
    if (n > space) {
        r->overflow_bytes += (n - space);
        n = space;                 /* 满则截断，记统计不崩 */
    }
    /* 分两段拷，处理绕回 */
    size_t to_end = RB_SIZE - r->head;
    size_t first  = (n < to_end) ? n : to_end;
    memcpy(r->buf + r->head, src, first);
    if (n > first)
        memcpy(r->buf, src + first, n - first);
    r->head = (r->head + n) & RB_MASK;
    return n;
}

int rb_read_byte(RingBuf *r, uint8_t *out) {
    if (rb_used(r) == 0) return -1;
    *out = r->buf[r->tail];
    r->tail = (r->tail + 1) & RB_MASK;
    return 0;
}

const uint8_t *rb_peak_contig(const RingBuf *r, size_t *len) {
    size_t used = rb_used(r);
    size_t to_end = RB_SIZE - r->tail;
    *len = (used < to_end) ? used : to_end;
    return r->buf + r->tail;
}

void rb_consume(RingBuf *r, size_t n) {
    r->tail = (r->tail + n) & RB_MASK;
}