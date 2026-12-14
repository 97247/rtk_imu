#ifndef RINGBUF_H
#define RINGBUF_H

#include <stddef.h>
#include <stdint.h>

/* 容量必须是 2 的幂，便于用 & (SIZE-1) 代替 % */
#define RB_SIZE 8192u

typedef struct {
    uint8_t  buf[RB_SIZE];
    size_t   head;   /* 写位置 */
    size_t   tail;   /* 读位置 */
    uint64_t overflow_bytes; /* 因满被丢弃的字节数统计 */
} RingBuf;

void    rb_init(RingBuf *r);
size_t  rb_used(const RingBuf *r);
size_t  rb_free(const RingBuf *r);
size_t  rb_write(RingBuf *r, const uint8_t *src, size_t n); /* 返回实际写入 */
int     rb_read_byte(RingBuf *r, uint8_t *out);             /* 0=ok, -1=空 */
const uint8_t *rb_peak_contig(const RingBuf *r, size_t *len); /* 连续读段，供 memchr 快扫 */
void    rb_consume(RingBuf *r, size_t n);

#endif