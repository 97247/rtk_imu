#ifndef UART_FRAME_H
#define UART_FRAME_H

#include <stdint.h>
#include <stddef.h>
#include "ringbuf.h"
#include "nmea.h"

#define SYNC1 0xFFu
#define SYNC2 0xFFu
#define TYPE1 0x40u
#define TYPE2 0x01u
#define PAYLOAD_LEN 640u

/* 解析统计 */
typedef struct {
    uint64_t frames_ok;
    uint64_t resync;
    uint64_t bytes_in;
    uint64_t bad_type;
} ParserStats;

typedef enum {
    ST_SYNC1 = 0, ST_SYNC2, ST_TYPE1, ST_TYPE2, ST_PAYLOAD
} ParseState;

typedef struct {
    ParseState st;
    uint8_t    payload[PAYLOAD_LEN];
    size_t     idx;
    uint8_t    t1;
    ParserStats stats;
} FrameParser;

void fp_init(FrameParser *p);
/* 从环形缓冲消费所有可读字节；每解析出一帧回调 cb */
void fp_feed_from_ring(FrameParser *p, RingBuf *rb,
                       void (*cb)(const uint8_t *payload, size_t len));

/* 串口初始化（O_NONBLOCK + raw）；uart_open 默认 921600 */
int uart_open(const char *path, int *fd);
int uart_open_ex(const char *path, int baud, int *fd);
void uart_print_stats(const FrameParser *p, const RingBuf *rb);
void nmea_print_stats(const NmeaLineParser *np, const RingBuf *rb);

#endif