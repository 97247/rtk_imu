#include "uart_frame.h"
#include <stdio.h>
#include <string.h>
#include <errno.h>
#include <unistd.h>
#include <fcntl.h>
#include <termios.h>

void fp_init(FrameParser *p) {
    p->st = ST_SYNC1;
    p->idx = 0;
    p->t1 = 0;
    memset(&p->stats, 0, sizeof(p->stats));
}

/* 单字节状态机：失步自动回退，重叠 FF 也能自愈 */
static void feed_byte(FrameParser *p, uint8_t c,
                      void (*cb)(const uint8_t*, size_t))
{
    switch (p->st) {
    case ST_SYNC1:
        p->st = (c == SYNC1) ? ST_SYNC2 : ST_SYNC1;
        break;
    case ST_SYNC2:
        if (c == SYNC2) p->st = ST_TYPE1;
        else { p->st = (c == SYNC1) ? ST_SYNC2 : ST_SYNC1; p->stats.resync++; }
        break;
    case ST_TYPE1:
        p->t1 = c; p->st = ST_TYPE2;
        break;
    case ST_TYPE2:
        if (p->t1 == TYPE1 && c == TYPE2) { p->st = ST_PAYLOAD; p->idx = 0; }
        else { p->stats.bad_type++; p->st = ST_SYNC1; }
        break;
    case ST_PAYLOAD:
        p->payload[p->idx++] = c;
        if (p->idx == PAYLOAD_LEN) {
            p->stats.frames_ok++;
            if (cb) cb(p->payload, PAYLOAD_LEN);
            p->st = ST_SYNC1; p->idx = 0;
        }
        break;
    }
}

void fp_feed_from_ring(FrameParser *p, RingBuf *rb,
                       void (*cb)(const uint8_t*, size_t))
{
    uint8_t c;
    while (rb_read_byte(rb, &c) == 0) {
        p->stats.bytes_in++;
        feed_byte(p, c, cb);
    }
}

static speed_t baud_to_speed(int baud)
{
    switch (baud) {
    case 9600:    return B9600;
    case 19200:   return B19200;
    case 38400:   return B38400;
    case 57600:   return B57600;
    case 115200:  return B115200;
    case 230400:  return B230400;
    case 460800:  return B460800;
    case 921600:  return B921600;
    default:      return 0;
    }
}

int uart_open(const char *path, int *fd) {
    return uart_open_ex(path, 921600, fd);
}

int uart_open_ex(const char *path, int baud, int *fd) {
    speed_t sp = baud_to_speed(baud);
    if (!sp) {
        errno = EINVAL;
        return -1;
    }

    int f = open(path, O_RDONLY | O_NOCTTY | O_NONBLOCK);
    if (f < 0) return -1;

    struct termios opt;
    if (tcgetattr(f, &opt) != 0) { close(f); return -1; }

    cfsetspeed(&opt, sp);
    opt.c_cflag &= ~(PARENB | CSTOPB | CSIZE | CRTSCTS);
    opt.c_cflag |=  CS8 | CLOCAL | CREAD;
    opt.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL | IXON);
    opt.c_iflag |=  IGNPAR;
    opt.c_oflag = 0;
    opt.c_lflag = 0;
    opt.c_cc[VMIN] = 0;
    opt.c_cc[VTIME] = 0;

    tcflush(f, TCIFLUSH);
    if (tcsetattr(f, TCSANOW, &opt) != 0) { close(f); return -1; }
    *fd = f;
    return 0;
}

void uart_print_stats(const FrameParser *p, const RingBuf *rb) {
    printf("\n---- frame stats ----\n");
    printf("bytes_in   : %llu\n", (unsigned long long)p->stats.bytes_in);
    printf("frames_ok  : %llu\n", (unsigned long long)p->stats.frames_ok);
    printf("resync     : %llu\n", (unsigned long long)p->stats.resync);
    printf("bad_type   : %llu\n", (unsigned long long)p->stats.bad_type);
    printf("rb_pending : %zu\n", rb_used(rb));
    printf("rb_dropped : %llu\n", (unsigned long long)rb->overflow_bytes);
}

void nmea_print_stats(const NmeaLineParser *np, const RingBuf *rb) {
    printf("\n---- nmea stats ----\n");
    printf("lines_ok       : %llu\n", (unsigned long long)np->lines_ok);
    printf("checksum_fail  : %llu\n", (unsigned long long)np->checksum_fail);
    printf("line_overflow  : %llu\n", (unsigned long long)np->overflow);
    printf("rb_pending     : %zu\n", rb_used(rb));
    printf("rb_dropped     : %llu\n", (unsigned long long)rb->overflow_bytes);
}