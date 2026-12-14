#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <unistd.h>
#include <poll.h>
#include <signal.h>
#include "ringbuf.h"
#include "uart_frame.h"
#include "nmea.h"

static volatile sig_atomic_t g_running = 1;
static void on_sig(int s) { (void)s; g_running = 0; }

typedef struct {
    GnssSolution sol;
    int verbose;
    uint32_t last_print_seq;
} App;

static void on_nmea_line(const char *line, void *user)
{
    App *app = (App *)user;
    if (app->verbose)
        printf("%s\n", line);
    nmea_apply_sentence(line, &app->sol);
    if (app->sol.seq == app->last_print_seq)
        return;
    app->last_print_seq = app->sol.seq;
    if (!app->sol.valid_pos)
        return;

    printf("GNSS lat=%.8f lon=%.8f alt=%.3f q=%s nsat=%d",
           app->sol.lat_deg, app->sol.lon_deg, app->sol.alt_ellipsoidal,
           gnss_quality_str(app->sol.quality), app->sol.num_sv);
    if (app->sol.valid_vel)
        printf(" ve=%.3f vn=%.3f", app->sol.ve, app->sol.vn);
    if (app->sol.valid_hdg)
        printf(" hdg=%.2f", app->sol.heading_deg);
    if (app->sol.valid_std)
        printf(" stdENU=%.3f/%.3f/%.3f", app->sol.std_e, app->sol.std_n, app->sol.std_u);
    printf("\n");
}

static App *g_app;
static NmeaLineParser *g_np;

static void handle_frame(const uint8_t *payload, size_t len)
{
    nmea_line_feed_buf(g_np, payload, len, on_nmea_line, g_app);
}

static void usage(const char *argv0)
{
    fprintf(stderr,
            "usage: %s [port] [--frame] [--baud N] [--raw]\n"
            "  port     default /dev/ttyUSB3\n"
            "  --frame  parse FF FF 40 01 + 640B then NMEA inside\n"
            "  --baud   115200/460800/921600, default 921600\n"
            "  --raw    print every valid NMEA sentence\n",
            argv0);
}

int main(int argc, char **argv)
{
    const char *port = "/dev/ttyUSB3";
    int baud = 115200;
    int use_frame = 0;
    int verbose = 0;

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "-h") == 0 || strcmp(argv[i], "--help") == 0) {
            usage(argv[0]);
            return 0;
        }
        if (strcmp(argv[i], "--frame") == 0) {
            use_frame = 1;
            continue;
        }
        if (strcmp(argv[i], "--raw") == 0) {
            verbose = 1;
            continue;
        }
        if (strcmp(argv[i], "--baud") == 0 && i + 1 < argc) {
            baud = atoi(argv[++i]);
            continue;
        }
        if (argv[i][0] != '-') {
            port = argv[i];
            continue;
        }
        fprintf(stderr, "unknown arg: %s\n", argv[i]);
        usage(argv[0]);
        return 1;
    }

    signal(SIGINT, on_sig);
    signal(SIGTERM, on_sig);

    int fd = -1;
    if (uart_open_ex(port, baud, &fd) != 0) {
        fprintf(stderr, "open %s baud %d failed: %s\n", port, baud, strerror(errno));
        return 1;
    }

    RingBuf rb;
    rb_init(&rb);
    FrameParser fp;
    fp_init(&fp);
    NmeaLineParser np;
    nmea_line_init(&np);

    App app;
    memset(&app, 0, sizeof(app));
    gnss_sol_init(&app.sol);
    app.verbose = verbose;
    g_app = &app;
    g_np = &np;

    struct pollfd pfd = { .fd = fd, .events = POLLIN };
    uint8_t chunk[2048];

    printf("listening on %s baud=%d mode=%s (Ctrl-C to quit)\n",
           port, baud, use_frame ? "binary-frame+nmea" : "nmea");

    while (g_running) {
        int pr = poll(&pfd, 1, 200);
        if (pr < 0) {
            if (errno == EINTR) continue;
            perror("poll");
            break;
        }
        if (pr == 0) continue;
        if (!(pfd.revents & POLLIN)) {
            if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) break;
            continue;
        }

        for (;;) {
            ssize_t n = read(fd, chunk, sizeof(chunk));
            if (n > 0) {
                rb_write(&rb, chunk, (size_t)n);
                if (rb_free(&rb) == 0) break;
                continue;
            }
            if (n == 0) { g_running = 0; break; }
            if (errno == EINTR) continue;
            if (errno == EAGAIN || errno == EWOULDBLOCK) break;
            perror("read");
            g_running = 0;
            break;
        }

        if (use_frame) {
            fp_feed_from_ring(&fp, &rb, handle_frame);
        } else {
            uint8_t c;
            while (rb_read_byte(&rb, &c) == 0)
                nmea_line_feed(&np, c, on_nmea_line, &app);
        }
    }

    if (use_frame)
        uart_print_stats(&fp, &rb);
    nmea_print_stats(&np, &rb);
    close(fd);
    return 0;
}
