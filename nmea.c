#include "nmea.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

void nmea_line_init(NmeaLineParser *p)
{
    memset(p, 0, sizeof(*p));
}

void gnss_sol_init(GnssSolution *s)
{
    memset(s, 0, sizeof(*s));
}

int nmea_checksum_ok(const char *s)
{
    if (!s || s[0] != '$') return 0;
    const char *star = strrchr(s, '*');
    if (!star || star - s < 2) return 0;
    if (!isxdigit((unsigned char)star[1]) || !isxdigit((unsigned char)star[2]))
        return 0;

    unsigned expect = (unsigned)strtoul(star + 1, NULL, 16);
    unsigned xor = 0;
    for (const char *p = s + 1; p < star; p++)
        xor ^= (unsigned char)*p;
    return xor == expect;
}

void nmea_line_feed(NmeaLineParser *p, uint8_t c,
                    void (*cb)(const char *line, void *user), void *user)
{
    if (c == '$') {
        p->len = 0;
        p->buf[p->len++] = '$';
        return;
    }
    if (p->len == 0)
        return;

    if (c == '\n' || c == '\r') {
        if (c == '\r') return;
        p->buf[p->len] = '\0';
        if (nmea_checksum_ok(p->buf)) {
            p->lines_ok++;
            if (cb) cb(p->buf, user);
        } else if (p->len > 6) {
            p->checksum_fail++;
        }
        p->len = 0;
        return;
    }

    if (p->len + 1 >= NMEA_LINE_MAX) {
        p->overflow++;
        p->len = 0;
        return;
    }
    if (c < 0x20 || c > 0x7E) {
        p->len = 0;
        return;
    }
    p->buf[p->len++] = (char)c;
}

void nmea_line_feed_buf(NmeaLineParser *p, const uint8_t *buf, size_t n,
                        void (*cb)(const char *line, void *user), void *user)
{
    for (size_t i = 0; i < n; i++)
        nmea_line_feed(p, buf[i], cb, user);
}

static int empty(const char *s)
{
    return !s || !s[0];
}

static int parse_d(const char *s, double *v)
{
    if (empty(s)) return -1;
    char *e = NULL;
    *v = strtod(s, &e);
    return (e != s) ? 0 : -1;
}

static int parse_i(const char *s, int *v)
{
    if (empty(s)) return -1;
    char *e = NULL;
    long x = strtol(s, &e, 10);
    if (e == s) return -1;
    *v = (int)x;
    return 0;
}

/* ddmm.mmmm / dddmm.mmmm → 度 */
static int parse_latlon(const char *ddmm, const char *hemi, double *deg)
{
    double raw;
    if (parse_d(ddmm, &raw) != 0 || empty(hemi)) return -1;
    int id = (int)(raw / 100.0);
    double minutes = raw - (double)id * 100.0;
    *deg = (double)id + minutes / 60.0;
    if (hemi[0] == 'S' || hemi[0] == 'W' || hemi[0] == 's' || hemi[0] == 'w')
        *deg = -*deg;
    return 0;
}

static const char *body(const char *f0)
{
    if (!f0 || f0[0] != '$') return "";
    const char *p = f0 + 1;
    size_t n = strlen(p);
    if (n >= 3) return p + n - 3;
    return p;
}

#define MAX_F 32

static int split_fields(char *line, char **f, int maxf)
{
    int n = 0;
    char *star = strrchr(line, '*');
    if (star) *star = '\0';
    char *p = line;
    while (n < maxf) {
        f[n++] = p;
        char *comma = strchr(p, ',');
        if (!comma) break;
        *comma = '\0';
        p = comma + 1;
    }
    return n;
}

static void cov_from_quality(GnssSolution *s)
{
    double h, v;
    switch (s->quality) {
    case GNSS_Q_RTK_FIX: h = 0.02; v = 0.04; break;
    case GNSS_Q_RTK_FLT: h = 0.25; v = 0.40; break;
    case GNSS_Q_DGPS:
    case GNSS_Q_PPS:     h = 0.8;  v = 1.2;  break;
    case GNSS_Q_SINGLE:  h = 3.0;  v = 5.0;  break;
    default:             h = 50.0; v = 50.0; break;
    }
    if (!s->valid_std) {
        s->std_n = s->std_e = h;
        s->std_u = v;
    }
}

static int apply_gga(char **f, int n, GnssSolution *s)
{
    if (n < 10) return -1;
    parse_d(f[1], &s->utc_hms);
    if (parse_latlon(f[2], f[3], &s->lat_deg) == 0 &&
        parse_latlon(f[4], f[5], &s->lon_deg) == 0)
        s->valid_pos = 1;
    int q = 0;
    parse_i(f[6], &q);
    s->quality = (GnssQuality)q;
    parse_i(f[7], &s->num_sv);
    parse_d(f[8], &s->hdop);
    if (parse_d(f[9], &s->alt_msl) == 0) {
        s->geoid_sep = 0;
        if (n > 11) parse_d(f[11], &s->geoid_sep);
        s->alt_ellipsoidal = s->alt_msl + s->geoid_sep;
    }
    cov_from_quality(s);
    s->seq++;
    return 1;
}

static int apply_rmc(char **f, int n, GnssSolution *s)
{
    if (n < 9) return -1;
    parse_d(f[1], &s->utc_hms);
    s->rmc_ok = (!empty(f[2]) && (f[2][0] == 'A' || f[2][0] == 'a'));
    if (s->rmc_ok) {
        if (parse_latlon(f[3], f[4], &s->lat_deg) == 0 &&
            parse_latlon(f[5], f[6], &s->lon_deg) == 0)
            s->valid_pos = 1;
        double knots = 0, cog = 0;
        if (parse_d(f[7], &knots) == 0) {
            s->sog_mps = knots * 0.514444;
            if (parse_d(f[8], &cog) == 0) {
                s->cog_deg = cog;
                double rad = cog * M_PI / 180.0;
                s->ve = s->sog_mps * sin(rad);
                s->vn = s->sog_mps * cos(rad);
                s->valid_vel = (s->sog_mps > 0.3);
            }
        }
    }
    s->seq++;
    return 1;
}

static int apply_gst(char **f, int n, GnssSolution *s)
{
    if (n < 9) return -1;
    double lat_std, lon_std, alt_std;
    if (parse_d(f[6], &lat_std) == 0 &&
        parse_d(f[7], &lon_std) == 0 &&
        parse_d(f[8], &alt_std) == 0) {
        s->std_n = lat_std;
        s->std_e = lon_std;
        s->std_u = alt_std;
        s->valid_std = 1;
    }
    s->seq++;
    return 1;
}

static int apply_vtg(char **f, int n, GnssSolution *s)
{
    if (n < 8) return -1;
    double cog = 0, kmh = 0;
    parse_d(f[1], &cog);
    if (parse_d(f[7], &kmh) == 0) {
        s->cog_deg = cog;
        s->sog_mps = kmh / 3.6;
        double rad = cog * M_PI / 180.0;
        s->ve = s->sog_mps * sin(rad);
        s->vn = s->sog_mps * cos(rad);
        s->valid_vel = (s->sog_mps > 0.3);
    }
    s->seq++;
    return 1;
}

static int apply_hdt(char **f, int n, GnssSolution *s)
{
    if (n < 2) return -1;
    if (parse_d(f[1], &s->heading_deg) == 0)
        s->valid_hdg = 1;
    s->seq++;
    return 1;
}

/* UM982 $KSXT,utc,lon,lat,h,heading,pitch,track,ve,vn,vu,roll,qual,nsv,... */
static int apply_ksxt(char **f, int n, GnssSolution *s)
{
    if (n < 13) return -1;
    parse_d(f[1], &s->utc_hms);
    double lon, lat, h;
    if (parse_d(f[2], &lon) == 0 && parse_d(f[3], &lat) == 0) {
        s->lon_deg = lon;
        s->lat_deg = lat;
        s->valid_pos = 1;
    }
    if (parse_d(f[4], &h) == 0) {
        s->alt_ellipsoidal = h;
        s->alt_msl = h;
    }
    if (parse_d(f[5], &s->heading_deg) == 0)
        s->valid_hdg = 1;
    parse_d(f[6], &s->pitch_deg);
    parse_d(f[8], &s->ve);
    parse_d(f[9], &s->vn);
    parse_d(f[10], &s->vu);
    s->valid_vel = 1;
    int q = 0;
    parse_i(f[12], &q);
    s->quality = (GnssQuality)q;
    if (n > 13) parse_i(f[13], &s->num_sv);
    if (n > 16) {
        if (parse_d(f[14], &s->std_e) == 0 &&
            parse_d(f[15], &s->std_n) == 0 &&
            parse_d(f[16], &s->std_u) == 0)
            s->valid_std = 1;
    }
    if (n > 17) parse_d(f[17], &s->std_hdg);
    cov_from_quality(s);
    s->seq++;
    return 1;
}

int nmea_apply_sentence(const char *line, GnssSolution *sol)
{
    if (!line || !sol || !nmea_checksum_ok(line)) return 0;

    char copy[NMEA_LINE_MAX];
    strncpy(copy, line, sizeof(copy) - 1);
    copy[sizeof(copy) - 1] = '\0';

    char *f[MAX_F];
    int n = split_fields(copy, f, MAX_F);
    if (n < 1) return 0;

    const char *b = body(f[0]);
    if (strcmp(b, "GGA") == 0) return apply_gga(f, n, sol);
    if (strcmp(b, "RMC") == 0) return apply_rmc(f, n, sol);
    if (strcmp(b, "GST") == 0) return apply_gst(f, n, sol);
    if (strcmp(b, "VTG") == 0) return apply_vtg(f, n, sol);
    if (strcmp(b, "HDT") == 0) return apply_hdt(f, n, sol);
    if (strcmp(b, "THS") == 0) return apply_hdt(f, n, sol);
    if (strncmp(f[0], "$KSXT", 5) == 0) return apply_ksxt(f, n, sol);
    return 0;
}

const char *gnss_quality_str(GnssQuality q)
{
    switch (q) {
    case GNSS_Q_INVALID: return "none";
    case GNSS_Q_SINGLE:  return "single";
    case GNSS_Q_DGPS:    return "dgps";
    case GNSS_Q_PPS:     return "pps";
    case GNSS_Q_RTK_FIX: return "rtk_fix";
    case GNSS_Q_RTK_FLT: return "rtk_float";
    case GNSS_Q_EST:     return "est";
    default:             return "other";
    }
}
