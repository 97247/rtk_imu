#ifndef NMEA_H
#define NMEA_H

#include <stddef.h>
#include <stdint.h>

#define NMEA_LINE_MAX 512u

typedef struct {
    char     buf[NMEA_LINE_MAX];
    size_t   len;
    uint64_t lines_ok;
    uint64_t checksum_fail;
    uint64_t overflow;
} NmeaLineParser;

/* GNSS 质量：与 GGA/KSXT 对齐 */
typedef enum {
    GNSS_Q_INVALID = 0,
    GNSS_Q_SINGLE  = 1,
    GNSS_Q_DGPS    = 2,
    GNSS_Q_PPS     = 3,
    GNSS_Q_RTK_FIX = 4,
    GNSS_Q_RTK_FLT = 5,
    GNSS_Q_EST     = 6
} GnssQuality;

typedef struct {
    int    valid_pos;
    int    valid_vel;
    int    valid_hdg;
    int    valid_std;
    int    rmc_ok;          /* RMC A=有效 */

    GnssQuality quality;
    int    num_sv;
    double hdop;

    double lat_deg;         /* WGS84, +N */
    double lon_deg;         /* WGS84, +E */
    double alt_msl;         /* GGA 海拔（平均海平面） */
    double geoid_sep;       /* GGA 大地水准面差距 */
    double alt_ellipsoidal; /* MSL + geoid，供 EKF */

    double ve;              /* 东向速度 m/s */
    double vn;              /* 北向速度 m/s */
    double vu;              /* 天向速度 m/s（KSXT） */
    double sog_mps;         /* 对地速度 */
    double cog_deg;         /* 航迹角 */

    double heading_deg;     /* 双天线航向，真北 */
    double pitch_deg;

    double std_n;           /* GST/KSXT 北向标准差 m */
    double std_e;
    double std_u;
    double std_hdg;         /* deg */

    double utc_hms;         /* hhmmss.ss */
    uint32_t seq;
} GnssSolution;

void nmea_line_init(NmeaLineParser *p);
void gnss_sol_init(GnssSolution *s);

/* 校验 $...*HH 的 XOR；0=通过 */
int nmea_checksum_ok(const char *s);

/* 喂入原始字节；完整且校验通过时回调（不含 \r\n） */
void nmea_line_feed(NmeaLineParser *p, uint8_t c,
                    void (*cb)(const char *line, void *user), void *user);
void nmea_line_feed_buf(NmeaLineParser *p, const uint8_t *buf, size_t n,
                        void (*cb)(const char *line, void *user), void *user);

/*
 * 解析一句并写入 sol。返回 1=已识别，0=忽略，-1=字段不足。
 * 支持 GGA/RMC/GST/VTG/HDT/THS/KSXT（UM982）。
 */
int nmea_apply_sentence(const char *line, GnssSolution *sol);

const char *gnss_quality_str(GnssQuality q);

#endif
