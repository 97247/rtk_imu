#include <ros/ros.h>
#include <sensor_msgs/NavSatFix.h>
#include <sensor_msgs/Imu.h>
#include <geometry_msgs/TwistWithCovarianceStamped.h>
#include <tf2/LinearMath/Quaternion.h>

#include <cerrno>
#include <cmath>
#include <cstring>
#include <poll.h>
#include <stdexcept>
#include <string>
#include <unistd.h>

extern "C" {
#include "nmea.h"
#include "ringbuf.h"
#include "uart_frame.h"
}

namespace {

int status_from_quality(GnssQuality q)
{
    switch (q) {
    case GNSS_Q_RTK_FIX:
    case GNSS_Q_RTK_FLT:
        return sensor_msgs::NavSatStatus::STATUS_GBAS_FIX;
    case GNSS_Q_DGPS:
    case GNSS_Q_PPS:
        return sensor_msgs::NavSatStatus::STATUS_SBAS_FIX;
    case GNSS_Q_SINGLE:
    case GNSS_Q_EST:
        return sensor_msgs::NavSatStatus::STATUS_FIX;
    default:
        return sensor_msgs::NavSatStatus::STATUS_NO_FIX;
    }
}

}  // namespace

class Um982Node {
public:
    Um982Node() : nh_(), pnh_("~")
    {
        pnh_.param<std::string>("port", port_, "/dev/ttyUSB3");
        pnh_.param("baud", baud_, 921600);
        pnh_.param("binary_frame", binary_frame_, false);
        pnh_.param<std::string>("frame_id", frame_id_, "gnss");
        pnh_.param("publish_invalid", publish_invalid_, false);
        pnh_.param("heading_is_nav", heading_is_nav_, true);

        pub_fix_ = nh_.advertise<sensor_msgs::NavSatFix>("um982/fix", 10);
        pub_vel_ = nh_.advertise<geometry_msgs::TwistWithCovarianceStamped>("um982/vel", 10);
        pub_hdg_ = nh_.advertise<sensor_msgs::Imu>("um982/heading", 10);

        gnss_sol_init(&sol_);
        nmea_line_init(&np_);
        fp_init(&fp_);
        rb_init(&rb_);

        if (uart_open_ex(port_.c_str(), baud_, &fd_) != 0) {
            ROS_FATAL("open %s baud %d failed: %s", port_.c_str(), baud_, strerror(errno));
            throw std::runtime_error("uart_open_ex");
        }
        ROS_INFO("UM982 on %s baud=%d mode=%s", port_.c_str(), baud_,
                 binary_frame_ ? "binary-frame" : "nmea");
    }

    ~Um982Node()
    {
        if (fd_ >= 0) close(fd_);
    }

    void spin()
    {
        ros::Rate idle(50);
        struct pollfd pfd {};
        pfd.fd = fd_;
        pfd.events = POLLIN;
        uint8_t chunk[2048];

        while (ros::ok()) {
            int pr = poll(&pfd, 1, 50);
            if (pr < 0) {
                if (errno == EINTR) continue;
                ROS_ERROR("poll: %s", strerror(errno));
                break;
            }
            if (pr > 0 && (pfd.revents & POLLIN)) {
                for (;;) {
                    ssize_t n = ::read(fd_, chunk, sizeof(chunk));
                    if (n > 0) {
                        rb_write(&rb_, chunk, static_cast<size_t>(n));
                        if (rb_free(&rb_) == 0) break;
                        continue;
                    }
                    if (n == 0) {
                        ROS_ERROR("UART hangup");
                        return;
                    }
                    if (errno == EINTR) continue;
                    if (errno == EAGAIN || errno == EWOULDBLOCK) break;
                    ROS_ERROR("read: %s", strerror(errno));
                    return;
                }
                drainParser();
            }
            ros::spinOnce();
            if (pr == 0) idle.sleep();
        }
    }

private:
    static void onLineThunk(const char *line, void *user)
    {
        static_cast<Um982Node *>(user)->onLine(line);
    }

    static void onFrameThunk(const uint8_t *payload, size_t len)
    {
        /* set via tls-like instance pointer in drainParser */
        g_self->nmea_line_feed_buf_wrap(payload, len);
    }

    void nmea_line_feed_buf_wrap(const uint8_t *payload, size_t len)
    {
        nmea_line_feed_buf(&np_, payload, len, onLineThunk, this);
    }

    void drainParser()
    {
        if (binary_frame_) {
            g_self = this;
            fp_feed_from_ring(&fp_, &rb_, onFrameThunk);
        } else {
            uint8_t c;
            while (rb_read_byte(&rb_, &c) == 0)
                nmea_line_feed(&np_, c, onLineThunk, this);
        }
    }

    void onLine(const char *line)
    {
        uint32_t before = sol_.seq;
        if (nmea_apply_sentence(line, &sol_) <= 0) return;
        if (sol_.seq == before) return;
        publish();
    }

    double enuYaw() const
    {
        double hdg = sol_.valid_hdg ? sol_.heading_deg : sol_.cog_deg;
        double yaw = hdg * M_PI / 180.0;
        if (heading_is_nav_)
            yaw = M_PI / 2.0 - yaw;
        return yaw;
    }

    void publish()
    {
        const ros::Time stamp = ros::Time::now();

        if (sol_.valid_pos &&
            (publish_invalid_ || sol_.quality != GNSS_Q_INVALID)) {
            sensor_msgs::NavSatFix fix;
            fix.header.stamp = stamp;
            fix.header.frame_id = frame_id_;
            fix.status.status = status_from_quality(sol_.quality);
            fix.status.service =
                sensor_msgs::NavSatStatus::SERVICE_GPS |
                sensor_msgs::NavSatStatus::SERVICE_GLONASS |
                sensor_msgs::NavSatStatus::SERVICE_COMPASS |
                sensor_msgs::NavSatStatus::SERVICE_GALILEO;
            fix.latitude = sol_.lat_deg;
            fix.longitude = sol_.lon_deg;
            fix.altitude = sol_.alt_ellipsoidal;
            const double se = sol_.std_e > 0 ? sol_.std_e : 5.0;
            const double sn = sol_.std_n > 0 ? sol_.std_n : 5.0;
            const double su = sol_.std_u > 0 ? sol_.std_u : 10.0;
            for (int i = 0; i < 9; i++) fix.position_covariance[i] = 0;
            fix.position_covariance[0] = se * se;
            fix.position_covariance[4] = sn * sn;
            fix.position_covariance[8] = su * su;
            fix.position_covariance_type =
                sensor_msgs::NavSatFix::COVARIANCE_TYPE_DIAGONAL_KNOWN;
            pub_fix_.publish(fix);
        }

        if (sol_.valid_vel && (sol_.valid_hdg || sol_.sog_mps > 0.3)) {
            geometry_msgs::TwistWithCovarianceStamped vel;
            vel.header.stamp = stamp;
            vel.header.frame_id = "base_link";
            const double yaw = enuYaw();
            const double c = std::cos(yaw), s = std::sin(yaw);
            /* ENU (ve,vn) → 车体 FLU（前、左） */
            vel.twist.twist.linear.x = sol_.ve * c + sol_.vn * s;
            vel.twist.twist.linear.y = -sol_.ve * s + sol_.vn * c;
            vel.twist.twist.linear.z = sol_.vu;
            const double vs = sol_.valid_std ? (sol_.std_e + sol_.std_n) * 0.5 : 0.5;
            const double vv = vs * vs;
            vel.twist.covariance[0] = vv;
            vel.twist.covariance[7] = vv;
            vel.twist.covariance[14] = vv * 4.0;
            pub_vel_.publish(vel);
        }

        if (sol_.valid_hdg) {
            sensor_msgs::Imu imu;
            imu.header.stamp = stamp;
            imu.header.frame_id = "base_link";
            const double yaw = enuYaw();
            tf2::Quaternion q;
            q.setRPY(0, 0, yaw);
            imu.orientation.x = q.x();
            imu.orientation.y = q.y();
            imu.orientation.z = q.z();
            imu.orientation.w = q.w();
            const double hd = (sol_.std_hdg > 0 ? sol_.std_hdg : 1.0) * M_PI / 180.0;
            imu.orientation_covariance[0] = 1e3;
            imu.orientation_covariance[4] = 1e3;
            imu.orientation_covariance[8] = hd * hd;
            imu.angular_velocity_covariance[0] = -1;
            imu.linear_acceleration_covariance[0] = -1;
            pub_hdg_.publish(imu);
        }
    }

    ros::NodeHandle nh_, pnh_;
    ros::Publisher pub_fix_, pub_vel_, pub_hdg_;
    std::string port_, frame_id_;
    int baud_{921600};
    bool binary_frame_{false};
    bool publish_invalid_{false};
    bool heading_is_nav_{true};
    int fd_{-1};
    RingBuf rb_{};
    FrameParser fp_{};
    NmeaLineParser np_{};
    GnssSolution sol_{};
    static Um982Node *g_self;
};

Um982Node *Um982Node::g_self = nullptr;

int main(int argc, char **argv)
{
    ros::init(argc, argv, "um982_node");
    try {
        Um982Node node;
        node.spin();
    } catch (const std::exception &e) {
        ROS_FATAL("%s", e.what());
        return 1;
    }
    return 0;
}
