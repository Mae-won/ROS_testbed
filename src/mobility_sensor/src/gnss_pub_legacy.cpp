#include <chrono>
#include <memory>
#include <cstdio>
#include <cstdint>
#include <limits>
#include <fcntl.h>
#include <unistd.h>
#include <time.h>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"

using namespace std::chrono_literals;

class GnssPublisher : public rclcpp::Node
{
public:
    GnssPublisher() : Node("gnss_pub")
    {
        pub_ = create_publisher<sensor_msgs::msg::NavSatFix>(
            "/gnss/fix", rclcpp::SensorDataQoS());

        timer_ = create_wall_timer(
            10ms, [this]() { publish_data(); });
    }

private:
    void publish_data()
    {
        int fd = open("/dev/virtual_sensor", O_RDONLY);

        if (fd < 0)
        {
            RCLCPP_ERROR_THROTTLE(
                get_logger(), *get_clock(), 1000,
                "Sensor device open failed");
            return;
        }

        char buf[128] = {};
        ssize_t len = read(fd, buf, sizeof(buf) - 1);

        close(fd);

        if (len <= 0)
            return;

        unsigned long long seq, ts;
        int lat, lon;

        if (sscanf(buf, "%llu,%llu,%d,%d",
                   &seq, &ts, &lat, &lon) != 4)
            return;

        // Ignore empty or previously received samples.
        if (seq == 0 || ts <= prev_ts_)
            return;

        // Kernel and user-space monotonic clock.
        struct timespec mono;

        if (clock_gettime(CLOCK_MONOTONIC, &mono) != 0)
            return;

        auto ros_now = now();

        uint64_t mono_ns =
            mono.tv_sec * 1000000000ULL + mono.tv_nsec;

        if (ts > mono_ns)
            return;

        uint64_t age_ns = mono_ns - ts;

        // Reject stale data older than 500ms.
        if (age_ns > 500000000ULL)
            return;

        sensor_msgs::msg::NavSatFix msg;

        // Convert kernel monotonic timestamp
        // to the ROS clock domain.
        msg.header.stamp =
            ros_now - rclcpp::Duration::from_nanoseconds(
			    static_cast<int64_t>(age_ns));

        msg.header.frame_id = "gnss_link";

        msg.status.status = 0;
        msg.status.service = 1;

        msg.latitude = lat / 1000000.0;
        msg.longitude = lon / 1000000.0;

        msg.altitude =
            std::numeric_limits<double>::quiet_NaN();

        // Detect missed kernel samples.
        if (prev_seq_ && seq > prev_seq_ + 1)
        {
            RCLCPP_WARN(
                get_logger(),
                "Missed kernel samples: %llu",
                seq - prev_seq_ - 1);
        }

        pub_->publish(msg);

        prev_seq_ = seq;
        prev_ts_ = ts;
    }

    unsigned long long prev_seq_ = 0;
    unsigned long long prev_ts_ = 0;

    rclcpp::Publisher<
        sensor_msgs::msg::NavSatFix>::SharedPtr pub_;

    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<GnssPublisher>());
    rclcpp::shutdown();

    return 0;
}
