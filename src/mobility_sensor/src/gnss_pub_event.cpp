#include <sys/ioctl.h>
#include <chrono>
#include <memory>
#include <cstdio>
#include <cstdint>
#include <limits>
#include <thread>
#include <atomic>
#include <cerrno>

#include <fcntl.h>
#include <unistd.h>
#include <time.h>
#include <poll.h>

#include "sensor_ioctl.h"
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

        running_ = true;

        worker_ = std::thread(
            &GnssPublisher::sensor_worker, this);
    }

    ~GnssPublisher()
    {
        running_ = false;

        if (worker_.joinable())
            worker_.join();
    }

private:

    void sensor_worker()
    {
        int fd = -1;

        bool fault = false;
	int timeout_count = 0;
	int recovery_attempts = 0;

	constexpr int TIMEOUT_THRESHOLD = 2;
	constexpr int MAX_RECOVERY_ATTEMPTS = 3;

        struct pollfd pfd = {};
        pfd.events = POLLIN;

        while (running_ && rclcpp::ok())
        {
            // Device open and reconnect
            if (fd < 0)
            {
                fd = open("/dev/virtual_sensor",
                          O_RDWR | O_NONBLOCK);

                if (fd < 0)
                {
                    RCLCPP_ERROR_THROTTLE(
                        get_logger(), *get_clock(), 1000,
                        "Sensor device open failed");

                    fault = true;

                    std::this_thread::sleep_for(500ms);
                    continue;
                }

                pfd.fd = fd;

                prev_seq_ = 0;
                prev_ts_ = 0;

                RCLCPP_INFO(
                    get_logger(), "Sensor device opened");
            }

            // Wait for kernel sensor event
            int ret = poll(&pfd, 1, 500);

            if (ret == 0)
            {
                if (!fault)
                {
                    RCLCPP_WARN(
                        get_logger(),
                        "[FAULT] Sensor data timeout");

                    fault = true;
                }
		
		if (timeout_count < TIMEOUT_THRESHOLD)
			timeout_count++;

		if (timeout_count >= TIMEOUT_THRESHOLD &&
		        recovery_attempts < MAX_RECOVERY_ATTEMPTS)
		    {
		        recovery_attempts++;
		        timeout_count = 0;

		        RCLCPP_WARN(
		            get_logger(),
		            "[RECOVERY] Attempt %d/%d",
		            recovery_attempts,
		            MAX_RECOVERY_ATTEMPTS);

		        if (ioctl(fd, SENSOR_START) < 0)
		        {
		            RCLCPP_ERROR(
		                get_logger(),
		                "SENSOR_START failed: errno=%d",
                		errno);
		        }
		        else
		        {
		            RCLCPP_INFO(
                		get_logger(),
		                "SENSOR_START accepted");
        		}

		        if (recovery_attempts == MAX_RECOVERY_ATTEMPTS)
        		{
		            RCLCPP_WARN(
                		get_logger(),
		                "Recovery retry limit reached; "
		                "waiting for valid data");
        		}
    		}
                continue;
            }

            if (ret < 0)
            {
                if (errno == EINTR)
                    continue;

                RCLCPP_ERROR(
                    get_logger(), "poll failed");

                close(fd);
                fd = -1;
                fault = true;
                continue;
            }

            if (pfd.revents &
                (POLLERR | POLLHUP | POLLNVAL))
            {
                RCLCPP_ERROR(
                    get_logger(), "Sensor device error");

                close(fd);
                fd = -1;
                fault = true;
                continue;
            }

            if (!(pfd.revents & POLLIN))
                continue;

            char buf[128] = {};

            ssize_t len =
                read(fd, buf, sizeof(buf) - 1);

            if (len < 0)
            {
                if (errno == EAGAIN || errno == EINTR)
                    continue;

                RCLCPP_ERROR(
                    get_logger(), "Sensor read failed");

                close(fd);
                fd = -1;
                fault = true;
                continue;
            }

            if (len == 0)
                continue;

            if (publish_data(buf))
            {
		timeout_count = 0;
	        recovery_attempts = 0;
                
		if(fault)
		{
	    	    RCLCPP_INFO(
                        get_logger(),
                        "[RECOVERY] Sensor data restored");

                    fault = false;
		}
	    }
        }

        if (fd >= 0)
            close(fd);

        RCLCPP_INFO(
            get_logger(), "Sensor worker stopped");
    }

    bool publish_data(const char *buf)
    {
        unsigned long long seq, ts;
        int lat, lon;

        if (sscanf(buf, "%llu,%llu,%d,%d",
                   &seq, &ts, &lat, &lon) != 4)
            return false;

        if (seq == 0 || ts <= prev_ts_)
            return false;

        struct timespec mono;

        if (clock_gettime(CLOCK_MONOTONIC, &mono) != 0)
            return false;

        auto ros_now = now();

        uint64_t mono_ns =
            mono.tv_sec * 1000000000ULL + mono.tv_nsec;

        if (ts > mono_ns)
            return false;

        uint64_t age_ns = mono_ns - ts;

        // Reject stale sensor data
        if (age_ns > 500000000ULL)
            return false;

        sensor_msgs::msg::NavSatFix msg;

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

        return true;
    }

    std::atomic<bool> running_{false};
    std::thread worker_;

    unsigned long long prev_seq_ = 0;
    unsigned long long prev_ts_ = 0;

    rclcpp::Publisher<
        sensor_msgs::msg::NavSatFix>::SharedPtr pub_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<GnssPublisher>();

    rclcpp::spin(node);

    node.reset();

    rclcpp::shutdown();

    return 0;
}
