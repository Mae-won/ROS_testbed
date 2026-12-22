
#include <chrono>
#include <memory>
#include <cmath>
#include <systemd/sd-daemon.h>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"

using namespace std::chrono_literals;
using SteadyClock = std::chrono::steady_clock;

class ImuPublisher : public rclcpp::Node
{
public:
    ImuPublisher() : Node("imu_pub")
    {
        pub_ = create_publisher<sensor_msgs::msg::Imu>(
            "/imu/data", rclcpp::SensorDataQoS());

        timer_ = create_wall_timer(
            10ms, [this]() { publish_data(); });

        last_heartbeat_ = SteadyClock::now();

        // Notify systemd that initialization is complete.
        sd_notify(0, "READY=1");

        RCLCPP_INFO(
            get_logger(),
            "IMU Publisher started. Watchdog enabled.");
    }

private:
    void publish_data()
    {
        sensor_msgs::msg::Imu msg;

        msg.header.stamp = now();
        msg.header.frame_id = "imu_link";

        // Linear acceleration (m/s^2)
        msg.linear_acceleration.x = 0.5 * std::sin(t_);
        msg.linear_acceleration.y = 0.0;
        msg.linear_acceleration.z = 9.81;

        // Angular velocity (rad/s)
        msg.angular_velocity.x = 0.0;
        msg.angular_velocity.y = 0.0;
        msg.angular_velocity.z = 0.1 * std::sin(t_);

        // Orientation is not provided.
        msg.orientation_covariance[0] = -1.0;

        pub_->publish(msg);

        t_ += 0.01;

        // Send heartbeat only after publishing completes.
        send_heartbeat();
    }

    void send_heartbeat()
    {
        auto current = SteadyClock::now();

        if (current - last_heartbeat_ >= 200ms)
        {
            int ret = sd_notify(0, "WATCHDOG=1");

            if (ret < 0)
            {
                RCLCPP_WARN(
                    get_logger(),
                    "Watchdog notification failed: %d", ret);
            }

            last_heartbeat_ = current;
        }
    }

    double t_ = 0.0;

    SteadyClock::time_point last_heartbeat_;

    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ImuPublisher>());

    sd_notify(0, "STOPPING=1");

    rclcpp::shutdown();

    return 0;
}

