#include <memory>
#include <cstdint>
#include <cmath>
#include <cinttypes>

#include "rclcpp/rclcpp.hpp"
#include "mobility_sensor/msg/sensor_data.hpp"

using SensorData = mobility_sensor::msg::SensorData;

class SensorSubscriber : public rclcpp::Node
{
public:
    SensorSubscriber() : Node("sensor_sub")
    {
	auto qos = rclcpp::QoS(10);
	qos.reliable();

        subscriber_ = create_subscription<SensorData>(
            "/sensor_data", qos,
            [this](SensorData::ConstSharedPtr msg)
            {
                receive_data(msg);
            });
    }

private:
    void receive_data(SensorData::ConstSharedPtr msg)
    {
        auto rx_time = now();
        auto tx_time = rclcpp::Time(msg->timestamp);

        double latency_ms =
            (rx_time - tx_time).seconds() * 1000.0;

        double jitter_ms = 0.0;

        if (initialized_)
        {
            if (msg->sequence > last_seq_ + 1)
            {
                lost_ += msg->sequence - last_seq_ - 1;
            }
            else if (msg->sequence <= last_seq_)
            {
                RCLCPP_WARN(
                    get_logger(),
                    "Sequence reset or out-of-order");

                received_ = 0;
                lost_ = 0;
            }

            double interval_ms =
                (rx_time - last_rx_time_).seconds()
                * 1000.0;

            jitter_ms = std::abs(interval_ms - 100.0);
        }

        initialized_ = true;

        received_++;
        last_seq_ = msg->sequence;
        last_rx_time_ = rx_time;

        double loss_rate =
            100.0 * lost_ / (received_ + lost_);

        RCLCPP_INFO(
            get_logger(),
            "SEQ=%" PRIu64
            " | Speed=%.1f"
            " | Latency=%.3fms"
            " | Jitter=%.3fms"
            " | Lost=%" PRIu64
            " (%.2f%%)",
            msg->sequence,
            msg->speed,
            latency_ms,
            jitter_ms,
            lost_,
            loss_rate);
    }

    bool initialized_ = false;

    uint64_t last_seq_ = 0;
    uint64_t received_ = 0;
    uint64_t lost_ = 0;

    rclcpp::Time last_rx_time_;

    rclcpp::Subscription<SensorData>::SharedPtr subscriber_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SensorSubscriber>());
    rclcpp::shutdown();

    return 0;
}
