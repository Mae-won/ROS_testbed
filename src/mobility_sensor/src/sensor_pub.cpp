#include <chrono>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "mobility_sensor/msg/sensor_data.hpp"

using namespace std::chrono_literals;
using SensorData = mobility_sensor::msg::SensorData;

class SensorPublisher : public rclcpp::Node
{
public:
    SensorPublisher() : Node("sensor_pub")
    {
	auto qos = rclcpp::QoS(10);
	qos.reliable();

        publisher_ = create_publisher<SensorData>(
            "/sensor_data", qos);

        timer_ = create_wall_timer(
            100ms,
            [this]() { publish_data(); });
    }

private:
    void publish_data()
    {
        SensorData msg;

        msg.sequence = sequence_++;
	msg.timestamp = now();
	msg.speed =speed_;

        publisher_->publish(msg);
        speed_ += 0.5f;

        if (speed_ > 100.0f)
            speed_ = 0.0f;
    }

    uint64_t sequence_ = 0;
    float speed_ = 0.0f;

    rclcpp::Publisher<SensorData>::SharedPtr publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SensorPublisher>());
    rclcpp::shutdown();

    return 0;
}
