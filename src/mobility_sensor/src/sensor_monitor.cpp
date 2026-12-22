
#include <chrono>
#include <memory>
#include <cmath>
#include <algorithm>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "sensor_msgs/msg/imu.hpp"

using namespace std::chrono_literals;
using SteadyClock = std::chrono::steady_clock;

enum class SensorState
{
    INIT,
    NORMAL,
    TIMEOUT,
    RECOVERY
};

struct SensorStats
{
    int count = 0;
    int interval_count = 0;

    double latency_sum = 0.0;
    double latency_max = 0.0;
    double jitter_sum = 0.0;
    double expected_ms;
    double timeout_ms;

    bool initialized = false;
    SteadyClock::time_point last_rx;
    SteadyClock::time_point started = SteadyClock::now();
    SteadyClock::time_point fault_start;

    SensorState state = SensorState::INIT;

    int recovery_count = 0;
    int fault_count = 0;

    SensorStats(double period, double timeout)
        : expected_ms(period),
          timeout_ms(timeout) {}

    void update(double latency)
    {
        auto current = SteadyClock::now();

        if (initialized)
        {
            double interval =
                std::chrono::duration<double, std::milli>(
                    current - last_rx).count();

            jitter_sum += std::abs(interval - expected_ms);
            interval_count++;
        }

        last_rx = current;
        initialized = true;

        count++;
        latency_sum += latency;
        latency_max = std::max(latency_max, latency);
    }

    void reset()
    {
        count = 0;
        interval_count = 0;
        latency_sum = 0.0;
        latency_max = 0.0;
        jitter_sum = 0.0;
    }
};

class SensorMonitor : public rclcpp::Node
{
public:
    SensorMonitor() : Node("sensor_monitor")
    {
        gnss_sub_ =
            create_subscription<sensor_msgs::msg::NavSatFix>(
                "/gnss/fix", rclcpp::SensorDataQoS(),
                [this](sensor_msgs::msg::NavSatFix::SharedPtr msg)
                {
                    double latency =
                        (now() - rclcpp::Time(msg->header.stamp))
                        .seconds() * 1000.0;

                    handle_rx("GNSS", gnss_, latency);
                });

        imu_sub_ =
            create_subscription<sensor_msgs::msg::Imu>(
                "/imu/data", rclcpp::SensorDataQoS(),
                [this](sensor_msgs::msg::Imu::SharedPtr msg)
                {
                    double latency =
                        (now() - rclcpp::Time(msg->header.stamp))
                        .seconds() * 1000.0;

                    handle_rx("IMU", imu_, latency);
                });

        last_report_ = SteadyClock::now();

        // Statistics reporting: 1 second
        timer_ = create_wall_timer(
            1s, [this]() { report(); });

        // Sensor watchdog: 20 milliseconds
        watchdog_timer_ = create_wall_timer(
            20ms, [this]()
            {
                check_timeout("GNSS", gnss_);
                check_timeout("IMU", imu_);
            });
    }

private:
    const char *state_name(SensorState state)
    {
        switch (state)
        {
            case SensorState::INIT:     return "INIT";
            case SensorState::NORMAL:   return "NORMAL";
            case SensorState::TIMEOUT:  return "TIMEOUT";
            case SensorState::RECOVERY: return "RECOVERY";
        }

        return "UNKNOWN";
    }

    void enter_timeout(
        const char *name,
        SensorStats &s,
        SteadyClock::time_point current,
        double gap)
    {
        s.state = SensorState::TIMEOUT;
        s.fault_start = current;
        s.fault_count++;
        s.recovery_count = 0;

        RCLCPP_ERROR(
            get_logger(),
            "[%s] TIMEOUT | Last RX: %.2f ms ago | "
            "Fault Count: %d",
            name, gap, s.fault_count);
    }

    void check_timeout(
        const char *name, SensorStats &s)
    {
        auto current = SteadyClock::now();

        double gap =
            std::chrono::duration<double, std::milli>(
                current - (s.initialized
                    ? s.last_rx : s.started)).count();

        if (s.state != SensorState::TIMEOUT &&
            gap >= s.timeout_ms)
        {
            enter_timeout(name, s, current, gap);
        }
    }

    void handle_rx(
        const char *name,
        SensorStats &s,
        double latency)
    {
        // Detect timeout between watchdog timer callbacks.
        check_timeout(name, s);

        auto current = SteadyClock::now();

        switch (s.state)
        {
            case SensorState::INIT:
            {
                s.state = SensorState::NORMAL;

                RCLCPP_INFO(
                    get_logger(),
                    "[%s] INIT -> NORMAL", name);

                break;
            }

            case SensorState::TIMEOUT:
            {
                s.state = SensorState::RECOVERY;
                s.recovery_count = 1;

                // Exclude outage interval from jitter.
                s.initialized = false;

                RCLCPP_INFO(
                    get_logger(),
                    "[%s] TIMEOUT -> RECOVERY", name);

                break;
            }

            case SensorState::RECOVERY:
            {
                if (++s.recovery_count >= 3)
                {
                    double recovery_ms =
                        std::chrono::duration<double, std::milli>(
                            current - s.fault_start).count();

                    s.state = SensorState::NORMAL;

                    RCLCPP_INFO(
                        get_logger(),
                        "[%s] RECOVERY -> NORMAL | "
                        "Recovery: %.2f ms",
                        name, recovery_ms);
                }

                break;
            }

            case SensorState::NORMAL:
                break;
        }

        s.update(latency);
    }

    void print_stats(
        const char *name,
        SensorStats &s,
        double elapsed)
    {
        if (s.count == 0)
        {
            RCLCPP_WARN(
                get_logger(),
                "[%s] State: %s | NO DATA | Faults: %d",
                name, state_name(s.state), s.fault_count);

            return;
        }

        RCLCPP_INFO(
            get_logger(),
            "[%s] State: %s | "
            "Rate: %.2f Hz | "
            "Latency: %.3f ms | Max: %.3f ms | "
            "Jitter: %.3f ms | Count: %d | Faults: %d",
            name,
            state_name(s.state),
            s.count / elapsed,
            s.latency_sum / s.count,
            s.latency_max,
            s.interval_count > 0
                ? s.jitter_sum / s.interval_count : 0.0,
            s.count,
            s.fault_count);

        s.reset();
    }

    void report()
    {
        auto current = SteadyClock::now();

        double elapsed =
            std::chrono::duration<double>(
                current - last_report_).count();

        print_stats("GNSS", gnss_, elapsed);
        print_stats("IMU", imu_, elapsed);

        last_report_ = current;
    }

    SensorStats gnss_{100.0, 500.0};
    SensorStats imu_{10.0, 100.0};

    SteadyClock::time_point last_report_;

    rclcpp::Subscription<
        sensor_msgs::msg::NavSatFix>::SharedPtr gnss_sub_;

    rclcpp::Subscription<
        sensor_msgs::msg::Imu>::SharedPtr imu_sub_;

    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::TimerBase::SharedPtr watchdog_timer_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SensorMonitor>());
    rclcpp::shutdown();

    return 0;
}

