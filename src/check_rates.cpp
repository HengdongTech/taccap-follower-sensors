// An independent DDS subscriber. Count delivered serialized messages, not
// publisher timers. Stamped streams also reject repeated/out-of-order stamps.
#include <rclcpp/rclcpp.hpp>
#include "rate_stamp.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <map>
#include <string>
#include <thread>

namespace {
using Clock = std::chrono::steady_clock;
struct Sample {
    bool stamped;
    uint64_t count{}, repeated{}, last_stamp{};
    rclcpp::GenericSubscription::SharedPtr sub;
};
}

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto n = std::make_shared<rclcpp::Node>("taccap_rate_check");
    const auto side = n->declare_parameter<std::string>("side", "both");
    const bool tactile = n->declare_parameter("tactile", true);
    const bool wrist = n->declare_parameter("wrist", true);
    const bool rw = n->declare_parameter("right_wrist_with_tactile", true);
    const bool infer = n->declare_parameter("inference", false);
    const double hz = n->declare_parameter("min_hz", 30.0);
    const int duration = n->declare_parameter("seconds", 10);
    const int warmup = n->declare_parameter("startup_timeout", 45);
    if ((side != "both" && side != "left" && side != "right") ||
        duration < 1 || warmup < 1 || !std::isfinite(hz) || hz <= 0 || (infer && !tactile))
        return 2;
    std::map<std::string, Sample> samples;
    auto capture_end = Clock::time_point::max();
    for (const std::string s : {"left", "right"}) {
        if (side != "both" && side != s) continue;
        auto add = [&](const std::string& leaf, const std::string& type, bool stamped = true) {
            std::string topic = "/taccap/" + s + "/" + leaf;
            auto& e = samples[topic]; e.stamped = stamped;
            e.sub = n->create_generic_subscription(topic, type, rclcpp::SensorDataQoS(),
                [&e, &capture_end](std::shared_ptr<rclcpp::SerializedMessage> msg) {
                    if (Clock::now() >= capture_end) return;  // exact half-open measurement window
                    if (e.stamped) {
                        const auto& cdr = msg->get_rcl_serialized_message();
                        const auto stamp = fsensors::cdr_header_stamp(cdr.buffer, cdr.buffer_length);
                        if (!stamp || *stamp <= e.last_stamp) { ++e.repeated; return; }
                        e.last_stamp = *stamp;
                    }
                    ++e.count;
                });
        };
        const auto image = [&](const std::string& k) { add(k, "sensor_msgs/msg/Image"); };
        add("imu/data_raw", "sensor_msgs/msg/Imu");
        add("imu/mag", "sensor_msgs/msg/MagneticField");
        add("imu/temperature", "sensor_msgs/msg/Temperature");
        add("motor/joint_state", "sensor_msgs/msg/JointState");
        add("motor/status", "diagnostic_msgs/msg/DiagnosticArray");
        add("motor/temperature", "sensor_msgs/msg/Temperature");
        add("motor/opening", "std_msgs/msg/Float64", false);
        if (wrist && (s == "left" || !tactile || rw)) image("wrist/image_raw");
        if (tactile) for (const std::string f : {"tactile_left/", "tactile_right/"}) {
            for (const auto* k : {"image_raw", "image_rect", "image_difference"}) image(f+k);
            if (infer) {
                for (const auto* k : {"depth", "flow", "force_field"}) image(f+k);
                add(f+"wrench", "geometry_msgs/msg/WrenchStamped");
            }
        }
    }
    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(n);
    const auto spin = [&] { exec.spin_once(std::chrono::milliseconds(20)); };
    auto deadline = Clock::now() + std::chrono::seconds(warmup);
    while (rclcpp::ok() && Clock::now() < deadline &&
        std::any_of(samples.begin(), samples.end(), [](const auto& p){return p.second.count < 2;}))
        spin();
    for (auto& p : samples) { p.second.count = 0; p.second.repeated = 0; }
    auto start = Clock::now();
    deadline = start + std::chrono::seconds(duration);
    capture_end = deadline;
    while (rclcpp::ok() && Clock::now() < deadline) spin();
    const auto window = std::chrono::duration<double>(std::min(Clock::now(), deadline)-start).count();
    bool ok = rclcpp::ok();
    for (const auto& [topic, v] : samples) {
        const double actual = v.count/window;
        bool pass = actual >= hz;
        ok &= pass;
        std::cout << (pass ? "PASS " : "FAIL ") << std::fixed << std::setprecision(3)
                  << actual << " Hz  n=" << v.count << "  duplicate/out-of-order=" << v.repeated
                  << "  " << topic << '\n';
    }
    std::cout << "window=" << window << " s; required=" << hz << " Hz; "
              << (ok ? "PASS" : "FAIL") << std::endl;
    rclcpp::shutdown();
    return ok ? 0 : 1;
}
