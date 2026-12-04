#pragma once
#include "gripper_control.hpp"
#include "skye_writer.hpp"
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <algorithm>
#include <array>

namespace fsensors {
// All methods run in the gripper's executor, never the SDK telemetry callback.
class SkyeHand {
    using Clock = std::chrono::steady_clock;
    using Time = Clock::time_point;
    using Gid = std::array<uint8_t, RMW_GID_STORAGE_SIZE>;
    using Gate = std_msgs::msg::Bool;
    using Target = std_msgs::msg::Float32;
    using S = GripperControl::Service;
    static constexpr auto timeout = std::chrono::milliseconds(300);
public:
    SkyeHand(rclcpp::Node::SharedPtr node, GripperControl& control,
             const std::string& root, const std::string& suffix)
        : n_(std::move(node)), writers_(*n_), control_(control), cmd_(root+"/control/gripperValue"+suffix),
          gate_(root+"/control/enable"+suffix), feedback_(root+"/info/gripper_feedback_"+suffix) {
        // The shipping Skye VR reader offers best-effort hand enables even
        // though the local source rebuild advertises reliable.
        gate_sub_ = n_->create_subscription<Gate>(gate_, rclcpp::QoS(10).best_effort(), [this](
            Gate::ConstSharedPtr m, const rclcpp::MessageInfo& i) {
            if (!source_ok(i, gate_gid_, gate_)) return;
            if (!m->data) {
                if (active_) must_stop_ = true;
                gate_on_ = false;
                target_.reset();
                blocked_ = false;  // deliberate release before retrying a failed enable
            } else if (recent(i)) {
                gate_on_ = true;
                gate_time_ = Clock::now();
            } else {
                RCLCPP_WARN_THROTTLE(n_->get_logger(), *n_->get_clock(), 5000,
                    "Skye input timestamp stale or unavailable on %s: %ld", gate_.c_str(),
                    static_cast<long>(i.get_rmw_message_info().source_timestamp));
            }
        });
        cmd_sub_ = n_->create_subscription<Target>(cmd_, rclcpp::QoS(1).best_effort(), [this](
            Target::ConstSharedPtr m, const rclcpp::MessageInfo& i) {
            if (!source_ok(i, cmd_gid_, cmd_) || !recent(i) || !gate_on_) return;
            if (!std::isfinite(m->data) || m->data < 0.f || m->data > 1.f) {
                target_.reset();
                if (active_) must_stop_ = true;
                return;
            }
            target_ = 1.0 - m->data;   // Skye trigger: 1=pressed; TacCap opening: 1=open
            cmd_time_ = Clock::now();
        });
    }

    void check() {
        const auto now = Clock::now();
        if (now >= graph_due_) {
            graph_due_ = now + std::chrono::milliseconds(200);
            // A vendor tool started alongside this one would also actuate, and
            // its feedback would be indistinguishable to the Apex recorder.
            if (n_->count_publishers(feedback_) > 1)
                throw std::runtime_error(feedback_ + ": another gripper tool is publishing; stop the duplicate tool");
            auto gates = n_->get_publishers_info_by_topic(gate_);
            std::optional<Gid> next_gate, next_cmd;
            if (gates.size() == 1) {
                const auto& g = gates.front();
                // A recorder/replay/VLA may advertise the same Float32 topic.
                // Only accept the writer belonging to the hand-enable producer.
                for (const auto& c : n_->get_publishers_info_by_topic(cmd_)) {
                    if (c.node_name() == g.node_name() && c.node_namespace() == g.node_namespace()) {
                        if (next_cmd) { next_cmd.reset(); break; }
                        next_cmd = writers_.resolve(c.endpoint_gid());
                    }
                }
                if (next_cmd) next_gate = writers_.resolve(g.endpoint_gid());
            }
            if (next_cmd != cmd_gid_ || next_gate != gate_gid_) {
                if (active_) must_stop_ = true;
                gate_on_ = false;
                target_.reset();
                gate_gid_ = next_gate;
                cmd_gid_ = next_cmd;
            }
        }
        const bool fresh = gate_on_ && now - gate_time_ < timeout && now - cmd_time_ < timeout;
        if (must_stop_ || (active_ && !fresh)) {
            if (now < stop_due_) return;
            stop_due_ = now + std::chrono::milliseconds(150);
            auto r = call("stop");
            if (!r.success) { must_stop_ = true; return; }
            active_ = must_stop_ = gate_on_ = false;
            target_.reset();
            return;
        }
        if (!fresh || blocked_ || !target_) return;
        if (!active_) {
            auto r = call("enable_grasp");
            active_ = r.success;
            if (!r.success) {
                must_stop_ = r.state == "stop_unconfirmed" || r.controller != "none";
                blocked_ = true;
            }
            // Controller initialization can block for serial round trips.
            // Never execute the pre-enable target after that delay.
            target_.reset();
            cmd_time_ = Clock::now();
            return;
        }
        auto r = call("grasp", *target_);
        target_.reset();
        if (!r.success) { blocked_ = true; must_stop_ = true; }
    }
private:
    bool source_ok(const rclcpp::MessageInfo& info, const std::optional<Gid>& id, const std::string& topic) {
        if (!id) return false;
        const auto* received = info.get_rmw_message_info().publisher_gid.data;
        if (std::equal(id->begin(), id->end(), received)) return true;
        auto hex = [](const uint8_t* p) {
            static constexpr char digits[] = "0123456789abcdef";
            std::string s;
            for (size_t j=0;j<RMW_GID_STORAGE_SIZE;++j) {
                s += digits[p[j] >> 4]; s += digits[p[j] & 15];
            }
            return s;
        };
        RCLCPP_WARN_THROTTLE(n_->get_logger(), *n_->get_clock(), 5000,
            "Skye writer mismatch on %s: graph=%s message=%s", topic.c_str(),
            hex(id->data()).c_str(), hex(received).c_str());
        return false;
    }
    static bool recent(const rclcpp::MessageInfo& info) {
        const auto ns = info.get_rmw_message_info().source_timestamp;
        // VR_reader and the gripper process run on the same Orin clock.
        const auto age = std::chrono::system_clock::now().time_since_epoch() - std::chrono::nanoseconds(ns);
        return ns > 0 && age >= -timeout && age < timeout;
    }
    S::Response call(const char* op, double opening = -1.) {
        S::Request q;
        q.command = op;
        q.opening = opening;
        if (opening >= 0.) q.grasp_torque_nm = 0.35;
        auto r = control_.call(q);
        if (!r.success) RCLCPP_ERROR_THROTTLE(n_->get_logger(), *n_->get_clock(), 2000,
            "Skye %s: %s", op, r.message.c_str());
        return r;
    }
    rclcpp::Node::SharedPtr n_;
    SkyeWriterIds writers_;
    GripperControl& control_;
    std::string cmd_, gate_, feedback_;
    std::optional<Gid> gate_gid_, cmd_gid_;
    Time gate_time_{}, cmd_time_{}, graph_due_{}, stop_due_{};
    bool gate_on_ = false, active_ = false, must_stop_ = false, blocked_ = false;
    std::optional<double> target_;
    rclcpp::Subscription<Gate>::SharedPtr gate_sub_;
    rclcpp::Subscription<Target>::SharedPtr cmd_sub_;
};
} // namespace fsensors
