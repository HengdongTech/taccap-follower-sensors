#pragma once

#include <taccap/follower_gripper.hpp>
#include <taccap/force_position_controller.hpp>
#include <taccap/impedance_controller.hpp>
#include <taccap_follower_sensors/srv/gripper_command.hpp>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <thread>

namespace fsensors {
// One session per physical port. Calls (including destruction) are serialized by
// the node's executor; only latest_ accesses data shared with the SDK reader.
class GripperControl {
    using G = xense::taccap::FollowerGripper;
    using Sample = xense::taccap::MotorStatusSample;
    using Map = xense::taccap::GripperPosition;
    using Imp = xense::taccap::ImpedanceController;
    using Force = xense::taccap::ForcePositionController;
    using Clock = std::chrono::steady_clock;
    static constexpr auto freshness = std::chrono::milliseconds(350); // SDK watchdog
    static constexpr double nan = std::numeric_limits<double>::quiet_NaN();
public:
    using Service = taccap_follower_sensors::srv::GripperCommand;
    using Latest = std::function<std::optional<Sample>()>;
    using Enable = std::function<void()>;
    GripperControl(G& g, Map map, Latest latest, Enable enable)
        : g_(g), map_(map), latest_(std::move(latest)), enable_(std::move(enable)) {}

    ~GripperControl() {
        if (owned_) try { stop(); } catch (...) {
            try { g_.motor().disable(); } catch (...) {}
        }
    }

    Service::Response call(const Service::Request& q) {
        Service::Response r;
        std::optional<Sample> confirmed;
        try {
            const auto& c = q.command;
            if (c == "position" || c == "grasp") {
                if (!std::isfinite(q.opening) || q.opening < 0 || q.opening > 1)
                    throw std::invalid_argument("opening must be supplied in [0,1]");
            } else if (q.opening != -1) throw std::invalid_argument("unexpected opening");
            if (c == "grasp") {
                if (!std::isfinite(q.grasp_torque_nm) || q.grasp_torque_nm <= 0)
                    throw std::invalid_argument("grasp requires positive finite grasp_torque_nm");
            } else if (q.grasp_torque_nm != 0 || q.grip)
                throw std::invalid_argument("torque and grip are only used by grasp");

            if (c == "status") {
                r.message = "snapshot";
            } else if (c == "stop") {
                confirmed = stop();
                r.message = "motor disabled (read back)";
            } else if (c == "enable_position" || c == "enable_grasp") {
                arm(c == "enable_grasp");
                r.message = "controller enabled";
            } else if (c == "position" || c == "grasp" || c == "hold" || c == "release") {
                if (!imp_ && !force_) throw std::logic_error("enable a controller first");
                if ((c == "position" && !imp_) || (c == "grasp" && !force_))
                    throw std::logic_error("wrong controller; stop before changing mode");
                const double actual = ready();
                if (c == "position") imp_->set_target(q.opening);
                else if (c == "grasp") force_->set_target(q.opening, q.grasp_torque_nm, q.grip);
                else if (force_) {
                    if (c == "hold") force_->hold_position(); else force_->release();
                } else imp_->set_target(c == "hold" ? actual : 1.0);
                r.message = "submitted; check actual_opening and state";
            } else throw std::invalid_argument("unknown command: " + c);
            r.success = true;
        } catch (const std::exception& e) { r.success = false; r.message = e.what(); }
        snapshot(r, confirmed ? confirmed : latest_());
        return r;
    }

private:
    static bool enabled(const Sample& s) {
        return s.status & xense::taccap::protocol::MotorStatusBit::Enabled;
    }
    bool valid(const std::optional<Sample>& s) const {
        return s && Clock::now() - s->host_time <= freshness && std::isfinite(s->actual_pos)
               && map_.valid() && !(s->monitor_version &&
                   (s->raw.monitor_flags & xense::taccap::protocol::MotorMonitorFlag::CommStale));
    }
    static void healthy(const Sample& s) {
        // Stalled is expected for a force-limited grasp. The other protection
        // bits and the current firmware fault code block new motion.
        if ((s.status & 0x0ffa) || s.fault_code)
            throw std::runtime_error("motor reports a fault; inspect motor/status");
    }
    template<class S>
    static void control_state(Service::Response& r, const S& snap) {
        r.state = to_string(snap.state);
        r.target_opening = snap.target_position;
        r.fault_reason = snap.fault_reason;
    }
    void snapshot(Service::Response& r, const std::optional<Sample>& s) const {
        r.controller = imp_ ? "impedance" : force_ ? "force_position" : "none";
        r.state = owned_ ? "stop_unconfirmed" : "idle";
        r.feedback_valid = valid(s);
        r.actual_opening = r.feedback_valid ? map_.to_position(s->actual_pos) : nan;
        r.motor_enabled = s && enabled(*s);
        r.target_opening = nan;
        if (imp_) control_state(r, imp_->snapshot());
        if (force_) {
            const auto snap = force_->snapshot();
            control_state(r, snap);
            r.holding = snap.holding;
            r.arrived = snap.arrived;
        }
    }
    double ready() const {
        const auto s = latest_();
        if (!valid(s) || !enabled(*s))
            throw std::runtime_error("no fresh enabled motor feedback; check status");
        healthy(*s);
        Service::Response r;
        snapshot(r, s);
        if (r.state == "fault" || !r.fault_reason.empty())
            throw std::runtime_error("controller fault: " + r.fault_reason);
        return r.actual_opening;
    }
    void arm(bool force) {
        namespace sdk = xense::taccap;
        if (owned_) {
            if ((force && force_) || (!force && imp_)) { ready(); return; }
            throw std::logic_error("stop and confirm disabled before changing controller");
        }
        const auto s = latest_();
        if (!valid(s)) throw std::runtime_error("fresh calibrated motor feedback required");
        healthy(*s);
        if (enabled(*s)) throw std::runtime_error("motor already enabled outside this session");
        const auto spec = g_.motor().get_spec();
        try {
            if (force) {
                force_ = std::make_unique<Force>(g_, sdk::ForcePositionConfig::for_spec(spec));
                owned_ = true;
                force_->start();
            } else {
                imp_ = std::make_unique<Imp>(g_, sdk::ImpedanceConfig::for_spec(spec));
                owned_ = true;
                imp_->start();
            }
            // Startup makes several firmware queries; recheck the fresh stream
            // and the SDK state before energizing, not just before start().
            const auto before_enable = latest_();
            if (!valid(before_enable) || enabled(*before_enable))
                throw std::runtime_error("motor feedback changed during controller startup");
            healthy(*before_enable);
            Service::Response initial;
            snapshot(initial, before_enable);
            if (initial.state == "fault" || !initial.fault_reason.empty())
                throw std::runtime_error("controller startup fault: " + initial.fault_reason);
            enable_();
            const auto deadline = Clock::now() + freshness;
            do {
                const auto sample = latest_();
                if (valid(sample) && enabled(*sample)) { ready(); return; }
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
            } while (Clock::now() < deadline);
            throw std::runtime_error("enable not confirmed by motor feedback");
        } catch (const std::exception& e) {
            if (owned_) try { stop(); } catch (const std::exception& cleanup) {
                throw std::runtime_error(std::string(e.what()) + "; stop unconfirmed: " + cleanup.what());
            }
            throw;
        }
    }
    Sample stop() {
        // Both controller destructors stop their loop, zero torque and disable.
        // Their disable may fail silently; verify AFTER they release the wire.
        const bool had_loop = imp_ || force_;
        owned_ = true;
        imp_.reset();
        force_.reset();
        if (!had_loop) g_.motor().disable(); // explicit stop, or retry after failure
        for (int i = 0; i < 3; ++i) {
            const auto s = g_.motor().read_status();
            if (!(s.monitor_version && (s.raw.monitor_flags &
                    xense::taccap::protocol::MotorMonitorFlag::CommStale)) && !enabled(s)) {
                owned_ = false;
                return s;
            }
            if (i == 0) g_.motor().disable();
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        throw std::runtime_error("motor disable not confirmed; retry stop");
    }
    G& g_;
    Map map_;
    Latest latest_;
    Enable enable_;
    bool owned_ = false;
    std::unique_ptr<Imp> imp_;
    std::unique_ptr<Force> force_;
};
} // namespace fsensors
