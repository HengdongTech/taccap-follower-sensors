#include "gripper_control.hpp"
#include "fake_follower.hpp"
#include <mutex>

namespace {
using Session = fsensors::GripperControl;
using namespace std::chrono_literals;
namespace sdk = xense::taccap;
namespace sim = taccap_test;
constexpr auto enabled = sdk::protocol::MotorStatusBit::Enabled;

class ControlTest : public ::testing::Test {
protected:
    sim::Pty pty;
    sim::FakeFollower fw{pty};
    std::mutex mu;
    std::optional<sdk::MotorStatusSample> latest;
    std::unique_ptr<sdk::FollowerGripper> g;
    std::unique_ptr<Session> ctl;
    bool reject_enable = false;
    unsigned enables = 0, disable_baseline = 0;
    void SetUp() override {
        g = sim::open_follower(pty);
        g->motor().on_status([this](const sdk::MotorStatusSample& s) {
            std::lock_guard<std::mutex> l(mu);
            latest = s;
        });
        g->start_streaming(50);
        ASSERT_TRUE(sim::wait_for([this] {
            std::lock_guard<std::mutex> l(mu); return latest.has_value();
        }, 1s));
        ctl = std::make_unique<Session>(*g, g->position_map(), [this] {
            std::lock_guard<std::mutex> l(mu);
            auto s = latest;
            // Vendor PTY models control submissions and disable but not enable.
            if (s && enables && disable_baseline == fw.disable_count()) s->status |= enabled;
            return s;
        }, [this] {
            if (reject_enable) return g->motor().enable();  // real transport NACK
            ++enables;
            disable_baseline = fw.disable_count();
        });
    }
    Session::Service::Response call(std::string name = "status", double opening = -1,
                                    double budget = 0., bool grip = false) {
        Session::Service::Request q;
        q.command = name;
        q.opening = opening;
        q.grasp_torque_nm = budget;
        q.grip = grip;
        return ctl->call(q);
    }
};

TEST_F(ControlTest, IdleAndInvalidRequestsDoNotWriteMotor) {
    EXPECT_EQ(Session::Service::Request().command, "status");
    const auto r = call();
    ASSERT_TRUE(r.success && r.feedback_valid);
    EXPECT_FALSE(r.motor_enabled);
    EXPECT_TRUE(std::isnan(r.target_opening));
    for (auto cmd : {"hold", "release", "position", "grasp", "typo"}) EXPECT_FALSE(call(cmd).success);
    EXPECT_FALSE(call("position", 0.5).success);
    EXPECT_FALSE(call("enable_position", 0.2).success);
    ctl.reset();
    EXPECT_EQ(enables, 0u);
    EXPECT_EQ(fw.disable_count(), 0u);
    EXPECT_EQ(fw.submit_count(), 0u);
}

TEST_F(ControlTest, BothControllersUseOriginalStreamAndKeepModesExclusive) {
    const auto starts = fw.stream_start_attempts();
    for (bool force : {false, true}) {
        const auto cmd = force ? "enable_grasp" : "enable_position";
        const auto arm = call(cmd);
        ASSERT_TRUE(arm.success) << arm.message;
        ASSERT_TRUE(arm.motor_enabled);
        EXPECT_NEAR(arm.target_opening, arm.actual_opening, 1e-4);
        EXPECT_TRUE(call(cmd).success);
        EXPECT_FALSE(call(force ? "enable_position" : "enable_grasp").success);
        EXPECT_FALSE(call("position", 1.1).success);
        EXPECT_FALSE(call("position", NAN).success);
        EXPECT_FALSE(call("position", 0.4, 0.3).success);
        EXPECT_FALSE(call("grasp", 0.4, 1000, true).success);
        EXPECT_FALSE(call("grasp", 0.4, INFINITY).success);
        auto move = force ? call("grasp", 0.4, 0.35, true) : call("position", 0.4);
        ASSERT_TRUE(move.success) << move.message;
        EXPECT_TRUE(sim::wait_for([&]{return std::abs(call().target_opening - 0.4) < 1e-4;}, 500ms));
        ASSERT_TRUE(call("hold").success);
        EXPECT_TRUE(sim::wait_for([&]{auto s = call(); return std::abs(s.target_opening - s.actual_opening) < 1e-4;}, 500ms));
        ASSERT_TRUE(call("release").success);
        EXPECT_TRUE(sim::wait_for([&]{return call().target_opening == 1.;}, 500ms));
        const auto stop = call("stop");
        ASSERT_TRUE(stop.success) << stop.message;
        EXPECT_FALSE(stop.motor_enabled);
        EXPECT_EQ(call().controller, "none");
        EXPECT_TRUE(g->is_streaming());
    }
    EXPECT_EQ(enables, 2u);
    EXPECT_EQ(starts, fw.stream_start_attempts());
    EXPECT_GT(fw.submit_count(), 0u);
    EXPECT_EQ(fw.config_writes(), 0u);
}

TEST_F(ControlTest, RejectedEnableCleansUpAndCanRetry) {
    reject_enable = true;
    const auto r = call("enable_position");
    EXPECT_FALSE(r.success);
    EXPECT_EQ(r.controller, "none");
    EXPECT_GT(fw.disable_count(), 0u);
    reject_enable = false;
    ASSERT_TRUE(call("enable_position").success);
    ctl.reset();
    EXPECT_GE(fw.disable_count(), 2u);
    EXPECT_TRUE(g->is_streaming());
}

TEST_F(ControlTest, StaleAndFaultedTelemetryRejectMotion) {
    fw.freeze_stream(true);
    ASSERT_TRUE(sim::wait_for([&]{return !call().feedback_valid;}, 1s));
    EXPECT_FALSE(call("enable_position").success);
    EXPECT_EQ(enables, 0u);
    fw.freeze_stream(false);
    ASSERT_TRUE(sim::wait_for([&]{return call().feedback_valid;}, 1s));
    ASSERT_TRUE(call("enable_grasp").success);
    fw.set_status_word(sdk::protocol::MotorStatusBit::Fault);
    ASSERT_TRUE(sim::wait_for([&]{return call().state == "fault";}, 1s));
    EXPECT_FALSE(call("grasp", 0.4, 0.35, true).success);
    EXPECT_TRUE(call("stop").success);
}

TEST_F(ControlTest, UnconfirmedStopBlocksRearmUntilReadback) {
    ASSERT_TRUE(call("enable_position").success);
    fw.set_status_word(enabled); // emulate stuck hardware ignoring disable
    const auto r = call("stop");
    EXPECT_FALSE(r.success);
    EXPECT_EQ(r.state, "stop_unconfirmed");
    EXPECT_FALSE(call("enable_grasp").success);
    fw.set_status_word(0);
    EXPECT_TRUE(call("stop").success);
}
} // namespace
