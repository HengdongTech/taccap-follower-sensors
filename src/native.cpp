#include "sources.hpp"
#include "gripper_control.hpp"
#include "skye_hand.hpp"
#ifdef TACCAP_HAS_UVC
#include "wrist_uvc.hpp"
#include <filesystem>
#include <fstream>
#endif

#include <taccap/follower_gripper.hpp>
#include <taccap/protocol/codec.hpp>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/magnetic_field.hpp>
#include <sensor_msgs/msg/temperature.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <std_msgs/msg/int32_multi_array.hpp>
#include <std_msgs/msg/header.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <exception>
#include <iterator>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

namespace fsensors {
namespace {
namespace sdk = xense::taccap;
namespace wire = xense::taccap::protocol;
using Clock = std::chrono::steady_clock;
using Ns = std::chrono::nanoseconds;
using namespace std::chrono_literals;
using Header = std_msgs::msg::Header;
using Array = diagnostic_msgs::msg::DiagnosticArray;
using Status = diagnostic_msgs::msg::DiagnosticStatus;
using Image = sensor_msgs::msg::Image;
using Imu = sensor_msgs::msg::Imu;
using Joint = sensor_msgs::msg::JointState;
using Mag = sensor_msgs::msg::MagneticField;
using Temp = sensor_msgs::msg::Temperature;
using Opening = std_msgs::msg::Float64;
template <class T> using Pub = typename rclcpp::Publisher<T>::SharedPtr;

void field(Status& s, std::string key, std::string value) {
    diagnostic_msgs::msg::KeyValue kv;
    kv.key = std::move(key);
    kv.value = std::move(value);
    s.values.emplace_back(std::move(kv));
}

template <class T>
void number(Status& s, const char* key, T value) {
    field(s, key, std::to_string(value));
}

template <std::size_t N>
std::string bounded_name(const char (&name)[N]) {
    return std::string(name, std::find(name, name + N, '\0'));
}

void xyz(geometry_msgs::msg::Vector3& out, const std::array<float, 3>& in,
         double scale = 1.0) {
    out.x = in[0] * scale;
    out.y = in[1] * scale;
    out.z = in[2] * scale;
}

// Each SDK callback owns this state, never the Source or the hardware handle.
// Neither publishing nor check() takes a lock needed to stop/join SDK workers.
struct Outputs {
    enum Stream : std::size_t { IMU, MOTOR, WRIST, COUNT };

    rclcpp::Clock::SharedPtr clock;
    const std::string ns, prefix, serial;
    const sdk::GripperPosition position_map;
    const Ns image_period, mcu_timeout;
    Pub<Imu> imu;
    Pub<Mag> mag;
    Pub<Temp> imu_temp, motor_temp;
    Pub<Joint> joint;
    Pub<Opening> opening;
    Pub<std_msgs::msg::Float32MultiArray> skye_feedback;
    Pub<std_msgs::msg::Int32MultiArray> skye_error;
    Pub<Array> status, key, error, info;
    Pub<Image> image;

    std::atomic<bool> closing{false};
    std::mutex health_mu;
    std::exception_ptr failure;
    const char* failed_topic = "";
    std::array<std::optional<Clock::time_point>, COUNT> last{};
    std::optional<sdk::MotorStatusSample> latest_motor;
    std::optional<Clock::time_point> next_image;  // camera worker only
    Clock::time_point started{};                 // initialized before factory returns

    Outputs(const rclcpp::Node::SharedPtr& node, const Device& d, const Options& o,
            const std::string& sn, const sdk::GripperPosition& map, int image_hz)
        : clock(node->get_clock()), ns(node->get_namespace()), prefix(d.side + "_taccap_"),
          serial(sn), position_map(map), image_period(Ns(1s) / image_hz),
          mcu_timeout(std::max(Ns(3s), Ns(4s) / o.mcu_hz)) {
        const auto sensor = rclcpp::QoS(5).best_effort();
        const auto event = rclcpp::QoS(32).reliable();
        imu = node->create_publisher<Imu>("imu/data_raw", sensor);
        mag = node->create_publisher<Mag>("imu/mag", sensor);
        imu_temp = node->create_publisher<Temp>("imu/temperature", sensor);
        joint = node->create_publisher<Joint>("motor/joint_state", sensor);
        opening = node->create_publisher<Opening>("motor/opening", sensor);
        if (o.skye_teleop) {
            const auto topic = "/" + o.apex_namespace + "/info/gripper_feedback_" + (d.side=="left" ? "L" : "R");
            if (node->count_publishers(topic))
                throw std::runtime_error(topic + ": already has a gripper feedback publisher");
            skye_feedback = node->create_publisher<std_msgs::msg::Float32MultiArray>(topic, 5);
            skye_error = node->create_publisher<std_msgs::msg::Int32MultiArray>(topic+"_err", 5);
        }
        motor_temp = node->create_publisher<Temp>("motor/temperature", sensor);
        status = node->create_publisher<Array>("motor/status", sensor);
        key = node->create_publisher<Array>("key", event);
        error = node->create_publisher<Array>("sensor_error", event);
        info = node->create_publisher<Array>("info", rclcpp::QoS(1).reliable().transient_local());
        if (o.wrist)
            image = node->create_publisher<Image>("wrist/image_raw", rclcpp::QoS(1).best_effort());
    }

    Header header(Clock::time_point host_time, const char* frame) const {
        const auto ros_now = clock->now();
        const auto age = std::max(Ns::zero(), std::chrono::duration_cast<Ns>(Clock::now() - host_time));
        Header h;
        // A simulated ROS clock can still be at epoch zero before the first /clock.
        h.stamp = rclcpp::Time(std::max<std::int64_t>(0, ros_now.nanoseconds() - age.count()),
                               ros_now.get_clock_type());
        h.frame_id = prefix + frame;
        return h;
    }

    Status diagnostic(const char* topic, std::uint8_t level, const char* text) const {
        Status s;
        s.name = ns + "/" + topic;
        s.hardware_id = serial;
        s.level = level;
        s.message = text;
        return s;
    }

    static void send(const Pub<Array>& pub, Header h, Status s) {
        Array msg;
        msg.header = std::move(h);
        msg.status.emplace_back(std::move(s));
        pub->publish(msg);
    }

    void received(Stream stream, Clock::time_point host_time) {
        std::lock_guard<std::mutex> lock(health_mu);
        last[stream] = host_time;
    }

    void check() {
        std::lock_guard<std::mutex> lock(health_mu);
        if (failure) {
            try { std::rethrow_exception(failure); }
            catch (const std::exception& e) {
                throw std::runtime_error(ns + "/" + failed_topic + ": " + e.what());
            } catch (...) {
                throw std::runtime_error(ns + "/" + failed_topic + ": unknown callback exception");
            }
        }
        const auto now = Clock::now();
        auto require = [&](Stream stream, const char* topic, Ns timeout) {
            const auto& t = last[stream];
            if (now - t.value_or(started) > timeout)
                throw std::runtime_error(ns + "/" + topic + (t ? ": stale samples" : ": no samples"));
        };
        require(IMU, "imu/data_raw", mcu_timeout);
        require(MOTOR, "motor/joint_state", mcu_timeout);
        if (image)
            require(WRIST, "wrist/image_raw", last[WRIST] ? std::max(Ns(5s), 4 * image_period) : Ns(10s));
    }

    void on_imu(const sdk::ImuSample& s) {
        Imu m;
        m.header = header(s.host_time, "imu_link");
        m.orientation_covariance[0] = -1;
        if (s.valid_flag & wire::ImuValid::Accel) xyz(m.linear_acceleration, s.accel_mps2);
        else m.linear_acceleration_covariance[0] = -1;
        if (s.valid_flag & wire::ImuValid::Gyro) xyz(m.angular_velocity, s.gyro_radps);
        else m.angular_velocity_covariance[0] = -1;
        imu->publish(m);
        if (s.valid_flag & wire::ImuValid::Mag) {
            Mag v;
            v.header = m.header;
            xyz(v.magnetic_field, s.mag_uT, 1e-6);
            mag->publish(v);
        }
        if (s.valid_flag & wire::ImuValid::Temp) {
            Temp t;
            t.header = m.header;
            t.temperature = s.temperature_c;
            imu_temp->publish(t);
        }
        received(IMU, s.host_time);
    }

    void on_motor(const sdk::MotorStatusSample& s) {
        Joint j;
        j.header = header(s.host_time, "motor_link");
        j.name = {prefix + "motor_shaft_joint"};
        j.position = {s.actual_pos};
        j.velocity = {s.actual_vel};
        j.effort = {s.actual_torque};
        joint->publish(j);
        if (position_map.valid() && std::isfinite(s.actual_pos)) {
            Opening o;
            o.data = position_map.to_position(s.actual_pos);
            opening->publish(o);
        }
        Temp t;
        t.header = j.header;
        t.temperature = s.motor_temp_c;
        motor_temp->publish(t);

        static constexpr const char* bit_names[] = {
            "enabled", "fault", "stalled", "over_temp", "over_current", "over_volt",
            "under_volt", "encoder_error", "driver_fault", "position_init_error",
            "hardware_id_error", "encoder_uncalibrated"};
        const bool active_fault = (s.status & 0x0ffe) || s.fault_code;
        const bool stale = s.monitor_version && (s.raw.monitor_flags & wire::MotorMonitorFlag::CommStale);
        if (skye_feedback) {
            const bool valid = !stale && position_map.valid() && std::isfinite(s.actual_pos) &&
                std::isfinite(s.actual_vel) && std::isfinite(s.actual_torque) &&
                Clock::now()-s.host_time < std::chrono::milliseconds(350);
            if (valid) {
                std_msgs::msg::Float32MultiArray fb;
                fb.data = {1.f-position_map.to_position(s.actual_pos), position_map.to_grip_frame(s.actual_vel),
                    position_map.to_grip_frame(s.actual_torque), std::numeric_limits<float>::quiet_NaN(), s.motor_temp_c};
                skye_feedback->publish(fb);
            }
            std_msgs::msg::Int32MultiArray err;
            err.data = {!valid ? -1 : s.fault_code ? static_cast<int32_t>(s.fault_code) : (s.status & 0x0ffa)};
            skye_error->publish(err);
        }
        auto d = diagnostic("motor/status", active_fault ? Status::ERROR : stale ? Status::STALE : Status::OK,
                            active_fault ? "Motor fault or protection active" : stale ? "Motor feedback stale" :
                            (s.status & wire::MotorStatusBit::Enabled) ? "Motor enabled" : "Motor disabled");
        number(d, "status", s.status);
        for (std::size_t i = 0; i < std::size(bit_names); ++i)
            number(d, bit_names[i], (s.status >> i) & 1);
        number(d, "control_mode", s.control_mode);
        number(d, "monitor_version", s.monitor_version);  // 0: legacy status without monitor extension
        number(d, "monitor_flags", s.raw.monitor_flags);
        number(d, "monitor_reserved", s.monitor_reserved);
        number(d, "fault_code", s.fault_code);
        number(d, "latched_fault_code", s.latched_fault_code);
        number(d, "stop_reason", s.stop_reason);
        number(d, "stop_fault_code", s.raw.stop_fault_code);
        send(status, std::move(j.header), std::move(d));
        std::lock_guard<std::mutex> lock(health_mu);
        latest_motor = s;
        last[MOTOR] = s.host_time;
    }

    void on_key(const sdk::KeySample& s) {
        auto d = diagnostic("key", Status::OK, "Key event");
        number(d, "key_id", s.key_id);
        number(d, "key_state", s.key_state);
        send(key, header(s.host_time, "base_link"), std::move(d));
    }

    void on_error(const sdk::SensorErrorSample& s) {
        const bool failed = s.error_code != wire::SensorErrCode::None;
        auto d = diagnostic("sensor_error", failed ? Status::ERROR : Status::OK,
                            failed ? "Sensor error" : "Sensor recovered");
        number(d, "sensor_id", s.sensor_id);
        number(d, "error_code", s.error_code);
        number(d, "error_count", s.error_count);
        number(d, "mcu_timestamp_ms", s.mcu_timestamp_ms);
        send(error, header(s.host_time, "base_link"), std::move(d));
    }

    void on_image(const sdk::CameraFrame& s) {
        // At the camera's native 30 fps every real frame counts. Applying a second
        // 30 Hz wall-time filter would discard frames arriving slightly early.
        if (image_period > Ns(1s) / 30 && next_image && s.host_time < *next_image) return;
        // Keep phase across ordinary frame jitter; discard missed slots after a stall.
        next_image = std::max(next_image.value_or(s.host_time), s.host_time - image_period / 2)
                     + image_period;
        const auto& mat = s.image;
        if (mat.empty() || mat.dims != 2 || mat.type() != CV_8UC3 ||
            static_cast<unsigned>(mat.cols) > std::numeric_limits<std::uint32_t>::max() / 3)
            throw std::runtime_error("SDK camera returned an invalid BGR8 frame");
        auto m = std::make_unique<Image>();
        m->header = header(s.host_time, "camera_optical_link");
        m->height = mat.rows;
        m->width = mat.cols;
        m->encoding = "bgr8";
        m->is_bigendian = 0;
        m->step = m->width * 3;
        const auto bytes = static_cast<std::size_t>(m->step) * m->height;
        m->data.resize(bytes);
        if (mat.isContinuous()) std::memcpy(m->data.data(), mat.data, bytes);
        else for (int row = 0; row < mat.rows; ++row)
            std::memcpy(m->data.data() + static_cast<std::size_t>(row) * m->step, mat.ptr(row), m->step);
        image->publish(std::move(m));
        received(WRIST, s.host_time);
    }
};

// SDK wrappers may swallow exceptions. Latch the original failure for the
// supervisor; never allow publishing failures to unwind an SDK worker.
template <class T>
auto guarded(std::shared_ptr<Outputs> out, const char* topic, void (Outputs::*fn)(const T&)) {
    return [out = std::move(out), topic, fn](const T& s) noexcept {
        if (out->closing.load()) return;
        try { ((*out).*fn)(s); }
        catch (...) {
            std::lock_guard<std::mutex> lock(out->health_mu);
            if (!out->failure) {
                out->failed_topic = topic;
                out->failure = std::current_exception();
            }
        }
    };
}

class Native final : public Source {
public:
    explicit Native(const sdk::FollowerGripper::Config& cfg) : gripper_(cfg) {}

    void start(const rclcpp::Node::SharedPtr& node, const Device& dev, const Options& o) {
        const auto& serial = gripper_.firmware_sn();
        if (!dev.sn.empty() && serial != dev.sn)
            throw std::runtime_error(dev.mcu + ": expected serial " + dev.sn + ", got '" + serial + "'");
        const auto cal = gripper_.get_gripper_config();
        const bool finite_cal = std::isfinite(cal.min_open_rad) && std::isfinite(cal.max_open_rad);
        const auto map = finite_cal ? sdk::GripperPosition(cal) : sdk::GripperPosition();
        out_ = std::make_shared<Outputs>(node, dev, o, serial, map, std::clamp(o.image_hz, 1, 30));
        auto d = out_->diagnostic("info", map.valid() ? Status::OK : Status::WARN,
                                  map.valid() ? "Follower identity" : "Uncalibrated; opening unavailable");
        field(d, "serial", serial);
        const auto fw = gripper_.firmware_version();
        field(d, "fw", fw ? wire::version_string(*fw) : "unknown");
        if (fw) number(d, "fw_build", fw->build);
        try {
            const auto model = gripper_.motor().get_model();
            field(d, "model", bounded_name(model.name));
            number(d, "model_from_flash", model.from_flash);
        } catch (const sdk::ProtocolError&) {
            // Older followers have the spec table but not the model-record command.
            field(d, "model", bounded_name(gripper_.motor().get_spec().name));
        }
        field(d, "side", dev.side);
        field(d, "mcu_device", dev.mcu);
        if (o.wrist) field(d, "wrist_device", dev.wrist);
        for (const auto& finger : dev.fingers) field(d, "tactile_" + finger.first + "_serial", finger.second);
        number(d, "calibration_valid", map.valid());
        number(d, "calibration_flags", cal.flags);
        number(d, "reverse", (cal.flags & wire::GripperConfigFlag::Reverse) != 0);
        number(d, "min_open_rad", cal.min_open_rad);
        number(d, "max_open_rad", cal.max_open_rad);

        gripper_.imu().on_data(guarded(out_, "imu/data_raw", &Outputs::on_imu));
        gripper_.motor().on_status(guarded(out_, "motor/status", &Outputs::on_motor));
        gripper_.key().on_event(guarded(out_, "key", &Outputs::on_key));
        gripper_.sensor_errors().on_report(guarded(out_, "sensor_error", &Outputs::on_error));
        gripper_.start_streaming(o.mcu_hz, o.mcu_hz);
        if (o.control || o.skye_teleop) {
            control_ = std::make_unique<GripperControl>(gripper_, map, [out = out_] {
                std::lock_guard<std::mutex> lock(out->health_mu);
                return out->latest_motor;
            }, [this] { gripper_.motor().enable(); });
            // GSPS bring-up takes seconds. Do not advertise a service that
            // queues commands while the executor cannot process them yet.
            expose_control_ = [this, node, teleop = o.skye_teleop, root = "/" + o.apex_namespace, side = dev.side] {
                if (teleop) {
                    skye_ = std::make_unique<SkyeHand>(node, *control_, root, side=="left" ? "L" : "R");
                    return;
                }
                using S = GripperControl::Service;
                command_ = node->create_service<S>("control/command",
                    [this](S::Request::SharedPtr q, S::Response::SharedPtr r) {
                        *r = control_->call(*q);
                    });
            };
        }
        if (const int bytes = o.wrist_uvc_bytes(dev.side); bytes > 0) {
#ifdef TACCAP_HAS_UVC
            namespace fs = std::filesystem;
            const auto v = fs::canonical(dev.wrist).filename();
            const auto usb = fs::canonical(fs::path("/sys/class/video4linux") / v / "device").parent_path();
            std::string xc;
            std::ifstream(usb / "serial") >> xc;
            if (xc.rfind("XC", 0) != 0) throw std::runtime_error("cannot identify paired XC serial");
            // GSPS briefly unbinds itself while reading calibration, then opens
            // its old video index. Keep the wrist's V4L2 index occupied until
            // all GSPS streams are running so they cannot inherit that index.
            open_xc_ = [this, node, xc, bytes, label = dev.side == "left" ? "Left" : "Right"] {
                uvc_ = std::make_unique<WristUvc>(xc, bytes);
                RCLCPP_INFO(node->get_logger(), "%s XC %s libuvc: probe %u, requested %d bytes/microframe",
                            label, xc.c_str(), uvc_->advertised, bytes);
                xc_thread_ = std::thread([this] {
                    try {
                        std::optional<uint32_t> last;
                        while (!out_->closing.load()) {
                            sdk::CameraFrame f{};
                            uint32_t seq = 0;
                            if (uvc_->read(f.image, seq, f.host_time) != WristUvc::Result::image) continue;
                            if (last && *last == seq) continue;
                            last = seq;
                            f.frame_index = seq;
                            out_->on_image(f);
                        }
                    } catch (...) {
                        std::lock_guard<std::mutex> lock(out_->health_mu);
                        out_->failure = std::current_exception();
                        out_->failed_topic = "wrist/image_raw";
                    }
                });
            };
#else
            throw std::runtime_error("right_wrist_uvc_bytes requires a build with libuvc");
#endif
        } else if (o.wrist) {
            gripper_.wrist_camera().start(guarded(out_, "wrist/image_raw", &Outputs::on_image));
        }
        out_->started = Clock::now();
        Outputs::send(out_->info, out_->header(out_->started, "base_link"), std::move(d));
    }

    ~Native() override {
        command_.reset();
        skye_.reset();
        control_.reset(); // stop an owned controller before closing transport or waiting for cameras
        if (out_) out_->closing.store(true);
#ifdef TACCAP_HAS_UVC
        if (xc_thread_.joinable()) xc_thread_.join();
        uvc_.reset();
#endif
        // close() stops streaming, releases the camera, joins transport workers,
        // and then drops all subscriptions. This also covers partial registration.
        gripper_.close();
    }

    void check() override {
        out_->check();
        if (skye_) skye_->check();
    }
    void finish_start() override {
#ifdef TACCAP_HAS_UVC
        if (open_xc_) {
            open_xc_();
            open_xc_ = {};
            out_->started = Clock::now();
        }
#endif
        if (expose_control_) {
            expose_control_();
            expose_control_ = {};
        }
    }

private:
#ifdef TACCAP_HAS_UVC
    std::function<void()> open_xc_;
    std::unique_ptr<WristUvc> uvc_;
    std::thread xc_thread_;
#endif
    std::shared_ptr<Outputs> out_;
    sdk::FollowerGripper gripper_;
    std::unique_ptr<GripperControl> control_;
    std::unique_ptr<SkyeHand> skye_;
    std::function<void()> expose_control_;
    rclcpp::Service<GripperControl::Service>::SharedPtr command_;
};
}  // namespace

std::unique_ptr<Source> start_native(rclcpp::Node::SharedPtr node, const Device& dev,
                                     const Options& o) {
    if (!node || dev.mcu.empty() || (o.wrist && dev.wrist.empty()))
        throw std::invalid_argument("native source needs a node, MCU path and enabled wrist path");
    if (o.mcu_hz < 1 || o.mcu_hz > 100 || (o.wrist && o.image_hz < 1))
        throw std::invalid_argument("native source needs mcu_hz in [1,100] and positive wrist image_hz");
    sdk::FollowerGripper::Config cfg;
    cfg.mcu_device = dev.mcu;
    cfg.open_cameras = o.wrist && !o.wrist_uvc_bytes(dev.side);
    cfg.wrist_video = cfg.open_cameras ? dev.wrist : "";
    cfg.wrist_color_mode = sdk::ColorMode::Bgr;
    cfg.wrist_cam_extra.fps = 30;
    auto source = std::make_unique<Native>(cfg);
    // Two-phase initialization: the closing destructor is already active
    // before installing the first callback or starting either stream.
    source->start(node, dev, o);
    return source;
}
}  // namespace fsensors
