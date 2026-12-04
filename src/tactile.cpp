#include <pybind11/embed.h>
#include <pybind11/numpy.h>

#include "sources.hpp"

#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/header.hpp>

#include <array>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstring>
#include <limits>
#include <mutex>
#include <set>
#include <stdexcept>
#include <thread>
#include <type_traits>

namespace fsensors {
namespace {
namespace py = pybind11;
using Clock = std::chrono::steady_clock;
using Header = std_msgs::msg::Header;
using Image = sensor_msgs::msg::Image;
using Wrench = geometry_msgs::msg::WrenchStamped;
using ImagePub = rclcpp::Publisher<Image>::SharedPtr;
using WrenchPub = rclcpp::Publisher<Wrench>::SharedPtr;

struct Finger {
    rclcpp::Node::SharedPtr node;
    std::string serial, frame;
    ImagePub raw, rect, difference, depth, flow, field;
    WrenchPub wrench;
    Clock::time_point next{};
    int empty = 0;
    bool sampled = false;
    bool capture_clock = false;
    std::vector<uint8_t> previous_raw;
    double capture_seconds = -1;

    Finger(const Rig& rig, const std::string& finger, const std::string& sn, bool infer)
        : node(rig.first), serial(sn) {
        const auto root = "tactile_" + finger;
        frame = rig.second.side + "_taccap_" + root + "_optical_frame";
        const auto qos = rclcpp::QoS(1).best_effort().durability_volatile();
        const auto image = [&](const char* leaf) {
            return node->create_publisher<Image>(root + "/" + leaf, qos);
        };
        raw = image("image_raw");
        rect = image("image_rect");
        difference = image("image_difference");
        if (infer) {
            depth = image("depth");
            flow = image("flow");
            field = image("force_field");
            wrench = node->create_publisher<Wrench>(root + "/wrench", qos);
        }
    }
};

// Keep native orientation and pack strided arrays. ROS owns the payload,
// so the SDK can reuse its buffers as soon as the next acquisition begins.
template<typename T, int Channels>
Image packed(py::handle value, const Header& header, const char* encoding) {
    if constexpr (std::is_same_v<T, uint8_t>) {
        if (!py::array_t<T>::check_(value))
            throw std::runtime_error("expected a uint8 BGR array");
    }
    using Packed = py::array_t<T, py::array::c_style | py::array::forcecast>;
    const auto a = Packed::ensure(value);
    if (!a || !((Channels == 1 && a.ndim() == 2) ||
                (a.ndim() == 3 && a.shape(2) == Channels)))
        throw std::runtime_error(std::string("invalid SDK array shape for ") + encoding);
    const auto h = a.shape(0), w = a.shape(1);
    constexpr auto max = std::numeric_limits<uint32_t>::max();
    if (h <= 0 || w <= 0 || static_cast<uint64_t>(h) > max ||
        static_cast<uint64_t>(w) > max / (Channels * sizeof(T)))
        throw std::runtime_error(std::string("invalid SDK image dimensions for ") + encoding);

    Image msg;
    msg.header = header;
    msg.height = static_cast<uint32_t>(h);
    msg.width = static_cast<uint32_t>(w);
    msg.encoding = encoding;
    const uint16_t endian_probe = 1;
    msg.is_bigendian = sizeof(T) > 1 && *reinterpret_cast<const unsigned char*>(&endian_probe) == 0;
    msg.step = static_cast<uint32_t>(w * Channels * sizeof(T));
    msg.data.resize(static_cast<size_t>(a.nbytes()));
    const auto* src = static_cast<const uint8_t*>(static_cast<const void*>(a.data()));
    if constexpr (std::is_same_v<T, float> && Channels == 1) {
        // SDK depth is mm, ROS depth is m. Neither byte buffer needs to be aligned.
        for (size_t i = 0; i < msg.data.size(); i += sizeof(float)) {
            float v;
            std::memcpy(&v, src + i, sizeof(v));
            v *= 0.001f;
            std::memcpy(msg.data.data() + i, &v, sizeof(v));
        }
    } else {
        std::memcpy(msg.data.data(), src, msg.data.size());
    }
    return msg;
}

Wrench resultant(py::handle value, const Header& header) {
    const auto a = py::array_t<double, py::array::c_style | py::array::forcecast>::ensure(value);
    std::array<double, 6> v;
    if (!a || a.size() != static_cast<py::ssize_t>(v.size()))
        throw std::runtime_error("ForceResultant: expected Fx,Fy,Fz,Mx,My,Mz");
    std::memcpy(v.data(), a.data(), sizeof(double) * v.size());
    Wrench msg;
    msg.header = header;
    // Preserve SDK axes and moment scale; no documented conversion factor.
    msg.wrench.force.x = v[0];
    msg.wrench.force.y = v[1];
    msg.wrench.force.z = v[2];
    msg.wrench.torque.x = v[3];
    msg.wrench.torque.y = v[4];
    msg.wrench.torque.z = v[5];
    return msg;
}

bool acquire(Finger& finger, const py::object& sensor, const py::list& types,
             Clock::duration period) {
    const py::object selected = sensor.attr("selectSensorInfo")(*types);
    Header header;
    header.stamp = finger.node->now();
    header.frame_id = finger.frame;
    // Account for time that selectSensorInfo itself spent waiting for the
    // sensor. Sleeping a full period *after* a blocking read nearly halves fps.
    const auto now = Clock::now();
    finger.next = (finger.next == Clock::time_point{}) ? now + period :
                  std::max(finger.next + period, now);
    py::sequence out;
    bool complete = !selected.is_none();
    if (complete) {
        if (!py::isinstance<py::tuple>(selected) && !py::isinstance<py::list>(selected))
            throw std::runtime_error("selectSensorInfo did not return a tuple or list");
        out = py::reinterpret_borrow<py::sequence>(selected);
        if (out.size() != types.size())
            throw std::runtime_error("unexpected selectSensorInfo output count");
        for (py::handle item : out)
            if (item.is_none()) complete = false;
    }
    if (!complete) {
        if (++finger.empty >= 3)
            throw std::runtime_error("three consecutive incomplete tactile frames");
        return false;
    }
    finger.empty = 0;
    const auto times = py::array_t<double, py::array::c_style | py::array::forcecast>::ensure(
        out[static_cast<py::ssize_t>(types.size()) - 1]);
    if (!times || times.size() != 1 || !std::isfinite(*times.data()))
        throw std::runtime_error("invalid SDK capture timestamp");
    const double sec = *times.data();
    if (sec <= finger.capture_seconds) return false;  // never count old or out-of-order frames
    finger.capture_seconds = sec;
    const auto age = std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count() - sec;
    if (age >= 0 && age < 60) {
        auto now = finger.node->now();
        header.stamp = rclcpp::Time(std::max<int64_t>(0, now.nanoseconds() -
            static_cast<int64_t>(age * 1e9)), now.get_clock_type());
    }
    auto raw = packed<uint8_t, 3>(out[0], header, "bgr8");
    // Older wheels only expose a processing timestamp. A faster SDK poll must
    // not turn a repeated camera buffer into another ROS sample. Exact compare
    // is conservative: even two real but byte-identical exposures are skipped.
    if (!finger.capture_clock && raw.data == finger.previous_raw) return false;
    auto rect = packed<uint8_t, 3>(out[1], header, "bgr8");
    auto difference = packed<uint8_t, 3>(out[2], header, "bgr8");
    Image depth, flow, field;
    Wrench wrench;
    if (finger.wrench) {
        // The SDK renderer uses the markers from the last selectSensorInfo.
        // Give it a private rectified canvas: neither raw nor rect is annotated.
        const auto drawn = sensor.attr("drawMarkerMove")(out[1].attr("copy")());
        flow = packed<uint8_t, 3>(drawn, header, "bgr8");
        depth = packed<float, 1>(out[3], header, "32FC1");
        field = packed<float, 3>(out[4], header, "32FC3");
        wrench = resultant(out[5], header);
    }
    {
        py::gil_scoped_release unlocked;
        finger.raw->publish(raw);
        finger.rect->publish(rect);
        finger.difference->publish(difference);
        if (finger.wrench) {
            finger.depth->publish(depth);
            finger.flow->publish(flow);
            finger.field->publish(field);
            finger.wrench->publish(wrench);
        }
    }
    if (!finger.capture_clock) finger.previous_raw.swap(raw.data);
    return true;
}

class TactileSource final : public Source {
public:
    TactileSource(const std::vector<Rig>& rigs, const Options& options) : options_(options) {
        if (options.image_hz < 1 || options.image_hz > 60)
            throw std::invalid_argument("image_hz must be 1..60");
        std::set<std::string> seen;
        for (const auto& rig : rigs) {
            for (const auto& [finger, sn] : rig.second.fingers) {
                if ((finger != "left" && finger != "right") || sn.empty())
                    throw std::invalid_argument("invalid tactile finger or empty serial");
                if (!seen.insert(sn).second)
                    throw std::invalid_argument("duplicate tactile serial: " + sn);
                fingers_.emplace_back(rig, finger, sn, options.inference);
            }
        }
        if (fingers_.empty())
            throw std::invalid_argument("no tactile serials supplied");
    }

    // Called after construction so even a startup exception runs our destructor.
    void start() {
        worker_ = std::thread(&TactileSource::run, this);
        std::unique_lock<std::mutex> lock(mutex_);
        wake_.wait(lock, [this] { return ready_ || finished_ || !error_.empty(); });
        if (!error_.empty()) throw std::runtime_error(error_);
    }

    void check() override {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!error_.empty()) throw std::runtime_error(error_);
    }

    ~TactileSource() override {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stop_ = true;
        }
        wake_.notify_all();
        if (worker_.joinable()) worker_.join();
    }

private:
    void fail(const std::string& where, const char* reason) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (error_.empty()) error_ = "tactile " + where + ": " + reason;
        stop_ = true;
        wake_.notify_all();
    }

    bool wait_until(Clock::time_point when) {
        // The SDK's internal capture threads may need the GIL to produce frames.
        py::gil_scoped_release unlocked;
        std::unique_lock<std::mutex> lock(mutex_);
        return !wake_.wait_until(lock, when, [this] { return stop_; }) && rclcpp::ok();
    }

    void capture(const std::vector<py::object>& sensors, const py::list& types,
                 std::string& stage) {
        const auto period = std::chrono::ceil<Clock::duration>(
            std::chrono::duration<double>(1.0 / options_.image_hz));
        stage = "start tactile readers";
        size_t outstanding = fingers_.size();  // protected by mutex_
        std::vector<std::thread> readers;
        readers.reserve(outstanding);
        {
            py::gil_scoped_release release;
            try {
                for (size_t i = 0; i < fingers_.size(); ++i) {
                    readers.emplace_back([&, i] {
                        auto& f = fingers_[i];
                        py::gil_scoped_acquire gil;
                        try {
                            auto last = Clock::now();
                            while (wait_until(f.next)) {
                                if (acquire(f, sensors[i], types, period)) {
                                    last = Clock::now();
                                    if (!f.sampled) {
                                        f.sampled = true;
                                        std::lock_guard<std::mutex> lock(mutex_);
                                        if (--outstanding == 0) { ready_ = true; wake_.notify_all(); }
                                    }
                                } else if (Clock::now() - last > std::chrono::seconds(5)) {
                                    throw std::runtime_error("no new capture timestamp in 5 s");
                                }
                            }
                        } catch (const std::exception& e) { fail(f.serial, e.what()); }
                          catch (...) { fail(f.serial, "unknown reader error"); }
                    });
                }
            } catch (const std::exception& e) {
                fail(stage, e.what());
            }
            for (auto& reader : readers) {
                if (reader.joinable()) reader.join();
            }
        }
    }

    void run_sdk(std::string& stage) {
        auto path = py::module_::import("sys").attr("path").cast<py::list>();
        // Optional target-installed GPU provider can precede the normal SDK
        // site-packages without replacing the CPU wheel or the system Python.
        auto sites = py::str(options_.python_site).attr("split")(":").cast<py::list>();
        for (auto i = sites.size(); i > 0; --i) {
            if (py::len(sites[i - 1])) path.attr("insert")(0, sites[i - 1]);
        }
        path.attr("insert")(0, options_.examples_dir);
        const auto helper = py::module_::import("_tactile");
        const auto cls = helper.attr("import_sensor_class")();
        const py::object open = helper.attr("open_sensor"), release = helper.attr("release_sensor");
        const py::object output = cls.attr("OutputType");
        py::list types;
        for (const char* name : {"Raw", "Rectify", "AugDifference"})
            types.append(output.attr(name));
        if (options_.inference) {
            for (const char* name : {"Depth", "Force", "ForceResultant", "Marker2D", "Marker2DInit"})
                types.append(output.attr(name));
        }
        const bool capture_clock = py::hasattr(output, "CaptureTimeStamp");
        types.append(output.attr(capture_clock ? "CaptureTimeStamp" : "TimeStamp"));
        for (auto& f : fingers_) f.capture_clock = capture_clock;

        // A cold open can re-enumerate the USB device. Use only the caller's
        // serials, open sequentially, then start acquiring once all are open.
        std::vector<py::object> sensors;
        sensors.reserve(fingers_.size());
        try {
            for (const auto& f : fingers_) {
                if (!rclcpp::ok()) break;
                stage = "open " + f.serial;
                const int w = options_.fast_rect_width;
                if (w) {
                    if (w < 80 || w > 400 || w % 4) throw std::invalid_argument("invalid fast rect width");
                    py::dict overrides;
                    overrides["process.diff_gain"] = helper.attr("DIFF_GAIN");
                    sensors.emplace_back(cls.attr("create")(f.serial,
                        py::arg("disable_infer") = !options_.inference,
                        py::arg("infer_mode") = "fast",
                        py::arg("rectify_size") = py::make_tuple(w, w * 7 / 4),
                        py::arg("overrides") = overrides));
                    const auto end = Clock::now() + std::chrono::milliseconds(500);
                    while (Clock::now() < end && rclcpp::ok())
                        sensors.back().attr("selectSensorInfo")(output.attr("Rectify"));
                    RCLCPP_INFO(f.node->get_logger(), "GSPS fast profile: rectified %dx%d; native raw",
                                w, w * 7 / 4);
                } else {
                    sensors.emplace_back(open(cls, f.serial, py::arg("disable_infer") = !options_.inference));
                }
                if (options_.inference && py::hasattr(sensors.back(), "infer_engine_using_gpu")) {
                    const auto gpu = py::str(sensors.back().attr("infer_engine_using_gpu")).cast<std::string>();
                    RCLCPP_INFO(f.node->get_logger(), "GSPS %s: SDK infer_engine_using_gpu=%s",
                                f.serial.c_str(), gpu.c_str());
                }
            }
            if (sensors.size() == fingers_.size()) capture(sensors, types, stage);
        } catch (const std::exception& e) {
            fail(stage, e.what());
        } catch (...) {
            fail(stage, "unknown exception");
        }
        // Attempt every release even if another release failed. The vendor
        // helper stops/joins its camera thread before closing the camera.
        while (!sensors.empty()) {
            const auto& serial = fingers_[sensors.size() - 1].serial;
            try {
                release(sensors.back());
            } catch (const std::exception& e) {
                RCLCPP_ERROR(fingers_.front().node->get_logger(), "release %s: %s", serial.c_str(), e.what());
                fail("release " + serial, e.what());
            } catch (...) {
                fail("release " + serial, "unknown exception");
            }
            sensors.pop_back();
        }
    }

    void run() {
        static_assert(PY_MAJOR_VERSION == 3 && PY_MINOR_VERSION == 10,
                      "xensesdk needs CPython 3.10");
        std::string stage = "initialize CPython";
        try {
            // This thread owns the interpreter and every Python reference.
            // rclcpp, not CPython, owns the process signal handlers.
            py::scoped_interpreter interpreter(false, 0, nullptr, false);
            stage = "load xensesdk";
            try {
                run_sdk(stage);
            } catch (const std::exception& e) {
                // In particular SystemExit from import_sensor_class(). Never
                // hand an exception_ptr holding a Python traceback to check().
                fail(stage, e.what());
            } catch (...) {
                fail(stage, "unknown exception");
            }
        } catch (const std::exception& e) {
            fail(stage, e.what());
        } catch (...) {
            fail(stage, "unknown exception");
        }
        std::lock_guard<std::mutex> lock(mutex_);
        finished_ = true;
        wake_.notify_all();
    }

    Options options_;
    std::vector<Finger> fingers_;
    std::mutex mutex_;
    std::condition_variable wake_;
    bool stop_ = false, ready_ = false, finished_ = false;
    std::string error_;
    std::thread worker_;
};

}  // namespace

std::unique_ptr<Source> start_tactile(const std::vector<Rig>& rigs, const Options& options) {
    auto source = std::make_unique<TactileSource>(rigs, options);
    source->start();
    return source;
}

}  // namespace fsensors
