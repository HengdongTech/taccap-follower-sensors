#include "discover.hpp"
#include <chrono>
#include <cstdlib>
#include <thread>

namespace {
template<class T>
T setting(const rclcpp::Node::SharedPtr& node, const char* key, T fallback) {
    rcl_interfaces::msg::ParameterDescriptor d;
    d.read_only = true;
    return node->declare_parameter<T>(key, fallback, d);
}
}

int main(int argc, char** argv) {
    if (argc > 1 && std::string(argv[1]) == "--tactile-worker")
        return fsensors::finger_main(argc, argv);
    rclcpp::init(argc, argv);
    int rc = 0;
    try {
        auto manager = std::make_shared<rclcpp::Node>("sensor_driver", "/taccap");
        const std::string side = setting<std::string>(manager, "side", "both");
        fsensors::Options opt;
        const auto mcu = setting<int>(manager, "mcu_hz", 50);
        const auto img = setting<int>(manager, "image_hz", 40);
        if (mcu < 1 || mcu > 100 || img < 1 || img > 60)
            throw std::invalid_argument("mcu_hz must be 1..100 and image_hz must be 1..60");
        if (side != "both" && side != "left" && side != "right")
            throw std::invalid_argument("side must be left, right or both");
        opt.mcu_hz = mcu;
        opt.image_hz = img;
        opt.right_wrist_uvc_bytes = setting<int>(manager, "right_wrist_uvc_bytes", 0);
        opt.left_wrist_follows_right = setting<bool>(manager, "left_wrist_follows_right", true);
        if (opt.right_wrist_uvc_bytes < 0 || opt.right_wrist_uvc_bytes > 3060)
            throw std::invalid_argument("right_wrist_uvc_bytes must be 0..3060");
        opt.fast_rect_width = setting<int>(manager, "fast_rect_width", 0);
        if (opt.fast_rect_width != 0 && (opt.fast_rect_width < 80 ||
            opt.fast_rect_width > 400 || opt.fast_rect_width % 4))
            throw std::invalid_argument("fast_rect_width must be 0 or a multiple of 4 in [80,400]");
        opt.wrist = setting<bool>(manager, "wrist", true);
        opt.control = setting<bool>(manager, "control", false);
        opt.skye_teleop = setting<bool>(manager, "skye_teleop", false);
        opt.apex_namespace = setting<std::string>(manager, "apex_namespace", "tj");
        if (opt.skye_teleop && opt.control)
            throw std::invalid_argument("select one command owner: skye_teleop or control services");
        if (opt.skye_teleop && (opt.apex_namespace.empty() ||
            opt.apex_namespace.front() == '/' || opt.apex_namespace.back() == '/'))
            throw std::invalid_argument("apex_namespace must be a nonempty relative namespace, e.g. tj");
        opt.tactile = setting<bool>(manager, "tactile", true);
        opt.right_wrist_with_tactile = setting<bool>(manager, "right_wrist_with_tactile", true);
        opt.inference = setting<bool>(manager, "inference", false);
        if (opt.inference && !opt.tactile)
            throw std::invalid_argument("inference requires tactile=true");
        const std::string home = std::getenv("HOME") ? std::getenv("HOME") : "";
        opt.examples_dir = setting<std::string>(manager, "examples_dir",
            home + "/Projects/taccap-gripper/python/examples");
        const auto venv = home + "/.venvs/taccap-ros310";
        const auto gpu = venv + "/opt/ort-cu126";
        opt.python_site = setting<std::string>(manager, "python_site", "");
        if (opt.python_site.empty()) {
            opt.python_site = venv + "/lib/python3.10/site-packages";
            if (opt.inference && fsensors::fs::exists(gpu + "/onnxruntime"))
                opt.python_site = gpu + ":" + opt.python_site;
        }

        rclcpp::executors::SingleThreadedExecutor executor;
        executor.add_node(manager);
        std::vector<fsensors::Rig> rigs;
        std::vector<std::unique_ptr<fsensors::Source>> sources;
        for (const auto& device : fsensors::discover(side, opt)) {
            auto node = std::make_shared<rclcpp::Node>("follower_sensors", "/taccap/" + device.side);
            executor.add_node(node);
            RCLCPP_INFO(node->get_logger(), "Follower %s: %s (%s)", device.side.c_str(),
                        device.sn.c_str(), device.mcu.c_str());
            rigs.emplace_back(node, device);
            auto local = opt;
            local.wrist = !device.wrist.empty();
            if (opt.wrist && !local.wrist) {
                RCLCPP_INFO(node->get_logger(), "Right wrist omitted by Orin USB profile; "
                    "the right xHCI bus cannot reserve three concurrent camera streams");
            }
            sources.push_back(fsensors::start_native(node, device, local));
        }
        if (opt.tactile && rclcpp::ok())
            sources.push_back(fsensors::start_fingers(rigs, opt));
        if (rclcpp::ok()) for (auto& s : sources) s->finish_start();
        while (rclcpp::ok()) {
            executor.spin_some();
            for (auto& s : sources) s->check();
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
    } catch (const std::exception& e) {
        if (rclcpp::ok()) {
            RCLCPP_ERROR(rclcpp::get_logger("taccap"), "%s", e.what());
            rc = 1;
        }
    }
    if (rclcpp::ok()) rclcpp::shutdown();
    return rc;
}
