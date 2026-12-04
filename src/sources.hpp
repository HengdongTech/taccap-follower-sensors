#pragma once

#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>
#include <rclcpp/rclcpp.hpp>

namespace fsensors {
struct Options {
    int mcu_hz = 50, image_hz = 40, fast_rect_width = 0, right_wrist_uvc_bytes = 0;
    bool wrist = true, tactile = true, inference = false;
    bool control = false;
    bool skye_teleop = false;
    std::string apex_namespace = "tj";
    bool right_wrist_with_tactile = true;
    bool left_wrist_follows_right = true;
    std::string examples_dir, python_site;

    int wrist_uvc_bytes(const std::string& side) const {
        return wrist && (side == "right" || (side == "left" && left_wrist_follows_right))
            ? right_wrist_uvc_bytes : 0;
    }
};

struct Device {
    std::string side, sn, mcu, wrist;
    std::map<std::string, std::string> fingers;
};

struct Source {
    virtual ~Source() = default;
    virtual void finish_start() {}  // after GSPS flash reads/re-enumeration
    virtual void check() = 0;
};

using Rig = std::pair<rclcpp::Node::SharedPtr, Device>;
std::unique_ptr<Source> start_native(rclcpp::Node::SharedPtr, const Device&, const Options&);
std::unique_ptr<Source> start_tactile(const std::vector<Rig>&, const Options&);
std::unique_ptr<Source> start_fingers(const std::vector<Rig>&, const Options&);
int finger_main(int argc, char** argv);
}
