#pragma once

#include "sources.hpp"
#include <filesystem>
#include <cctype>
#include <optional>
#include <regex>
#include <stdexcept>
#include <taccap/discovery.hpp>

namespace fsensors {
namespace fs = std::filesystem;

inline bool matching_wrist(std::string sn, std::string xc) {
    if (sn.rfind("TCGU01", 0) != 0 || xc.rfind("XC", 0) != 0) return false;
    auto upper = [](std::string value) {
        for (auto& ch : value) ch = static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
        return value;
    };
    return upper(sn.substr(6)) == upper(xc.substr(2));
}

// Both /sys/class/tty/.../device and /sys/class/video4linux/.../device
// lead to a USB interface, then the USB device, then its actual parent hub.
// Full sysfs paths distinguish identical port numbers on different buses.
inline fs::path hub_for(const fs::path& sys_device) {
    std::error_code ec;
    auto p = fs::canonical(sys_device, ec);
    if (ec) return {};
    for (; p.has_parent_path() && p != p.parent_path(); p = p.parent_path()) {
        if (fs::exists(p / "idVendor") && fs::exists(p / "idProduct"))
            return p.parent_path();
    }
    return {};
}

inline void pair_video(Device& d, const Options& o) {
    if (!o.wrist && !o.tactile) return;
    const auto tty = fs::canonical(d.mcu).filename();
    const auto hub = hub_for(fs::path("/sys/class/tty") / tty / "device");
    if (hub.empty()) throw std::runtime_error("No USB parent hub for " + d.mcu);
    static const std::regex xc("(XC[A-Z][0-9]{2}[ZA][0-9]{4}[sS])");
    static const std::regex gs("(GSPS01[A-Z][0-9]{2}[ZA]([0-9]{4})[mMsS]?)");
    for (const auto& entry : fs::directory_iterator("/dev/v4l/by-id")) {
        const auto name = entry.path().filename().string();
        const std::string suffix = "-video-index0";
        if (name.size() < suffix.size() ||
            name.compare(name.size() - suffix.size(), suffix.size(), suffix)) continue;
        std::error_code ec;
        const auto video = fs::canonical(entry.path(), ec).filename();
        if (ec) continue;
        const bool same_hub = hub_for(fs::path("/sys/class/video4linux") / video / "device") == hub;
        std::smatch m;
        if (o.wrist && std::regex_search(name, m, xc)) {
            // A wrist moved to another controller can still be paired by its
            // full factory identity (batch, line, sequence and role), not parity.
            if (!same_hub && !matching_wrist(d.sn, m[1].str())) continue;
            if (!d.wrist.empty() && !fs::equivalent(d.wrist, entry.path()))
                throw std::runtime_error("Ambiguous wrist camera: " + d.sn);
            d.wrist = entry.path().string();
        } else if (o.tactile && same_hub && std::regex_search(name, m, gs)) {
            const auto finger = ((m[2].str().back() - '0') % 2) ? "left" : "right";
            auto result = d.fingers.emplace(finger, m[1].str());
            if (!result.second && result.first->second != m[1].str())
                throw std::runtime_error("Ambiguous " + std::string(finger) + " finger: " + d.sn);
        }
    }
    if (o.wrist && d.wrist.empty()) throw std::runtime_error("Missing wrist camera: " + d.sn);
    if (o.tactile && d.fingers.size() != 2) throw std::runtime_error("Missing GSPS finger: " + d.sn);
}

inline std::vector<Device> discover(const std::string& selected, const Options& o) {
    namespace disc = xense::taccap::discovery;
    const auto all = disc::scan_all();  // Do not probe a second time after opening a port.
    std::vector<Device> result;
    for (const std::string side : {"left", "right"}) {
        if (selected != "both" && selected != side) continue;
        std::optional<Device> found;
        for (const auto& ep : all) {
            if (ep.role != disc::Role::Follower ||
                ep.side != (side == "left" ? disc::Side::Left : disc::Side::Right)) continue;
            if (found) throw std::runtime_error("Multiple followers on side: " + side);
            found = Device{side, ep.firmware_sn, ep.mcu_device, {}, {}};
        }
        if (!found) throw std::runtime_error("Follower missing or serial port busy: " + side);
        auto devices = o;
        if (side == "right" && o.tactile && !o.right_wrist_with_tactile)
            devices.wrist = false;
        pair_video(*found, devices);
        if (!devices.wrist) found->wrist.clear();
        result.push_back(*found);
    }
    return result;
}
}
