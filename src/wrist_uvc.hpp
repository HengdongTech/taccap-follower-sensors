#pragma once

// Alternative capture for a single XC camera. No writes to flash; Linux
// uvcvideo is reattached on normal close. Never select a camera by index.
#include <libuvc/libuvc.h>
#include <opencv2/imgcodecs.hpp>
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <thread>
#include <cerrno>
#include <cstdio>
#include <fcntl.h>
#include <linux/usbdevice_fs.h>
#include <sys/ioctl.h>
#include <unistd.h>

namespace fsensors {
class WristUvc {
    uvc_context_t* ctx_{};
    uvc_device_t* dev_{};
    uvc_device_handle_t* handle_{};
    uvc_stream_handle_t* stream_{};
    int recovery_fd_{-1};
    static void require(uvc_error_t err, const char* stage) {
        if (err < 0) throw std::runtime_error(std::string(stage) + ": " + uvc_strerror(err));
    }
    void close() noexcept {
        if (stream_) uvc_stream_close(stream_);
        if (handle_) uvc_close(handle_);
        if (dev_) uvc_unref_device(dev_);
        if (ctx_) uvc_exit(ctx_);
        if (recovery_fd_ >= 0) {
            // Some 5.15 controllers leave both interfaces unbound when libuvc
            // tries to reattach them before closing its libusb handle. Retry
            // the standard USB driver attach on the VC interface after close.
            usbdevfs_getdriver driver{};
            if (ioctl(recovery_fd_, USBDEVFS_GETDRIVER, &driver) < 0 && errno == ENODATA) {
                usbdevfs_ioctl bind{0, static_cast<int>(USBDEVFS_CONNECT), nullptr};
                if (ioctl(recovery_fd_, USBDEVFS_IOCTL, &bind) < 0 && errno != ENODEV)
                    std::perror("restore XC uvcvideo");
            }
            ::close(recovery_fd_);
        }
    }
public:
    uint32_t advertised{};
    WristUvc(const std::string& serial, unsigned bytes) {
        if (serial.empty() || !bytes || bytes > 3060) throw std::invalid_argument("invalid XC serial or UVC budget");
        try {
            require(uvc_init(&ctx_, nullptr), "init libuvc");
            require(uvc_find_device(ctx_, &dev_, 0x1bcf, 0x384f, serial.c_str()), "find XC by serial (check USB ACL)");
            char path[40];
            std::snprintf(path, sizeof(path), "/dev/bus/usb/%03u/%03u",
                unsigned(uvc_get_bus_number(dev_)), unsigned(uvc_get_device_address(dev_)));
            recovery_fd_ = ::open(path, O_RDWR | O_CLOEXEC);
            if (recovery_fd_ < 0) throw std::runtime_error(std::string("cannot open XC USB node ") + path);
            require(uvc_open(dev_, &handle_), "claim XC");
            uvc_stream_ctrl_t ctrl{};
            require(uvc_get_stream_ctrl_format_size(handle_, &ctrl, UVC_FRAME_FORMAT_MJPEG, 640, 480, 30), "probe XC VGA MJPEG");
            advertised = ctrl.dwMaxPayloadTransferSize;
            if (ctrl.dwFrameInterval != 333333 || !ctrl.dwMaxVideoFrameSize || !advertised)
                throw std::runtime_error("unexpected XC probe response");
            ctrl.dwMaxPayloadTransferSize = std::min(bytes, advertised);
            require(uvc_stream_open_ctrl(handle_, &stream_, &ctrl), "commit XC");
            require(uvc_stream_start(stream_, nullptr, nullptr, 0), "start XC isochronous transfers");
        } catch (...) { close(); throw; }
    }
    WristUvc(const WristUvc&) = delete;
    WristUvc& operator=(const WristUvc&) = delete;
    ~WristUvc() { close(); }
    enum class Result { empty, invalid, image };
    Result read(cv::Mat& image, uint32_t& sequence, std::chrono::steady_clock::time_point& time) {
        uvc_frame_t* f{};
        // 0.0.6's timed polling branch can return ETIMEDOUT with its mutex
        // still held. Its nonblocking poll always unlocks, even at startup.
        const auto rc = uvc_stream_get_frame(stream_, &f, -1);
        time = std::chrono::steady_clock::now(); // libuvc 0.0.6 has no usable capture_time
        if (rc == UVC_ERROR_TIMEOUT || (!f && rc == UVC_SUCCESS)) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            return Result::empty;
        }
        require(rc, "read XC");
        if (!f || !f->data || f->frame_format != UVC_FRAME_FORMAT_MJPEG ||
            f->width != 640 || f->height != 480 || f->data_bytes < 4 || f->data_bytes > 640*480*2)
            return Result::invalid;
        auto* p = static_cast<unsigned char*>(f->data);
        // Require an explicit JPEG EOI: imdecode alone can conceal a truncated frame.
        auto n = f->data_bytes;
        while (n > 2 && p[n-1] == 0) --n;
        if (p[0] != 0xff || p[1] != 0xd8 || p[n-2] != 0xff || p[n-1] != 0xd9)
            return Result::invalid;
        image = cv::imdecode(cv::Mat(1, static_cast<int>(n), CV_8U, p), cv::IMREAD_COLOR);
        if (image.size() != cv::Size(640, 480) || image.type() != CV_8UC3) return Result::invalid;
        sequence = f->sequence;
        return Result::image;
    }
};
}
