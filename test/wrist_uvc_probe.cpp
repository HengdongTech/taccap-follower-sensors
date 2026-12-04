#include "../src/wrist_uvc.hpp"
#include <csignal>
#include <iostream>

namespace {
volatile std::sig_atomic_t stopped = 0;
void stop(int) { stopped = 1; }
}

int main(int argc, char** argv) {
    try {
        if (argc != 4) throw std::invalid_argument("usage: wrist_uvc_probe XC_SERIAL PAYLOAD_BYTES SECONDS");
        const auto seconds = std::stoi(argv[3]);
        if (seconds < 1 || seconds > 600) throw std::invalid_argument("seconds must be 1..600");
        std::signal(SIGINT, stop);
        std::signal(SIGTERM, stop);
        fsensors::WristUvc cam(argv[1], std::stoul(argv[2]));
        using Clock = std::chrono::steady_clock;
        const auto start = Clock::now() + std::chrono::seconds(1), end = start + std::chrono::seconds(seconds);
        std::cout << "XC open: advertised=" << cam.advertised << " requested=" << argv[2] << std::endl;
        uint32_t last = 0, seq = 0;
        unsigned good = 0, bad = 0, gaps = 0;
        cv::Mat img;
        while (!stopped && Clock::now() < end) {
            Clock::time_point t;
            auto result = cam.read(img, seq, t);
            if (t < start || t >= end || result == fsensors::WristUvc::Result::empty) continue;
            if (result == fsensors::WristUvc::Result::invalid || (good && seq == last)) { ++bad; continue; }
            if (good) gaps += seq - last - 1;
            last = seq;
            ++good;
        }
        std::cout << "XC complete decoded VGA frames=" << good << " window=" << seconds
                  << " Hz=" << double(good)/seconds << " invalid=" << bad << " gaps=" << gaps << std::endl;
        return stopped || good < 30u * seconds || bad || gaps ? 1 : 0;
    } catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 2; }
}
