#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include "sources.hpp"

#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <spawn.h>
#include <sys/prctl.h>
#include <sys/wait.h>
#include <unistd.h>

#include <cerrno>
#include <charconv>
#include <chrono>
#include <cstdio>
#include <set>
#include <stdexcept>
#include <string_view>
#include <system_error>
#include <thread>

namespace fsensors {
namespace {
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
constexpr int ready_fd = 3;  // child only; stdin/out/err remain as in the manager
constexpr auto open_timeout = 90s;

void checked(int error, const char* operation) {
    if (error) throw std::system_error(error, std::generic_category(), operation);
}

class Fd {
public:
    explicit Fd(int fd) : fd_(fd) {}
    ~Fd() { reset(); }
    Fd(const Fd&) = delete;
    Fd& operator=(const Fd&) = delete;
    int get() const { return fd_; }
    void reset() {
        if (fd_ >= 0) ::close(fd_);  // on Linux, do not retry close on EINTR
        fd_ = -1;
    }
private:
    int fd_;
};

struct Actions {
    posix_spawn_file_actions_t value;
    Actions() { checked(posix_spawn_file_actions_init(&value), "spawn actions"); }
    ~Actions() { posix_spawn_file_actions_destroy(&value); }
    Actions(const Actions&) = delete;
    Actions& operator=(const Actions&) = delete;
};

bool valid_side(std::string_view s) { return s == "left" || s == "right"; }

void require_running() {
    if (!rclcpp::ok()) throw std::runtime_error("tactile startup interrupted");
}

struct Child {
    std::string label;
    pid_t pid = -1;

    // Drop ownership immediately on reap: never signal a recycled PID.
    bool reap(int& status, int flags) noexcept {
        if (pid < 0) return false;
        pid_t result;
        do { result = ::waitpid(pid, &status, flags); } while (result < 0 && errno == EINTR);
        if (result == 0) return false;
        if (result < 0) status = -1;
        if (result > 0 || errno == ECHILD) pid = -1;
        return true;
    }
};

std::string exit_reason(int status) {
    if (status < 0) return "could not collect child status";
    if (WIFEXITED(status)) return "exit code " + std::to_string(WEXITSTATUS(status));
    if (WIFSIGNALED(status)) return "signal " + std::to_string(WTERMSIG(status));
    return "unexpected child status";
}

class FingerProcesses final : public Source {
public:
    ~FingerProcesses() override { stop(); }

    void check() override {
        for (auto& child : children_) {
            int status;
            if (child.reap(status, WNOHANG)) {
                stop();
                throw std::runtime_error(child.label + ": " + exit_reason(status));
            }
        }
    }

    void launch(const std::string& side, const std::string& finger, const std::string& serial,
                const Options& opt) {
        require_running();
        check();
        int fds[2];
        if (::pipe2(fds, O_CLOEXEC) < 0) checked(errno, "tactile readiness pipe");
        Fd reader(fds[0]), writer(fds[1]);
        Actions actions;
        checked(posix_spawn_file_actions_adddup2(&actions.value, writer.get(), ready_fd),
                "spawn readiness fd");
        // The manager already owns live MCU/wrist/DDS descriptors. Even ones
        // opened without CLOEXEC by third-party libraries must not leak across exec.
        checked(posix_spawn_file_actions_addclosefrom_np(&actions.value, ready_fd + 1),
                "spawn close inherited descriptors");

        std::vector<std::string> args{
            "/proc/self/exe", "--tactile-worker", "--parent-pid", std::to_string(::getpid()),
            "--side", side, "--finger", finger, "--serial", serial,
            "--image-hz", std::to_string(opt.image_hz), "--inference", opt.inference ? "1" : "0",
            "--fast-rect-width", std::to_string(opt.fast_rect_width),
            "--examples-dir", opt.examples_dir, "--python-site", opt.python_site};
        std::vector<char*> argv;
        for (auto& arg : args) argv.push_back(arg.data());
        argv.push_back(nullptr);
        // Allocate the tracking slot before spawn so no throw can orphan a child.
        children_.push_back({"tactile " + side + "/" + finger + " (" + serial + ")"});
        auto& child = children_.back();
        pid_t pid;
        checked(::posix_spawn(&pid, argv.front(), &actions.value, nullptr, argv.data(), environ),
                "spawn tactile worker");
        child.pid = pid;
        writer.reset();
        wait_ready(reader.get(), child);
    }

private:
    void wait_ready(int fd, const Child& child) {
        const auto deadline = Clock::now() + open_timeout;
        pollfd event{fd, POLLIN, 0};
        for (;;) {
            require_running();
            if (Clock::now() >= deadline)
                throw std::runtime_error(child.label + ": timed out waiting for first frame (90 s)");
            const int n = ::poll(&event, 1, 100);
            if (n < 0 && errno == EINTR) continue;
            if (n < 0) checked(errno, "poll tactile readiness");
            if (n > 0) {
                // One atomic write, well below PIPE_BUF, and no data-plane traffic.
                char reply[512];
                const auto count = ::read(fd, reply, sizeof(reply));
                if (count < 0 && errno == EINTR) continue;
                if (count < 0) checked(errno, "read tactile readiness");
                if (count > 0 && reply[0] == 'E')
                    throw std::runtime_error(child.label + ": " + std::string(reply + 1, count - 1));
                check();
                require_running();
                if (count == 1 && reply[0] == 'R') return;
                throw std::runtime_error(child.label + ": worker closed readiness pipe without first frame");
            }
            check();  // also notice previously opened fingers dying during this open
        }
    }

    void stop() noexcept {
        for (auto& child : children_)
            if (child.pid > 0) ::kill(child.pid, SIGTERM);
        const auto deadline = Clock::now() + 5s;
        int status;
        for (;;) {
            bool alive = false;
            for (auto& child : children_) {
                child.reap(status, WNOHANG);
                alive |= child.pid > 0;
            }
            if (!alive) return;
            if (Clock::now() >= deadline) break;
            std::this_thread::sleep_for(20ms);
        }
        // A vendor open/read/release may be blocked even after ROS shutdown.
        for (auto& child : children_)
            if (child.pid > 0) ::kill(child.pid, SIGKILL);
        for (auto& child : children_) child.reap(status, 0);
    }
    std::vector<Child> children_;
};

int number(std::string_view text) {
    int n = 0;
    const auto end = text.data() + text.size();
    const auto parsed = std::from_chars(text.data(), end, n);
    if (parsed.ec != std::errc{} || parsed.ptr != end)
        throw std::invalid_argument("invalid tactile worker number: " + std::string(text));
    return n;
}

ssize_t notify(int fd, const char* message, size_t size) {
    ssize_t n;
    do { n = ::write(fd, message, size); } while (n < 0 && errno == EINTR);
    return n;
}
}  // namespace

std::unique_ptr<Source> start_fingers(const std::vector<Rig>& rigs, const Options& opt) {
#if defined(TACCAP_WITH_TACTILE) && !TACCAP_WITH_TACTILE
    // Builds without an explicit compile definition instead use the linked
    // no_tactile adapter; its error is returned over the same readiness pipe.
    return start_tactile(rigs, opt);
#else
    auto processes = std::make_unique<FingerProcesses>();
    std::set<std::string> serials;
    std::set<std::pair<std::string, std::string>> names;
    for (const auto& rig : rigs) {
        const auto& side = rig.second.side;
        for (const auto& [finger, serial] : rig.second.fingers) {
            if (!valid_side(side) || !valid_side(finger) || serial.empty() ||
                !serials.insert(serial).second || !names.emplace(side, finger).second)
                throw std::invalid_argument("invalid or duplicate tactile finger: " +
                                            side + "/" + finger + " (" + serial + ")");
        }
    }
    if (serials.empty()) throw std::invalid_argument("no tactile serials supplied");
    for (const auto& rig : rigs)
        for (const auto& [finger, serial] : rig.second.fingers)
            processes->launch(rig.second.side, finger, serial, opt);
    return processes;
#endif
}

int finger_main(int argc, char** argv) {
    Fd ready(ready_fd);
    int rc = 0;
    try {
        int pos = 2;
        const auto arg = [&](std::string_view key) -> std::string_view {
            if (pos + 1 >= argc || key != argv[pos])
                throw std::invalid_argument("expected tactile worker option " + std::string(key));
            pos += 2;
            return argv[pos - 1];
        };
        const auto parent = number(arg("--parent-pid"));
        // Arm before initializing ROS/Python, then close the spawn-to-prctl race.
        if (::prctl(PR_SET_PDEATHSIG, SIGKILL) < 0) checked(errno, "PR_SET_PDEATHSIG");
        if (parent <= 0 || ::getppid() != parent) return 1;
        if (::fcntl(ready.get(), F_SETFD, FD_CLOEXEC) < 0) checked(errno, "protect readiness fd");
        if (::signal(SIGPIPE, SIG_IGN) == SIG_ERR) checked(errno, "ignore SIGPIPE");
        sigset_t signals;
        sigemptyset(&signals);
        sigaddset(&signals, SIGINT);
        sigaddset(&signals, SIGTERM);
        if (::sigprocmask(SIG_UNBLOCK, &signals, nullptr) < 0) checked(errno, "unblock worker signals");

        Device device;
        device.side = arg("--side");
        const std::string finger(arg("--finger"));
        const std::string serial(arg("--serial"));
        if (!valid_side(device.side) || !valid_side(finger) || serial.empty())
            throw std::invalid_argument("invalid tactile worker side, finger or serial");
        device.fingers.emplace(finger, serial);
        Options opt;
        opt.wrist = false;
        opt.image_hz = number(arg("--image-hz"));
        const int inference = number(arg("--inference"));
        if (inference != 0 && inference != 1) throw std::invalid_argument("invalid --inference");
        opt.inference = inference != 0;
        opt.fast_rect_width = number(arg("--fast-rect-width"));
        opt.examples_dir = arg("--examples-dir");
        opt.python_site = arg("--python-site");
        std::vector<const char*> ros_args{argv[0]};
        if (pos < argc && std::string_view(argv[pos]) != "--ros-args")
            throw std::invalid_argument("unexpected tactile worker arguments");
        while (pos < argc) ros_args.push_back(argv[pos++]);
        const int ros_argc = static_cast<int>(ros_args.size());
        ros_args.push_back(nullptr);
        rclcpp::init(ros_argc, ros_args.data());
        auto node = std::make_shared<rclcpp::Node>("tactile_" + finger + "_sensor",
                                                  "/taccap/" + device.side);
        rclcpp::executors::SingleThreadedExecutor executor;
        executor.add_node(node);
        // start_tactile returns after publishing the first complete frame (or
        // shutdown). The OFF build uses no_tactile.cpp and never loads Python.
        auto source = start_tactile({{node, device}}, opt);
        source->check();
        require_running();
        if (notify(ready.get(), "R", 1) != 1)
            throw std::runtime_error("manager disconnected during tactile startup");
        ready.reset();
        while (rclcpp::ok()) {
            source->check();
            executor.spin_once(100ms);
        }
    } catch (const std::exception& e) {
        if (ready.get() >= 0) {
            char msg[512];
            std::snprintf(msg, sizeof(msg), "E%s", e.what());
            notify(ready.get(), msg, std::string_view(msg).size());
        }
        std::fprintf(stderr, "tactile worker: %s\n", e.what());
        rc = 1;
    }
    if (rclcpp::ok()) rclcpp::shutdown();
    return rc;
}
}  // namespace fsensors
