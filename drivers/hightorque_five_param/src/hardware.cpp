#include "sdk.hpp"
#include "feedback.hpp"
#include <livelybot_serial/hardware/robot.h>
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>

namespace ht {
namespace fs = std::filesystem;

// Hold this lock across SDK teardown too. The factory program does not take
// our lock, so check existing tty owners independently before constructing it.
class PortGuard {
    int fd_ = -1;
public:
    PortGuard() {
        fd_ = open("/tmp/hightorque-pi-plus.lock", O_CREAT | O_CLOEXEC | O_NOFOLLOW | O_RDWR, 0600);
        require(fd_ >= 0 && flock(fd_, LOCK_EX | LOCK_NB) == 0, "cannot lock Pi Plus driver");
    }
    ~PortGuard() { close(fd_); }

    void check() const {
        for (const auto& proc : fs::directory_iterator("/proc")) {
            const auto pid = proc.path().filename().string();
            if (pid.find_first_not_of("0123456789") != std::string::npos) continue;
            std::error_code ec;
            fs::directory_iterator fd(proc.path() / "fd", ec);
            for (; !ec && fd != fs::directory_iterator(); fd.increment(ec)) {
                std::error_code ignored;
                auto target = fs::read_symlink(fd->path(), ignored).string();
                require(target.rfind("/dev/ttyACM", 0) != 0, target + " owned by PID " + pid);
            }
        }
    }
};

class Hardware final : public Bus {
    livelybot_serial::robot& robot_;
    Motors motors_;
    Feedback feedback_;

public:
    Hardware(ros::NodeHandle& nh, livelybot_serial::robot& robot)
        : robot_(robot), motors_(bind_motors(robot.Motors)), feedback_(nh) {}

    void poll() override { robot_.send_get_motor_state_cmd(); }
    bool healthy(Time cutoff) override {
        robot_.detect_motor_limit();
        return !robot_.motor_position_limit_flag && !robot_.motor_torque_limit_flag &&
               robot_.imu_limt() && feedback_.fresh(cutoff);
    }
    void write(const Frame& frame) override {
        stage(motors_, frame);
        robot_.motor_send_2();
    }
    void stop() override { robot_.set_stop(); }
};
}  // namespace ht

int main(int argc, char** argv) {
    const std::string mode = argc > 1 ? argv[1] : "";
    if (mode != "--hardware" && mode != "--check-ports") {
        std::cerr << "Explicit hardware opt-in required. Use hardware.launch.\n";
        return 2;
    }
    try {
        ht::PortGuard guard;
        guard.check();
        if (mode == "--check-ports") return 0;
        ros::init(argc, argv, "driver");
        ros::NodeHandle nh;
        ht::require(ros::Time::isSystemTime() && nh.getNamespace() == "/hightorque/five_param",
                    "expected real time in /hightorque/five_param");
        const auto config = ht::read_config();
        ht::check_layout(nh);
        const int ms = nh.param("robot/motor_timeout_ms", 0);
        ht::require(ms >= 10 && ms <= 1000, "invalid SDK motor timeout");
        ros::V_string nodes;
        ht::require(ros::master::getNodes(nodes) &&
                    std::find(nodes.begin(), nodes.end(), "/sim2real_master_node") == nodes.end(),
                    "ROS master unavailable or factory controller still running");
        guard.check();
        livelybot_serial::robot robot;
        try {
            ht::Hardware bus(nh, robot);
            ht::run(bus, config);
        } catch (...) {
            // SDK destructors join threads that loop while ros::ok().
            ros::shutdown();
            throw;
        }
    } catch (const std::exception& e) {
        std::cerr << "Pi Plus driver: " << e.what() << '\n';
        return 1;
    }
    return 0;
}
