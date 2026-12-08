// Process lifecycle only. Flight commands and watchdogs live in separate native nodes.
#include <fcntl.h>
#include <sys/wait.h>
#include <unistd.h>

#include <chrono>
#include <csignal>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "robotics_core/operator_session.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_msgs/msg/string.hpp"
using namespace std::chrono_literals;
static volatile std::sig_atomic_t stop_requested = 0;
static void request_stop(int) {
  stop_requested = 1;
}
class DroneSupervisor final : public rclcpp::Node {
 public:
  DroneSupervisor() : Node("drone_application_supervisor") {
    auto config = declare_parameter("config_file", std::string{});
    if (config.empty())
      throw std::runtime_error("physical configuration path required");
    const auto mode = declare_parameter("operating_mode", std::string("autonomous"));
    if (mode != "autonomous" && mode != "manual_stabilized")
      throw std::invalid_argument("invalid operating mode");
    manual_ = mode == "manual_stabilized";
    const bool simulation = declare_parameter("simulation_mode", false);
    shutdown_request_ = create_subscription<std_msgs::msg::Empty>(
        "flight/shutdown_request", 1, [](std_msgs::msg::Empty::SharedPtr) { stop_requested = 1; });
    emergency_ = create_publisher<std_msgs::msg::Empty>("flight/emergency_request",
                                                        rclcpp::QoS(1).reliable());
    feedback_ = create_subscription<std_msgs::msg::String>(
        "flight/status", 10, [this](std_msgs::msg::String::SharedPtr m) {
          try {
            status_ = robotics::flight::Json::parse(m->data);
            // Sticky: a contradictory/actuator-capable report revokes any read-only exemption.
            authority_seen_ |= status_.value("hardware_output_enabled", false) ||
                               status_.value("actuator_authority_acquired", false) ||
                               status_.value("receiver_transmitting", false);
            receipt_ = std::chrono::steady_clock::now();
            auto text = status_.dump();
            if (text != last_status_) {
              RCLCPP_INFO(get_logger(), "%s", text.c_str());
              last_status_ = text;
            }
          } catch (const std::exception&) {
          }
        });
    std::string arg = "config:=" + config;
    int lifecycle[2];
    if (pipe(lifecycle) != 0)
      throw std::runtime_error("cannot create launch lifecycle pipe");
    lifecycle_fd_ = lifecycle[0];
    if (fcntl(lifecycle_fd_, F_SETFL, O_NONBLOCK) < 0) {
      close(lifecycle[0]);
      close(lifecycle[1]);
      throw std::runtime_error("cannot configure launch lifecycle pipe");
    }
    child_ = fork();
    if (child_ < 0) {
      close(lifecycle[0]);
      close(lifecycle[1]);
      throw std::runtime_error("cannot fork physical launch");
    }
    if (child_ == 0) {
      close(lifecycle[0]);
      setenv("ROBOTICS_LIFECYCLE_FD", std::to_string(lifecycle[1]).c_str(), 1);
      setsid();
      signal(SIGINT, SIG_DFL);
      signal(SIGTERM, SIG_DFL);
      execlp("ros2", "ros2", "launch", "robotics_bringup",
             simulation                    ? "cleanflight_sim.launch.py"
             : mode == "manual_stabilized" ? "manual_stabilized.launch.py"
                                           : "physical_flight.launch.py",
             arg.c_str(), nullptr);
      const auto notified = write(lifecycle[1], "I", 1);  // No component could have started.
      _exit(notified == 1 ? 127 : 126);
    }
    close(lifecycle[1]);
    timer_ = create_wall_timer(50ms, [this] { tick(); });
    RCLCPP_INFO(get_logger(),
                "Application started; hardware readiness pending. No automatic arming or takeoff.");
  }
  ~DroneSupervisor() override {
    if (lifecycle_fd_ >= 0)
      close(lifecycle_fd_);
  }
  int exit_code() const {
    return exit_code_;
  }

 private:
  void tick() {
    char events[16];
    const auto count = read(lifecycle_fd_, events, sizeof(events));
    for (ssize_t i = 0; i < count; ++i) {
      if (exit_sent_)
        continue;  // Expected component exits during an authorized shutdown.
      if (manual_ && events[i] == 'R')
        read_only_proven_ = true;
      if (manual_ && events[i] == 'I')
        initialization_failed_ = true;
      if (events[i] == 'F' || events[i] == 'I') {
        component_failed_ = true;
        stop_requested = 1;
        RCLCPP_ERROR(get_logger(), "Onboard component failed; inspect the component error above");
      }
    }
    int status = 0;
    if (!child_reaped_ && waitpid(child_, &status, WNOHANG) == child_) {
      child_reaped_ = true;
      exit_code_ = WIFEXITED(status) ? WEXITSTATUS(status) : 128 + WTERMSIG(status);
      if (component_failed_ && exit_code_ == 0)
        exit_code_ = 2;
      RCLCPP_INFO(get_logger(), "Onboard launch exited with code %d", exit_code_);
      stop_requested = 1;
      if (!manual_) {
        rclcpp::shutdown();
        return;
      }
    }
    if (!stop_requested)
      return;
    bool safe = false;
    try {
      safe =
          std::chrono::duration<double>(std::chrono::steady_clock::now() - receipt_).count() < .4 &&
          status_.value("connected", false) && status_.value("identity_verified", false) &&
          (manual_ || status_.value("ground", false)) && status_.contains("armed") &&
          status_["armed"] == false;
    } catch (const std::exception&) {
    }
    // Missing feedback is never proof. Only the launch's frozen output override or
    // the adapter's reserved pre-output initialization exit can grant this exemption.
    safe |= manual_ && !authority_seen_ && (read_only_proven_ || initialization_failed_);
    if (safe) {
      if (child_reaped_) {
        rclcpp::shutdown();
        return;
      }
      if (!exit_sent_) {
        kill(-child_, SIGINT);
        exit_sent_ = true;
      }
    } else {
      emergency_->publish(std_msgs::msg::Empty{});
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
                           "Shutdown pending verified ground/disarming feedback; emergency "
                           "recovery requested; independent pilot recovery remains available");
    }
  }
  pid_t child_{};
  int exit_code_{1};
  int lifecycle_fd_{-1};
  bool exit_sent_{}, manual_{}, read_only_proven_{}, initialization_failed_{}, authority_seen_{};
  bool child_reaped_{}, component_failed_{};
  robotics::flight::Json status_ = robotics::flight::Json::object();
  std::string last_status_;
  std::chrono::steady_clock::time_point receipt_{};
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr emergency_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr feedback_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr shutdown_request_;
  rclcpp::TimerBase::SharedPtr timer_;
};
int main(int argc, char** argv) {
  rclcpp::init(argc, argv, rclcpp::InitOptions{}, rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, request_stop);
  std::signal(SIGTERM, request_stop);
  auto supervisor = std::make_shared<DroneSupervisor>();
  rclcpp::spin(supervisor);
  return supervisor->exit_code();
}
