#include <fcntl.h>
#include <sys/ioctl.h>
#include <unistd.h>
#ifdef __linux__
#include <linux/i2c-dev.h>
#endif

#include <chrono>
#include <cmath>
#include <fstream>
#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

// UPS readings describe the X1200 supply, never an invented aircraft-LiPo sensor.
class OnboardHealth final : public rclcpp::Node {
 public:
  OnboardHealth() : Node("onboard_health") {
    require_ups_ = declare_parameter("require_ups", true);
    simulated_ = declare_parameter("simulation_mode", false);
    temperature_path_ = declare_parameter("cpu_temperature_path",
                                          std::string("/sys/class/thermal/thermal_zone0/temp"));
    maximum_temperature_ = declare_parameter("maximum_cpu_temperature_c", 80.);
    minimum_voltage_ = declare_parameter("minimum_ups_voltage_v", 0.);
    scale_ = declare_parameter("ups_voltage_v_per_count", 0.);
    publisher_ = create_publisher<std_msgs::msg::String>("flight/onboard_health", 1);
    if (!simulated_) {
      const auto path = declare_parameter("x1200_i2c_device", std::string("/dev/i2c-1"));
      const bool configured = std::isfinite(minimum_voltage_) && minimum_voltage_ > 0 &&
                              std::isfinite(scale_) && scale_ > 0;
      if (require_ups_ && !configured)
        throw std::invalid_argument(
            "verified X1200 register scale and measured supply threshold required");
#ifdef __linux__
      if (configured) {
        fd_ = ::open(path.c_str(), O_RDWR | O_CLOEXEC);
        if (fd_ >= 0 && ::ioctl(fd_, I2C_SLAVE, 0x36) < 0) {
          ::close(fd_);
          fd_ = -1;
        }
      }
      if (require_ups_ && fd_ < 0)
        throw std::runtime_error("X1200 fuel gauge unavailable");
#else
      if (require_ups_)
        throw std::runtime_error("X1200 monitoring requires Linux I2C");
#endif
    }
    if (!std::isfinite(maximum_temperature_) || maximum_temperature_ <= 0 ||
        maximum_temperature_ > 85)
      throw std::invalid_argument("invalid conservative Pi thermal limit");
    timer_ = create_wall_timer(std::chrono::milliseconds(200), [this] { sample(); });
  }
  ~OnboardHealth() override {
    if (fd_ >= 0)
      ::close(fd_);
  }

 private:
  void sample() {
    double temperature = 0, voltage = 0;
    bool good = simulated_, voltage_valid = false, temp_valid = false;
    if (!simulated_) {
      std::ifstream temp(temperature_path_);
      temp_valid = bool(temp >> temperature);
      temperature /= 1000.;
      unsigned char address = 2, bytes[2]{};
      voltage_valid = fd_ >= 0 && ::write(fd_, &address, 1) == 1 && ::read(fd_, bytes, 2) == 2;
      voltage = ((std::uint16_t(bytes[0]) << 8) | bytes[1]) * scale_;
      good = temp_valid && temperature > 0 && temperature < maximum_temperature_ &&
             (!require_ups_ ||
              (voltage_valid && std::isfinite(voltage) && voltage >= minimum_voltage_));
      if (voltage_valid && (!std::isfinite(voltage) || voltage < minimum_voltage_))
        good = false;
    }
    // A new cgroup OOM event is a persistent resource fault, not a healthy restart.
    std::ifstream events("/sys/fs/cgroup/memory.events");
    std::string name;
    std::uint64_t value;
    while (events >> name >> value)
      if (name == "oom_kill") {
        if (oom_seen_ && value > oom_count_)
          resource_fault_ = true;
        oom_count_ = value;
        oom_seen_ = true;
      }
    nlohmann::json j{
        {"stamp", now().seconds()},
        {"healthy", good && !resource_fault_},
        {"simulated", simulated_},
        {"source",
         simulated_ ? "explicit software fixture" : "X1200 fuel gauge and Linux thermal sensor"},
        {"ups_voltage_v", voltage_valid ? nlohmann::json(voltage) : nlohmann::json(nullptr)},
        {"cpu_temperature_c", temp_valid ? nlohmann::json(temperature) : nlohmann::json(nullptr)},
        {"resource_fault", resource_fault_}};
    std_msgs::msg::String m;
    m.data = j.dump();
    publisher_->publish(m);
  }
  bool require_ups_{true};
  bool simulated_{}, resource_fault_{}, oom_seen_{};
  std::uint64_t oom_count_{};
  int fd_{-1};
  double minimum_voltage_{}, scale_{}, maximum_temperature_{};
  std::string temperature_path_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<OnboardHealth>());
  } catch (const std::exception& e) {
    RCLCPP_FATAL(rclcpp::get_logger("onboard_health"), "%s", e.what());
    rclcpp::shutdown();
    return 2;
  }
  rclcpp::shutdown();
  return 0;
}
