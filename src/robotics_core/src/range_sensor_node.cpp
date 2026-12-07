#include <fcntl.h>
#include <sys/ioctl.h>
#include <unistd.h>
#ifdef __linux__
#include <linux/i2c-dev.h>
#endif

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/range.hpp>
#include <std_msgs/msg/string.hpp>

// Existing installed ADC only. Neither Pi GPIO nor the X1200 fuel gauge is an
// invented analogue input. An unavailable acquisition path publishes no range.
class RangeSensor final : public rclcpp::Node {
 public:
  RangeSensor() : Node("range_sensor") {
    source_ = declare_parameter("source", std::string("unavailable"));
    path_ = declare_parameter("device", std::string{});
    scale_ = declare_parameter("adc_scale_v_per_count", 0.);
    latency_ = declare_parameter("sample_latency_s", 0.);
    voltage_ = declare_parameter("voltage_v", std::vector<double>{});
    distance_ = declare_parameter("distance_m", std::vector<double>{});
    publisher_ = create_publisher<sensor_msgs::msg::Range>("flight/range",
                                                           rclcpp::SensorDataQoS().keep_last(1));
    diagnostics_ = create_publisher<std_msgs::msg::String>("flight/range_status", 1);
    const bool mounting = declare_parameter("downward_mount_verified", false);
    if (source_ != "unavailable") {
      if (!mounting || !std::isfinite(scale_) || scale_ <= 0 || !std::isfinite(latency_) ||
          latency_ < 0 || latency_ > .1 || voltage_.size() < 3 || voltage_.size() > 128 ||
          voltage_.size() != distance_.size())
        throw std::invalid_argument(
            "measured range mounting, ADC scale and monotonic calibration required");
      for (std::size_t i = 0; i < voltage_.size(); ++i)
        if (!std::isfinite(voltage_[i]) || voltage_[i] <= 0 || !std::isfinite(distance_[i]) ||
            distance_[i] < .1 || distance_[i] > .8 ||
            (i && (voltage_[i] <= voltage_[i - 1] || distance_[i] >= distance_[i - 1])))
          throw std::invalid_argument(
              "Sharp range calibration must cover only its monotonic 10-80 cm branch");
      if (source_ == "ads1115") {
#ifdef __linux__
        const int address = declare_parameter("i2c_address", 0x48);
        if (address < 0x48 || address > 0x4b)
          throw std::invalid_argument("invalid installed ADS1115 address");
        fd_ = ::open(path_.c_str(), O_RDWR | O_CLOEXEC);
        const unsigned char config[] = {1, 0xc2, 0x83};  // AIN0, ±4.096 V, continuous 128 SPS.
        if (fd_ < 0 || ::ioctl(fd_, I2C_SLAVE, address) < 0 || ::write(fd_, config, 3) != 3)
          throw std::runtime_error("installed ADS1115 unavailable");
#else
        throw std::runtime_error("ADS1115 requires Linux I2C");
#endif
      } else if (source_ != "iio")
        throw std::invalid_argument("unsupported installed ADC interface");
    }
    timer_ = create_wall_timer(std::chrono::milliseconds(50), [this] { sample(); });
  }
  ~RangeSensor() override {
    if (fd_ >= 0)
      ::close(fd_);
  }

 private:
  void sample() {
    double raw = 0;
    bool available = false;
    if (source_ == "iio") {
      std::ifstream input(path_);
      available = bool(input >> raw);
    } else if (source_ == "ads1115" && fd_ >= 0) {
      unsigned char reg = 0, bytes[2]{};
      if (::write(fd_, &reg, 1) == 1 && ::read(fd_, bytes, 2) == 2) {
        raw = static_cast<std::int16_t>((std::uint16_t(bytes[0]) << 8) | bytes[1]);
        available = true;
      }
    }
    const double voltage = raw * scale_;
    auto hi = std::lower_bound(voltage_.begin(), voltage_.end(), voltage);
    if (!available || !std::isfinite(voltage) || hi == voltage_.begin() || hi == voltage_.end()) {
      std_msgs::msg::String d;
      d.data =
          "range unavailable/outside calibrated monotonic branch; ground confirmation inhibited";
      diagnostics_->publish(d);
      return;
    }
    const auto i = static_cast<std::size_t>(hi - voltage_.begin());
    const double alpha = (voltage - voltage_[i - 1]) / (voltage_[i] - voltage_[i - 1]);
    sensor_msgs::msg::Range m;
    m.header.stamp = now() - rclcpp::Duration::from_seconds(latency_);
    m.header.frame_id = "range_down";
    m.radiation_type = m.INFRARED;
    m.min_range = .1;
    m.max_range = .8;
    m.field_of_view = 0;  // No unmeasured cone is used as free-space evidence.
    m.range = distance_[i - 1] + alpha * (distance_[i] - distance_[i - 1]);
    publisher_->publish(m);
  }
  std::string source_, path_;
  double scale_{}, latency_{};
  std::vector<double> voltage_, distance_;
  int fd_{-1};
  rclcpp::Publisher<sensor_msgs::msg::Range>::SharedPtr publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr diagnostics_;
  rclcpp::TimerBase::SharedPtr timer_;
};
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<RangeSensor>());
  } catch (const std::exception& e) {
    RCLCPP_FATAL(rclcpp::get_logger("range_sensor"), "%s", e.what());
    rclcpp::shutdown();
    return 2;
  }
  rclcpp::shutdown();
  return 0;
}
