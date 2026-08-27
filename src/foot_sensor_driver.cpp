#include <array>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <fcntl.h>
#include <string>
#include <termios.h>
#include <unistd.h>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp/qos.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_msgs/msg/key_value.hpp"
#include "foot_sensor_driver/msg/foot_sensor_data.hpp"

namespace {
constexpr uint16_t kMagic = 0xA55A;
constexpr uint8_t kVersion = 1;
constexpr size_t kSensorCount = 8;

struct __attribute__((packed)) SerialSensorFrame {
  uint16_t magic;
  uint8_t version;
  uint8_t frame_size;
  uint32_t sequence;
  uint64_t timestamp_us;
  uint8_t valid_mask;
  uint8_t trigger;
  uint16_t status_flags;
  float pressure_in_h2o[kSensorCount];
  float temperature_c[kSensorCount];
  uint16_t crc;
};
static_assert(sizeof(SerialSensorFrame) == 86);

diagnostic_msgs::msg::KeyValue diagnostic_value(std::string key, std::string value) {
  diagnostic_msgs::msg::KeyValue result;
  result.key = std::move(key);
  result.value = std::move(value);
  return result;
}

uint16_t crc16_ccitt(const uint8_t *data, size_t length) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < length; ++i) {
    crc ^= static_cast<uint16_t>(data[i]) << 8;
    for (uint8_t bit = 0; bit < 8; ++bit) {
      crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021)
                           : static_cast<uint16_t>(crc << 1);
    }
  }
  return crc;
}
}  // namespace

class FootSensorSerialNode : public rclcpp::Node {
public:
  FootSensorSerialNode() : Node("foot_sensor_driver") {
    port_ = declare_parameter<std::string>("port", "/dev/foot_sensors");
    const auto topic = declare_parameter<std::string>("topic", "/foot_sensors/data");
    frame_id_ = declare_parameter<std::string>("frame_id", "foot_sensors");
    publisher_ = create_publisher<foot_sensor_driver::msg::FootSensorData>(
        topic, rclcpp::SensorDataQoS());
    diagnostic_publisher_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
        "/diagnostics", 10);
    diagnostic_timer_ = create_wall_timer(std::chrono::seconds(1),
        [this]() { publish_diagnostics(); });
    timer_ = create_wall_timer(std::chrono::milliseconds(1), [this]() { poll_serial(); });
    open_serial();
    RCLCPP_INFO(get_logger(), "Publishing %s from %s", topic.c_str(), port_.c_str());
  }

  ~FootSensorSerialNode() override {
    if (serial_fd_ >= 0) close(serial_fd_);
  }

private:
  void open_serial() {
    if (serial_fd_ >= 0) return;
    serial_fd_ = open(port_.c_str(), O_RDONLY | O_NOCTTY | O_NONBLOCK);
    if (serial_fd_ < 0) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "Cannot open %s: %s", port_.c_str(), std::strerror(errno));
      return;
    }

    termios tty{};
    if (tcgetattr(serial_fd_, &tty) != 0) {
      RCLCPP_ERROR(get_logger(), "tcgetattr(%s): %s", port_.c_str(), std::strerror(errno));
      close(serial_fd_);
      serial_fd_ = -1;
      return;
    }
    cfmakeraw(&tty);
    cfsetispeed(&tty, B921600);
    cfsetospeed(&tty, B921600);
    tty.c_cflag |= CLOCAL | CREAD;
    tty.c_cflag &= ~CRTSCTS;
    tty.c_cc[VMIN] = 0;
    tty.c_cc[VTIME] = 0;
    if (tcsetattr(serial_fd_, TCSANOW, &tty) != 0) {
      RCLCPP_ERROR(get_logger(), "tcsetattr(%s): %s", port_.c_str(), std::strerror(errno));
      close(serial_fd_);
      serial_fd_ = -1;
      return;
    }
    tcflush(serial_fd_, TCIFLUSH);
    RCLCPP_INFO(get_logger(), "Opened %s at 921600 baud", port_.c_str());
  }

  void poll_serial() {
    if (serial_fd_ < 0) {
      open_serial();
      return;
    }
    std::array<uint8_t, 4096> chunk{};
    while (true) {
      const ssize_t count = read(serial_fd_, chunk.data(), chunk.size());
      if (count > 0) {
        buffer_.insert(buffer_.end(), chunk.begin(), chunk.begin() + count);
      } else if (count == 0 || errno == EAGAIN || errno == EWOULDBLOCK) {
        break;
      } else {
        RCLCPP_WARN(get_logger(), "Serial read failed: %s; reconnecting", std::strerror(errno));
        close(serial_fd_);
        serial_fd_ = -1;
        buffer_.clear();
        return;
      }
    }
    parse_frames();
  }

  void parse_frames() {
    constexpr uint8_t magic_low = static_cast<uint8_t>(kMagic & 0xFF);
    constexpr uint8_t magic_high = static_cast<uint8_t>(kMagic >> 8);
    while (buffer_.size() >= 2) {
      size_t offset = 0;
      for (; offset + 1 < buffer_.size(); ++offset) {
        if (buffer_[offset] == magic_low && buffer_[offset + 1] == magic_high) break;
      }
      if (offset + 1 >= buffer_.size()) {
        const bool keep_low = buffer_.back() == magic_low;
        buffer_.assign(keep_low ? 1 : 0, magic_low);
        return;
      }
      if (offset) buffer_.erase(buffer_.begin(), buffer_.begin() + offset);
      if (buffer_.size() < sizeof(SerialSensorFrame)) return;

      SerialSensorFrame frame{};
      std::memcpy(&frame, buffer_.data(), sizeof(frame));
      const bool header_ok = frame.magic == kMagic && frame.version == kVersion &&
                             frame.frame_size == sizeof(SerialSensorFrame);
      const uint16_t expected_crc = crc16_ccitt(buffer_.data(), sizeof(frame) - sizeof(frame.crc));
      if (!header_ok || frame.crc != expected_crc) {
        ++crc_errors_;
        buffer_.erase(buffer_.begin());
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                             "Serial resynchronization (CRC/header errors: %zu)", crc_errors_);
        continue;
      }
      publish(frame);
      buffer_.erase(buffer_.begin(), buffer_.begin() + sizeof(frame));
    }
  }

  void publish(const SerialSensorFrame &frame) {
    if (have_sequence_) {
      const uint32_t dropped = frame.sequence - last_sequence_ - 1U;
      if (dropped != 0U) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                             "Dropped %u ESP32 frame(s)", dropped);
      }
    }
    last_sequence_ = frame.sequence;
    have_sequence_ = true;

    foot_sensor_driver::msg::FootSensorData message;
    message.header.stamp = now();
    message.header.frame_id = frame_id_;
    message.sequence = frame.sequence;
    message.device_timestamp_us = frame.timestamp_us;
    message.trigger = frame.trigger != 0;
    message.i2c_controller_ready[0] = (frame.status_flags & (1U << 0)) != 0;
    message.mux_ready[0] = (frame.status_flags & (1U << 1)) != 0;
    message.i2c_controller_ready[1] = (frame.status_flags & (1U << 2)) != 0;
    message.mux_ready[1] = (frame.status_flags & (1U << 3)) != 0;
    for (size_t i = 0; i < kSensorCount; ++i) {
      message.valid[i] = (frame.valid_mask & (1U << i)) != 0;
      message.pressure_in_h2o[i] = frame.pressure_in_h2o[i];
      message.temperature_c[i] = frame.temperature_c[i];
    }
    last_frame_time_ = now();
    last_valid_mask_ = frame.valid_mask;
    last_status_flags_ = frame.status_flags;
    have_frame_ = true;
    publisher_->publish(message);
  }

  void publish_diagnostics() {
    using Status = diagnostic_msgs::msg::DiagnosticStatus;
    diagnostic_msgs::msg::DiagnosticArray array;
    array.header.stamp = now();

    Status connection;
    connection.name = std::string(get_fully_qualified_name()) + "/serial";
    connection.hardware_id = port_;
    if (serial_fd_ < 0) {
      connection.level = Status::ERROR;
      connection.message = "ESP32 serial device not connected; retrying";
    } else if (!have_frame_) {
      connection.level = Status::WARN;
      connection.message = "Serial device open, waiting for a valid ESP32 frame";
    } else {
      const double age = (now() - last_frame_time_).seconds();
      connection.values.push_back(diagnostic_value("last_frame_age_s", std::to_string(age)));
      connection.values.push_back(diagnostic_value("crc_errors", std::to_string(crc_errors_)));
      if (age > 1.0) {
        connection.level = Status::ERROR;
        connection.message = "ESP32 data stream is stale";
      } else {
        connection.level = Status::OK;
        connection.message = "ESP32 serial stream active";
      }
    }
    array.status.push_back(connection);

    Status hardware;
    hardware.name = std::string(get_fully_qualified_name()) + "/sensors";
    hardware.hardware_id = "ESP32 foot sensor board";
    if (!have_frame_) {
      hardware.level = Status::STALE;
      hardware.message = "No hardware status received";
    } else {
      const bool controller0 = (last_status_flags_ & (1U << 0)) != 0;
      const bool mux0 = (last_status_flags_ & (1U << 1)) != 0;
      const bool controller1 = (last_status_flags_ & (1U << 2)) != 0;
      const bool mux1 = (last_status_flags_ & (1U << 3)) != 0;
      size_t valid_count = 0;
      std::string missing;
      for (size_t i = 0; i < kSensorCount; ++i) {
        if (last_valid_mask_ & (1U << i)) ++valid_count;
        else missing += (missing.empty() ? "" : ",") + std::to_string(i);
      }
      hardware.values.push_back(diagnostic_value("i2c0_controller", controller0 ? "ready" : "failed"));
      hardware.values.push_back(diagnostic_value("i2c0_mux", mux0 ? "found" : "not found"));
      hardware.values.push_back(diagnostic_value("i2c1_controller", controller1 ? "ready" : "failed"));
      hardware.values.push_back(diagnostic_value("i2c1_mux", mux1 ? "found" : "not found"));
      hardware.values.push_back(diagnostic_value("valid_sensor_count", std::to_string(valid_count)));
      hardware.values.push_back(diagnostic_value("missing_sensor_ids", missing));
      if (!controller0 || !controller1) {
        hardware.level = Status::ERROR;
        hardware.message = "ESP32 I2C controller initialization failed";
      } else if (!mux0 || !mux1) {
        hardware.level = Status::ERROR;
        hardware.message = "One or more multiplexers not found; ESP32 is retrying";
      } else if (valid_count == 0) {
        hardware.level = Status::ERROR;
        hardware.message = "No foot sensors responding; ESP32 is retrying";
      } else if (valid_count < kSensorCount) {
        hardware.level = Status::WARN;
        hardware.message = "One or more foot sensors missing; ESP32 is retrying";
      } else {
        hardware.level = Status::OK;
        hardware.message = "Both multiplexers and all eight sensors are operational";
      }
    }
    array.status.push_back(hardware);
    diagnostic_publisher_->publish(array);
  }

  std::string port_;
  std::string frame_id_;
  int serial_fd_{-1};
  std::vector<uint8_t> buffer_;
  size_t crc_errors_{0};
  uint32_t last_sequence_{0};
  bool have_sequence_{false};
  bool have_frame_{false};
  uint8_t last_valid_mask_{0};
  uint16_t last_status_flags_{0};
  rclcpp::Time last_frame_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Publisher<foot_sensor_driver::msg::FootSensorData>::SharedPtr publisher_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostic_publisher_;
  rclcpp::TimerBase::SharedPtr diagnostic_timer_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FootSensorSerialNode>());
  rclcpp::shutdown();
  return 0;
}
