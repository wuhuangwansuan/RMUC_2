#ifndef RM_SERIAL_DRIVER__RM_SERIAL_DRIVER_HPP_
#define RM_SERIAL_DRIVER__RM_SERIAL_DRIVER_HPP_

#include <array>
#include <boost/asio/io_context.hpp>
#include <boost/asio/serial_port.hpp>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "pb_rm_interfaces/msg/event_data.hpp"
#include "pb_rm_interfaces/msg/game_status.hpp"
#include "pb_rm_interfaces/msg/rfid_status.hpp"
#include "pb_rm_interfaces/msg/robot_status.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rm_serial_driver/packet.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/int32.hpp"

namespace rm_serial_driver
{
// Only the permission heartbeat can renew permission. Neither a posture change
// nor re-enabling motion can renew an old velocity sample.
class MotionGuard
{
public:
  using Time = std::chrono::steady_clock::time_point;
  MotionGuard(bool require_permission, double permission_timeout, double velocity_timeout)
  : required_(require_permission),
    permission_timeout_(permission_timeout),
    velocity_timeout_(velocity_timeout)
  {
  }

  void reset()
  {
    enabled_ = false;
    clearVelocity();
  }

  void permit(bool enabled, Time now)
  {
    if (!enabled || !permitted(now)) {
      clearVelocity();
    }
    enabled_ = enabled;
    permission_time_ = now;
  }

  void setVelocity(float x, float y, float z, Time now)
  {
    if (!permitted(now) || !primed_ ||
        !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
      velocity_ = SendPacket{};
      return;
    }
    velocity_.vx = x;
    velocity_.vy = y;
    velocity_.vz = z;
    velocity_time_ = now;
  }

  SendPacket sample(uint8_t status, Time now)
  {
    if (!permitted(now)) {
      reset();
    } else {
      primed_ = true;  // First packet after enabling is zero. Wait for a new Twist.
      if (now - velocity_time_ >= velocity_timeout_) {
        velocity_ = SendPacket{};
      }
    }
    SendPacket packet = velocity_;
    packet.status = status;
    return packet;
  }

private:
  bool permitted(Time now) const
  {
    return !required_ || (enabled_ && now - permission_time_ < permission_timeout_);
  }

  void clearVelocity()
  {
    velocity_ = SendPacket{};
    primed_ = false;
  }

  const bool required_;
  const std::chrono::duration<double> permission_timeout_, velocity_timeout_;
  bool enabled_ = false;
  bool primed_ = false;
  Time permission_time_{}, velocity_time_{};
  SendPacket velocity_{};
};

class RMSerialDriver : public rclcpp::Node
{
public:
  explicit RMSerialDriver(const rclcpp::NodeOptions & options);

private:
  using Clock = std::chrono::steady_clock;
  using Serial = boost::asio::serial_port;
  using Error = boost::system::error_code;

  // Changing a launch-only setting (especially dry_run) must never report
  // success while I/O continues with the previous value.
  template<typename T>
  T option(const std::string & name, T fallback)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    return declare_parameter<T>(name, fallback, descriptor);
  }

  void tick();
  void connect();
  void disconnect(const std::string & reason);
  void readChunk();
  void publish(const ReceivePacket & packet);
  void send();

  const bool dry_run_;
  const bool debug_hex_;
  const std::string device_;
  MotionGuard guard_;
  uint8_t status_ = 3;
  Serial::baud_rate baud_;
  Serial::flow_control flow_;
  Serial::parity parity_;
  Serial::stop_bits stop_bits_;

  // All I/O completions run on the ROS timer, in the same mutually exclusive
  // callback group as the command subscriptions. No blocking reader to join.
  FrameDecoder decoder_;
  std::array<uint8_t, 256> chunk_{};
  SendPacket outgoing_{};
  boost::asio::io_context io_;
  Serial port_{io_};
  bool writing_ = false;
  Clock::time_point retry_at_{}, last_send_{};

  rclcpp::Publisher<pb_rm_interfaces::msg::EventData>::SharedPtr events_;
  rclcpp::Publisher<pb_rm_interfaces::msg::GameStatus>::SharedPtr game_;
  rclcpp::Publisher<pb_rm_interfaces::msg::RobotStatus>::SharedPtr robot_;
  rclcpp::Publisher<pb_rm_interfaces::msg::RfidStatus>::SharedPtr rfid_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr mode_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr twist_sub_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr status_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr permit_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace rm_serial_driver

#endif  // RM_SERIAL_DRIVER__RM_SERIAL_DRIVER_HPP_
