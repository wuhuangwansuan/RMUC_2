#include "rm_serial_driver/rm_serial_driver.hpp"

#include <algorithm>
#include <boost/asio/write.hpp>
#include <cmath>
#include <iomanip>
#include <map>
#include <sstream>
#include <stdexcept>

#include "rclcpp_components/register_node_macro.hpp"

namespace rm_serial_driver
{
using namespace std::chrono_literals;
namespace
{
double positive(double value)
{
  if (!std::isfinite(value) || value <= 0.0) {
    throw std::invalid_argument("Timeout must be finite and positive");
  }
  return value;
}

std::string hexDump(const uint8_t * bytes, size_t size)
{
  std::ostringstream stream;
  stream << std::hex << std::setfill('0');
  for (size_t i = 0; i < size; ++i) {
    stream << std::setw(2) << static_cast<unsigned>(bytes[i]) << ' ';
  }
  return stream.str();
}
}  // namespace

RMSerialDriver::RMSerialDriver(const rclcpp::NodeOptions & options)
: Node("rm_serial_driver", options),
  dry_run_(option("dry_run", false)),
  debug_hex_(option("debug_raw_hex", false)),
  device_(option<std::string>("device_name", "/dev/ttyACM0")),
  guard_(option("require_motion_enable", true),
         positive(option("enable_timeout_sec", 0.4)),
         positive(option("velocity_timeout_sec", 0.25)))
{
  const int baud = option("baud_rate", 115200);
  if (baud <= 0 || device_.empty()) {
    throw std::invalid_argument("Invalid baud_rate or device_name");
  }
  baud_ = Serial::baud_rate(baud);
  using Flow = Serial::flow_control;
  using Parity = Serial::parity;
  using Stop = Serial::stop_bits;
  const std::map<std::string, Flow::type> flow{
    {"none", Flow::none}, {"software", Flow::software}, {"hardware", Flow::hardware}};
  const std::map<std::string, Parity::type> parity{
    {"none", Parity::none}, {"odd", Parity::odd}, {"even", Parity::even}};
  const std::map<std::string, Stop::type> stop{
    {"1", Stop::one}, {"1.0", Stop::one}, {"1.5", Stop::onepointfive},
    {"2", Stop::two}, {"2.0", Stop::two}};
  flow_ = Flow(flow.at(option<std::string>("flow_control", "none")));
  parity_ = Parity(parity.at(option<std::string>("parity", "none")));
  stop_bits_ = Stop(stop.at(option<std::string>("stop_bits", "1")));

  using namespace pb_rm_interfaces::msg;
  events_ = create_publisher<EventData>("referee/event_data", 10);
  game_ = create_publisher<GameStatus>("referee/game_status", 10);
  robot_ = create_publisher<RobotStatus>("referee/robot_status", 10);
  rfid_ = create_publisher<RfidStatus>("referee/rfid_status", 10);
  mode_ = create_publisher<std_msgs::msg::Int32>("rm_serial_driver/received_robot_mode", 10);

  // A status update must never refresh velocity or cause a stale packet to be resent.
  status_sub_ = create_subscription<std_msgs::msg::Int32>(
    "sentry_status", rclcpp::SensorDataQoS().keep_last(1),
    [this](const std_msgs::msg::Int32 & input) {
      std_msgs::msg::Int32 msg;
      msg.data = std::clamp(input.data, 0, 255);
      status_ = static_cast<uint8_t>(msg.data);
      mode_->publish(msg);
    });
  twist_sub_ = create_subscription<geometry_msgs::msg::Twist>(
    "cmd_vel_base_real_yaw", rclcpp::SensorDataQoS().keep_last(1),
    [this](const geometry_msgs::msg::Twist & msg) {
      guard_.setVelocity(msg.linear.x, msg.linear.y, msg.angular.z, Clock::now());
    });
  if (get_parameter("require_motion_enable").as_bool()) {
    permit_sub_ = create_subscription<std_msgs::msg::Bool>(
      "rmul_3v3/motion_enabled", 1, [this](const std_msgs::msg::Bool & msg) {
        guard_.permit(msg.data, Clock::now());
      });
  } else {
    RCLCPP_WARN(get_logger(), "Legacy mode: decision motion permission disabled");
  }
  if (dry_run_) {
    RCLCPP_WARN(get_logger(), "dry_run: serial port disabled");
  }
  timer_ = create_wall_timer(5ms, [this]() { tick(); });
}

void RMSerialDriver::tick()
{
  try {
    if (!dry_run_) {
      if (io_.stopped()) {
        io_.restart();
      }
      // Bound the work per tick even on a noisy link.
      for (int i = 0; i < 16 && io_.poll_one() != 0; ++i) {}
      if (!port_.is_open()) {
        if (Clock::now() < retry_at_) {
          return;
        }
        connect();
      }
    }
    const auto age = Clock::now() - last_send_;
    if (writing_ && age > 200ms) {
      disconnect("write timeout");
    } else if (!writing_ && age >= 20ms) {
      send();
    }
  } catch (const boost::system::system_error & error) {
    disconnect(error.what());
  }
}

void RMSerialDriver::connect()
{
  port_.open(device_);
  port_.set_option(baud_);
  port_.set_option(Serial::character_size(8));
  port_.set_option(flow_);
  port_.set_option(parity_);
  port_.set_option(stop_bits_);
  guard_.reset();
  decoder_ = FrameDecoder{};
  RCLCPP_INFO(get_logger(), "Opened %s, RX 17 B, TX 16 B", device_.c_str());
  readChunk();
}

void RMSerialDriver::disconnect(const std::string & reason)
{
  Error ignored;
  port_.close(ignored);
  writing_ = false;
  guard_.reset();
  retry_at_ = Clock::now() + 1s;
  RCLCPP_WARN_THROTTLE(
    get_logger(), *get_clock(), 2000, "Serial %s: %s, retrying", device_.c_str(), reason.c_str());
}

void RMSerialDriver::readChunk()
{
  port_.async_read_some(boost::asio::buffer(chunk_), [this](Error error, size_t size) {
    if (!port_.is_open()) {
      return;
    }
    if (error || size == 0) {
      disconnect(error ? error.message() : "empty read");
      return;
    }
    if (debug_hex_) {
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 1000, "RX: %s", hexDump(chunk_.data(), size).c_str());
    }
    ReceivePacket packet{};
    for (size_t i = 0; i < size; ++i) {
      const auto result = decoder_.push(chunk_[i], packet);
      if (result == FrameDecoder::Result::Ready) {
        publish(packet);
      } else if (result == FrameDecoder::Result::BadCrc) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Invalid CRC16, resynchronizing");
      }
    }
    readChunk();
  });
}

void RMSerialDriver::publish(const ReceivePacket & packet)
{
  using namespace pb_rm_interfaces::msg;
  GameStatus game;
  game.game_progress = packet.game_process;
  game.stage_remain_time = packet.remain_time;
  game_->publish(game);

  RobotStatus robot;
  robot.current_hp = packet.current_hp;
  robot.projectile_allowance_17mm = packet.projectile_allowance;
  robot.robot_id = packet.robot_id;
  robot_->publish(robot);

  RfidStatus rfid;
  rfid.friendly_supply_zone_non_exchange = packet.friendly_supply_zone_non_exchange;
  rfid.friendly_supply_zone_exchange = packet.friendly_supply_zone_exchange;
  rfid.friendly_fortress_gain_point = packet.friendly_fortress_gain_point;
  rfid_->publish(rfid);

  EventData event;
  event.base_hp = packet.base_hp;
  event.fortress_gain_zone = packet.fortress_status;
  events_->publish(event);
  RCLCPP_INFO_THROTTLE(
    get_logger(), *get_clock(), 1000, "RX id=%d game=%d time=%d hp=%d ammo=%d supply=%d",
    robot.robot_id, game.game_progress, game.stage_remain_time, robot.current_hp,
    robot.projectile_allowance_17mm,
    rfid.friendly_supply_zone_non_exchange || rfid.friendly_supply_zone_exchange);
}

void RMSerialDriver::send()
{
  last_send_ = Clock::now();
  outgoing_ = guard_.sample(status_, last_send_);
  RCLCPP_INFO_THROTTLE(
    get_logger(), *get_clock(), 1000, "TX vx=%.3f vy=%.3f vz=%.3f status=%d",
    outgoing_.vx, outgoing_.vy, outgoing_.vz, outgoing_.status);
  if (dry_run_) {
    return;
  }
  crc16::Append_CRC16_Check_Sum(reinterpret_cast<uint8_t *>(&outgoing_), sizeof(outgoing_));
  writing_ = true;
  // async_write completes the entire frame, including any partial writes.
  boost::asio::async_write(
    port_, boost::asio::buffer(&outgoing_, sizeof(outgoing_)),
    [this](Error error, size_t) {
      writing_ = false;
      if (error && port_.is_open()) {
        disconnect(error.message());
      }
    });
}
}  // namespace rm_serial_driver

RCLCPP_COMPONENTS_REGISTER_NODE(rm_serial_driver::RMSerialDriver)
