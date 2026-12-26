// SPDX-License-Identifier: Apache-2.0

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "example_interfaces/msg/float32.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "pb2025_sentry_behavior/rmul_3v3_policy.hpp"
#include "pb_rm_interfaces/msg/game_status.hpp"
#include "pb_rm_interfaces/msg/rfid_status.hpp"
#include "pb_rm_interfaces/msg/robot_status.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/int32.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"

namespace pb2025_sentry_behavior::rmul_3v3
{
using Pose = std::array<double, 3>;
inline double steadySeconds()
{
  return std::chrono::duration<double>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

// The node uses one mutually exclusive callback group. Only one goal can be
// pending/accepted here. Close the velocity gate immediately during cancellation.
class Navigation
{
  using Action = nav2_msgs::action::NavigateToPose;
  using Client = rclcpp_action::Client<Action>;
  using Handle = rclcpp_action::ClientGoalHandle<Action>;

public:
  Navigation(rclcpp::Node & node, const std::string & action, const std::string & frame,
             double retry_sec, double response_sec)
  : node_(node), client_(rclcpp_action::create_client<Action>(&node, action)),
    frame_(frame), retry_(retry_sec), response_(response_sec)
  {
  }

  bool arrived() const { return arrived_; }
  bool active() const { return handle_ && !cancelling_; }
  bool ready() const { return client_->action_server_is_ready(); }
  bool idle() const { return !pending_ && !handle_; }

  void cancel()
  {
    arrived_ = false;
    retry_at_ = 0.0;
    if (idle() || cancelling_) {
      return;
    }
    cancelling_ = true;
    deadline_ = steadySeconds() + response_;
    if (handle_) {
      requestCancel(handle_);
    }
  }

  // Replacing a goal waits for its terminal result without blocking the executor.
  // A timed-out request may still be accepted later, so cancel its exact handle.
  std::string poll(double now)
  {
    if ((pending_ || cancelling_) && now >= deadline_) {
      ++seq_;
      const bool cancel_failed = cancelling_;
      pending_ = cancelling_ = false;
      handle_.reset();
      retry_at_ = now + retry_;
      RCLCPP_WARN(node_.get_logger(), "Navigation %s timeout",
                  cancel_failed ? "cancel" : "response");
      return cancel_failed ? "navigation cancel timeout" : "";
    }
    if (active() && !ready()) {
      return "navigation server disconnected";
    }
    return {};
  }

  void drive(const Pose & pose, double now, double home_timeout)
  {
    if (active() && home_timeout > 0 && now - sent_at_ >= home_timeout) {
      RCLCPP_WARN(node_.get_logger(), "Home goal timed out, retrying home");
      cancel();
      retry_at_ = now + retry_;
    }
    if (!idle() || arrived_ || now < retry_at_) {
      return;
    }
    if (!ready()) {
      RCLCPP_WARN(node_.get_logger(), "Waiting for navigation action server");
      retry_at_ = now + retry_;
      return;
    }
    Action::Goal goal;
    goal.pose.header.frame_id = frame_;
    goal.pose.header.stamp = node_.now();
    goal.pose.pose.position.x = pose[0];
    goal.pose.pose.position.y = pose[1];
    goal.pose.pose.orientation.z = std::sin(pose[2] / 2.0);
    goal.pose.pose.orientation.w = std::cos(pose[2] / 2.0);

    const auto seq = ++seq_;
    pending_ = true;
    sent_at_ = now;
    deadline_ = now + response_;
    Client::SendGoalOptions options;
    options.goal_response_callback = [this, seq](Handle::SharedPtr handle) {
      if (seq != seq_) {
        if (handle) {
          requestCancel(handle);
        }
        return;
      }
      pending_ = false;
      handle_ = handle;
      if (!handle_) {
        if (!cancelling_) {
          RCLCPP_WARN(node_.get_logger(), "Navigation goal rejected");
          retry_at_ = steadySeconds() + retry_;
        }
        cancelling_ = false;
      } else if (cancelling_) {
        requestCancel(handle_);
      }
    };
    options.result_callback = [this, seq](const Handle::WrappedResult & result) {
      if (seq != seq_) {
        return;
      }
      handle_.reset();
      if (cancelling_) {
        cancelling_ = false;
        return;
      }
      arrived_ = result.code == rclcpp_action::ResultCode::SUCCEEDED;
      if (!arrived_) {
        RCLCPP_WARN(node_.get_logger(), "Navigation result code %d, retrying",
                    static_cast<int>(result.code));
        retry_at_ = steadySeconds() + retry_;
      }
    };
    RCLCPP_INFO(node_.get_logger(), "Send goal #%lu (%.2f, %.2f, %.2f)",
                static_cast<unsigned long>(seq), pose[0], pose[1], pose[2]);
    try {
      client_->async_send_goal(goal, options);
    } catch (const std::exception & error) {
      ++seq_;
      pending_ = false;
      retry_at_ = now + retry_;
      RCLCPP_ERROR(node_.get_logger(), "Cannot send goal: %s", error.what());
    }
  }

private:
  void requestCancel(const Handle::SharedPtr & handle)
  {
    try {
      client_->async_cancel_goal(handle);
    } catch (const std::exception & error) {
      RCLCPP_WARN(node_.get_logger(), "Cannot cancel goal: %s", error.what());
    }
  }

  rclcpp::Node & node_;
  Client::SharedPtr client_;
  Handle::SharedPtr handle_;
  const std::string frame_;
  const double retry_, response_;
  uint64_t seq_ = 0;
  double sent_at_ = 0, deadline_ = 0, retry_at_ = 0;
  bool pending_ = false, cancelling_ = false, arrived_ = false;
};

struct Settings
{
  Pose home, a, b;
  Strategy strategy;

  static Pose point(const rclcpp::Parameter & value)
  {
    const auto & data = value.as_double_array();
    if (data.size() != 3 ||
        !std::all_of(data.begin(), data.end(), [](double v) { return std::isfinite(v); })) {
      throw std::invalid_argument(value.get_name() + " must contain finite [x, y, yaw]");
    }
    return {data[0], data[1], data[2]};
  }

  const Pose & pose(Target target) const
  {
    return target == Target::Home ? home : (target == Target::A ? a : b);
  }

  // Validate the whole candidate, including cross-field constraints, before use.
  static Settings read(rclcpp::Node & node, const std::vector<rclcpp::Parameter> & changes = {})
  {
    const auto param = [&](const std::string & key) {
      for (const auto & p : changes) {
        if (p.get_name() == key) {
          return p;
        }
      }
      return node.get_parameter(key);
    };
    Settings settings;
    settings.home = point(param("home_pose"));
    settings.a = point(param("patrol_point_1"));
    settings.b = point(param("patrol_point_2"));
    const auto low = param("low_hp_threshold").as_int();
    const auto recover = param("recover_hp_threshold").as_int();
    const auto minimum = param("min_resume_hp_after_timeout").as_int();
    if (low < 1 || minimum <= low || recover < minimum || recover > 65535) {
      throw std::invalid_argument("Expected 1 <= low_hp < timeout_hp <= recover_hp <= 65535");
    }
    auto & s = settings.strategy;
    s.low_hp = low;
    s.recover_hp = recover;
    s.timeout_hp = minimum;
    s.dwell_sec = param("patrol_dwell_sec").as_double();
    s.supply_sec = param("max_supply_wait_sec").as_double();
    s.goal_sec = param("goal_timeout_sec").as_double();
    if (!std::isfinite(s.dwell_sec) || !std::isfinite(s.supply_sec) ||
        !std::isfinite(s.goal_sec) || s.dwell_sec < 0) {
      throw std::invalid_argument("Timers must be finite and dwell must be non-negative");
    }
    return settings;
  }
};

using namespace std::chrono_literals;
using namespace pb_rm_interfaces::msg;
using Trigger = std_srvs::srv::Trigger;

class Decision : public rclcpp::Node
{
public:
  Decision()
  : Node("rmul_3v3_decision"), buffer_(get_clock()), listener_(buffer_, this, false),
    global_frame_(fixed<std::string>("global_frame", "map")),
    base_frame_(fixed<std::string>("robot_base_frame", "gimbal_yaw_fake")),
    offline_(fixed("ignore_game_status", false)),
    use_rfid_(fixed("use_rfid_confirm_supply", true)),
    referee_timeout_(positive("referee_timeout_sec", 1.0)),
    tf_timeout_(positive("tf_timeout_sec", 0.5)),
    home_radius_(positive("rfid_home_radius", 0.35)),
    idle_(status("status_idle", 3)), patrol_(status("status_patrol_move", 3)),
    dwell_(status("status_patrol_dwell", 1)), home_(status("status_go_home", 3)),
    supply_(status("status_supply", 3)),
    nav_(*this, fixed<std::string>("navigate_action_name", "navigate_to_pose"), global_frame_,
         positive("goal_retry_interval_sec", 2.0), positive("goal_response_timeout_sec", 2.0))
  {
    declare_parameter<std::vector<double>>("home_pose", {-0.9, -6.0, 0.0});
    declare_parameter<std::vector<double>>("patrol_point_1", {5.7, -2.93, 0.0});
    declare_parameter<std::vector<double>>("patrol_point_2", {2.7, -0.53, 0.0});
    declare_parameter("low_hp_threshold", 150);
    declare_parameter("recover_hp_threshold", 380);
    declare_parameter("min_resume_hp_after_timeout", 250);
    declare_parameter("max_supply_wait_sec", 20.0);
    declare_parameter("patrol_dwell_sec", 10.0);
    declare_parameter("goal_timeout_sec", 25.0);
    config_ = Settings::read(*this);
    param_callback_ = add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & changes) {
        rcl_interfaces::msg::SetParametersResult result;
        try {
          Settings::read(*this, changes);
          result.successful = true;
          reload_ = true;  // Re-read committed values on the executor's next tick.
        } catch (const std::exception & ex) {
          result.reason = ex.what();
        }
        return result;
      });

    game_sub_ = create_subscription<GameStatus>(
      "referee/game_status", 1, [this](const GameStatus & msg) {
        const double time = steadySeconds();
        if (!offline_ && game_time_) {
          checkGap(time - *game_time_, "game status timeout");
        }
        running_ = msg.game_progress == GameStatus::RUNNING;
        game_time_ = time;
      });
    robot_sub_ = create_subscription<RobotStatus>(
      "referee/robot_status", 1, [this](const RobotStatus & msg) {
        const double time = steadySeconds();
        if (hp_) {
          checkGap(time - hp_time_, "robot HP timeout");
        }
        hp_ = msg.current_hp;
        hp_time_ = time;
      });
    rfid_sub_ = create_subscription<RfidStatus>(
      "referee/rfid_status", 1, [this](const RfidStatus & msg) {
        in_supply_ = msg.friendly_supply_zone_non_exchange || msg.friendly_supply_zone_exchange;
        rfid_time_ = steadySeconds();
      });
    permit_pub_ = create_publisher<std_msgs::msg::Bool>("rmul_3v3/motion_enabled", 1);
    status_pub_ = create_publisher<std_msgs::msg::Int32>("sentry_status", 1);
    spin_pub_ = create_publisher<example_interfaces::msg::Float32>("cmd_spin", 1);
    state_pub_ = create_publisher<std_msgs::msg::String>("rmul_3v3/state", 1);
    stop_ = create_service<Trigger>(
      "rmul_3v3/stop", [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr out) {
        policy_.stop("manual stop");
        tick();
        out->success = true;
        out->message = "Motion disabled. Manual resume required.";
      });
    resume_ = create_service<Trigger>(
      "rmul_3v3/resume", [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr out) {
        const auto time = steadySeconds();
        const auto in = inputs(time);
        if (!nav_.idle() || !nav_.ready()) {
          out->message = "Navigation unavailable or still cancelling";
        } else if (!policy_.resume(in, config_.strategy, time)) {
          out->message = in.fault.empty() ? "Need FAULT_STOP, running match and live robot" : in.fault;
        } else {
          tick();
          out->success = policy_.state() != State::FaultStop;
          out->message = name(policy_.state());
        }
      });
    if (offline_) {
      RCLCPP_WARN(get_logger(), "OFFLINE test: ignoring game phase, HP optional until first sample");
    }
    timer_ = create_wall_timer(100ms, [this]() { tick(); });
  }

private:
  template<typename T>
  T fixed(const std::string & key, T value)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    return declare_parameter<T>(key, value, descriptor);
  }

  double positive(const std::string & key, double fallback)
  {
    const double value = fixed(key, fallback);
    if (!std::isfinite(value) || value <= 0) {
      throw std::invalid_argument(key + " must be positive and finite");
    }
    return value;
  }

  int status(const std::string & key, int fallback)
  {
    const auto value = fixed<int64_t>(key, fallback);
    if (value < 0 || value > 255) {
      throw std::invalid_argument(key + " must be 0..255");
    }
    return static_cast<int>(value);
  }

  // Remember interruptions that end between two ticks, before overwriting the
  // previous sample's timestamp.
  void checkGap(double gap, const std::string & reason)
  {
    if (policy_.state() != State::WaitStart && gap >= referee_timeout_) {
      policy_.stop(reason);
    }
  }

  Inputs inputs(double time)
  {
    Inputs in{offline_ || running_, hp_, {}};
    if (!offline_ && (!game_time_ || time - *game_time_ >= referee_timeout_)) {
      in.fault = "game status missing or stale";
    } else if (!in.running) {
      return in;
    } else if ((!offline_ && !hp_) || (hp_ && time - hp_time_ >= referee_timeout_)) {
      in.fault = "robot HP missing or stale";
    } else if (policy_.state() == State::WaitStart && !nav_.ready()) {
      in.fault = "waiting for navigation server";
    } else {
      try {
        const auto tf = buffer_.lookupTransform(global_frame_, base_frame_, tf2::TimePointZero);
        const rclcpp::Time stamp(tf.header.stamp);
        if (stamp.nanoseconds() != tf_stamp_) {
          tf_stamp_ = stamp.nanoseconds();
          tf_received_ = time;
        }
        const double age = (now() - stamp).seconds();
        const auto & pos = tf.transform.translation;
        if (std::abs(age) >= tf_timeout_ || time - tf_received_ >= tf_timeout_ ||
            !std::isfinite(pos.x) || !std::isfinite(pos.y)) {
          in.fault = "localization stale or invalid";
        } else {
          home_distance_ = std::hypot(pos.x - config_.home[0], pos.y - config_.home[1]);
        }
      } catch (const tf2::TransformException &) {
        in.fault = "localization unavailable";
      }
    }
    return in;
  }

  void tick()
  {
    const double time = steadySeconds();
    if (reload_) {
      config_ = Settings::read(*this);
      reload_ = false;
      if (target_ != Target::None && current_ != config_.pose(target_)) {
        nav_.cancel();
        policy_.retarget(time);
      }
    }
    const auto in = inputs(time);
    const auto nav_fault = nav_.poll(time);
    if (!nav_fault.empty()) {
      policy_.stop(nav_fault);
    }
    const bool docked = policy_.state() == State::GoHome && use_rfid_ && in_supply_ &&
      time - rfid_time_ < referee_timeout_ && home_distance_ <= home_radius_;
    policy_.step(in, config_.strategy, time, nav_.arrived() || docked);

    const auto desired = policy_.target();
    if (desired != target_) {
      nav_.cancel();
      target_ = desired;
    }
    if (target_ != Target::None) {
      current_ = config_.pose(target_);
      nav_.drive(current_, time, target_ == Target::Home ? config_.strategy.goal_sec : 0.0);
    }
    output();
    if (policy_.state() != logged_state_) {
      RCLCPP_INFO(get_logger(), "%s -> %s, HP=%d %s", name(logged_state_), name(policy_.state()),
                  hp_.value_or(-1), policy_.reason().c_str());
      logged_state_ = policy_.state();
    }
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 2000, "state=%s hp=%d moving=%d %s",
      name(policy_.state()), hp_.value_or(-1), nav_.active(),
      policy_.state() == State::FaultStop ? policy_.reason().c_str() : in.fault.c_str());
  }

  void output()
  {
    std_msgs::msg::Bool permit;
    permit.data = target_ != Target::None && nav_.active();
    permit_pub_->publish(permit);
    std_msgs::msg::Int32 status;
    switch (policy_.state()) {
      case State::PatrolMove: status.data = patrol_; break;
      case State::PatrolDwell: status.data = dwell_; break;
      case State::GoHome: status.data = home_; break;
      case State::SupplyWait: status.data = supply_; break;
      default: status.data = idle_;
    }
    status_pub_->publish(status);
    spin_pub_->publish(example_interfaces::msg::Float32{});
    std_msgs::msg::String state;
    state.data = name(policy_.state());
    state_pub_->publish(state);
  }

  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;
  const std::string global_frame_, base_frame_;
  const bool offline_, use_rfid_;
  const double referee_timeout_, tf_timeout_, home_radius_;
  const int idle_, patrol_, dwell_, home_, supply_;
  Navigation nav_;
  Policy policy_;
  Settings config_{};
  Target target_ = Target::None;
  Pose current_{};
  State logged_state_ = State::WaitStart;
  std::optional<int> hp_;
  std::optional<double> game_time_;
  int64_t tf_stamp_ = 0;
  double tf_received_ = 0;
  double hp_time_ = 0, rfid_time_ = 0, home_distance_ = 0;
  bool reload_ = false, running_ = false, in_supply_ = false;
  rclcpp::Subscription<GameStatus>::SharedPtr game_sub_;
  rclcpp::Subscription<RobotStatus>::SharedPtr robot_sub_;
  rclcpp::Subscription<RfidStatus>::SharedPtr rfid_sub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr permit_pub_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr status_pub_;
  rclcpp::Publisher<example_interfaces::msg::Float32>::SharedPtr spin_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Service<Trigger>::SharedPtr stop_, resume_;
  OnSetParametersCallbackHandle::SharedPtr param_callback_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace pb2025_sentry_behavior::rmul_3v3

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<pb2025_sentry_behavior::rmul_3v3::Decision>());
  rclcpp::shutdown();
  return 0;
}
