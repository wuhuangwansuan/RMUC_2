// SPDX-License-Identifier: Apache-2.0

#ifndef PB2025_SENTRY_BEHAVIOR__RMUL_3V3_POLICY_HPP_
#define PB2025_SENTRY_BEHAVIOR__RMUL_3V3_POLICY_HPP_

#include <optional>
#include <string>

namespace pb2025_sentry_behavior::rmul_3v3
{
enum class State { WaitStart, PatrolMove, PatrolDwell, GoHome, SupplyWait, DeadWait, FaultStop };
enum class Target { None, A, B, Home };

inline const char * name(State state)
{
  switch (state) {
    case State::WaitStart: return "WAIT_START";
    case State::PatrolMove: return "PATROL_MOVE";
    case State::PatrolDwell: return "PATROL_DWELL";
    case State::GoHome: return "GO_HOME";
    case State::SupplyWait: return "SUPPLY_WAIT";
    case State::DeadWait: return "DEAD_WAIT";
    case State::FaultStop: return "FAULT_STOP";
  }
  return "UNKNOWN";
}

struct Strategy
{
  int low_hp = 150;
  int recover_hp = 380;
  int timeout_hp = 250;
  double supply_sec = 20.0;
  double dwell_sec = 10.0;
  double goal_sec = 25.0;
};

struct Inputs
{
  bool running = false;
  // Empty HP is allowed only for an explicitly offline run before its first HP sample.
  std::optional<int> hp;
  std::string fault;
};

// All elapsed times use monotonic seconds. No ROS callbacks or I/O in the policy.
class Policy
{
public:
  State state() const { return state_; }
  const std::string & reason() const { return reason_; }
  Target target() const
  {
    if (state_ == State::GoHome) {
      return Target::Home;
    }
    return state_ == State::PatrolMove ? patrol_ : Target::None;
  }

  void stop(const std::string & reason)
  {
    if (state_ != State::FaultStop) {
      reason_ = reason;
      state_ = State::FaultStop;
    }
  }

  bool resume(const Inputs & input, const Strategy & strategy, double now)
  {
    if (state_ != State::FaultStop || !input.fault.empty() || !input.running || input.hp == 0) {
      return false;
    }
    reason_.clear();
    state_ = State::WaitStart;
    step(input, strategy, now, false);
    return true;
  }

  void step(const Inputs & input, const Strategy & strategy, double now, bool arrived)
  {
    if (state_ == State::FaultStop) {
      return;
    }
    if (!input.fault.empty()) {
      // Incomplete input at cold start is expected. Losing it in a match latches a stop.
      if (state_ != State::WaitStart) {
        stop(input.fault);
      }
      return;
    }
    if (!input.running) {
      state_ = State::WaitStart;
      patrol_ = Target::A;
      returning_ = false;
      return;
    }
    if (input.hp == 0) {
      returning_ = true;
      state_ = State::DeadWait;
      return;
    }
    if (input.hp && *input.hp <= strategy.low_hp) {
      returning_ = true;
    }
    if (returning_) {
      const bool waited = state_ == State::SupplyWait && strategy.supply_sec > 0 &&
        now - entered_ >= strategy.supply_sec;
      if (input.hp && (*input.hp >= strategy.recover_hp ||
                       (waited && *input.hp >= strategy.timeout_hp))) {
        returning_ = false;
        enter(State::PatrolMove, now);
      } else if (state_ == State::GoHome && arrived) {
        enter(State::SupplyWait, now);
      } else if (state_ != State::SupplyWait && state_ != State::GoHome) {
        enter(State::GoHome, now);
      }
      return;
    }

    if (state_ == State::PatrolMove) {
      if (arrived) {
        advancePatrol();
        enter(strategy.dwell_sec > 0 ? State::PatrolDwell : State::PatrolMove, now);
      } else if (strategy.goal_sec > 0 && now - entered_ >= strategy.goal_sec) {
        advancePatrol();
        enter(State::PatrolMove, now);
      }
    } else if (state_ != State::PatrolDwell || now - entered_ >= strategy.dwell_sec) {
      enter(State::PatrolMove, now);
    }
  }

  // Changing a live waypoint starts a new travel budget. Retries do not reset it.
  void retarget(double now) { entered_ = now; }

private:
  void advancePatrol() { patrol_ = patrol_ == Target::A ? Target::B : Target::A; }
  void enter(State state, double now)
  {
    state_ = state;
    entered_ = now;
  }
  State state_ = State::WaitStart;
  Target patrol_ = Target::A;
  bool returning_ = false;
  double entered_ = 0;
  std::string reason_;
};
}  // namespace pb2025_sentry_behavior::rmul_3v3

#endif  // PB2025_SENTRY_BEHAVIOR__RMUL_3V3_POLICY_HPP_
