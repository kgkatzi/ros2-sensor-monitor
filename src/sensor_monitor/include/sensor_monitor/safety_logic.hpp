#pragma once

#include <cstdint>

namespace sensor_monitor
{

enum class State : std::uint8_t { kOk = 0, kWarning = 1, kFault = 2 };

inline const char * to_string(State state)
{
  switch (state) {
    case State::kOk: return "OK";
    case State::kWarning: return "WARNING";
    case State::kFault: return "FAULT";
  }
  return "UNKNOWN";
}

class SafetyLogic
{
public:
  SafetyLogic(
    double warn_threshold = 30.0, double fault_threshold = 35.0, int fault_count = 3,
    double hysteresis = 1.0)
  : warn_threshold_(warn_threshold),
    fault_threshold_(fault_threshold),
    fault_count_(fault_count),
    hysteresis_(hysteresis)
  {
  }

  State update(double value)
  {
    last_value_ = value;
    if (state_ == State::kFault) {
      return state_;  
    }

    if (value >= fault_threshold_) {
      ++consecutive_fault_samples_;
    } else {
      consecutive_fault_samples_ = 0;
    }

    if (consecutive_fault_samples_ >= fault_count_) {
      state_ = State::kFault;
    } else if (value > warn_threshold_) {
      state_ = State::kWarning;
    } else if (state_ == State::kWarning && value > warn_threshold_ - hysteresis_) {

    } else {
      state_ = State::kOk;
    }
    return state_;
  }


  void force_fault() {state_ = State::kFault;}

  bool reset()
  {
    if (state_ != State::kFault || last_value_ > warn_threshold_) {
      return false;
    }
    state_ = State::kOk;
    consecutive_fault_samples_ = 0;
    return true;
  }

  State state() const {return state_;}

private:
  double warn_threshold_;
  double fault_threshold_;
  int fault_count_;
  double hysteresis_;
  State state_{State::kOk};
  int consecutive_fault_samples_{0};
  double last_value_{0.0};
};

}  // namespace sensor_monitor