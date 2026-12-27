#pragma once

#include <algorithm>
#include <cmath>

namespace sensor_monitor_perception
{

enum class ServoState { kSearch, kAlign, kApproach, kReached };

inline const char * to_string(ServoState state)
{
  switch (state) {
    case ServoState::kSearch: return "SEARCH";
    case ServoState::kAlign: return "ALIGN";
    case ServoState::kApproach: return "APPROACH";
    case ServoState::kReached: return "REACHED";
  }
  return "UNKNOWN";
}

struct ServoConfig
{
  double target_area_ratio{0.10}; 
  double k_angular{1.5};           
  double max_angular{0.8};        
  double search_angular{0.4};      
  double max_linear{0.2};         
  double align_tolerance{0.15};   
  int lost_limit{15};              
};

struct Observation
{
  bool found{false};
  double bearing{0.0};     // rad
  double area_ratio{0.0};
};

struct Command
{
  double linear{0.0};   // m/s
  double angular{0.0};  // rad/s
};

class ServoLogic
{
public:
  explicit ServoLogic(ServoConfig config = ServoConfig{})
  : config_(config)
  {
  }

  Command update(const Observation & obs)
  {
    if (!obs.found) {
      if (lost_count_ <= config_.lost_limit) {
        ++lost_count_;
      }
      if (lost_count_ > config_.lost_limit) {
        state_ = ServoState::kSearch;
        return Command{0.0, config_.search_angular};
      }
      return Command{}; 
    }
    lost_count_ = 0;


    const double threshold = (state_ == ServoState::kReached) ?
      0.8 * config_.target_area_ratio : config_.target_area_ratio;
    if (obs.area_ratio >= threshold) {
      state_ = ServoState::kReached;
      return Command{};
    }

    const double angular = std::clamp(
      config_.k_angular * obs.bearing, -config_.max_angular, config_.max_angular);

    if (std::abs(obs.bearing) > config_.align_tolerance) {
      state_ = ServoState::kAlign;
      return Command{0.0, angular};
    }

    state_ = ServoState::kApproach;
    return Command{config_.max_linear, angular};
  }

  ServoState state() const {return state_;}

private:
  ServoConfig config_;
  ServoState state_{ServoState::kSearch};
  int lost_count_{0};
};

}  