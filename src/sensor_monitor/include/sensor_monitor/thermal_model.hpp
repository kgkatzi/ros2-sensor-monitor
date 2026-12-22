#pragma once

namespace sensor_monitor
{

//   dT/dt = heat_gain * load - cooling_coeff * (T - ambient)
class ThermalModel
{
public:
  ThermalModel(double ambient = 25.0, double heat_gain = 2.4, double cooling_coeff = 0.1)
  : ambient_(ambient),
    heat_gain_(heat_gain),
    cooling_coeff_(cooling_coeff),
    temperature_(ambient)
  {
  }

  double step(double load, double dt)
  {
    temperature_ += (heat_gain_ * load - cooling_coeff_ * (temperature_ - ambient_)) * dt;
    return temperature_;
  }

  double temperature() const {return temperature_;}

  double steady_state(double load) const
  {
    return ambient_ + heat_gain_ * load / cooling_coeff_;
  }

private:
  double ambient_;
  double heat_gain_;
  double cooling_coeff_;
  double temperature_;
};

}  