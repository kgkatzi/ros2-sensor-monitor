#include <gtest/gtest.h>

#include "sensor_monitor/thermal_model.hpp"

using sensor_monitor::ThermalModel;

TEST(ThermalModelTest, StartsAtAmbient)
{
  ThermalModel model(25.0, 2.4, 0.1);
  EXPECT_DOUBLE_EQ(model.temperature(), 25.0);
}

TEST(ThermalModelTest, HeatsUpUnderLoad)
{
  ThermalModel model(25.0, 2.4, 0.1);
  for (int i = 0; i < 100; ++i) {
    model.step(1.0, 0.1);
  }
  EXPECT_GT(model.temperature(), 25.0);
}

TEST(ThermalModelTest, ConvergesToSteadyState)
{
  ThermalModel model(25.0, 2.4, 0.1);
  for (int i = 0; i < 10000; ++i) {
    model.step(1.0, 0.1);
  }
  EXPECT_NEAR(model.temperature(), model.steady_state(1.0), 0.01);
  EXPECT_NEAR(model.steady_state(1.0), 49.0, 1e-9);
}

TEST(ThermalModelTest, CoolsDownWithoutLoad)
{
  ThermalModel model(25.0, 2.4, 0.1);
  for (int i = 0; i < 1000; ++i) {
    model.step(1.0, 0.1);
  }
  const double hot = model.temperature();
  for (int i = 0; i < 10000; ++i) {
    model.step(0.0, 0.1);
  }
  EXPECT_LT(model.temperature(), hot);
  EXPECT_NEAR(model.temperature(), 25.0, 0.01);
}

TEST(ThermalModelTest, ZeroTimeStepChangesNothing)
{
  ThermalModel model(25.0, 2.4, 0.1);
  model.step(1.0, 0.0);
  EXPECT_DOUBLE_EQ(model.temperature(), 25.0);
}