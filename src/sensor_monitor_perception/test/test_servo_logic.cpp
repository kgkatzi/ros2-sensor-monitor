#include <gtest/gtest.h>

#include "sensor_monitor_perception/servo_logic.hpp"

using sensor_monitor_perception::Observation;
using sensor_monitor_perception::ServoConfig;
using sensor_monitor_perception::ServoLogic;
using sensor_monitor_perception::ServoState;

namespace
{
Observation seen(double bearing, double area_ratio)
{
  return Observation{true, bearing, area_ratio};
}
}  

TEST(ServoLogicTest, StartsInSearchState)
{
  EXPECT_EQ(ServoLogic().state(), ServoState::kSearch);
}

TEST(ServoLogicTest, SearchesWhenTargetIsLostLongEnough)
{
  ServoConfig config;
  ServoLogic logic(config);
  sensor_monitor_perception::Command cmd;
  for (int i = 0; i <= config.lost_limit; ++i) {
    cmd = logic.update(Observation{});
  }
  EXPECT_EQ(logic.state(), ServoState::kSearch);
  EXPECT_DOUBLE_EQ(cmd.angular, config.search_angular);
  EXPECT_DOUBLE_EQ(cmd.linear, 0.0);
}

TEST(ServoLogicTest, HoldsStillOnShortDropout)
{
  ServoLogic logic;
  logic.update(seen(0.0, 0.01)); 
  const auto cmd = logic.update(Observation{});
  EXPECT_DOUBLE_EQ(cmd.linear, 0.0);
  EXPECT_DOUBLE_EQ(cmd.angular, 0.0);
  EXPECT_EQ(logic.state(), ServoState::kApproach); 
}

TEST(ServoLogicTest, TurnsTowardTargetOnTheLeftWithoutDriving)
{
  ServoLogic logic;
  const auto cmd = logic.update(seen(0.5, 0.01));
  EXPECT_EQ(logic.state(), ServoState::kAlign);
  EXPECT_GT(cmd.angular, 0.0);
  EXPECT_DOUBLE_EQ(cmd.linear, 0.0);
}

TEST(ServoLogicTest, TurnsRightWhenTargetIsOnTheRight)
{
  ServoLogic logic;
  const auto cmd = logic.update(seen(-0.5, 0.01));
  EXPECT_LT(cmd.angular, 0.0);
}

TEST(ServoLogicTest, AngularVelocityIsClamped)
{
  ServoConfig config;
  ServoLogic logic(config);
  const auto cmd = logic.update(seen(1.0, 0.01)); 
  EXPECT_DOUBLE_EQ(cmd.angular, config.max_angular);
}

TEST(ServoLogicTest, DrivesForwardWhenAligned)
{
  ServoConfig config;
  ServoLogic logic(config);
  const auto cmd = logic.update(seen(0.05, 0.01));
  EXPECT_EQ(logic.state(), ServoState::kApproach);
  EXPECT_DOUBLE_EQ(cmd.linear, config.max_linear);
}

TEST(ServoLogicTest, StopsWhenTargetIsBigEnough)
{
  ServoLogic logic;
  const auto cmd = logic.update(seen(0.0, 0.12));
  EXPECT_EQ(logic.state(), ServoState::kReached);
  EXPECT_DOUBLE_EQ(cmd.linear, 0.0);
  EXPECT_DOUBLE_EQ(cmd.angular, 0.0);
}

TEST(ServoLogicTest, ReachedHasHysteresis)
{
  ServoLogic logic;  
  logic.update(seen(0.0, 0.10));
  ASSERT_EQ(logic.state(), ServoState::kReached);

  logic.update(seen(0.0, 0.09));  
  EXPECT_EQ(logic.state(), ServoState::kReached);

  logic.update(seen(0.0, 0.05)); 
  EXPECT_EQ(logic.state(), ServoState::kApproach);
}