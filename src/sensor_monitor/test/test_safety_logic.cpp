#include <gtest/gtest.h>

#include "sensor_monitor/safety_logic.hpp"

using sensor_monitor::SafetyLogic;
using sensor_monitor::State;

TEST(SafetyLogicTest, StartsInOkState)
{
  SafetyLogic logic(30.0, 35.0, 3);
  EXPECT_EQ(logic.state(), State::kOk);
}

TEST(SafetyLogicTest, WarnsAboveWarnThresholdAndRecovers)
{
  SafetyLogic logic(30.0, 35.0, 3);
  EXPECT_EQ(logic.update(31.0), State::kWarning);
  EXPECT_EQ(logic.update(29.0), State::kOk);
}

TEST(SafetyLogicTest, FaultRequiresConsecutiveSamples)
{
  SafetyLogic logic(30.0, 35.0, 3);
  EXPECT_EQ(logic.update(36.0), State::kWarning);
  EXPECT_EQ(logic.update(36.0), State::kWarning);
  EXPECT_EQ(logic.update(20.0), State::kOk);
  EXPECT_EQ(logic.update(36.0), State::kWarning);
  EXPECT_EQ(logic.update(36.0), State::kWarning);
  EXPECT_EQ(logic.update(36.0), State::kFault);
}

TEST(SafetyLogicTest, FaultIsLatched)
{
  SafetyLogic logic(30.0, 35.0, 3);
  for (int i = 0; i < 3; ++i) {
    logic.update(36.0);
  }
  ASSERT_EQ(logic.state(), State::kFault);
  EXPECT_EQ(logic.update(20.0), State::kFault); 
}

TEST(SafetyLogicTest, ResetOnlyWhenValueIsSafe)
{
  SafetyLogic logic(30.0, 35.0, 3);
  for (int i = 0; i < 3; ++i) {
    logic.update(36.0);
  }
  ASSERT_EQ(logic.state(), State::kFault);
  EXPECT_FALSE(logic.reset());  

  logic.update(20.0);
  EXPECT_TRUE(logic.reset());
  EXPECT_EQ(logic.state(), State::kOk);
}

TEST(SafetyLogicTest, ResetFailsWhenNotInFault)
{
  SafetyLogic logic(30.0, 35.0, 3);
  EXPECT_FALSE(logic.reset());
}


TEST(SafetyLogicTest, HysteresisKeepsWarningNearThreshold)
{
  SafetyLogic logic(30.0, 35.0, 3, 1.0);
  EXPECT_EQ(logic.update(31.0), State::kWarning);
  EXPECT_EQ(logic.update(29.5), State::kWarning);  
  EXPECT_EQ(logic.update(29.0), State::kOk);       
}

TEST(SafetyLogicTest, ZeroHysteresisRecoversImmediately)
{
  SafetyLogic logic(30.0, 35.0, 3, 0.0);
  EXPECT_EQ(logic.update(31.0), State::kWarning);
  EXPECT_EQ(logic.update(29.9), State::kOk);
}

TEST(SafetyLogicTest, ForceFaultLatchesAndCanBeReset)
{
  SafetyLogic logic(30.0, 35.0, 3);
  logic.update(20.0);
  logic.force_fault();
  EXPECT_EQ(logic.state(), State::kFault);
  EXPECT_EQ(logic.update(20.0), State::kFault);  
  EXPECT_TRUE(logic.reset());                    
  EXPECT_EQ(logic.state(), State::kOk);
}