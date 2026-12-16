#include <gtest/gtest.h>

#include "actuator_calibration.hpp"

TEST(ActuatorCalibration, CommandToPulse)
{
  EXPECT_DOUBLE_EQ(cr_hand::CommandToPulseUs(0.0, 992.0, 2000.0), 992.0);
  EXPECT_DOUBLE_EQ(cr_hand::CommandToPulseUs(1.0, 992.0, 2000.0), 2000.0);
  EXPECT_DOUBLE_EQ(cr_hand::CommandToPulseUs(0.5, 992.0, 2000.0), 1496.0);
  // out of range commands are clamped, as the node does before sending them
  EXPECT_DOUBLE_EQ(cr_hand::CommandToPulseUs(-0.2, 992.0, 2000.0), 992.0);
  EXPECT_DOUBLE_EQ(cr_hand::CommandToPulseUs(1.3, 992.0, 2000.0), 2000.0);
}

TEST(ActuatorCalibration, PulseToStroke)
{
  EXPECT_DOUBLE_EQ(cr_hand::PulseToStroke(1000.0, 1000.0, 2000.0, 0.020), 0.0);
  EXPECT_DOUBLE_EQ(cr_hand::PulseToStroke(2000.0, 1000.0, 2000.0, 0.020), 0.020);
  EXPECT_NEAR(cr_hand::PulseToStroke(1496.0, 1000.0, 2000.0, 0.020), 0.00992, 1e-12);
  // below / above the actuator range
  EXPECT_DOUBLE_EQ(cr_hand::PulseToStroke(992.0, 1000.0, 2000.0, 0.020), 0.0);
  EXPECT_DOUBLE_EQ(cr_hand::PulseToStroke(2100.0, 1000.0, 2000.0, 0.020), 0.020);
}

TEST(ActuatorCalibration, ReversedDirection)
{
  // swapping the two pulse widths reverses the actuator
  EXPECT_DOUBLE_EQ(cr_hand::PulseToStroke(2000.0, 2000.0, 1000.0, 0.020), 0.0);
  EXPECT_DOUBLE_EQ(cr_hand::PulseToStroke(1000.0, 2000.0, 1000.0, 0.020), 0.020);
  EXPECT_NEAR(cr_hand::PulseToStroke(1250.0, 2000.0, 1000.0, 0.020), 0.015, 1e-12);
}

TEST(ActuatorCalibration, SamePulseWidthsGiveZero)
{
  EXPECT_DOUBLE_EQ(cr_hand::PulseToStroke(1500.0, 1500.0, 1500.0, 0.020), 0.0);
}
