// Copyright 2026 RMOSS contributors
// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include <limits>
#include "../plugins/omni_drive/OmniKinematics.hh"

std::vector<rmoss::OmniWheel> layout()
{
  const double pi = std::acos(-1);
  return {{.25, .20, 3*pi/4, .05, 60}, {-.25, .20, -3*pi/4, .05, 60},
    {-.25, -.20, -pi/4, .05, 60}, {.25, -.20, pi/4, .05, 60}};
}
TEST(OmniKinematics, IndependentAxes)
{
  rmoss::OmniKinematics k(layout());
  const auto x = k.wheelSpeeds({1,0,0});
  const auto y = k.wheelSpeeds({0,1,0});
  const auto yaw = k.wheelSpeeds({0,0,1});
  const double speed = std::sqrt(2) * 10;
  for (int i=0; i<4; ++i)
  {
    EXPECT_NEAR(x[i], (i<2 ? -1:1)*speed, 1e-10);
    EXPECT_NEAR(y[i], (i==0 || i==3 ? 1:-1)*speed, 1e-10);
    EXPECT_NEAR(yaw[i], .45/.05/std::sqrt(2), 1e-10);
  }
}
TEST(OmniKinematics, LimitsPreserveDirection)
{
  auto wheels = layout();
  wheels[1].maxAngularSpeed = 3;
  rmoss::OmniKinematics k(wheels);
  const Eigen::Vector3d command(5,-3,9);
  const auto limited = k.limit(command);
  EXPECT_LT(limited.norm(), command.norm());
  EXPECT_NEAR(limited.cross(command).norm(), 0, 1e-10);
  const auto speeds = k.wheelSpeeds(limited);
  for (int i=0; i<4; ++i) EXPECT_LE(std::abs(speeds[i]), wheels[i].maxAngularSpeed+1e-10);
  EXPECT_EQ(k.limit(Eigen::Vector3d::Zero()).norm(), 0);
}
TEST(OmniKinematics, InvalidGeometry)
{
  auto wheels = layout();
  wheels[0].radius = 0;
  EXPECT_THROW(rmoss::OmniKinematics k(wheels), std::invalid_argument);
  wheels = layout();
  for (auto &w : wheels) w.rollingAngle = 0;
  EXPECT_THROW(rmoss::OmniKinematics k(wheels), std::invalid_argument);
  wheels = layout();
  wheels[0].x = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(rmoss::OmniKinematics k(wheels), std::invalid_argument);
  EXPECT_THROW(rmoss::OmniKinematics k(std::vector<rmoss::OmniWheel>{}), std::invalid_argument);
  rmoss::OmniKinematics k(layout());
  EXPECT_THROW(k.limit({0, std::numeric_limits<double>::infinity(), 0}), std::invalid_argument);
}
