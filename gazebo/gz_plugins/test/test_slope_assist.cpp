// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include <limits>
#include "../plugins/omni_drive/SlopeAssist.hh"
#include "../plugins/omni_drive/OmniKinematics.hh"

namespace {
rmoss::SlopeAssistConfig config() {
  rmoss::SlopeAssistConfig c; c.enabled=true; c.mass=24.; return c;
}
Eigen::Vector3d gravity(double angle) {return {-9.8*std::sin(angle),0,-9.8*std::cos(angle)};}
const Eigen::Vector3d zero=Eigen::Vector3d::Zero();
}

TEST(SlopeAssist, CorrectsMountingAndBigYaw) {
  const Eigen::Quaterniond worldBody(Eigen::AngleAxisd(-.35,Eigen::Vector3d::UnitY()));
  for (double yaw : {0.,.7,3.1,-3.1,6.4}) {
    const Eigen::Quaterniond mount = Eigen::AngleAxisd(yaw,Eigen::Vector3d::UnitZ())
      *Eigen::AngleAxisd(.26180306,Eigen::Vector3d::UnitY());
    const auto g=rmoss::BodyGravity(worldBody*mount,mount,{0,0,-9.8});
    EXPECT_NEAR((g-worldBody.conjugate()*Eigen::Vector3d(0,0,-9.8)).norm(),0,1.e-10);
    const auto flat=rmoss::BodyGravity(mount,mount,{0,0,-9.8});
    EXPECT_NEAR(flat.head<2>().norm(),0,1.e-10);
  }
}
TEST(SlopeAssist, HysteresisAndForceRate) {
  auto c=config(); rmoss::SlopeAssist controller(c);rmoss::SlopeAssistOutput out;
  for(int i=0;i<100;++i)out=controller.Update(.01,gravity(.026),true,true,true,zero,zero,zero,true);
  EXPECT_FALSE(out.active);EXPECT_EQ(out.feedforward.norm(),0);
  for(int i=0;i<10;++i)out=controller.Update(.01,gravity(.35),true,true,true,zero,zero,zero,true);
  EXPECT_FALSE(out.active);
  Eigen::Vector2d previous=out.feedforward;
  for(int i=0;i<200;++i) {
    out=controller.Update(.01,gravity(.35),true,true,true,zero,zero,zero,true);
    EXPECT_LE((out.feedforward-previous).norm(),c.forceRate*.01+1.e-8);previous=out.feedforward;
  }
  EXPECT_TRUE(out.active);EXPECT_NEAR(out.feedforward.x(),24*9.8*std::sin(.35),.001);
  for(int i=0;i<200;++i)out=controller.Update(.01,gravity(.026),true,true,true,zero,zero,zero,true);
  EXPECT_FALSE(out.active);EXPECT_NEAR(out.feedforward.norm(),0,1.e-8);
}
TEST(SlopeAssist, UphillDownhillAndHillHold) {
  for(double angle : {.34906585,-.34906585}) {
    auto c=config();rmoss::SlopeAssist controller(c);double v=0.;rmoss::SlopeAssistOutput out;
    for(int i=0;i<2000;++i) {
      const double desired=i<1000 ? .2 : 0.;
      out=controller.Update(.005,gravity(angle),true,true,true,{desired,0,0},{v,0,0},{desired,0,0},true);
      const double force=std::clamp(120*(desired-v)+out.feedforward.x()+out.velocityForce.x(),-150.,150.);
      v+=.005*(force+24*gravity(angle).x())/24.;
      ASSERT_TRUE(out.ready); ASSERT_FALSE(out.tractionBlocked);
      if(i==999) {EXPECT_NEAR(v,.2,.005);}
    }
    EXPECT_NEAR(v,0,.005);
  }
}
TEST(SlopeAssist, StaleImuFreefallPowerAndTiltRemoveAssistance) {
  for(int fault=0;fault<5;++fault) {
    rmoss::SlopeAssist controller(config());rmoss::SlopeAssistOutput out;
    const Eigen::Vector3d requested(.035,0,0);
    const Eigen::Vector3d actual = fault==4
      ? Eigen::Vector3d(std::numeric_limits<double>::quiet_NaN(),0,0) : zero;
    for(int i=0;i<100;++i)out=controller.Update(.01,gravity(.35),true,true,true,requested,zero,requested,true);
    ASSERT_GT(out.feedforward.norm(),50);
    ASSERT_GT(out.velocityForce.norm(),0);
    out=controller.Update(.01,gravity(fault==3?.8:.35),fault!=0,fault!=1,fault!=2,requested,actual,requested,true);
    if(fault==1)for(int i=0;i<11;++i)out=controller.Update(.01,gravity(.35),true,false,true,requested,zero,requested,true);
    if(fault==3)for(int i=0;i<100;++i)out=controller.Update(.01,gravity(.8),true,true,true,requested,zero,requested,true);
    EXPECT_FALSE(out.ready);EXPECT_EQ(out.feedforward.norm(),0);
    EXPECT_EQ(out.velocityForce.norm(),0);
  }
}
TEST(SlopeAssist, TransientImpactStopsPropulsionBeforeDisarmingAuto) {
  rmoss::SlopeAssist controller(config());rmoss::SlopeAssistOutput out;
  for(int i=0;i<100;++i)out=controller.Update(.01,gravity(.35),true,true,true,zero,zero,zero,true);
  ASSERT_GT(out.feedforward.norm(),50);
  const Eigen::Vector2d previousForce=out.feedforward;
  out=controller.Update(.01,gravity(.35),true,false,true,zero,zero,zero,true);
  EXPECT_TRUE(out.ready);EXPECT_FALSE(out.propulsionAllowed);
  EXPECT_STREQ(out.reason,"support_transient");EXPECT_EQ(out.feedforward.norm(),0.);
  out=controller.Update(.01,gravity(.35),true,true,true,zero,zero,zero,true);
  EXPECT_TRUE(out.ready);EXPECT_TRUE(out.propulsionAllowed);EXPECT_TRUE(out.active);
  EXPECT_LE((out.feedforward-previousForce).norm(),3.00001);
  for(int i=0;i<12;++i)out=controller.Update(.01,gravity(.35),true,false,true,zero,zero,zero,true);
  EXPECT_FALSE(out.ready);EXPECT_FALSE(out.propulsionAllowed);
  EXPECT_STREQ(out.reason,"unsupported_or_impact");
}
TEST(SlopeAssist, SustainedSlipLatchesUntilZeroCommand) {
  rmoss::SlopeAssist controller(config());rmoss::SlopeAssistOutput out;
  for(int i=0;i<500;++i)out=controller.Update(.01,gravity(.35),true,true,true,{.2,0,0},zero,{.2,0,0},true);
  EXPECT_TRUE(out.tractionBlocked);EXPECT_FALSE(out.ready);
  for(int i=0;i<100;++i)out=controller.Update(.01,gravity(.35),true,true,true,{.2,0,0},{.2,0,0},{.2,0,0},true);
  EXPECT_TRUE(out.tractionBlocked);
  for(int i=0;i<60;++i)out=controller.Update(.01,gravity(.35),true,true,true,zero,zero,zero,true);
  EXPECT_FALSE(out.tractionBlocked);EXPECT_TRUE(out.ready);
}
TEST(SlopeAssist, EncoderInverseAndInvalidParameters) {
  const double pi=std::acos(-1);
  rmoss::OmniKinematics k({{.2,.2,3*pi/4,.065,8},{-.2,.2,-3*pi/4,.065,8},
    {-.2,-.2,-pi/4,.065,8},{.2,-.2,pi/4,.065,8}});
  const Eigen::Vector3d motion(.1,-.2,.3);
  EXPECT_NEAR((k.bodyVelocity(k.wheelSpeeds(motion))-motion).norm(),0,1.e-10);
  auto c=config();c.exitAngle=c.enterAngle;EXPECT_THROW(rmoss::SlopeAssist x(c),std::invalid_argument);
  c=config();c.gravityGain=2;EXPECT_THROW(rmoss::SlopeAssist x(c),std::invalid_argument);
}
TEST(SlopeAssist, BoundedLowSpeedBreakawayAndStopReset) {
  rmoss::SlopeAssist controller(config());rmoss::SlopeAssistOutput out;double speed=0.;
  bool moved=false;
  for(int i=0;i<6000;++i) {
    // LIO/MPC entry commands vary across 0.02 m/s; that is still motion.
    const double requested=.02+.005*std::sin(i*.005);
    out=controller.Update(.005,gravity(.026),true,true,true,{requested,0,0},{speed,0,0},{requested,0,0},true);
    const double force=120*(requested-speed)+out.velocityForce.x();
    const double resistance = std::abs(speed)<.001 ? std::clamp(force,-15.,15.) : std::copysign(15.,speed);
    speed+=.005*(force-resistance)/24.;moved|=speed>.01;
    ASSERT_LE(out.velocityForce.norm(),80.00001);
    ASSERT_FALSE(out.tractionBlocked);
  }
  EXPECT_TRUE(moved);
  out=controller.Update(.005,gravity(.026),true,true,true,zero,{speed,0,0},zero,true);
  EXPECT_EQ(out.velocityForce.norm(),0.);
}
TEST(SlopeAssist, BuildsBoundedEffortBeforeDeclaringBlocked) {
  rmoss::SlopeAssist controller(config());rmoss::SlopeAssistOutput out;
  for(int i=0;i<200;++i)out=controller.Update(.01,gravity(0),true,true,true,{.2,0,0},zero,{.2,0,0},true);
  EXPECT_FALSE(out.tractionBlocked);EXPECT_GT(out.velocityForce.norm(),40.);
  for(int i=0;i<400;++i)out=controller.Update(.01,gravity(0),true,true,true,{.2,0,0},zero,{.2,0,0},true);
  EXPECT_TRUE(out.tractionBlocked);EXPECT_EQ(out.velocityForce.norm(),0.);
}
TEST(SlopeAssist, MovingTurnBuildsEffortAndStopsIfBlocked) {
  rmoss::SlopeAssist controller(config());rmoss::SlopeAssistOutput out;
  for(int i=0;i<200;++i)out=controller.Update(.01,gravity(0),true,true,true,{.02,0,.2},zero,{.02,0,.2},true);
  EXPECT_FALSE(out.tractionBlocked);EXPECT_GT(out.velocityForce.norm(),0.);
  for(int i=0;i<4000;++i)out=controller.Update(.01,gravity(0),true,true,true,{.02,0,.2},zero,{.02,0,.2},true);
  EXPECT_TRUE(out.tractionBlocked);EXPECT_EQ(out.velocityForce.norm(),0.);
}
TEST(SlopeAssist, TransportsIntegralThroughBodyRotationAndClearsForPureTurn) {
  rmoss::SlopeAssist controller(config());rmoss::SlopeAssistOutput out;
  const Eigen::Vector2d requestedWorld(.03,0);
  for(int i=0;i<1000;++i) {
    const auto body=Eigen::Rotation2Dd(-.2*.01*(i+1))*requestedWorld;
    out=controller.Update(.01,gravity(0),true,true,true,{body.x(),body.y(),.2},{0,0,.2},{body.x(),body.y(),.2},true);
    ASSERT_TRUE(out.ready);
  }
  const auto forceWorld=Eigen::Rotation2Dd(2.)*out.velocityForce;
  EXPECT_NEAR((forceWorld-Eigen::Vector2d(36,0)).norm(),0.,1.e-8);
  out=controller.Update(.01,gravity(0),true,true,true,{0,0,.2},{0,0,.2},{0,0,.2},true);
  EXPECT_EQ(out.velocityForce.norm(),0.);
}
