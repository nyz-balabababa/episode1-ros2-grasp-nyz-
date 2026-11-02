#include <limits>
#include <gtest/gtest.h>
#include "episode_driver/fake_motion_backend.hpp"
using episode_driver::FakeMotionBackend;

TEST(FakeMotion, RejectsMalformedAndUnsafeSimulationInputs)
{
  EXPECT_THROW(FakeMotionBackend::validate_goal({1, 2}, 0.2), std::invalid_argument);
  EXPECT_THROW(FakeMotionBackend::validate_goal({4, 0, 0, 0, 0, 0}, 0.2), std::invalid_argument);
  EXPECT_THROW(FakeMotionBackend::validate_goal(
    {std::numeric_limits<double>::quiet_NaN(), 0, 0, 0, 0, 0}, 0.2), std::invalid_argument);
  EXPECT_THROW(FakeMotionBackend::validate_goal({0, 0, 0, 0, 0, 0}, 0), std::invalid_argument);
  EXPECT_THROW(FakeMotionBackend::validate_goal({0, 0, 0, 0, 0, 0}, 2), std::invalid_argument);
}

TEST(FakeMotion, StepsWithoutOvershootAndStopsAtCurrentPosition)
{
  FakeMotionBackend backend;
  backend.start({0.15, -0.15, 0, 0, 0, 0}, 0.5);
  backend.step(0.2);
  EXPECT_NEAR(backend.positions()[0], 0.1, 1e-12);
  EXPECT_NEAR(backend.positions()[1], -0.1, 1e-12);
  backend.stop();
  backend.step(10);
  EXPECT_NEAR(backend.positions()[0], 0.1, 1e-12);
  backend.start({0.15, -0.15, 0, 0, 0, 0}, 0.5);
  backend.step(1);
  EXPECT_DOUBLE_EQ(backend.max_error(), 0.0);
}

TEST(FakeMotion, GripperRejectsInvalidValueWithoutChangingState)
{
  FakeMotionBackend backend;
  backend.set_gripper(0.3);
  EXPECT_THROW(backend.set_gripper(-1), std::invalid_argument);
  EXPECT_DOUBLE_EQ(backend.gripper(), 0.3);
}
