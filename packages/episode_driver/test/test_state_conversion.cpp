#include <gtest/gtest.h>
#include "episode_driver/state_conversion.hpp"

TEST(StateConversion, DegreesBecomeRosRadians)
{
  const auto values = episode_driver::positions_from_raw(
    episode::json{0, 90, -90, 180, -180, 45}, "degrees");
  ASSERT_EQ(values.size(), 6u);
  EXPECT_DOUBLE_EQ(values[0], 0.0);
  EXPECT_NEAR(values[1], episode_driver::kPi / 2, 1e-12);
  EXPECT_NEAR(values[2], -episode_driver::kPi / 2, 1e-12);
  EXPECT_NEAR(values[3], episode_driver::kPi, 1e-12);
  EXPECT_NEAR(values[4], -episode_driver::kPi, 1e-12);
  EXPECT_NEAR(values[5], episode_driver::kPi / 4, 1e-12);
}

TEST(StateConversion, RadiansAreNotConvertedTwice)
{
  const auto values = episode_driver::positions_from_raw(
    episode::json{0.0, 0.5, -0.5, 1.0, -1.0, 2.0}, "radians");
  EXPECT_EQ(values, (std::vector<double>{0.0, 0.5, -0.5, 1.0, -1.0, 2.0}));
}

TEST(StateConversion, InvalidReadingsCannotBecomeJointPositions)
{
  EXPECT_THROW(episode_driver::positions_from_raw(nullptr, "degrees"), std::runtime_error);
  EXPECT_THROW(episode_driver::positions_from_raw(
    episode::json{1, 2, 3}, "degrees"), std::runtime_error);
  EXPECT_THROW(episode_driver::positions_from_raw(
    episode::json{1, 2, true, 4, 5, 6}, "degrees"), std::runtime_error);
}

TEST(StateConversion, UnknownUnitsAreRejected)
{
  EXPECT_THROW(episode_driver::positions_from_raw(
    episode::json{1, 2, 3, 4, 5, 6}, "deg"), std::invalid_argument);
}

TEST(StateConversion, NamesMustIdentifySixDistinctJoints)
{
  EXPECT_NO_THROW(episode_driver::validate_joint_names(
    {"j1", "j2", "j3", "j4", "j5", "j6"}));
  EXPECT_THROW(episode_driver::validate_joint_names({"j1"}), std::invalid_argument);
  EXPECT_THROW(episode_driver::validate_joint_names(
    {"j1", "j1", "j3", "j4", "j5", "j6"}), std::invalid_argument);
  EXPECT_THROW(episode_driver::validate_joint_names(
    {"", "j2", "j3", "j4", "j5", "j6"}), std::invalid_argument);
}
