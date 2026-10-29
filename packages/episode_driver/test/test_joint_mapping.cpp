#include <limits>
#include <gtest/gtest.h>
#include "episode_driver/joint_mapping.hpp"

namespace {
const std::vector<std::string> source = {"j1", "j2", "j3", "j4", "j5", "j6"};
const std::vector<std::string> target = {"u1", "u2", "u3", "u4", "u5", "u6"};
const std::vector<double> positive(6, 1.0);
const std::vector<double> zero(6, 0.0);
}

TEST(JointMapping, IdentityPreservesRadians)
{
  episode_driver::JointMapping map(source, target, positive, zero);
  EXPECT_EQ(map.apply(source, {0, 0.5, -0.5, 1, -1, 2}),
    (std::vector<double>{0, 0.5, -0.5, 1, -1, 2}));
  EXPECT_EQ(map.target_names(), target);
}

TEST(JointMapping, SourceNamesDetermineOrderRatherThanArrayPosition)
{
  episode_driver::JointMapping map(source, target, positive, zero);
  EXPECT_EQ(map.apply({"j3", "j1", "j6", "j2", "j5", "j4"}, {3, 1, 6, 2, 5, 4}),
    (std::vector<double>{1, 2, 3, 4, 5, 6}));
}

TEST(JointMapping, DirectionAndOffsetApplyInUrdfCoordinates)
{
  episode_driver::JointMapping map(
    source, target, {-1, 1, 1, 1, 1, 1}, {0.25, 0, 0, 0, 0, 0});
  EXPECT_DOUBLE_EQ(map.apply(source, {0.5, 0, 0, 0, 0, 0})[0], -0.25);
}

TEST(JointMapping, MissingNamesAndMalformedSamplesAreRejected)
{
  episode_driver::JointMapping map(source, target, positive, zero);
  EXPECT_THROW(map.apply({"other", "j2", "j3", "j4", "j5", "j6"}, zero),
    std::invalid_argument);
  EXPECT_THROW(map.apply(source, {1, 2}), std::invalid_argument);
  EXPECT_THROW(map.apply({"j1", "j1", "j3", "j4", "j5", "j6"}, zero),
    std::invalid_argument);
  auto values = zero;
  values[0] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(map.apply(source, values), std::invalid_argument);
}

TEST(JointMapping, InvalidCalibrationConfigurationIsRejected)
{
  EXPECT_THROW((episode_driver::JointMapping(source, target, {1}, zero)),
    std::invalid_argument);
  EXPECT_THROW((episode_driver::JointMapping(source, target, {0, 1, 1, 1, 1, 1}, zero)),
    std::invalid_argument);
  auto offsets = zero;
  offsets[0] = std::numeric_limits<double>::infinity();
  EXPECT_THROW((episode_driver::JointMapping(source, target, positive, offsets)),
    std::invalid_argument);
  EXPECT_THROW((episode_driver::JointMapping(
    source, {"u1", "u1", "u3", "u4", "u5", "u6"}, positive, zero)), std::invalid_argument);
}

TEST(JointMapping, OverflowDoesNotProduceInfiniteTransforms)
{
  episode_driver::JointMapping map(
    source, target, positive, {std::numeric_limits<double>::max(), 0, 0, 0, 0, 0});
  EXPECT_THROW(map.apply(source, {std::numeric_limits<double>::max(), 0, 0, 0, 0, 0}),
    std::invalid_argument);
}
