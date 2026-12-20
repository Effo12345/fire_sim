// Validation names the first bad field.
#include <fire/validate.hpp>

#include "robots.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <string>

namespace fire {
namespace {

TEST(Validate, AcceptsTheExampleRobot) {
    EXPECT_FALSE(validate(testing::makeRobot()));
}

TEST(Validate, NamesEveryBadParameter) {
    for (const auto &info : kParameterInfo) {
        auto config = testing::makeRobot();
        (config.parameters.*info.member).value = std::nanf("");

        const auto error = validate(config);
        ASSERT_TRUE(error) << info.name;
        EXPECT_STREQ(error.field, info.name);
    }
}

TEST(Validate, RejectsAnEmptyConfigAndBadGeometry) {
    EXPECT_STREQ(validate(RobotConfig{}).field, "mass");

    auto config = testing::makeRobot();
    config.wheels[4].radius = 0;
    EXPECT_STREQ(validate(config).field, "wheels.radius");
    EXPECT_EQ(validate(config).index, 4);

    config = testing::makeRobot();
    config.wheel_count = 3;
    EXPECT_STREQ(validate(config).problem, "are missing on one side");

    config = testing::makeRobot();
    for (int i = 0; i < config.wheel_count; ++i) {
        config.wheels[i].y *= -1;
    }
    EXPECT_STREQ(validate(config).field, "wheels.y");
}

} // namespace
} // namespace fire
