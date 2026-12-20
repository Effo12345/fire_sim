// Round trips, damage and limits of the .firelog format.
#include "fire/log.hpp"

#include <gtest/gtest.h>

#include <array>
#include <vector>

namespace fire::log {
namespace {
constexpr std::array kChannels{
    Channel{"motor_1.voltage", ChannelType::I16, "mV"}, Channel{"motor_1.position", ChannelType::I32, "ticks"},
    Channel{"imu.rotation", ChannelType::F32, "deg"},   Channel{"motor_1.flags", ChannelType::U8, "bits"},
    Channel{"battery.voltage", ChannelType::U16, "mV"},
};
constexpr std::string_view kRobot = "name = \"it's \\\"quoted\\\"\" # C:\\path\r\n[units]\nlength = \"in\"\n";

std::vector<std::uint8_t> record(int samples) {
    std::vector<std::uint8_t> buffer(1 << 16);
    Writer writer(buffer);
    EXPECT_TRUE(writer.begin({"test 1.0", "sim", kRobot, "[operator]\ntaped_distance = 1.8\n"}, kChannels));
    EXPECT_TRUE(writer.event(5, 2, 1.5f, "stage 4"));
    for (int i = 0; i < samples; ++i) {
        const std::array<double, 5> row{-12000.0 + i, 2147483647.0, 0.1 * i, 300, -4};
        EXPECT_TRUE(writer.sample(static_cast<std::uint32_t>(10000 * i), row));
    }
    EXPECT_TRUE(writer.truth({.t_us = 7, .x = 1.25f, .wheels = 2, .slip = {0.1f, 0.2f}, .load = {10, 11}}));
    buffer.resize(writer.bytes().size());

    return buffer;
}

TEST(Log, RoundTrips) {
    const auto r = read(record(50), TruthAccess::TestsOnly);

    ASSERT_EQ(r.error, "");
    EXPECT_EQ(r.ignored_bytes, 0u);
    EXPECT_EQ(r.robot_toml, kRobot);
    EXPECT_NE(r.header.find("taped_distance = 1.8"), std::string::npos);
    ASSERT_EQ(r.channels.size(), kChannels.size());
    for (std::size_t i = 0; i < kChannels.size(); ++i) {
        EXPECT_EQ(r.channels[i].name, kChannels[i].name);
        EXPECT_EQ(r.channels[i].type, kChannels[i].type);
        EXPECT_EQ(r.channels[i].unit, kChannels[i].unit);
    }

    ASSERT_EQ(r.t_us.size(), 50u);
    EXPECT_EQ(r.t_us[3], 30000u);
    EXPECT_EQ(r.at(3, 0), -11997);
    EXPECT_EQ(r.at(3, 1), 2147483647.0);
    EXPECT_FLOAT_EQ(static_cast<float>(r.at(3, 2)), 0.3f);
    EXPECT_EQ(r.at(3, 3), 255); // Saturated, not wrapped
    EXPECT_EQ(r.at(3, 4), 0);
    EXPECT_EQ(r.find("imu.rotation"), 2);
    EXPECT_EQ(r.find("nothing"), -1);

    ASSERT_EQ(r.events.size(), 1u);
    EXPECT_EQ(r.events[0].text, "stage 4");
    ASSERT_EQ(r.truth.size(), 1u);
    EXPECT_EQ(r.truth[0].load[1], 11);
}

TEST(Log, RefusesTruthByDefault) {
    const auto r = read(record(5));
    EXPECT_TRUE(r.has_truth);
    EXPECT_TRUE(r.truth.empty());
}

TEST(Log, AnyTruncationCostsOnlyTheTail) {
    const auto whole = record(20);
    const auto header = read(whole).header.size() + 12;
    for (std::size_t size = 0; size <= whole.size(); ++size) {
        const auto r = read(std::span(whole).first(size));
        EXPECT_EQ(r.error.empty(), size >= header) << size;
        EXPECT_EQ(r.values.size(), r.t_us.size() * r.channels.size());
    }

    // The truth record at the end is 58 bytes: losing it costs no samples, and two bytes more cost one
    EXPECT_EQ(read(std::span(whole).first(whole.size() - 58)).t_us.size(), 20u);
    EXPECT_EQ(read(std::span(whole).first(whole.size() - 60)).t_us.size(), 19u);
}

TEST(Log, StopsAtACorruptRecord) {
    auto bytes = record(20);
    const auto header = read(bytes).header.size() + 12;
    const std::size_t event = 5 + 10 + 7, sample = 5 + 4 + 13;
    bytes[header + event + 8 * sample + 9] ^= 0x10;

    const auto r = read(bytes);
    EXPECT_EQ(r.error, "");
    EXPECT_EQ(r.t_us.size(), 8u);
    EXPECT_GT(r.ignored_bytes, 0u);
}

TEST(Log, RejectsOtherFilesAndFullBuffers) {
    const std::vector<std::uint8_t> other(100, 'x');
    EXPECT_NE(read(other).error, "");

    std::vector<std::uint8_t> small(600);
    Writer writer(small);
    ASSERT_TRUE(writer.begin({"test", "robot", "", ""}, kChannels));
    const std::array<double, 5> row{};
    int written = 0;
    while (writer.sample(0, row)) {
        ++written;
    }
    EXPECT_EQ(read(writer.bytes()).t_us.size(), static_cast<std::size_t>(written));
    EXPECT_FALSE(writer.sample(0, std::array<double, 2>{}));
}

} // namespace
} // namespace fire::log
