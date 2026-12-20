#include <fire/config.hpp>

#include <doctest/doctest.h>

#include <numbers>
#include <string>

using namespace fire;
using doctest::Approx;

namespace {
std::string errorOf(const std::string &text) {
    try {
        config::parseSim("schema_version = 1\n" + text, "sim.toml");
    } catch (const config::Error &error) {
        return error.what();
    }

    return "";
}
} // namespace

TEST_CASE("an empty sim.toml is a full field") {
    const config::Sim sim = config::parseSim("schema_version = 1", "sim.toml");

    CHECK(sim.walls);
    CHECK(sim.size_x == Approx(3.5687));
    CHECK_FALSE(sim.ideal);
}

TEST_CASE("sim.toml values") {
    const config::Sim sim = config::parseSim("schema_version = 1\n[units]\nlength = \"cm\"\n"
                                             "[field]\nsize = [244, 200]\n[start]\nposition = [-50, 20]\nheading = 90\n"
                                             "[run]\nseed = 7\nrealism = \"ideal\"\n[match]\ndriver = 60\n"
                                             "[distance]\nnear_error = 2\n",
                                             "sim.toml");

    CHECK(sim.size_y == Approx(2));
    CHECK(sim.start_x == Approx(-0.5));
    CHECK(sim.start_heading == Approx(std::numbers::pi / 2));
    CHECK(sim.seed == 7);
    CHECK(sim.ideal);
    CHECK(sim.driver_time == 60);
    CHECK(sim.distance.near_error == Approx(0.02));
}

TEST_CASE("sim.toml mistakes name the line") {
    CHECK(errorOf("[field]\ntype = \"ice\"\n").starts_with("sim.toml:3: field.type: must be one of: field, plane"));
    CHECK(errorOf("[start]\nposition = [80, 0]\n").find("outside the field") != std::string::npos);
    CHECK(errorOf("[run]\nsped = 2\n").find("not a known key") != std::string::npos);
    CHECK(errorOf("[run]\nspeed = 0\n").find("above zero") != std::string::npos);
    CHECK(errorOf("[keyboard]\nx = \"Q\"\n").find("already presses another control") != std::string::npos);
    CHECK(errorOf("[keyboard]\nx = \"F13\"\n").starts_with("sim.toml:3: keyboard.x: must be"));
    CHECK(errorOf("[distance]\nfixed_share = 2\n").find("between 0 and 1") != std::string::npos);
}
