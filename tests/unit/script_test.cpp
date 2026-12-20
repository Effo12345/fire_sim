#include "sim/script.hpp"

#include <doctest/doctest.h>

using namespace fire_sim;

TEST_CASE("events apply at their time and hold") {
    Script script;
    ControllerState state;
    REQUIRE(script.parse("# comment\n\n200 r1 1\n100 left_y -127 # back\n200 left_y 0\r\n") == "");

    script.advance(99, state);
    CHECK(state.analog[1] == 0);

    script.advance(150, state);
    CHECK(state.analog[1] == -127);
    CHECK_FALSE(state.buttons[2]);

    script.advance(1000, state);
    CHECK(state.analog[1] == 0);
    CHECK(state.buttons[2]);
}

TEST_CASE("mistakes are reported with their line") {
    Script script;

    CHECK(script.parse("0 left_y 1\n5 left_z 1\n") == "line 2: unknown control \"left_z\"");
    CHECK(script.parse("0 left_y 128") == "line 1: left_y must be from -127 to 127");
    CHECK(script.parse("0 a 2") == "line 1: a must be from 0 to 1");
    CHECK(script.parse("0 a") == "line 1: expected a time in ms, a control and a value");
    CHECK(script.parse("0 a 1 1") == "line 1: expected a time in ms, a control and a value");
    CHECK(script.parse("-1 a 1") == "line 1: expected a time in ms, a control and a value");
}
