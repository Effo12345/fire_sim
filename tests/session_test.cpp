// Runs the unmodified PROS template's program under a Session and steers it, then the operator test program for the
// brain screen. Usage: session_test BUILD_FOLDER PROGRAMS_FOLDER
#include "session.hpp"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <functional>
#include <thread>

using namespace fire_sim;
using namespace fire_sim::app;
using Clock = std::chrono::steady_clock;

namespace {
void check(bool ok, const char *what) {
    std::printf("%s  %s\n", ok ? "pass" : "FAIL", what);
    std::fflush(stdout);

    if (!ok) {
        std::exit(1);
    }
}

// Waits for the program to get there, at most 20 s
bool reaches(Session &session, const std::function<bool()> &done) {
    for (const auto start = Clock::now(); Clock::now() - start < std::chrono::seconds(20);) {
        session.poll();
        if (done()) {
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    std::printf("gave up at %.3f s: %s\n", double(session.now.ms) / 1000, session.ended.c_str());

    return false;
}

void listen(Session &session, int ms) {
    for (const auto start = Clock::now(); Clock::now() - start < std::chrono::milliseconds(ms);) {
        session.poll();
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
}
} // namespace

int main(int argc, char **argv) {
    if (argc != 3) {
        return 2;
    }

    std::filesystem::path program = std::filesystem::path(argv[1]) / "robot";
    if (!std::filesystem::exists(program)) {
        program += ".exe";
    }

    const std::string robots = FIRE_TEST_DIR "/robots/";
    Session session({program.string(), "--robot", robots + "pros_template/robot.toml", "--sim",
                     robots + "ideal_field.toml", "--watchdog", "1"});

    check(reaches(session, [&] { return session.now.initialized != 0; }), "the program starts and connects");
    check(reaches(session, [&] { return session.lcd[1] == "Hello PROS User!"; }), "LCD text arrives");

    //=== Driving ===//
    link::Controller stick;
    stick.analog[1] = 127; // Left stick, up
    session.control(stick);
    check(reaches(session, [&] { return session.now.pose.x > 0.3; }), "the stick drives the robot");
    check(!session.forward.value.empty() && session.trail.size() > 10, "speeds and the trail are kept");
    check(reaches(session, [&] { return session.now.pose.x > 1.2; }), "it drives on to the wall");
    session.control({});
    listen(session, 500);
    check(session.now.pose.x < 1.79, "the wall stops it");

    session.pressLcd(2);
    check(reaches(session, [&] { return session.lcd[2] == "I was pressed!"; }), "the center LCD button calls back");
    session.pressLcd(0);

    //=== Time ===//
    session.run(1, true);
    listen(session, 100);
    const std::uint64_t held = session.now.ms;
    listen(session, 1500);
    check(session.now.ms == held && session.ended.empty(), "a pause holds time, also past the watchdog");

    session.step(50);
    listen(session, 100);
    check(session.now.ms >= held + 40 && session.now.ms <= held + 50, "a step runs that long");

    const double turned = session.now.motors[1].position;
    session.place({-0.5, 0.25, 1});
    listen(session, 100);
    check(std::abs(session.now.pose.x + 0.5) < 1e-9 && std::abs(session.now.pose.yaw - 1) < 1e-9,
          "the robot can be placed");
    session.run(1, false);
    listen(session, 200);
    check(std::abs(session.now.motors[1].position - turned) < 1, "placing it doesn't turn the motors");

    const std::uint64_t before = session.now.ms;
    session.run(10, false);
    listen(session, 1000);
    const double speed = double(session.now.ms - before) / 1000;
    std::printf("      10x ran at %.1fx\n", speed);
    check(speed > 5 && speed < 11, "the speed follows");

    //=== Match ===//
    session.setMode(link::Mode::Disabled);
    check(reaches(session, [&] { return session.now.status == 5; }), "disabled");
    session.setMode(link::Mode::Match);
    check(reaches(session, [&] { return session.now.status == 6; }), "a match starts autonomous");
    check(session.now.phase_length == 15, "for 15 s");
    check(reaches(session, [&] { return session.now.status == 4; }), "then driver control");

    //=== Ending ===//
    session.restart();
    check(session.lcd[1].empty() && session.now.ms == 0, "a restart forgets the last run");
    check(reaches(session, [&] { return session.now.initialized != 0; }) && session.now.ms < 5000, "and runs again");
    check(session.speed() == 10, "at the same speed");

    //=== Brain screen and controller display, from the operator test program ===//
    const std::filesystem::path operator_program = std::filesystem::path(argv[2]) / "programs_operator.exe";
    Session screen({operator_program.string(), "--robot", robots + "fire_docs/robot.toml", "--sim",
                    robots + "ideal_field.toml"});
    check(reaches(screen, [&] { return screen.shows_screen && screen.screen[3].text == "Press confirm"; }),
          "screen text arrives and takes over the brain screen");
    check(screen.screen[0].large && !screen.screen[3].large, "with its size");
    check(reaches(screen, [&] { return screen.controller_lines[0] == "Push it" && screen.rumble == "."; }),
          "controller text and rumbles arrive");

    return 0;
}
