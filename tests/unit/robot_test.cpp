#include <fire/config.hpp>

#include <doctest/doctest.h>

#include <algorithm>
#include <fstream>
#include <iterator>
#include <numbers>
#include <string>

using namespace fire;
using doctest::Approx;

namespace {
std::string example() {
    std::ifstream file(FIRE_TEST_DIR "/robots/fire_docs/robot.toml", std::ios::binary);
    std::string text{std::istreambuf_iterator<char>(file), {}};
    REQUIRE(!text.empty());

    return text;
}

std::string replaced(std::string text, const std::string &from, const std::string &to) {
    const std::size_t at = text.find(from);
    REQUIRE_MESSAGE(at != std::string::npos, from);

    return text.replace(at, from.size(), to);
}

std::string errorOf(const std::string &text) {
    try {
        config::parseRobot(text, "robot.toml");
    } catch (const config::Error &error) {
        return error.what();
    }

    return "";
}

// The error must name the line that holds `at`, and say `message`
void checkError(const std::string &text, const std::string &at, const std::string &message) {
    const std::string error = errorOf(text);
    const std::size_t offset = text.rfind(at);
    REQUIRE(offset != std::string::npos);
    const auto line = 1 + std::count(text.begin(), text.begin() + std::ptrdiff_t(offset), '\n');

    INFO(error);
    CHECK(error.starts_with("robot.toml:" + std::to_string(line) + ": "));
    CHECK(error.find(message) != std::string::npos);
}

void checkEdit(const std::string &from, const std::string &to, const std::string &message) {
    checkError(replaced(example(), from, to), to, message);
}

void checkAdded(const std::string &added, const std::string &at, const std::string &message) {
    checkError(example() + "\n" + added, at, message);
}

const std::string kIdentified = "[identified]\nschema_version = 1\nstatus = \"identified\"\n";
} // namespace

TEST_CASE("the example robot loads") {
    const config::Robot robot = config::parseRobot(example(), "robot.toml");
    const RobotConfig &c = robot.config;

    CHECK(robot.name == "fire_docs robot");
    CHECK(robot.warnings.empty());
    CHECK(c.parameters.mass.value == Approx(15 * 0.45359237));
    CHECK(c.length == Approx(17 * 0.0254));

    REQUIRE(c.motor_count == 6);
    CHECK(c.motors[0].port == -1);
    CHECK(c.motors[0].group == kLeftGroup);
    CHECK(c.motors[5].port == 6);
    CHECK(c.motors[5].group == kRightGroup);
    CHECK(c.motors[0].cartridge == 6);
    CHECK(c.motors[0].ratio == Approx(48.0 / 36));

    REQUIRE(c.wheel_count == 6);
    CHECK(c.wheels[0].radius == Approx(3.25 / 2 * 0.0254));
    CHECK(c.wheels[0].group == kLeftGroup);
    CHECK(c.wheels[3].group == kRightGroup);

    REQUIRE(robot.free_motors.size() == 1);
    CHECK(robot.free_motors[0].port == 7);

    REQUIRE(c.tracking_count == 2);
    CHECK(std::string(c.tracking[1].name.data()) == "sideways");
    CHECK(c.tracking[0].offset.value == Approx(-0.5 * 0.0254));
    CHECK(c.tracking[1].offset.value == Approx(-3 * 0.0254));

    CHECK(c.imus[0].port == 8);
    CHECK(c.distances[0].x == Approx(8.5 * 0.0254));
    REQUIRE(robot.devices.size() == 1);
    CHECK(robot.devices[0].type == config::DeviceType::Optical);
    REQUIRE(robot.adi.size() == 1);
    CHECK(robot.adi[0].port == 'A');
}

TEST_CASE("windows line endings load the same robot") {
    const std::string unix = example();
    std::string windows;
    for (const char c : unix) {
        windows += c == '\n' ? std::string("\r\n") : std::string(1, c);
    }

    const config::Robot a = config::parseRobot(unix, "robot.toml");
    const config::Robot b = config::parseRobot(windows, "robot.toml");
    CHECK(b.warnings.empty());
    CHECK(b.config.hash == a.config.hash);
    CHECK(config::robotHeader(b, unix) == config::robotHeader(a, unix));
}

TEST_CASE("links carry ratios to the side's first wheel shaft") {
    std::string text = replaced(example(), "[[motor_group]]\nname = \"left_drive\"",
                                "[[shaft]]\nname = \"idler\"\n\n[[link]]\nshafts = [\"idler\", \"left_wheels\"]\n"
                                "teeth = [12, 36]\n\n[[motor_group]]\nname = \"left_drive\"");
    text = replaced(text, "shaft = \"left_wheels\"\nteeth = [36, 48]", "shaft = \"idler\"\nratio = 0.5");

    // Wheels turn at a third of the idler, which turns at half the motor
    const config::Robot robot = config::parseRobot(text, "robot.toml");
    CHECK(robot.config.motors[0].ratio == Approx(6));
    CHECK(robot.config.wheels[0].ratio == Approx(1));

    const std::string loop = "\n[[link]]\nshafts = [\"left_wheels\", \"idler\"]\nteeth = ";
    CHECK(errorOf(text + loop + "[36, 12]\n").empty());
    checkError(text + loop + "[36, 24]\n", "teeth = [36, 24]", "different speed");
}

TEST_CASE("the front weight places the center of mass") {
    const std::string text = replaced(example(), "# front_weight = 7.2 ", "front_weight = 10 ");
    const config::Robot robot = config::parseRobot(text, "robot.toml");

    // Two thirds of the weight on the front wheels, from -6 to 6 in
    CHECK(robot.config.parameters.com_x.value == Approx(2 * 0.0254));
}

TEST_CASE("sensors on drive shafts, expanders and motors") {
    const config::Robot robot = config::parseRobot(
        example() + "\n[[device]]\nport = -13\ntype = \"rotation\"\nshaft = \"right_wheels\"\n"
                    "[[tracking_wheel]]\nname = \"third\"\nsensor = { expander = 15, adi = [\"G\", \"H\"], reversed = true }\n"
                    "position = [0, 0]\ndirection = 0\ndiameter = 2.75\n"
                    "[[tracking_wheel]]\nsensor = { motor = 1 }\nposition = [0, 0]\ndirection = 0\ndiameter = 3.25\n"
                    "[[adi]]\nexpander = 15\nport = \"A\"\ntype = \"digital_out\"\n",
        "robot.toml");

    CHECK(robot.config.tracking[2].sensor == TrackingSensor::AdiEncoder);
    CHECK(robot.config.tracking[2].port == 15);
    CHECK(robot.config.tracking[2].reversed);
    CHECK(std::string(robot.config.tracking[3].name.data()) == "wheel4");
    CHECK(robot.adi.back().expander == 15);

    const auto encoder = std::find_if(robot.devices.begin(), robot.devices.end(), [](const auto &d) { return d.port == 13; });
    REQUIRE(encoder != robot.devices.end());
    CHECK(encoder->ratio == -1);
    CHECK(encoder->group == kRightGroup);
    CHECK(std::count_if(robot.devices.begin(), robot.devices.end(), [](const auto &d) { return d.port == 15; }) == 1);
}

TEST_CASE("identified values replace priors") {
    const std::string block = kIdentified + "robot_hash = \"000000\"\n[identified.provenance]\nmotor_temperature = 34.0\n"
                                            "[identified.parameters]\n"
                                            "yaw_inertia = { value = 0.118, se = 0.004, status = \"identified\" }\n"
                                            "tracking_diameter_forward = { value = 0.0701, status = \"identified\" }\n"
                                            "[identified.derived]\nlinear = { kS = 0.62 }\n";
    const config::Robot robot = config::parseRobot(example() + "\n" + block, "robot.toml");

    CHECK(robot.config.parameters.yaw_inertia.value == 0.118f);
    CHECK(robot.config.parameters.yaw_inertia.se == 0.004f);
    CHECK(robot.config.parameters.yaw_inertia.status == ParameterStatus::Identified);
    CHECK(robot.config.tracking[0].diameter.value == 0.0701f);
    CHECK(robot.config.motor_settings.reference_temperature == 34);
    REQUIRE(robot.warnings.size() == 1);
    CHECK(robot.warnings[0].find("changed since") != std::string::npos);

    checkAdded(block + kIdentified, "[identified]", "Delete the old block");
    checkAdded(kIdentified + "[identified.parameters]\ndrag = { value = 1, status = \"prior\" }\n", "drag",
               "not a parameter");
    checkAdded(kIdentified + "[identified.parameters]\nmass = { value = 1, status = \"good\" }\n", "mass",
               "identified, prior, validated");
}

TEST_CASE("the hash ignores comments, formatting and the identified block") {
    const auto hash = [](const std::string &text) { return config::parseRobot(text, "robot.toml").config.hash; };
    const std::uint32_t original = hash(example());

    CHECK(hash("# a comment\n" + replaced(example(), "port = 7", "port   =   7")) == original);
    CHECK(hash(example() + "\n" + kIdentified) == original);
    CHECK(hash(replaced(example(), "weight = 15.0", "weight = 15.1")) != original);
}

TEST_CASE("keys and values") {
    // A missing key has no line of its own, so the table's is named
    checkError(replaced(example(), "port = 7", "prot = 7"), "[[motor]]", "motor.port: is missing");
    checkError(replaced(example(), "width = 15.0", "width = 15.0\nheight = 3"), "height = 3", "not a known key");
    checkEdit("weight = 15.0", "weight = \"15\"", "must be a number");
    checkEdit("weight = 15.0", "weight = -1", "above zero");
    checkEdit("port = 7", "port = 7.5", "whole number");
    checkEdit("schema_version = 1", "schema_version = 2", "must be 1");
    checkEdit("length = \"in\"", "length = \"ft\"", "cm, in, m, mm");
    checkEdit("cartridge = \"blue\"", "cartridge = \"purple\"", "blue, green, red");
    checkEdit("type = \"omni\"", "type = \"mecanum\"", "omni, traction");
    checkEdit("teeth = [36, 48]", "teeth = [36]", "two tooth counts");
    checkEdit("position = [0.0, 0.5]", "position = 0.5", "[x, y]");
    checkEdit("weight = 15.0", "weight = 1O", "expected digit");
    checkAdded("[[motor]]\nport = 14\ntype = \"5.5W\"\ncartridge = \"green\"\n", "cartridge", "left out");
    checkAdded("[[motor]]\nport = 14\ncartridge = \"green\"\nteeth = [1, 2]\n", "teeth", "needs a shaft");
    checkAdded("[[adi]]\nport = \"B\"\ntype = \"toaster\"\n", "type", "must be one of");
    checkAdded("[[device]]\nport = 14\ntype = \"toaster\"\n", "type", "must be one of");
}

TEST_CASE("ports") {
    checkEdit("port = 7", "port = 22", "from 1 to 21");
    checkEdit("port = 7", "port = 0", "from 1 to 21");
    checkEdit("port = 7", "port = 8", "already used");
    checkEdit("port = 11", "port = -11", "can't be negative");
    checkAdded("[[adi]]\nport = \"A\"\ntype = \"digital_in\"\n", "port", "already used");
    checkAdded("[[adi]]\nport = \"J\"\ntype = \"digital_in\"\n", "port", "\"A\" to \"H\"");
    checkEdit("{ rotation = 9 }", "{ adi = [\"D\", \"E\"] }", "neighboring pair");
    checkEdit("{ rotation = 9 }", "{ rotation = 9, motor = 1 }", "exactly one");
    CHECK(errorOf(replaced(example(), "{ rotation = 9 }", "{ motor = 20 }")).find("no motor on that port") !=
          std::string::npos);
}

TEST_CASE("drivetrains that can't work") {
    checkEdit("shaft = \"left_wheels\"", "shaft = \"front\"", "no [[shaft]] named");

    const std::string both = replaced(example(), "[[6.0, -6.0]", "[[6.0, 6.0]");
    CHECK(errorOf(both).find("both sides") != std::string::npos);

    std::string one = replaced(example(), "[[6.0, -6.0], [0.0, -6.0], [-6.0, -6.0]]", "[[6.0, 6.0]]");
    CHECK(errorOf(one).find("every wheel on one side") != std::string::npos);

    const std::string loose = replaced(example(), "[[wheel]]", "[[shaft]]\nname = \"loose\"\n\n[[wheel]]\nshaft = \"loose\"\n"
                                                               "type = \"omni\"\ndiameter = 3.25\nposition = [3, 6]\n\n[[wheel]]");
    CHECK(errorOf(loose).find("aren't connected") != std::string::npos);

    // Only a warning: a passive side is unusual, not wrong
    std::string passive = replaced(example(), "ports = [4, 5, 6]\ncartridge = \"blue\"\nshaft = \"right_wheels\"\nteeth = [36, 48]",
                                   "ports = [4, 5, 6]\ncartridge = \"blue\"");
    const config::Robot robot = config::parseRobot(passive, "robot.toml");
    REQUIRE(robot.warnings.size() == 1);
    CHECK(robot.warnings[0].find("right") != std::string::npos);
    CHECK(robot.free_motors.size() == 4);
}

TEST_CASE("[model] sets model values and priors, in SI") {
    const std::string block = "[model]\nidle_current = 0.7\nnominal_battery = 12.5\ngravity = 9.81\n"
                              "load_filter_time = 0.004\n[model.parameters]\nrolling_resistance = 0.03\n"
                              "friction_torque_left = 0.4\ncom_height = 0.1\n[model.motor]\nmax_voltage = 11\n"
                              "derating_temperature = [50, 55, 60, 65]\nderating_share = [0.6, 0.3, 0.1, 0]\n"
                              "small_torque_scale = 0.5\n[model.smoothing]\ncreep = 0.02\nfriction_most = 0.9\n";
    const config::Robot robot = config::parseRobot(example() + "\n" + block, "robot.toml");
    const RobotConfig &c = robot.config;

    CHECK(c.idle_current == 0.7f);
    CHECK(c.nominal_battery == 12.5f);
    CHECK(c.gravity == 9.81f);
    CHECK(c.load_filter_time == 0.004f);
    CHECK(c.parameters.rolling_resistance.value == 0.03f);
    CHECK(c.parameters.rolling_resistance.status == ParameterStatus::Prior);
    CHECK(c.parameters.friction_torque_left.value == 0.4f);
    CHECK(c.parameters.com_height.value == 0.1f);
    CHECK(c.motor_settings.max_voltage == 11);
    CHECK(c.motor_settings.derating_temperature[0] == 50);
    CHECK(c.motor_settings.derating_share[0] == 0.6f);
    CHECK(c.motor_settings.small_torque_scale == 0.5f);
    CHECK(c.smoothing.creep == 0.02f);
    CHECK(c.smoothing.friction_most == 0.9f);
    CHECK(c.smoothing.slip_speed == SmoothingSettings{}.slip_speed);
    CHECK(robot.hand_priors.size() == 3);
    CHECK(c.hash != config::parseRobot(example(), "robot.toml").config.hash);

    // A fitted value still wins
    const config::Robot fitted = config::parseRobot(
        example() + "\n" + block + kIdentified +
            "[identified.parameters]\nrolling_resistance = { value = 0.05, status = \"identified\" }\n",
        "robot.toml");
    CHECK(fitted.config.parameters.rolling_resistance.value == 0.05f);
    CHECK(fitted.config.parameters.rolling_resistance.status == ParameterStatus::Identified);
    CHECK(fitted.hand_priors.size() == 2);
}

TEST_CASE("[model] keys and values") {
    checkAdded("[model]\nwind = 1\n", "wind", "not a known key");
    checkAdded("[model.motor]\ntorque = 1\n", "torque", "not a known key");
    checkAdded("[model.parameters]\ndrag = 1\n", "drag", "not a parameter");
    checkAdded("[model.parameters]\nmass = 5\n", "mass", "[robot]");
    checkAdded("[model.parameters]\nyaw_inertia = 0.1\n", "yaw_inertia", "[robot]");
    checkAdded("[model.parameters]\ntracking_diameter_forward = 0.07\n", "tracking_diameter", "[[tracking_wheel]]");
    checkAdded("[model.parameters]\nreference_temperature = 30\n", "reference_temperature", "provenance");
    checkAdded("[model.motor]\nreference_temperature = 30\n", "reference_temperature", "provenance");
    checkAdded("[model.parameters]\nrolling_resistance = { value = 0.02 }\n", "rolling_resistance", "plain number");
    checkAdded("[model.motor]\nderating_share = [0.5, 0.25]\n", "derating_share", "exactly 4");
    checkAdded("[model.smoothing]\ncreep = \"small\"\n", "creep", "must be a number");
    const std::string twice = replaced(example(), "# com_height = 4.0", "com_height = 4.0");
    checkError(twice + "\n[model.parameters]\ncom_height = 0.1\n", "com_height = 0.1", "Keep one of them");

    // validate() finds these. The error names the key in the file
    checkAdded("[model]\ngravity = -1\n", "gravity", "model.gravity: must be positive");
    checkAdded("[model.motor]\nderating_share = [0.5, 0.25, 0.125, 2]\n", "derating_share",
               "model.motor.derating_share: must be from 0 to 1");
    checkAdded("[model.motor]\nderating_temperature = [55, 50, 65, 70]\n", "derating_temperature", "must rise");
    checkAdded("[model.smoothing]\ncreep = 0\n", "creep", "model.smoothing.creep: must be positive");
    checkAdded("[model.parameters]\nrolling_resistance = -0.1\n", "rolling_resistance",
               "model.parameters.rolling_resistance: must not be negative");
    checkAdded("[model.parameters]\nrolling_resistance = 0.02\n" + kIdentified +
                   "[identified.parameters]\nrolling_resistance = { value = -1, status = \"prior\" }\n",
               "rolling_resistance", "identified.parameters.rolling_resistance");
}
