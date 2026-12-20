#include <fire/config.hpp>
#include <fire/validate.hpp>

#define TOML_EXCEPTIONS 0
#include <toml++/toml.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <numbers>
#include <optional>
#include <set>
#include <sstream>
#include <utility>

namespace fire::config {
namespace {
constexpr int kPorts = 21;
constexpr float kRadians = std::numbers::pi_v<float> / 180;
constexpr double kRatioTolerance = 1e-6; // Between two gear paths to the same shaft

template <class Value> struct Choice {
    const char *name;
    Value value;
};

// Constants, not maps: a team's global constructors load the robot before this file's globals would be built
constexpr Choice<double> kLengths[] = {{"cm", 0.01}, {"in", 0.0254}, {"m", 1}, {"mm", 0.001}};
constexpr Choice<double> kMasses[] = {{"kg", 1}, {"lb", 0.45359237}};
constexpr Choice<float> kCartridges[] = {{"blue", 6}, {"green", 18}, {"red", 36}};
constexpr Choice<WheelType> kWheelTypes[] = {{"omni", WheelType::Omni}, {"traction", WheelType::Traction}};
constexpr Choice<MotorType> kMotorTypes[] = {{"11W", MotorType::W11}, {"5.5W", MotorType::W5_5}};
constexpr Choice<ParameterStatus> kStatuses[] = {{"identified", ParameterStatus::Identified},
                                                 {"prior", ParameterStatus::Prior},
                                                 {"validated", ParameterStatus::Validated}};
constexpr Choice<DeviceType> kDevices[] = {
    {"ai_vision", DeviceType::AiVision}, {"expander", DeviceType::Expander}, {"gps", DeviceType::Gps},
    {"optical", DeviceType::Optical},    {"radio", DeviceType::Radio},       {"rotation", DeviceType::Rotation},
    {"serial", DeviceType::Serial},      {"vision", DeviceType::Vision}};
constexpr Choice<bool> kAdiTypes[] = {{"analog_in", true},   {"analog_out", true}, {"digital_in", true},
                                      {"digital_out", true}, {"encoder", true},    {"gyro", true},
                                      {"led", true},         {"motor", true},      {"potentiometer", true},
                                      {"ultrasonic", true}};

std::string listed(const std::vector<std::string> &names) {
    std::string text;
    for (const std::string &name : names) {
        text += (text.empty() ? "" : ", ") + name;
    }

    return text;
}

// A [x, y] pair
struct Point {
    double x = 0, y = 0;
};

// One table, remembering which keys were asked for so that the rest can be reported
class Table {
  public:
    Table(const toml::table &table, std::string name, std::string file)
        : table_(table), name_(std::move(name)), file_(std::move(file)) {}

    [[noreturn]] void fail(const std::string &key, const std::string &problem) const {
        const toml::node *node = table_.get(key);
        const auto line = (node ? node->source() : table_.source()).begin.line;
        const std::string path = name_.empty() ? key : (key.empty() ? name_ : name_ + "." + key);

        throw Error(file_ + ":" + std::to_string(std::max<unsigned>(line, 1)) + ": " + path + ": " + problem);
    }

    bool has(const std::string &key) {
        known_.insert(key);

        return table_.contains(key);
    }

    const toml::node &require(const std::string &key) {
        if (!has(key)) {
            fail(key, "is missing. Add it to this table");
        }

        return *table_.get(key);
    }

    double number(const std::string &key) {
        return toNumber(key, require(key));
    }
    double number(const std::string &key, double fallback) {
        return has(key) ? number(key) : fallback;
    }

    double positive(const std::string &key) {
        const double value = number(key);
        if (value <= 0) {
            fail(key, "must be above zero");
        }

        return value;
    }

    std::string string(const std::string &key) {
        const toml::node &node = require(key);
        if (!node.is_string()) {
            fail(key, "must be text in quotes");
        }

        return **node.as_string();
    }
    std::string string(const std::string &key, const std::string &fallback) {
        return has(key) ? string(key) : fallback;
    }

    template <class Value, std::size_t N> Value choice(const std::string &key, const Choice<Value> (&choices)[N]) {
        const std::string name = string(key);
        std::vector<std::string> names;

        for (const Choice<Value> &choice : choices) {
            if (name == choice.name) {
                return choice.value;
            }
            names.emplace_back(choice.name);
        }

        fail(key, "must be one of: " + listed(names));
    }

    std::int64_t integer(const std::string &key) {
        return toInteger(key, require(key));
    }

    bool boolean(const std::string &key, bool fallback) {
        if (!has(key)) {
            return fallback;
        }

        const toml::node &node = require(key);
        if (!node.is_boolean()) {
            fail(key, "must be true or false");
        }

        return **node.as_boolean();
    }

    const toml::array &array(const std::string &key) {
        const toml::node &node = require(key);
        if (!node.is_array()) {
            fail(key, "must be a list in square brackets");
        }

        return *node.as_array();
    }

    std::vector<std::int64_t> integers(const std::string &key) {
        std::vector<std::int64_t> values;
        for (const toml::node &node : array(key)) {
            values.push_back(toInteger(key, node));
        }

        return values;
    }

    std::vector<std::string> strings(const std::string &key, std::size_t count) {
        std::vector<std::string> values;
        for (const toml::node &node : array(key)) {
            if (!node.is_string()) {
                fail(key, "must be a list of texts in quotes");
            }
            values.push_back(**node.as_string());
        }

        if (values.size() != count) {
            fail(key, "needs exactly " + std::to_string(count) + " entries");
        }

        return values;
    }

    Point point(const std::string &key) {
        return toPoint(key, require(key));
    }
    Point point(const std::string &key, const Point &fallback) {
        return has(key) ? point(key) : fallback;
    }

    std::vector<Point> points(const std::string &key) {
        std::vector<Point> values;
        for (const toml::node &node : array(key)) {
            values.push_back(toPoint(key, node));
        }

        return values;
    }

    // teeth = [a, b] as a / b
    double teeth(const std::string &key) {
        const std::vector<std::int64_t> values = integers(key);
        if (values.size() != 2 || values[0] <= 0 || values[1] <= 0) {
            fail(key, "must be two tooth counts above zero, such as [36, 48]");
        }

        return double(values[0]) / double(values[1]);
    }

    Table table(const std::string &key) {
        const toml::node &node = require(key);
        if (!node.is_table()) {
            fail(key, "must be a table");
        }

        return {*node.as_table(), path(key), file_};
    }

    // Every [[key]], or none
    std::vector<Table> tables(const std::string &key) {
        std::vector<Table> result;
        if (!has(key)) {
            return result;
        }

        const toml::node &node = require(key);
        if (!node.is_array() || !node.as_array()->is_array_of_tables()) {
            fail(key, "must be written with double brackets: [[" + key + "]]");
        }

        for (const toml::node &entry : *node.as_array()) {
            result.emplace_back(*entry.as_table(), path(key), file_);
        }

        return result;
    }

    std::vector<std::string> keys() const {
        std::vector<std::string> names;
        for (const auto &[key, node] : table_) {
            names.emplace_back(key.str());
        }

        return names;
    }

    // Call once everything was read
    void finish() const {
        for (const std::string &key : keys()) {
            if (!known_.contains(key)) {
                fail(key, "is not a known key. This table takes: " + listed({known_.begin(), known_.end()}));
            }
        }
    }

  private:
    std::string path(const std::string &key) const {
        return name_.empty() ? key : name_ + "." + key;
    }

    double toNumber(const std::string &key, const toml::node &node) const {
        const std::optional<double> value = node.is_number() ? node.value<double>() : std::nullopt;
        if (!value || !std::isfinite(*value)) {
            fail(key, "must be a number");
        }

        return *value;
    }

    std::int64_t toInteger(const std::string &key, const toml::node &node) const {
        if (!node.is_integer()) {
            fail(key, "must be a whole number");
        }

        return **node.as_integer();
    }

    Point toPoint(const std::string &key, const toml::node &node) const {
        const toml::array *values = node.as_array();
        if (!values || values->size() != 2) {
            fail(key, "must be [x, y]");
        }

        return {toNumber(key, (*values)[0]), toNumber(key, (*values)[1])};
    }

    const toml::table &table_;
    std::string name_, file_;
    std::set<std::string> known_;
};

// A motor, before its shaft is known to drive the robot
struct MotorEntry {
    DriveMotor motor;
    std::string shaft;
};

struct WheelEntry {
    DriveWheel wheel;
    std::string shaft;
};

struct EncoderEntry {
    std::size_t device = 0;
    std::string shaft;
    double ratio = 1; // Sensor turns per shaft turn
};

class Loader {
  public:
    Loader(const toml::table &root, std::string_view file) : root_(root, "", std::string(file)), toml_(root) {}

    Robot load() {
        if (root_.integer("schema_version") != 1) {
            root_.fail("schema_version", "must be 1, the only version this fire_sim reads");
        }

        readUnits();
        readShafts();
        readMotors();
        readWheels();
        assignGroups();
        readBody();
        readSensors();
        checkTrackingMotors();

        robot_.config.hash = hash();
        readIdentified();
        root_.finish();

        if (const ConfigError error = validate(robot_.config)) {
            root_.fail(error.field, error.problem);
        }

        return std::move(robot_);
    }

  private:
    void readUnits() {
        if (!root_.has("units")) {
            root_.fail("units", "is missing. Add [units] with length and mass");
        }

        Table units = root_.table("units");
        length_ = units.choice("length", kLengths);
        mass_ = units.choice("mass", kMasses);
        units.finish();
    }

    //=============================== Drivetrain ===============================//

    void readShafts() {
        for (Table &table : root_.tables("shaft")) {
            const std::string name = table.string("name");
            if (!shafts_.emplace(name, shafts_.size()).second) {
                table.fail("name", "\"" + name + "\" is already used by another shaft");
            }
            table.finish();
        }

        component_.resize(shafts_.size());
        speed_.assign(shafts_.size(), 1);
        for (std::size_t i = 0; i < component_.size(); ++i) {
            component_[i] = i;
        }

        for (Table &table : root_.tables("link")) {
            const std::vector<std::string> names = table.strings("shafts", 2);
            const std::size_t a = shaft(table, "shafts", names[0]), b = shaft(table, "shafts", names[1]);
            const double ratio = table.teeth("teeth"); // Speed of b over speed of a
            table.finish();

            if (a == b) {
                table.fail("shafts", "must be two different shafts");
            }

            if (component_[a] == component_[b]) {
                if (std::abs(speed_[b] / (speed_[a] * ratio) - 1) > kRatioTolerance) {
                    table.fail("teeth", "gives \"" + names[1] + "\" a different speed than the other links do");
                }
                continue;
            }

            const std::size_t merged = component_[b];
            const double scale = speed_[a] * ratio / speed_[b];
            for (std::size_t i = 0; i < component_.size(); ++i) {
                if (component_[i] == merged) {
                    component_[i] = component_[a];
                    speed_[i] *= scale;
                }
            }
        }
    }

    std::size_t shaft(const Table &table, const std::string &key, const std::string &name) const {
        const auto it = shafts_.find(name);
        if (it == shafts_.end()) {
            table.fail(key, "there is no [[shaft]] named \"" + name + "\"");
        }

        return it->second;
    }

    void readMotors() {
        for (Table &table : root_.tables("motor")) {
            readMotor(table, {table.integer("port")}, "port");
        }

        for (Table &table : root_.tables("motor_group")) {
            const std::vector<std::int64_t> ports = table.integers("ports");
            if (ports.empty()) {
                table.fail("ports", "needs at least one port");
            }
            readMotor(table, ports, "ports");
        }
    }

    void readMotor(Table &table, const std::vector<std::int64_t> &ports, const std::string &key) {
        table.string("name", "");

        MotorEntry entry;
        entry.motor.type = table.has("type") ? table.choice("type", kMotorTypes) : MotorType::W11;
        if (entry.motor.type == MotorType::W11) {
            entry.motor.cartridge = table.choice("cartridge", kCartridges);
        } else if (table.has("cartridge")) {
            table.fail("cartridge", "must be left out: the 5.5 W motor's gearing can't be changed");
        }

        entry.shaft = table.string("shaft", "");
        if (!entry.shaft.empty()) {
            shaft(table, "shaft", entry.shaft);
        }
        entry.motor.ratio = float(1 / gearing(table, !entry.shaft.empty()));
        table.finish();

        for (const std::int64_t port : ports) {
            claim(table, key, port, true);
            entry.motor.port = std::int8_t(port);
            motors_.push_back(entry);
            motor_ports_.insert(int(std::abs(port)));
        }
    }

    // Shaft speed over motor speed
    double gearing(Table &table, bool on_shaft) {
        const bool teeth = table.has("teeth"), ratio = table.has("ratio");
        if ((teeth || ratio) && !on_shaft) {
            table.fail(teeth ? "teeth" : "ratio", "needs a shaft to turn. Add shaft = \"...\"");
        }

        if (teeth && ratio) {
            table.fail("ratio", "and teeth say the same thing. Keep one of them");
        }

        return teeth ? table.teeth("teeth") : (ratio ? table.positive("ratio") : 1);
    }

    void readWheels() {
        for (Table &table : root_.tables("wheel")) {
            table.string("name", "");

            WheelEntry entry;
            entry.shaft = table.string("shaft");
            shaft(table, "shaft", entry.shaft);
            entry.wheel.type = table.choice("type", kWheelTypes);
            entry.wheel.radius = float(table.positive("diameter") / 2 * length_);

            const bool one = table.has("position"), many = table.has("positions");
            if (one == many) {
                table.fail(one ? "positions" : "position", one ? "and position can't both be given. Keep one of them"
                                                               : "is missing. Add position or positions");
            }

            const std::vector<Point> points = one ? std::vector{table.point("position")} : table.points("positions");
            if (points.empty()) {
                table.fail("positions", "needs at least one position");
            }
            table.finish();

            for (const Point &point : points) {
                entry.wheel.x = float(point.x * length_);
                entry.wheel.y = float(point.y * length_);
                wheels_.push_back(entry);
            }

            if (wheels_.size() > kMaxDriveWheels) {
                table.fail("", "is wheel number " + std::to_string(wheels_.size()) + ". The most is " +
                                   std::to_string(kMaxDriveWheels));
            }
        }

        if (wheels_.empty()) {
            root_.fail("wheel", "is missing. Add a [[wheel]] for each side");
        }
    }

    // Finds which connected shafts drive each side, and every ratio to that side's first wheel shaft
    void assignGroups() {
        const auto [low, high] = std::minmax_element(wheels_.begin(), wheels_.end(), [](const auto &a, const auto &b) {
            return a.wheel.y < b.wheel.y;
        });
        const float middle = (low->wheel.y + high->wheel.y) / 2;
        if (high->wheel.y - low->wheel.y < 1e-6f) {
            root_.fail("wheel", "has every wheel on one side. Left wheels need a larger y than right wheels");
        }

        // Before anything else, since it would also look like two unconnected shafts
        std::map<std::size_t, std::uint8_t> sides;
        for (const WheelEntry &entry : wheels_) {
            const std::uint8_t side = entry.wheel.y > middle ? kLeftGroup : kRightGroup;
            if (sides.emplace(component_[shafts_.at(entry.shaft)], side).first->second != side) {
                root_.fail("wheel", "shaft \"" + entry.shaft + "\" drives wheels on both sides of the robot. Each side "
                                                                "needs its own shafts");
            }
        }

        std::array<std::optional<std::size_t>, kGroups> first;
        for (WheelEntry &entry : wheels_) {
            const std::size_t index = shafts_.at(entry.shaft);
            const std::uint8_t side = entry.wheel.y > middle ? kLeftGroup : kRightGroup;
            const char *name = side == kLeftGroup ? "left" : "right";

            if (!first[side]) {
                first[side] = index;
            } else if (component_[*first[side]] != component_[index]) {
                root_.fail("wheel", std::string("the ") + name + " wheels are on shafts that aren't connected. Join \"" +
                                        entry.shaft + "\" to the others with a [[link]]");
            }

            entry.wheel.group = side;
            entry.wheel.ratio = float(speed_[index] / speed_[*first[side]]);
            robot_.config.wheels[robot_.config.wheel_count++] = entry.wheel;
        }
        first_ = first;

        std::array<int, kGroups> powered{};
        for (MotorEntry &entry : motors_) {
            const auto group = entry.shaft.empty() ? std::nullopt : groupOf(shafts_.at(entry.shaft));
            if (!group) {
                robot_.free_motors.push_back({entry.motor.port, entry.motor.type, entry.motor.cartridge});
                continue;
            }

            if (robot_.config.motor_count == kMaxDriveMotors) {
                root_.fail("motor", "more than " + std::to_string(kMaxDriveMotors) + " motors drive the robot");
            }

            entry.motor.group = *group;
            entry.motor.ratio *= float(shaftRatio(entry.shaft, *group));
            robot_.config.motors[robot_.config.motor_count++] = entry.motor;
            ++powered[*group];
        }

        for (std::size_t g = 0; g < kGroups; ++g) {
            if (powered[g] == 0) {
                robot_.warnings.push_back(std::string("no motor drives the ") + (g == kLeftGroup ? "left" : "right") +
                                          " wheels");
            }
        }
    }

    std::optional<std::uint8_t> groupOf(std::size_t shaft) const {
        for (const std::uint8_t g : {kLeftGroup, kRightGroup}) {
            if (component_[*first_[g]] == component_[shaft]) {
                return g;
            }
        }

        return std::nullopt;
    }

    // Shaft speed over group speed
    double shaftRatio(const std::string &name, std::uint8_t group) const {
        return speed_[shafts_.at(name)] / speed_[*first_[group]];
    }

    //================================== Body ==================================//

    void readBody() {
        if (!root_.has("robot")) {
            root_.fail("robot", "is missing. Add [robot] with name, weight, length and width");
        }

        Table table = root_.table("robot");
        RobotConfig &c = robot_.config;
        robot_.name = table.string("name");
        c.length = float(table.positive("length") * length_);
        c.width = float(table.positive("width") * length_);

        const Point center = table.point("center", {});
        c.center_x = float(center.x * length_);
        c.center_y = float(center.y * length_);

        const double weight = table.positive("weight");
        const double mass = weight * mass_;

        // Without a measurement, the weight sits at the middle of the wheels
        double x = 0, y = 0;
        float front = wheels_.front().wheel.x, rear = front;
        for (const WheelEntry &entry : wheels_) {
            x += entry.wheel.x / double(wheels_.size());
            y += entry.wheel.y / double(wheels_.size());
            front = std::max(front, entry.wheel.x);
            rear = std::min(rear, entry.wheel.x);
        }

        if (table.has("com") && table.has("front_weight")) {
            table.fail("front_weight", "and com both place the center of mass. Keep one of them");
        }

        if (table.has("com")) {
            const Point com = table.point("com");
            x = com.x * length_;
            y = com.y * length_;
        } else if (table.has("front_weight")) {
            const double share = table.number("front_weight") / weight;
            if (share < 0 || share > 1) {
                table.fail("front_weight", "must be between zero and weight");
            }
            x = rear + share * (front - rear);
        }

        Parameters &p = c.parameters;
        p.mass.value = float(mass);
        p.com_x.value = float(x);
        p.com_y.value = float(y);
        p.yaw_inertia.value = float(mass * (double(c.length) * c.length + double(c.width) * c.width) / 12);

        if (table.has("com_height")) {
            p.com_height.value = float(table.positive("com_height") * length_);
        }

        if (table.has("yaw_inertia")) {
            p.yaw_inertia.value = float(table.positive("yaw_inertia") * mass_ * length_ * length_);
        }

        table.finish();
    }

    //================================= Sensors ================================//

    void readSensors() {
        RobotConfig &c = robot_.config;

        for (Table &table : root_.tables("tracking_wheel")) {
            limit(table, c.tracking_count, kMaxTrackingWheels);
            readTrackingWheel(table, c.tracking[c.tracking_count]);
            ++c.tracking_count;
        }

        for (Table &table : root_.tables("imu")) {
            limit(table, c.imu_count, kMaxImus);
            Imu &imu = c.imus[c.imu_count++];
            imu.port = claim(table, "port", table.integer("port"));
            place(table, imu, table.point("position", {}), table.number("heading", 0));
            table.finish();
        }

        for (Table &table : root_.tables("distance")) {
            limit(table, c.distance_count, kMaxDistanceSensors);
            DistanceSensor &sensor = c.distances[c.distance_count++];
            sensor.port = claim(table, "port", table.integer("port"));
            place(table, sensor, table.point("position"), table.number("heading"));
            sensor.height = float(table.number("height", 0) * length_);
            table.finish();
        }

        for (Table &table : root_.tables("device")) {
            readDevice(table);
        }

        for (Table &table : root_.tables("adi")) {
            const std::uint8_t expander = table.has("expander") ? claimExpander(table) : 0;
            const std::string port = table.string("port");
            std::string type = table.string("type");
            table.choice("type", kAdiTypes);
            table.finish();
            robot_.adi.push_back({expander, claimAdi(table, "port", expander, port), std::move(type)});
        }
    }

    void limit(const Table &table, std::size_t count, std::size_t most) const {
        if (count == most) {
            table.fail("", "there can be at most " + std::to_string(most) + " of these");
        }
    }

    template <class Sensor> void place(const Table &, Sensor &sensor, const Point &at, double heading) const {
        sensor.x = float(at.x * length_);
        sensor.y = float(at.y * length_);
        sensor.heading = float(heading) * kRadians;
    }

    void readTrackingWheel(Table &table, TrackingWheel &wheel) {
        const std::string name =
            table.string("name", "wheel" + std::to_string(int(robot_.config.tracking_count) + 1));
        const bool plain = !name.empty() && std::all_of(name.begin(), name.end(), [](char c) {
            return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '_';
        });
        if (!plain || name.size() >= wheel.name.size()) {
            table.fail("name", "must be 1 to " + std::to_string(wheel.name.size() - 1) +
                                   " letters, digits and underscores, because it becomes part of parameter names");
        }

        if (!tracking_names_.insert(name).second) {
            table.fail("name", "\"" + name + "\" is already used by another tracking wheel");
        }
        std::copy(name.begin(), name.end(), wheel.name.begin());

        Table sensor = table.table("sensor");
        const int kinds = sensor.has("rotation") + sensor.has("motor") + sensor.has("adi");
        if (kinds != 1) {
            table.fail("sensor", "needs exactly one of rotation, adi or motor");
        }

        if (sensor.has("rotation")) {
            const std::int64_t port = sensor.integer("rotation");
            claim(sensor, "rotation", port, true);
            wheel.sensor = TrackingSensor::Rotation;
            wheel.port = std::int8_t(port);
        } else if (sensor.has("motor")) {
            const std::int64_t port = sensor.integer("motor");
            checkPort(sensor, "motor", port, true);
            wheel.sensor = TrackingSensor::Motor;
            wheel.port = std::int8_t(port);
            tracking_motors_.push_back(int(std::abs(port)));
        } else {
            const std::uint8_t expander = sensor.has("expander") ? claimExpander(sensor) : 0;
            const std::vector<std::string> ports = sensor.strings("adi", 2);
            wheel.sensor = TrackingSensor::AdiEncoder;
            wheel.port = std::int8_t(expander);
            wheel.adi_top = claimAdi(sensor, "adi", expander, ports[0]);
            wheel.adi_bottom = claimAdi(sensor, "adi", expander, ports[1]);
            wheel.reversed = sensor.boolean("reversed", false);

            if ((wheel.adi_top - 'A') % 2 != 0 || wheel.adi_bottom != wheel.adi_top + 1) {
                sensor.fail("adi", "must be a neighboring pair: A and B, C and D, E and F, or G and H");
            }
        }
        sensor.finish();

        const Point at = table.point("position");
        wheel.x = float(at.x * length_);
        wheel.y = float(at.y * length_);
        wheel.direction = float(table.number("direction")) * kRadians;
        wheel.ratio = table.has("teeth") ? float(table.teeth("teeth")) : 1;
        wheel.diameter.value = float(table.positive("diameter") * length_);
        wheel.offset.value = wheel.x * std::sin(wheel.direction) - wheel.y * std::cos(wheel.direction);
        table.finish();
    }

    void readDevice(Table &table) {
        Device device;
        device.type = table.choice("type", kDevices);
        const std::int64_t port = table.integer("port");
        const bool rotation = device.type == DeviceType::Rotation;

        if (device.type == DeviceType::Expander) {
            device.port = claimExpander(table, "port");
            table.finish();
            return;
        }
        device.port = claim(table, "port", port, rotation);

        if (device.type == DeviceType::Gps) {
            place(table, device, table.point("position", {}), table.number("heading", 0));
        }

        if (rotation && table.has("shaft")) {
            const std::string name = table.string("shaft");
            const auto group = groupOf(shaft(table, "shaft", name));
            const double teeth = table.has("teeth") ? table.teeth("teeth") : 1; // [shaft, sensor]
            if (group) {
                device.group = *group;
                device.ratio = float(shaftRatio(name, *group) * teeth * (port < 0 ? -1 : 1));
            }
        }

        table.finish();
        robot_.devices.push_back(device);
    }

    void checkTrackingMotors() {
        for (const int port : tracking_motors_) {
            if (!motor_ports_.contains(port)) {
                root_.fail("tracking_wheel", "reads the motor on port " + std::to_string(port) +
                                                 ", but there is no motor on that port");
            }
        }
    }

    //================================== Ports =================================//

    void checkPort(const Table &table, const std::string &key, std::int64_t port, bool may_reverse) const {
        if (port < 0 && !may_reverse) {
            table.fail(key, "can't be negative: only motors and rotation sensors can be reversed");
        }

        if (std::abs(port) < 1 || std::abs(port) > kPorts) {
            table.fail(key, std::to_string(port) + " is not a port. Ports go from 1 to 21");
        }
    }

    std::uint8_t claim(const Table &table, const std::string &key, std::int64_t port, bool may_reverse = false) {
        checkPort(table, key, port, may_reverse);

        const int number = int(std::abs(port));
        if (!ports_.insert(number).second) {
            table.fail(key, "port " + std::to_string(number) + " is already used by another device");
        }

        return std::uint8_t(number);
    }

    // Several three-wire devices can share one expander
    std::uint8_t claimExpander(Table &table, const std::string &key = "expander") {
        const std::int64_t port = table.integer(key);
        if (expanders_.contains(int(port))) {
            return std::uint8_t(port);
        }

        const std::uint8_t claimed = claim(table, key, port);
        expanders_.insert(claimed);
        Device device;
        device.port = claimed;
        device.type = DeviceType::Expander;
        robot_.devices.push_back(device);

        return claimed;
    }

    char claimAdi(const Table &table, const std::string &key, std::uint8_t expander, const std::string &port) {
        if (port.size() != 1 || port[0] < 'A' || port[0] > 'H') {
            table.fail(key, "three-wire ports are \"A\" to \"H\"");
        }

        if (!adi_ports_.insert({expander, port[0]}).second) {
            table.fail(key, "three-wire port " + port + " is already used by another device");
        }

        return port[0];
    }

    //================================ Identified ==============================//

    // Over the parsed hand-written values, so comments and formatting don't matter. Six hex digits
    std::uint32_t hash() const {
        toml::table written = toml_;
        written.erase("identified");
        std::ostringstream text;
        text << toml::json_formatter(written);

        std::uint32_t value = 2166136261u; // FNV-1a
        for (const char c : text.str()) {
            value = (value ^ std::uint8_t(c)) * 16777619u;
        }

        return value & 0xffffff;
    }

    void readIdentified() {
        if (!root_.has("identified")) {
            return;
        }

        Table table = root_.table("identified");
        if (table.integer("schema_version") != 1) {
            table.fail("schema_version", "must be 1, the only version this fire_sim reads");
        }
        table.choice("status", kStatuses);

        const std::string fitted = table.string("robot_hash", "");
        char now[8];
        std::snprintf(now, sizeof now, "%06x", unsigned(robot_.config.hash));
        if (!fitted.empty() && fitted != now) {
            robot_.warnings.push_back("the robot description changed since [identified] was measured (" + fitted +
                                      ", now " + now + "). Run fire_sysid again");
        }

        // Written for people. Only the temperature matters here
        if (table.has("provenance")) {
            Table provenance = table.table("provenance");
            robot_.config.motor_settings.reference_temperature = float(
                provenance.number("motor_temperature", robot_.config.motor_settings.reference_temperature));
        }
        table.has("derived");

        if (table.has("parameters")) {
            Table parameters = table.table("parameters");
            for (const std::string &name : parameters.keys()) {
                readParameter(parameters, name);
            }
        }
        table.finish();
    }

    void readParameter(Table &parameters, const std::string &name) {
        Parameter *target = parameter(name);
        if (!target) {
            parameters.fail(name, "is not a parameter of this robot's model");
        }

        Table entry = parameters.table(name);
        Parameter value;
        value.value = float(entry.number("value"));
        value.se = float(entry.number("se", 0));
        value.status = entry.choice("status", kStatuses);
        entry.string("reason", "");
        entry.finish();

        if (value.se < 0) {
            entry.fail("se", "must not be negative");
        }
        *target = value;
    }

    Parameter *parameter(const std::string &name) {
        for (const ParameterInfo &info : kParameterInfo) {
            if (name == info.name) {
                return &(robot_.config.parameters.*info.member);
            }
        }

        for (std::size_t i = 0; i < robot_.config.tracking_count; ++i) {
            TrackingWheel &wheel = robot_.config.tracking[i];
            if (name == std::string("tracking_diameter_") + wheel.name.data()) {
                return &wheel.diameter;
            }

            if (name == std::string("tracking_offset_") + wheel.name.data()) {
                return &wheel.offset;
            }
        }

        return nullptr;
    }

    Table root_;
    const toml::table &toml_;
    Robot robot_;
    double length_ = 1, mass_ = 1;

    std::map<std::string, std::size_t> shafts_;
    std::vector<std::size_t> component_; // Connected shafts share a number
    std::vector<double> speed_;          // Relative to the others in the component
    std::array<std::optional<std::size_t>, kGroups> first_;

    std::vector<MotorEntry> motors_;
    std::vector<WheelEntry> wheels_;

    std::set<int> ports_, expanders_, motor_ports_;
    std::set<std::pair<int, char>> adi_ports_;
    std::set<std::string> tracking_names_;
    std::vector<int> tracking_motors_;
};

// Line of the second [identified] header, or 0
std::size_t secondIdentified(std::string_view text) {
    std::istringstream lines{std::string(text)};
    std::size_t number = 0;
    int seen = 0;

    for (std::string line; std::getline(lines, line);) {
        ++number;
        const std::size_t start = line.find_first_not_of(" \t");
        if (start != std::string::npos && line.compare(start, 12, "[identified]") == 0 && ++seen == 2) {
            return number;
        }
    }

    return 0;
}
} // namespace

Robot parseRobot(std::string_view text, std::string_view file) {
    if (const std::size_t line = secondIdentified(text)) {
        throw Error(std::string(file) + ":" + std::to_string(line) +
                    ": identified: there are two of these blocks. Delete the old block, including its marker lines");
    }

    const toml::parse_result result = toml::parse(text, file);
    if (!result) {
        const toml::parse_error &error = result.error();
        throw Error(std::string(file) + ":" + std::to_string(error.source().begin.line) + ": " +
                    std::string(error.description()));
    }

    return Loader(result.table(), file).load();
}

} // namespace fire::config
