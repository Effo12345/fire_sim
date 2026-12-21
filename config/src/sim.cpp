#include "table.hpp"

#include <numbers>

namespace fire::config {
namespace {
constexpr double kRadians = std::numbers::pi / 180;
constexpr Choice<bool> kFields[] = {{"field", true}, {"plane", false}};
constexpr Choice<bool> kRealism[] = {{"ideal", true}, {"realistic", false}};
constexpr Choice<bool> kUnlisted[] = {{"free", true}, {"missing", false}};

// Keeps `value` unless the table has the key
void positive(Table &table, const std::string &key, double &value, double scale = 1) {
    if (table.has(key)) {
        value = table.positive(key) * scale;
    }
}

void share(Table &table, const std::string &key, double &value, double most) {
    value = table.number(key, value);
    if (value < 0 || value > most) {
        table.fail(key, "must be between 0 and " + std::to_string(int(most)));
    }
}

void notNegative(Table &table, const std::string &key, double &value, double scale = 1) {
    if (table.has(key)) {
        value = table.number(key) * scale;
        if (value < 0) {
            table.fail(key, "must not be negative");
        }
    }
}

bool isKey(const std::string &name) {
    if (name.size() == 1) {
        return (name[0] >= 'A' && name[0] <= 'Z') || (name[0] >= '0' && name[0] <= '9');
    }

    return name == "Up" || name == "Down" || name == "Left" || name == "Right";
}
} // namespace

Sim parseSim(std::string_view text, std::string_view file) {
    const toml::table parsed = parseToml(text, file);
    Table root(parsed, "", std::string(file));
    Sim sim;

    if (root.integer("schema_version") != 1) {
        root.fail("schema_version", "must be 1, the only version this fire_sim reads");
    }

    double length = 0.0254;
    if (root.has("units")) {
        Table units = root.table("units");
        length = units.has("length") ? units.choice("length", kLengths) : length;
        units.finish();
    }

    if (root.has("field")) {
        Table field = root.table("field");
        sim.walls = field.has("type") ? field.choice("type", kFields) : true;
        if (field.has("size")) {
            const Point size = field.point("size");
            if (size.x <= 0 || size.y <= 0) {
                field.fail("size", "must be above zero");
            }
            sim.size_x = size.x * length;
            sim.size_y = size.y * length;
        }
        positive(field, "wall_height", sim.wall_height, length);
        field.finish();
    }

    if (root.has("start")) {
        Table start = root.table("start");
        const Point at = start.point("position", {});
        sim.start_x = at.x * length;
        sim.start_y = at.y * length;
        sim.start_heading = start.number("heading", 0) * kRadians;
        start.finish();

        if (sim.walls && (std::abs(sim.start_x) >= sim.size_x / 2 || std::abs(sim.start_y) >= sim.size_y / 2)) {
            start.fail("position", "is outside the field. It is measured from the middle");
        }
    }

    if (root.has("run")) {
        Table run = root.table("run");
        if (run.has("seed")) {
            const std::int64_t seed = run.integer("seed");
            if (seed < 0 || seed > 0xffffffffLL) {
                run.fail("seed", "must be between 0 and 4294967295");
            }
            sim.seed = std::uint32_t(seed);
        }
        sim.ideal = run.has("realism") ? run.choice("realism", kRealism) : false;
        positive(run, "speed", sim.speed);
        sim.sd_card = run.has("sd_card") ? run.string("sd_card") : "";
        run.finish();
    }

    if (root.has("defaults")) {
        Table defaults = root.table("defaults");
        sim.unlisted_motors_spin = defaults.has("unlisted_motors") ? defaults.choice("unlisted_motors", kUnlisted) : true;
        defaults.finish();
    }

    if (root.has("power")) {
        Table power = root.table("power");
        if (power.has("battery_voltage")) {
            sim.battery_voltage = power.positive("battery_voltage");
        }
        sim.motor_temperature = power.number("motor_temperature", sim.motor_temperature);
        power.finish();
    }

    if (root.has("match")) {
        Table match = root.table("match");
        positive(match, "autonomous", sim.autonomous_time);
        positive(match, "driver", sim.driver_time);
        match.finish();
    }

    if (root.has("gamepad")) {
        Table gamepad = root.table("gamepad");
        share(gamepad, "deadband", sim.deadband, 1);
        gamepad.finish();
    }

    if (root.has("keyboard")) {
        Table keyboard = root.table("keyboard");
        for (std::size_t i = 0; i < kControls.size(); ++i) {
            const std::string control = kControls[i];
            if (keyboard.has(control)) {
                sim.keys[i] = keyboard.string(control);
            }

            if (!isKey(sim.keys[i])) {
                keyboard.fail(control, "must be A to Z, 0 to 9, Up, Down, Left or Right");
            }
        }

        for (std::size_t i = 0; i < kControls.size(); ++i) {
            const auto same = std::find(sim.keys.begin(), sim.keys.begin() + std::ptrdiff_t(i), sim.keys[i]);
            if (same != sim.keys.begin() + std::ptrdiff_t(i)) {
                keyboard.fail(keyboard.has(kControls[i]) ? kControls[i] : kControls[std::size_t(same - sim.keys.begin())],
                              "\"" + sim.keys[i] + "\" already presses another control");
            }
        }
        keyboard.finish();
    }

    if (root.has("distance")) {
        Table distance = root.table("distance");
        DistanceModel &d = sim.distance;
        notNegative(distance, "near_error", d.near_error, length);
        share(distance, "relative_error", d.relative_error, 1);
        share(distance, "fixed_share", d.fixed_share, 1);
        positive(distance, "period", d.period);
        share(distance, "startup", d.startup, 60);
        notNegative(distance, "cone", d.cone, kRadians);
        distance.finish();
    }

    if (root.has("inertial")) {
        Table inertial = root.table("inertial");
        notNegative(inertial, "drift", sim.inertial.drift, kRadians);
        notNegative(inertial, "rate_noise", sim.inertial.rate_noise, kRadians);
        notNegative(inertial, "accel_noise", sim.inertial.accel_noise);
        inertial.finish();
    }

    if (root.has("gps")) {
        Table gps = root.table("gps");
        notNegative(gps, "position_noise", sim.gps.position_noise, length);
        notNegative(gps, "heading_noise", sim.gps.heading_noise, kRadians);
        positive(gps, "period", sim.gps.period);
        gps.finish();
    }

    root.finish();

    return sim;
}

} // namespace fire::config
