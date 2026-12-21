#pragma once
// Reading TOML tables with errors that name the file, line and key. Shared by the robot and sim loaders.
#include <fire/config.hpp>

#define TOML_EXCEPTIONS 0
#include <toml++/toml.hpp>

#include <algorithm>
#include <cmath>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace fire::config {

template <class Value> struct Choice {
    const char *name;
    Value value;
};

inline constexpr Choice<double> kLengths[] = {{"cm", 0.01}, {"in", 0.0254}, {"m", 1}, {"mm", 0.001}};

inline std::string listed(const std::vector<std::string> &names) {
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

    std::vector<double> numbers(const std::string &key, std::size_t count) {
        std::vector<double> values;
        for (const toml::node &node : array(key)) {
            values.push_back(toNumber(key, node));
        }

        if (values.size() != count) {
            fail(key, "needs exactly " + std::to_string(count) + " numbers");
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

inline toml::table parseToml(std::string_view text, std::string_view file) {
    toml::parse_result result = toml::parse(text, file);
    if (!result) {
        const toml::parse_error &error = result.error();
        throw Error(std::string(file) + ":" + std::to_string(error.source().begin.line) + ": " +
                    std::string(error.description()));
    }

    return std::move(result).table();
}

} // namespace fire::config
