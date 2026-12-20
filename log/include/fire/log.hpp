#pragma once
// The .firelog recording format, version 1 (docs/contract/log_format.md). Written by fire_sysid on the brain and by
// fire_sim, read by the fit, the viewer and the plots.
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace fire::log {

enum class ChannelType : std::uint8_t { F32, I32, I16, U16, U8 };

struct Channel {
    std::string_view name;
    ChannelType type = ChannelType::F32;
    std::string_view unit;
};

// What the header says besides the channels. `robot_toml` is the hand-written file, kept word for word.
struct Header {
    std::string_view writer; // Program and version
    std::string_view source; // "robot" or "sim"
    std::string_view robot_toml;
    std::string_view extra; // More TOML lines, such as the operator's measurements
};

// True state, written by fire_sim only.
struct Truth {
    std::uint32_t t_us = 0;
    float x = 0, y = 0, yaw = 0;
    float vx = 0, vy = 0, w = 0;
    float shaft_left = 0, shaft_right = 0; // rad/s
    std::uint8_t wheels = 0;
    float slip[16] = {};
    float load[16] = {}; // N
};

// Fills a buffer that the caller reserved, so recording never allocates or blocks. Save bytes() once motion stops.
class Writer {
  public:
    explicit Writer(std::span<std::uint8_t> buffer) : buffer_(buffer) {}

    // Each returns false, writing nothing, when the record doesn't fit. Keep `channels` alive while recording.
    bool begin(const Header &header, std::span<const Channel> channels);
    bool sample(std::uint32_t t_us, std::span<const double> values); // One value per channel, in order
    bool event(std::uint32_t t_us, std::uint16_t kind, float value, std::string_view text);
    bool truth(const Truth &truth);

    std::span<const std::uint8_t> bytes() const {
        return buffer_.first(used_);
    }
    std::size_t sampleSize() const; // Bytes per sample, to plan the buffer

  private:
    template <class T> void put(T value);
    void putText(std::string_view text);
    bool open(std::uint8_t type, std::size_t size);
    void close();

    std::span<std::uint8_t> buffer_;
    std::span<const Channel> channels_;
    std::size_t used_ = 0;
    std::size_t record_ = 0;
};

struct Event {
    std::uint32_t t_us = 0;
    std::uint16_t kind = 0;
    float value = 0;
    std::string text;
};

struct Recording {
    struct Column {
        std::string name;
        ChannelType type = ChannelType::F32;
        std::string unit;
    };

    std::string header; // All of it, as TOML
    std::string robot_toml;
    std::vector<Column> channels;

    std::vector<std::uint32_t> t_us;
    std::vector<double> values; // Row by row, one column per channel
    std::vector<Event> events;

    std::vector<Truth> truth; // Empty unless asked for
    bool has_truth = false;

    std::size_t ignored_bytes = 0; // After the first damaged record
    std::string error;             // Why nothing could be read; empty otherwise

    double at(std::size_t row, std::size_t column) const {
        return values[row * channels.size() + column];
    }

    // Column of a channel, or -1
    int find(std::string_view name) const;
};

// Reads up to the first truncated or corrupt record. Truth is for tests: anything that estimates must leave it off.
enum class TruthAccess : std::uint8_t { Refuse, TestsOnly };
Recording read(std::span<const std::uint8_t> bytes, TruthAccess access = TruthAccess::Refuse);

} // namespace fire::log
