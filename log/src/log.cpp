// .firelog records: type u8, size u16, payload, CRC-16 over all three. Little-endian, like both the brain and a PC.
#include "fire/log.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstring>
#include <limits>

namespace fire::log {
namespace {
static_assert(std::endian::native == std::endian::little);

constexpr std::string_view kMagic = "FIRELOG1";
constexpr std::size_t kOverhead = 5; // Type, size and CRC
constexpr std::array<std::string_view, 5> kTypeNames{"f32", "i32", "i16", "u16", "u8"};
constexpr std::array<std::size_t, 5> kTypeSizes{4, 4, 2, 2, 1};

enum RecordType : std::uint8_t { kSample = 1, kEvent = 2, kTruth = 3 };

// CRC-16/CCITT-FALSE
std::uint16_t crc(std::span<const std::uint8_t> bytes) {
    std::uint16_t value = 0xffff;
    for (const auto byte : bytes) {
        value = static_cast<std::uint16_t>(value ^ (byte << 8));
        for (int i = 0; i < 8; ++i) {
            value = static_cast<std::uint16_t>((value & 0x8000) != 0 ? (value << 1) ^ 0x1021 : value << 1);
        }
    }

    return value;
}

std::size_t sizeOf(ChannelType type) {
    return kTypeSizes[static_cast<std::size_t>(type)];
}

std::size_t truthSize(std::size_t wheels) {
    return 4 + 8 * 4 + 1 + 2 * 4 * wheels;
}

// A TOML multi-line string that gives back exactly `text`
std::string quoted(std::string_view text) {
    std::string out = "\"\"\"\n";
    for (const char c : text) {
        if (c == '\\' || c == '"') {
            out += '\\';
        }

        if (c == '\r') {
            out += "\\r";
            continue;
        }
        out += c;
    }

    return out + "\"\"\"";
}

std::string unquoted(std::string_view text) {
    std::string out;
    for (std::size_t i = 0; i < text.size() && text[i] != '"'; ++i) {
        if (text[i] == '\\' && i + 1 < text.size()) {
            ++i;
            out += text[i] == 'r' ? '\r' : text[i];
            continue;
        }
        out += text[i];
    }

    return out;
}

// The value of `key = "..."` in one line of the channel table that Writer wrote
std::string_view field(std::string_view line, std::string_view key) {
    const std::string start = std::string(key) + " = \"";
    const auto at = line.find(start);
    if (at == std::string_view::npos) {
        return {};
    }

    const auto rest = line.substr(at + start.size());
    return rest.substr(0, rest.find('"'));
}

struct Cursor {
    std::span<const std::uint8_t> bytes;

    template <class T> T take() {
        T value;
        std::memcpy(&value, bytes.data(), sizeof(T));
        bytes = bytes.subspan(sizeof(T));

        return value;
    }
};

double takeValue(Cursor &cursor, ChannelType type) {
    switch (type) {
    case ChannelType::F32:
        return cursor.take<float>();
    case ChannelType::I32:
        return cursor.take<std::int32_t>();
    case ChannelType::I16:
        return cursor.take<std::int16_t>();
    case ChannelType::U16:
        return cursor.take<std::uint16_t>();
    case ChannelType::U8:
        return cursor.take<std::uint8_t>();
    }

    return 0;
}

bool parseChannels(Recording &out) {
    const auto table = out.header.find("\nchannels = [\n");
    if (table == std::string::npos) {
        return false;
    }

    std::string_view rest = std::string_view(out.header).substr(table + 14);
    while (!rest.empty() && rest.front() != ']') {
        const auto line = rest.substr(0, rest.find('\n'));
        rest.remove_prefix(std::min(rest.size(), line.size() + 1));

        const auto type = std::find(kTypeNames.begin(), kTypeNames.end(), field(line, "type"));
        if (field(line, "name").empty() || type == kTypeNames.end()) {
            return false;
        }

        out.channels.push_back({std::string(field(line, "name")), static_cast<ChannelType>(type - kTypeNames.begin()),
                                std::string(field(line, "unit"))});
    }

    return !out.channels.empty();
}

// False when the payload doesn't fit its type
bool parseRecord(std::uint8_t type, Cursor payload, TruthAccess access, Recording &out) {
    const std::size_t size = payload.bytes.size();

    if (type == kSample) {
        std::size_t expected = 4;
        for (const auto &c : out.channels) {
            expected += sizeOf(c.type);
        }
        if (size != expected) {
            return false;
        }

        out.t_us.push_back(payload.take<std::uint32_t>());
        for (const auto &c : out.channels) {
            out.values.push_back(takeValue(payload, c.type));
        }
        return true;
    }

    if (type == kEvent) {
        if (size < 10) {
            return false;
        }

        Event e;
        e.t_us = payload.take<std::uint32_t>();
        e.kind = payload.take<std::uint16_t>();
        e.value = payload.take<float>();
        e.text.assign(payload.bytes.begin(), payload.bytes.end());
        out.events.push_back(std::move(e));
        return true;
    }

    if (type == kTruth) {
        out.has_truth = true;
        if (access == TruthAccess::Refuse) {
            return true;
        }

        if (size < truthSize(0)) {
            return false;
        }

        Truth t;
        t.t_us = payload.take<std::uint32_t>();
        for (float *value : {&t.x, &t.y, &t.yaw, &t.vx, &t.vy, &t.w, &t.shaft_left, &t.shaft_right}) {
            *value = payload.take<float>();
        }

        t.wheels = payload.take<std::uint8_t>();
        if (t.wheels > 16 || size != truthSize(t.wheels)) {
            return false;
        }

        for (int i = 0; i < t.wheels; ++i) {
            t.slip[i] = payload.take<float>();
        }
        for (int i = 0; i < t.wheels; ++i) {
            t.load[i] = payload.take<float>();
        }
        out.truth.push_back(t);
        return true;
    }

    return true; // A later version's record: skip it
}
} // namespace

//================================= Writer =================================//

template <class T> void Writer::put(T value) {
    std::memcpy(buffer_.data() + used_, &value, sizeof(T));
    used_ += sizeof(T);
}

void Writer::putText(std::string_view text) {
    std::copy(text.begin(), text.end(), buffer_.begin() + static_cast<std::ptrdiff_t>(used_));
    used_ += text.size();
}

bool Writer::open(std::uint8_t type, std::size_t size) {
    if (used_ == 0 || size > std::numeric_limits<std::uint16_t>::max() || used_ + size + kOverhead > buffer_.size()) {
        return false;
    }

    record_ = used_;
    put(type);
    put(static_cast<std::uint16_t>(size));

    return true;
}

void Writer::close() {
    put(crc(buffer_.subspan(record_, used_ - record_)));
}

std::size_t Writer::sampleSize() const {
    std::size_t size = 4 + kOverhead;
    for (const auto &c : channels_) {
        size += sizeOf(c.type);
    }

    return size;
}

bool Writer::begin(const Header &header, std::span<const Channel> channels) {
    std::string text = "format = 1\n";
    text += "writer = \"" + std::string(header.writer) + "\"\n";
    text += "source = \"" + std::string(header.source) + "\"\n";
    text += "robot_toml = " + quoted(header.robot_toml) + "\n";
    text += "channels = [\n";
    for (const auto &c : channels) {
        text += "  { name = \"" + std::string(c.name) + "\", type = \"" +
                std::string(kTypeNames[static_cast<std::size_t>(c.type)]) + "\", unit = \"" + std::string(c.unit) +
                "\" },\n";
    }
    text += "]\n";
    text += header.extra;

    if (used_ != 0 || kMagic.size() + 4 + text.size() > buffer_.size()) {
        return false;
    }

    putText(kMagic);
    put(static_cast<std::uint32_t>(text.size()));
    putText(text);
    channels_ = channels;

    return true;
}

bool Writer::sample(std::uint32_t t_us, std::span<const double> values) {
    if (values.size() != channels_.size() || !open(kSample, sampleSize() - kOverhead)) {
        return false;
    }

    // Integers saturate: a wrapped reading would look plausible. PROS_ERR is INT32_MAX and survives in an i32
    const auto integer = [](double value, double low, double high) {
        return std::isnan(value) ? high : std::clamp(std::round(value), low, high);
    };

    put(t_us);
    for (std::size_t i = 0; i < values.size(); ++i) {
        switch (channels_[i].type) {
        case ChannelType::F32:
            put(static_cast<float>(values[i]));
            break;
        case ChannelType::I32:
            put(static_cast<std::int32_t>(integer(values[i], -2147483648.0, 2147483647.0)));
            break;
        case ChannelType::I16:
            put(static_cast<std::int16_t>(integer(values[i], -32768, 32767)));
            break;
        case ChannelType::U16:
            put(static_cast<std::uint16_t>(integer(values[i], 0, 65535)));
            break;
        case ChannelType::U8:
            put(static_cast<std::uint8_t>(integer(values[i], 0, 255)));
            break;
        }
    }
    close();

    return true;
}

bool Writer::event(std::uint32_t t_us, std::uint16_t kind, float value, std::string_view text) {
    if (!open(kEvent, 10 + text.size())) {
        return false;
    }

    put(t_us);
    put(kind);
    put(value);
    putText(text);
    close();

    return true;
}

bool Writer::truth(const Truth &t) {
    if (t.wheels > 16 || !open(kTruth, truthSize(t.wheels))) {
        return false;
    }

    put(t.t_us);
    for (const float value : {t.x, t.y, t.yaw, t.vx, t.vy, t.w, t.shaft_left, t.shaft_right}) {
        put(value);
    }

    put(t.wheels);
    for (int i = 0; i < t.wheels; ++i) {
        put(t.slip[i]);
    }
    for (int i = 0; i < t.wheels; ++i) {
        put(t.load[i]);
    }
    close();

    return true;
}

//================================= Reader =================================//

int Recording::find(std::string_view name) const {
    for (std::size_t i = 0; i < channels.size(); ++i) {
        if (channels[i].name == name) {
            return static_cast<int>(i);
        }
    }

    return -1;
}

Recording read(std::span<const std::uint8_t> bytes, TruthAccess access) {
    Recording out;
    if (bytes.size() < kMagic.size() + 4 || std::memcmp(bytes.data(), kMagic.data(), kMagic.size()) != 0) {
        out.error = "not a .firelog file, or one from another version";
        return out;
    }

    Cursor cursor{bytes.subspan(kMagic.size())};
    const auto header_size = cursor.take<std::uint32_t>();
    if (header_size > cursor.bytes.size()) {
        out.error = "the header is cut off";
        return out;
    }

    out.header.assign(cursor.bytes.begin(), cursor.bytes.begin() + header_size);
    cursor.bytes = cursor.bytes.subspan(header_size);
    if (!parseChannels(out)) {
        out.error = "the header has no readable channel table";
        return out;
    }

    constexpr std::string_view robot = "\nrobot_toml = \"\"\"\n";
    if (const auto at = out.header.find(robot); at != std::string::npos) {
        out.robot_toml = unquoted(std::string_view(out.header).substr(at + robot.size()));
    }

    while (cursor.bytes.size() >= kOverhead) {
        const auto record = cursor.bytes;
        const std::uint8_t type = cursor.take<std::uint8_t>();
        const std::size_t size = cursor.take<std::uint16_t>();
        if (size + 2 > cursor.bytes.size()) {
            cursor.bytes = record;
            break;
        }

        Cursor check{record.subspan(3 + size)};
        if (check.take<std::uint16_t>() != crc(record.first(3 + size)) ||
            !parseRecord(type, {record.subspan(3, size)}, access, out)) {
            cursor.bytes = record;
            break;
        }
        cursor.bytes = record.subspan(size + kOverhead);
    }
    out.ignored_bytes = cursor.bytes.size();

    return out;
}

} // namespace fire::log
