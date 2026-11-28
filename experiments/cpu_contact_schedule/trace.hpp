#pragma once

#include <array>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace contact_schedule {
struct Event {
    uint32_t left, right, target;
    float before_left, before_right, after_left, after_right;
    int8_t axis, direction;
    uint8_t flags, reserved;
};
static_assert(sizeof(Event) == 32);

struct Header {
    char magic[8] = {'S', 'V', 'C', 'O', 'N', 'T', '1', 0};
    uint32_t count = 0, grains = 0, map = 0, tick = 0;
    float mass = 0.f, compaction = 0.f;
};
static_assert(sizeof(Header) == 32);

inline uint32_t bits(float value) {
    uint32_t result;
    std::memcpy(&result, &value, sizeof(result));
    return result;
}

struct Result {
    float left, right, work;
    uint32_t flags;
};

inline Result contact(float left, float right, int direction, const Header &h) {
    const float relative = (left - right) * direction;
    if (!(relative > 0.f)) return {left, right, 0.f, 0};
    const float shared = (left * h.mass + right * h.mass) / (h.mass + h.mass);
    const bool compact = relative >= h.compaction;
    const float work = compact ? 0.125f * h.mass * relative * relative : 0.f;
    return {shared, shared, work, compact ? 3u : 1u};
}

// The instrumentation runs on the scalar sand sweep. Flush in blocks so that
// capture can include multi-million-contact ticks without keeping a second world.
inline bool recording = false;
inline Header captured;
inline std::ofstream output;
inline std::vector<Event> pending;

inline void flush() {
    if (!pending.empty()) {
        output.write(reinterpret_cast<const char *>(pending.data()), std::streamsize(pending.size() * sizeof(Event)));
        if (!output) throw std::runtime_error("Could not write contact trace");
        pending.clear();
    }
}

inline void open(const std::string &file, int map, int tick, int grains) {
    captured = {};
    captured.map = uint32_t(map);
    captured.tick = uint32_t(tick);
    captured.grains = uint32_t(grains);
    output.open(file, std::ios::binary | std::ios::trunc);
    if (!output) throw std::runtime_error("Could not create " + file);
    output.write(reinterpret_cast<const char *>(&captured), sizeof(captured));
    pending.reserve(65536);
    recording = true;
}

inline void emit(int left, int right, int target, int axis, int direction, float before_left, float before_right,
                 float after_left, float after_right, float relative, float mass, float threshold) {
    if (captured.count == std::numeric_limits<uint32_t>::max()) throw std::runtime_error("Trace index overflow");
    if (!captured.count) { captured.mass = mass; captured.compaction = threshold; }
    pending.push_back({uint32_t(left), uint32_t(right), uint32_t(target), before_left, before_right, after_left, after_right,
                       int8_t(axis), int8_t(direction), uint8_t(relative >= threshold ? 3 : relative > 0.f), 0});
    ++captured.count;
    if (pending.size() == 65536) flush();
}

inline void close() {
    recording = false;
    flush();
    output.seekp(0);
    output.write(reinterpret_cast<const char *>(&captured), sizeof(captured));
    output.close();
    if (!output) throw std::runtime_error("Could not finish trace");
}
} // namespace contact_schedule
