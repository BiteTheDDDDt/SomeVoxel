#include "trace.hpp"
#include "core/detail/voxel_water_spans.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <memory>
#include <numeric>

namespace {
using namespace contact_schedule;
using Clock = std::chrono::steady_clock;
constexpr uint32_t external = UINT32_MAX;
// Each predecessor is twice the previous event index plus its left/right selector.
struct Node {
    uint32_t ref[2];
    float anchor[2];
    int direction;
};
struct Case {
    Header h;
    std::vector<Event> events;
};
Case load(const std::string &name) {
    Case c;
    const auto sep = name.find(':');
    const auto shape = name.substr(0, sep);
    if (shape == "chain" || shape == "independent") {
        const int n = sep == name.npos ? 100000 : std::stoi(name.substr(sep + 1));
        if (n < 1 || n > 10000000) throw std::runtime_error("synthetic case size out of range");
        c.h.count = n;
        c.h.grains = shape == "chain" ? n + 1 : 2 * n;
        c.h.mass = 0.0016f;
        c.h.compaction = 16.73f;
        float carry = 3.f;
        for (int i = 0; i < n; ++i) {
            const uint32_t a = shape == "chain" ? i : 2 * i, b = a + 1;
            const float right = i % 2 ? 20.f : -20.f;
            const int dir = carry > right ? 1 : -1;
            const Result r = contact(carry, right, dir, c.h);
            c.events.push_back({a, b, b, carry, right, r.left, r.right, 0, int8_t(dir), uint8_t(r.flags), 0});
            carry = shape == "chain" ? r.right : 3.f;
        }
        return c;
    }
    std::ifstream f(name, std::ios::binary);
    if (!f.read(reinterpret_cast<char *>(&c.h), sizeof(c.h)) || std::memcmp(c.h.magic, Header{}.magic, 8) ||
            c.h.count > UINT32_MAX / 2 || c.h.grains > UINT32_MAX / 3 || std::filesystem::file_size(name) !=
            sizeof(Header) + uint64_t(c.h.count) * sizeof(Event)) throw std::runtime_error("invalid or truncated trace");
    c.events.resize(c.h.count);
    if (!f.read(reinterpret_cast<char *>(c.events.data()), std::streamsize(c.events.size() * sizeof(Event))))
        throw std::runtime_error("cannot read events");
    return c;
}

struct OrderedContact {
    uint32_t key[2];
    float anchor[2];
    uint8_t replace = 0;
    int8_t direction = 0;
};
struct Plan {
    std::vector<Node> original, sorted;
    std::vector<OrderedContact> ordered;
    uint32_t strict_depth = 0;
    std::vector<uint32_t> starts, original_to_sorted;
    uint64_t links = 0, first_inputs = 0, changed_inputs = 0;
};

template<bool controls>
Plan build(const Case &c) {
    const uint32_t n = c.h.count;
    Plan p;
    p.original.resize(n);
    if constexpr (controls) p.ordered.resize(n);
    std::vector<uint32_t> last(size_t(c.h.grains) * 3, external), levels(n), strict, widths;
    if constexpr (controls) strict.resize(n);
    for (uint32_t i = 0; i < n; ++i) {
        const Event &e = c.events[i];
        if (e.left >= c.h.grains || e.right >= c.h.grains || e.left == e.right ||
                unsigned(e.axis) >= 3 || std::abs(int(e.direction)) != 1 || e.flags > 3 || e.flags == 2)
            throw std::runtime_error("invalid contact identity, axis, direction or flags");
        Node &node = p.original[i];
        node.direction = e.direction;
        if constexpr (controls) p.ordered[i].direction = e.direction;
        uint32_t level = 0, strict_level = 0;
        for (int side = 0; side < 2; ++side) {
            const uint32_t key = 3 * (side ? e.right : e.left) + unsigned(e.axis);
            auto &prior = last[key];
            const float value = side ? e.before_right : e.before_left;
            node.anchor[side] = value;
            node.ref[side] = external;
            if (prior == external) ++p.first_inputs;
            else {
                if constexpr (controls) strict_level = std::max(strict_level, strict[prior / 2] + 1);
                const auto &prev = c.events[prior / 2];
                if (bits(value) == bits(prior % 2 ? prev.after_right : prev.after_left)) {
                    node.ref[side] = prior;
                    level = std::max(level, levels[prior / 2] + 1);
                    ++p.links;
                } else ++p.changed_inputs;
            }
            if constexpr (controls) {
                auto &ordered = p.ordered[i];
                ordered.key[side] = key;
                ordered.anchor[side] = value;
                if (node.ref[side] == external) ordered.replace |= uint8_t(1u << side);
            }
            prior = i * 2 + side;
        }
        if constexpr (controls) { strict[i] = strict_level; p.strict_depth = std::max(p.strict_depth, strict_level + 1); }
        levels[i] = level;
        if (level == widths.size()) widths.push_back(0);
        ++widths[level];
    }
    p.starts.resize(widths.size() + 1);
    std::partial_sum(widths.begin(), widths.end(), p.starts.begin() + 1);
    p.original_to_sorted.resize(n);
    auto next = p.starts;
    for (uint32_t i = 0; i < n; ++i) p.original_to_sorted[i] = next[levels[i]]++;
    p.sorted.resize(n);
    for (uint32_t i = 0; i < n; ++i) {
        Node node = p.original[i];
        for (auto &r : node.ref) if (r != external) r = 2 * p.original_to_sorted[r / 2] + r % 2;
        p.sorted[p.original_to_sorted[i]] = node;
    }
    return p;
}

void solve_range(const std::vector<Node> &nodes, std::vector<Result> &out, const Header &h, uint32_t first, uint32_t end) {
    for (uint32_t i = first; i < end; ++i) {
        const Node &v = nodes[i];
        const auto input = [&](int side) {
            const uint32_t r = v.ref[side];
            if (r == external) return v.anchor[side];
            return r % 2 ? out[r / 2].right : out[r / 2].left;
        };
        out[i] = contact(input(0), input(1), v.direction, h);
    }
}

void solve_ordered(const std::vector<OrderedContact> &ops, std::vector<float> &velocities,
                   const Header &h, std::vector<Result> &output) {
    for (size_t i = 0; i < ops.size(); ++i) {
        const auto &op = ops[i];
        const float left = (op.replace & 1) ? op.anchor[0] : velocities[op.key[0]];
        const float right = (op.replace & 2) ? op.anchor[1] : velocities[op.key[1]];
        Result r = contact(left, right, op.direction, h);
        velocities[op.key[0]] = r.left;
        velocities[op.key[1]] = r.right;
        output[i] = r;
    }
}

uint64_t solve_levels(const Plan &p, const Header &h, somevoxel::HeadWorkers &pool, std::vector<Result> &out) {
    uint64_t parallel = 0;
    for (size_t level = 0; level + 1 < p.starts.size(); ++level) {
        const uint32_t start = p.starts[level], end = p.starts[level + 1], width = end - start;
        if (pool.count == 1 || width < 512u * pool.count) {
            solve_range(p.sorted, out, h, start, end);
            continue;
        }
        parallel += width;
        pool.run([&](int worker) {
            solve_range(p.sorted, out, h, start + uint64_t(width) * worker / pool.count,
                        start + uint64_t(width) * (worker + 1) / pool.count);
        });
    }
    return parallel;
}

uint64_t verify(const Case &c, const std::vector<Result> &out, const std::vector<uint32_t> *mapping) {
    uint64_t hash = 14695981039346656037ull;
    const auto add = [&](uint32_t value) { hash = (hash ^ value) * 1099511628211ull; };
    for (uint32_t i = 0; i < c.h.count; ++i) {
        const auto &e = c.events[i];
        const Result &r = out[mapping ? (*mapping)[i] : i];
        const float rel = (e.before_left - e.before_right) * e.direction;
        const float work = (e.flags & 2) ? 0.125f * c.h.mass * rel * rel : 0.f;
        if (bits(r.left) != bits(e.after_left) || bits(r.right) != bits(e.after_right) || r.flags != e.flags ||
                bits(r.work) != bits(work)) throw std::runtime_error("first unequal contact: " + std::to_string(i));
        add(bits(r.left)); add(bits(r.right)); add(r.flags);
        if (r.flags & 2) { add(e.target); add(bits(r.work)); }
    }
    return hash;
}

double quantile(std::vector<double> data, int q) {
    std::sort(data.begin(), data.end());
    return data[(data.size() * q + 99) / 100 - 1];
}

int bench(int argc, char **argv) {
    if (argc < 2) throw std::runtime_error("usage: schedule trace.bin|chain:N|independent:N [repeats [threads...]]");
    const int repeats = argc > 2 ? std::stoi(argv[2]) : 7;
    if (repeats < 1 || repeats > 1000) throw std::runtime_error("repeats must be 1..1000");
    const Case c = load(argv[1]);
    const auto started = Clock::now();
    double plan_ms;
    size_t measured_levels;
    {
        const auto lean = build<false>(c);
        plan_ms = std::chrono::duration<double, std::milli>(Clock::now() - started).count();
        measured_levels = lean.starts.size();
    }
    const Plan p = build<true>(c);
    if (p.starts.size() != measured_levels) throw std::runtime_error("inconsistent schedule");
    uint32_t widest = 0, closed = 0, compact = 0;
    for (size_t j = 1; j < p.starts.size(); ++j) widest = std::max(widest, p.starts[j] - p.starts[j - 1]);
    for (const auto &e : c.events) { closed += bool(e.flags & 1); compact += bool(e.flags & 2); }
    std::cout << std::fixed << std::setprecision(3)
        << "case=" << argv[1] << " attempts=" << c.h.count << " accepted=" << closed << " compaction=" << compact
        << " linked_inputs=" << p.links << " first_inputs=" << p.first_inputs << " external_changes=" << p.changed_inputs
        << " grains=" << c.h.grains << " levels=" << p.starts.size()-1 << " ordered_endpoint_depth=" << p.strict_depth
        << " widest=" << widest << " plan_ms=" << plan_ms << " schedule_execution_MiB="
        << (p.sorted.capacity() * sizeof(Node) + p.starts.capacity() * sizeof(uint32_t) +
            uint64_t(c.h.count) * sizeof(Result)) / (1024.0 * 1024.0) << '\n';

    std::vector<int> counts{-1, 0};
    if (argc > 3) {
        for (int i = 3; i < argc; ++i) counts.push_back(std::stoi(argv[i]));
    } else counts.insert(counts.end(), {1, 4, 8, 16});
    std::vector<std::unique_ptr<somevoxel::HeadWorkers>> pools;
    std::vector<std::vector<double>> times(counts.size());
    std::vector<uint64_t> distributed(counts.size());
    std::vector<Result> output(c.h.count);
    std::vector<float> velocities(size_t(c.h.grains) * 3);
    for (size_t i = 0; i < counts.size(); ++i) {
        if (i >= 2 && (counts[i] < 1 || counts[i] > 64)) throw std::runtime_error("threads must be 1..64");
        pools.push_back(counts[i] > 0 ? std::make_unique<somevoxel::HeadWorkers>(counts[i]) : nullptr);
    }
    uint64_t hash = 0;
    // Warm every implementation, then rotate and reverse its turn. Every node
    // writes its own output; construction order prohibits dependencies on stale data.
    for (int r = -1; r < repeats; ++r) {
        for (size_t k = 0; k < counts.size(); ++k) {
            size_t i = (k + size_t(r + 1)) % counts.size();
            if (r >= 0 && r % 2) i = counts.size() - 1 - i;
            const auto t = Clock::now();
            if (pools[i]) distributed[i] = solve_levels(p, c.h, *pools[i], output);
            else if (counts[i] == 0) solve_range(p.original, output, c.h, 0, c.h.count);
            else solve_ordered(p.ordered, velocities, c.h, output);
            const double ms = std::chrono::duration<double, std::milli>(Clock::now() - t).count();
            if (r >= 0) times[i].push_back(ms);
            if (r == -1 || r == repeats - 1) hash = verify(c, output, pools[i] ? &p.original_to_sorted : nullptr);
        }
    }
    for (size_t i = 0; i < counts.size(); ++i)
        std::cout << "workers=" << std::max(counts[i], 1) << " order=" << (counts[i] > 0 ? "levels" : counts[i] == 0 ? "source_dag" : "source_ids") << " samples=" << repeats
            << " parallel_events=" << distributed[i] << " p50_ms=" << quantile(times[i], 50)
            << " p95_ms=" << quantile(times[i], 95) << " hash=" << std::hex << hash << std::dec << '\n';
    return 0;
}
}
int main(int argc, char **argv) {
    try { return bench(argc, argv); }
    catch (const std::exception &e) { std::cerr << e.what() << '\n'; return 1; }
}
