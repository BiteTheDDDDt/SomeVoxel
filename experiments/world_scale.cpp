#include "core/world.hpp"

#include <algorithm>
#include <charconv>
#include <chrono>
#include <cstring>
#include <iostream>
#include <memory>
#include <string_view>

namespace somevoxel {
// Hash the simulation's actual motion state in stable particle order. Following the
// material inventories avoids walking hundreds of millions of empty cells at 1 cm.
class WorldReplayDigest {
    uint64_t hash = 14695981039346656037ull;
    void add(uint32_t value) { hash = (hash ^ value) * 1099511628211ull; }
    void vector(Vec3 v) {
        for (int axis = 0; axis < 3; ++axis) {
            uint32_t bits;
            static_assert(sizeof(bits) == sizeof(float));
            std::memcpy(&bits, &v[axis], sizeof(bits));
            add(bits);
        }
    }
    void grain(const World::Grain &g) {
        add(g.position);
        add(g.previous);
        add(g.moved);
        add(g.extent);
        add(g.blocked_faces);
        add(g.sand_units);
        vector(g.velocity);
        vector(g.travel);
    }

public:
    uint64_t checkpoint(const World &w) {
        add(w.tick);
        for (const auto *particles : {&w.grains, &w.gravel, &w.rock_fragments}) {
            add(uint32_t(particles->size()));
            for (const auto &g : *particles) {
                grain(g);
                add(w.voxels[g.position].kind);
                add(w.voxels[g.position].occupant);
            }
        }
        add(uint32_t(w.water_positions.size()));
        for (int p : w.water_positions) {
            add(p);
            add(w.voxels[p].kind);
            add(w.voxels[p].occupant);
            add(w.liquid_head.get(p));
            if (w.voxels[p].liquid_moving) grain(w.liquid_particle(p));
        }
        const auto peak = w.sand_impact_peak(World::Stone);
        if (peak) vector({peak->speed, peak->impulse, 0.f});
        return hash;
    }
};
} // namespace somevoxel

namespace {
using namespace somevoxel;
using Clock = std::chrono::steady_clock;
using Boxes = std::vector<int32_t>;
void box(Boxes &layout, Cell lo, Cell hi, World::Kind kind) {
    layout.insert(layout.end(), {lo.x, lo.y, lo.z, hi.x, hi.y, hi.z, int(kind)});
}
Boxes layout_for(std::string_view scene) {
    const auto d = World::dimensions();
    Boxes layout;
    if (scene == "contact") {
        // The 12x12 falling slab stacks on a second slab at y=31 in a closed shaft.
        // The four walls, both slabs and the final contact plane span chunk boundaries.
        box(layout, {25, 0, 25}, {39, 43, 39}, World::Stone);
        box(layout, {26, 31, 26}, {38, 43, 38}, World::Empty);
        box(layout, {26, 31, 26}, {38, 32, 38}, World::Sand);
        box(layout, {26, 36, 26}, {38, 38, 38}, World::Sand);
    } else if (scene == "terrain") {
        box(layout, {}, {d.x, d.y / 2, d.z}, World::Stone);
        box(layout, {1, d.y / 2 + 2, 1}, {4, d.y / 2 + 3, 4}, World::Stone);
    } else if (scene == "sparse") {
        // Two equally sized pockets near opposite map corners, including the top Y band.
        for (Cell p : {Cell{1, 12, 1}, Cell{d.x - 13, d.y - 10, d.z - 13}}) {
            box(layout, {p.x, 0, p.z}, {p.x + 12, 1, p.z + 12}, World::Stone);
            box(layout, p, p + Cell{12, 6, 12}, World::Sand);
        }
    } else if (scene == "flight" || scene == "distant") {
        box(layout, {12, 0, 12}, {84, 1, 84}, World::Stone);
        for (int y = 5; y < 29; y += 2)
            box(layout, {16, y, 16}, {80, y + 1, 80}, World::Sand);
        // The anchored pier interrupts only part of each suspended sheet.
        // Columns to its sides continue falling while supported grains collide.
        box(layout, {37, 1, 31}, {43, 29, 41}, World::Stone);
        box(layout, {34, 8, 28}, {46, 10, 44}, World::Stone);
        if (scene == "distant") {
            // Most sand columns are dry. At one edge they meet water, while
            // a separate reservoir and a packed body evolve across the map.
            box(layout, {77, 1, 20}, {83, 3, 32}, World::Water);
            box(layout, {d.x - 40, 0, d.z - 40}, {d.x - 2, 1, d.z - 2}, World::Stone);
            box(layout, {d.x - 36, 1, d.z - 36}, {d.x - 4, 19, d.z - 4}, World::Water);
            box(layout, {d.x - 20, 20, d.z - 20}, {d.x - 16, 24, d.z - 16}, World::Preset18);
        }
    } else if (scene == "dense") {
        // At the default dimensions these 40 suspended sheets contain 1,105,920 grains.
        // Every sheet has an open cell below each grain.
        const int width = std::min(192, d.x - 16), depth = std::min(144, d.z - 16);
        box(layout, {4, 0, 4}, {12 + width, 1, 12 + depth}, World::Stone);
        for (int y = 12; y < std::min(92, d.y - 2); y += 2)
            box(layout, {8, y, 8}, {8 + width, y + 1, 8 + depth}, World::Sand);
    } else {
        // Sand falls into a shallow pool. A translating pull disturbs the interface.
        box(layout, {6, 0, 6}, {58, 32, 58}, World::Stone);
        box(layout, {7, 1, 7}, {57, 32, 57}, World::Empty);
        box(layout, {7, 1, 7}, {57, 8, 57}, World::Water);
        box(layout, {8, 10, 8}, {56, 22, 56}, World::Sand);
    }
    return layout;
}

bool contact_settled(const World &w) {
    constexpr int slab = 12 * 12;
    return w.range_count(World::Sand, {26, 31, 26}, {38, 34, 38}) == 3 * slab &&
           w.range_count(World::Stone, {25, 30, 25}, {39, 31, 39}) == 14 * 14 &&
           w.range_count(World::Stone, {25, 31, 25}, {39, 38, 39}) == (14 * 14 - slab) * 7;
}

int integer(std::string_view arg) {
    int value = -1;
    const auto result = std::from_chars(arg.data(), arg.data() + arg.size(), value);
    return result.ec == std::errc{} && result.ptr == arg.data() + arg.size() ? value : -1;
}

bool replay(std::string_view scene, int workers, int requested_ticks, int run, bool profile, uint64_t &digest) {
    const auto start = Clock::now();
    auto world = std::make_unique<World>();
    world->set_sand_workers(workers);
    const auto boxes = layout_for(scene);
    if (!world->load_boxes(boxes.data(), boxes.size())) return false;
    const auto load_ms = std::chrono::duration<double, std::milli>(Clock::now() - start).count();
    const auto initial = world->status();
    if (scene == "terrain") {
        const Cell d = World::dimensions();
        const auto at = [&](Cell p) { return world->sample((Vec3(p) + Vec3(0.5f, 0.5f, 0.5f)) * initial.cell_size); };
        if (at({d.x - 2, d.y / 2 - 1, d.z - 2}) != World::Stone || at({2, d.y / 2 + 2, 2}) != World::Rock ||
                at({0, 0, 0}) != World::Bedrock) return false;
    }
    if (scene == "distant" && !world->place_body(Vec3(24.5f, 1.1f, 32.5f) * initial.cell_size,
            1.4f * initial.cell_size, 2.5f * initial.cell_size)) return false;
    world->set_sand_sweep_profiling(profile);
    const int settle_ticks = int(std::ceil(0.65f / initial.step_seconds));
    const bool sheet_impact = scene == "flight" || scene == "distant";
    const int impact_ticks = int(std::ceil(std::sqrt(16.f * initial.cell_size /
        world->gravity_acceleration()) / initial.step_seconds));
    const int scene_ticks = sheet_impact ? std::max(45, impact_ticks) : (scene == "contact" ? settle_ticks : 64);
    const int ticks = requested_ticks ? requested_ticks : scene_ticks;
    const int warmup = std::min(8, ticks / 4);
    WorldReplayDigest state;
    std::vector<double> samples;
    int64_t moved_sum = 0, moved_peak = 0, parallel_sum = 0, contacts = 0;
    int64_t parallel_contacts = 0, parallel_impulses = 0;
    for (int i = 0; i < ticks; ++i) {
        if (scene == "mixed") {
            const float t = float(i) / ticks;
            const Vec3 point(20.f + 48.f * t, 12.f, 30.f);
            world->set_field(point * initial.cell_size, t > 0.2f && t < 0.75f);
        }
        const auto before = Clock::now();
        world->step();
        const auto after = Clock::now();
        if (i >= warmup) samples.push_back(std::chrono::duration<double, std::milli>(after - before).count());
        const auto current = world->status();
        if (current.sand_mass != initial.sand_mass || current.water_volume != initial.water_volume) {
            std::cerr << "Inventory changed at step " << i + 1 << '\n';
            return false;
        }
        moved_sum += current.moved;
        moved_peak = std::max(moved_peak, current.moved);
        parallel_sum += world->sand_sweep_stats().parallel_integrated;
        contacts += world->sand_sweep_stats().contacts;
        parallel_contacts += world->sand_sweep_stats().parallel_contacts;
        parallel_impulses += world->sand_sweep_stats().parallel_sand_impulses;
        if (i == ticks / 2 || i + 1 == ticks) digest = state.checkpoint(*world);
    }
    if (scene == "contact" && ticks >= settle_ticks && !contact_settled(*world)) {
        std::cerr << "Shaft failed to retain the settled slabs and walls\n";
        return false;
    }
    if (scene != "terrain" && ticks * initial.step_seconds >= 0.2f && !moved_sum) {
        std::cerr << "Suspended sand never moved\n";
        return false;
    }
    if ((scene == "mixed" || scene == "flight" || scene == "distant") && profile && ticks >= 32 && world->sand_worker_count() > 1 &&
        (!parallel_sum || !contacts)) {
        std::cerr << "Expected parallel sand integration and material contact during the replay\n";
        return false;
    }
    if (sheet_impact && profile && ticks >= impact_ticks && world->sand_worker_count() > 1 &&
            (!parallel_contacts || !parallel_impulses)) {
        std::cerr << "Expected independent columns to transfer sand-to-sand momentum on impact\n";
        return false;
    }
    const auto last = world->status();
    const auto d = World::dimensions();
    std::sort(samples.begin(), samples.end());
    const auto percentile = [&](int p) { return samples[(samples.size() * p + 99) / 100 - 1]; };
    std::cout << "scene=" << scene << " run=" << run << " grid=" << d.x << 'x' << d.y << 'x' << d.z
              << " cell_m=" << last.cell_size << " dt_s=" << last.step_seconds
              << " water_hz=" << last.bulk_water_hz << " sand_workers=" << world->sand_worker_count()
              << " water_workers=" << world->water_worker_count() << " initial_sand=" << initial.sand
              << " sand_mass=" << last.sand_mass << " water_volume=" << last.water_volume
              << " moved_sum=" << moved_sum << " moved_peak=" << moved_peak << " chunks=" << last.chunks
              << " profiled=" << profile << " parallel_integrated=" << parallel_sum << " contacts=" << contacts
              << " parallel_contacts=" << parallel_contacts << " parallel_sand_impulses=" << parallel_impulses
              << " stone_peak_impulse=" << world->sand_impact_peak(World::Stone)->impulse
              << " grid_bytes=" << last.dense_grid_bytes << " particle_record_bytes=" << last.particle_record_bytes
              << " sand_workspace_bytes=" << last.sand_workspace_bytes << " load_ms=" << load_ms << " warmup_ticks=" << warmup
              << " measured_ticks=" << samples.size() << " step_p50_ms=" << percentile(50)
              << " step_p95_ms=" << percentile(95) << " digest=" << std::hex << digest << std::dec << std::endl;
    if (scene == "sparse") {
        if (!world->load_boxes(nullptr, 0)) return false;
        const auto empty = world->status();
        const auto corner = (Vec3(d) - Vec3(0.5f, 0.5f, 0.5f)) * empty.cell_size;
        const Vec3 old_floor(d.x - 7.5f, 0.5f, d.z - 7.5f);
        if (empty.sand_mass || empty.water_volume || world->humidity_at(corner) <= 0.f || world->sample(corner) != World::Empty ||
            world->sample(old_floor * empty.cell_size) != World::Empty) return false;
    }
    return true;
}
} // namespace

int main(int argc, char **argv) {
    const bool profile = argc > 1 && std::string_view(argv[argc - 1]) == "--profile";
    if (profile) --argc;
    const std::string_view scene = argc > 1 ? argv[1] : "";
    const int workers = argc > 2 ? integer(argv[2]) : 4;
    const int ticks = argc > 3 ? integer(argv[3]) : 0;
    const int repeats = argc > 4 ? integer(argv[4]) : 1;
    if ((scene != "contact" && scene != "sparse" && scene != "dense" && scene != "mixed" && scene != "flight" && scene != "distant" && scene != "terrain") || argc > 5 ||
        workers < 1 || workers > 16 || ticks < 0 || ticks > 100000 || repeats < 1 || repeats > 100) {
        std::cerr << "Usage: somevoxel_scale_bench contact|sparse|dense|mixed|flight|distant|terrain [workers [ticks [repeats]]] [--profile]\n";
        return 2;
    }
    uint64_t reference;
    if (!replay(scene, 1, ticks, 0, profile, reference)) return 1;
    for (int run = 1; run <= repeats; ++run) {
        uint64_t digest;
        if (!replay(scene, workers, ticks, run, profile, digest) || reference != digest) {
            std::cerr << "Replay failed to match the serial reference\n";
            return 1;
        }
    }
}
