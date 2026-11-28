#include "world_replay_digest.hpp"

#include <algorithm>
#include <array>
#include <charconv>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <string_view>
#include <vector>

namespace {
using somevoxel::Vec3;
using somevoxel::World;
using Clock = std::chrono::steady_clock;

struct Scene {
    Vec3 start, target;
    struct Inventory { int sand, gravel, water; };
    Inventory three_cm, two_cm, one_cm;
};

// Inputs and motion from SomeAvatar b9ecd51, lab_layouts.gd and voxel_lab_bench.gd.
constexpr std::array<Scene, 2> scenes{{
    {{3.95f, 1.35f, 3.87f}, {6.42f, 0.47f, 3.87f}, {142312, 5107, 308448}, {485999, 16973, 1041012}, {5312952, 0, 8328096}},
    {{3.30f, 1.45f, 6.57f}, {3.30f, 0.47f, 4.40f}, {124768, 6364, 311040}, {425698, 21251, 1049760}, {5097168, 0, 8398080}}
}};
// The centimetre game benchmark samples the same gesture over 32 frames per map.
constexpr bool short_route = SOMEVOXEL_REFINEMENT == 18;
constexpr int batches = short_route ? 32 : 240;
constexpr int warmup = short_route ? 8 : 45;
constexpr int first_pull = short_route ? 5 : 34;
constexpr int mid_pull = short_route ? 15 : 119;
constexpr int last_pull = short_route ? 23 : 179;

bool load_layouts(const char *path, std::array<std::vector<int32_t>, 2> &layouts) {
    std::ifstream input(path);
    if (!input) return false;
    while (input >> std::ws && !input.eof()) {
        int map;
        std::array<int32_t, 7> box;
        if (!(input >> map) || map < 1 || map > 2) return false;
        for (auto &value : box)
            if (!(input >> value)) return false;
        auto &layout = layouts[map - 1];
        layout.insert(layout.end(), box.begin(), box.end());
    }
    return input.eof() && !layouts[0].empty() && !layouts[1].empty();
}

void checkpoint(const World &world, int map, int tick) {
    const auto state = world.status();
    uint64_t occupancy = 14695981039346656037ull;
    const auto dims = World::dimensions();
    for (int y = 0; y < dims.y; ++y)
        for (int z = 0; z < dims.z; ++z)
            for (int x = 0; x < dims.x; ++x) {
                const Vec3 position = Vec3(x + 0.5f, y + 0.5f, z + 0.5f) * state.cell_size;
                occupancy = (occupancy ^ uint64_t(world.sample(position))) * 1099511628211ull;
            }
    const auto peak = world.sand_impact_peak(World::Stone).value();
    std::cout << "map=" << map << " tick=" << tick << " material_hash=" << std::hex << occupancy << std::dec
        << " sand=" << state.sand << " gravel=" << state.gravel << " sand_mass=" << state.sand_mass
        << " sand_volume=" << state.sand_volume << " water=" << state.water << " active_water=" << state.active_water
        << " moved_sand=" << state.moved << " moved_gravel=" << state.moved_gravel
        << " stone_fractures=" << state.contact_stone_fractures << " peak_speed=" << std::hexfloat << peak.speed
        << " peak_impulse=" << peak.impulse << std::defaultfloat << '\n';
}

bool replay(World &world, int map, const std::vector<int32_t> &layout, std::string_view mode, int count) {
    const Scene &scene = scenes[map - 1];
    if (!world.load_boxes(layout.data(), layout.size())) return false;
    const auto initial = world.status();
    const auto expected = short_route ? scene.one_cm : initial.refinement == 6 ? scene.three_cm : scene.two_cm;
    if (initial.sand != expected.sand || initial.gravel != expected.gravel || initial.water != expected.water) {
        std::cerr << "Map " << map << " failed its initial material inventory check.\n";
        return false;
    }
    std::vector<double> samples;
    samples.reserve(count);
    for (int frame = 0; frame < count; ++frame) {
        const double route_time = short_route ? frame * 239.0 / 31.0 : frame;
        const double t = std::clamp((route_time - 72) / 93.0, 0.0, 1.0);
        world.set_field(scene.start.lerp(scene.target, float(t * t * (3.0 - 2.0 * t))), route_time >= 34 && route_time < 180);
        const auto start = Clock::now();
        world.step();
        world.step();
        if (mode != "timing") {
            // Sample settling, the start and end of the pull, travel and the released pile.
            if (frame == 0 || frame == first_pull || frame == mid_pull || frame == last_pull || frame == count - 1) {
                const int tick = (frame + 1) * 2;
                if (mode == "check") checkpoint(world, map, tick);
                else std::cout << "map=" << map << " tick=" << tick << " motion_hash=" << std::hex
                               << somevoxel::WorldReplayDigest().checkpoint(world) << std::dec << '\n';
            }
        } else if (frame >= warmup) {
            samples.push_back(std::chrono::duration<double, std::milli>(Clock::now() - start).count());
        }
    }
    const auto final = world.status();
    if (initial.sand_mass != final.sand_mass || initial.water_volume != final.water_volume) {
        std::cerr << "Map " << map << " did not conserve sand or water.\n";
        return false;
    }
    if (mode == "timing") {
        std::sort(samples.begin(), samples.end());
        const auto percentile = [&](int percent) { return samples[(samples.size() * percent + 99) / 100 - 1]; };
        std::cout << "map=" << map << " steps_per_batch=2 samples=" << samples.size()
            << " sand_workers=" << world.sand_worker_count()
            << " p50_ms=" << percentile(50) << " p95_ms=" << percentile(95) << '\n';
    }
    return true;
}
}

int main(int argc, char **argv) {
    const std::string_view mode = argc > 2 ? argv[2] : "";
    const auto number = [](std::string_view value) {
        int n;
        const auto parsed = std::from_chars(value.data(), value.data() + value.size(), n);
        return parsed.ec == std::errc{} && parsed.ptr == value.data() + value.size() ? n : -1;
    };
    const int count = argc >= 4 ? number(argv[3]) : batches;
    const int workers = argc == 5 ? number(argv[4]) : -1;
    if (argc < 3 || argc > 5 || (mode != "check" && mode != "motion" && mode != "timing") || (argc == 5 && workers < 0)
            || count < 1 || count > batches || (mode == "timing" && count <= warmup)) {
        std::cerr << "Usage: somevoxel_sand_world_bench layout.txt check|motion|timing [batches [sand_workers]]\n";
        return 2;
    }
    std::array<std::vector<int32_t>, 2> layouts;
    if (!load_layouts(argv[1], layouts)) {
        std::cerr << "Expected map ID followed by seven integer box fields in " << argv[1] << '\n';
        return 2;
    }
    auto world = std::make_unique<World>();
    world->set_sand_workers(workers);
    const auto config = world->status();
    const bool supported = (config.refinement == 6 && config.bulk_water_hz == 90)
                        || ((config.refinement == 9 || config.refinement == 18) && config.bulk_water_hz == 60);
    if (!supported || std::abs(120.f * config.step_seconds - 1.f) > 1e-6f) {
        std::cerr << "Use 120 Hz physics with 3 cm/90 Hz water, 2 cm/60 Hz water or 1 cm/60 Hz water.\n";
        return 2;
    }
    for (int map = 1; map <= 2; ++map)
        if (!replay(*world, map, layouts[map - 1], mode, count)) return 1;
    return 0;
}
