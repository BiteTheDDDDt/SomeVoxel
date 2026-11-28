#include "world_replay_digest.hpp"

#include <algorithm>
#include <array>
#include <charconv>
#include <chrono>
#include <cmath>
#include <filesystem>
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
bool load_layouts(const char *path, std::array<std::vector<int32_t>, 2> &layouts, int source_cells_per_cell) {
    std::ifstream input(path);
    if (!input) return false;
    while (input >> std::ws && !input.eof()) {
        int map;
        std::array<int32_t, 7> box;
        if (!(input >> map) || map < 1 || map > 2) return false;
        for (auto &value : box)
            if (!(input >> value)) return false;
        for (int i = 0; i < 6; ++i) {
            if (box[i] % source_cells_per_cell != 0) return false;
            box[i] /= source_cells_per_cell;
        }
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

bool save_reference(const World &world, const std::filesystem::path &folder, int map, int tick) {
    std::vector<int32_t> cells;
    cells.reserve(world.grain_count());
    double squared_speed = 0;
    int wet = 0;
    somevoxel::WorldReplayDigest::visit_loose_sand(world, [&](int position, Vec3 velocity, bool touches_water) {
        cells.push_back(position);
        squared_speed += velocity.length_squared();
        wet += touches_water;
    });
    const auto file = folder / ("map" + std::to_string(map) + "-tick" + std::to_string(tick) + ".i32");
    std::ofstream output(file, std::ios::binary);
    output.write(reinterpret_cast<const char *>(cells.data()), std::streamsize(cells.size() * sizeof(int32_t)));
    output.close();
    if (!output) {
        std::cerr << "Failed to write " << file << '\n';
        return false;
    }
    std::cout << "map=" << map << " tick=" << tick << " loose_sand=" << cells.size()
        << " rms_speed_m_s=" << std::sqrt(squared_speed / cells.size()) << " touching_water=" << wet << '\n';
    return true;
}

bool replay(World &world, int map, const std::vector<int32_t> &layout, std::string_view mode, int count,
            const std::filesystem::path &folder, int source_cells_per_cell) {
    const Scene &scene = scenes[map - 1];
    if (!world.load_boxes(layout.data(), layout.size())) return false;
    world.set_sand_sweep_profiling(mode == "work");
    const auto initial = world.status();
    const bool short_route = initial.refinement == 18 || source_cells_per_cell > 1;
    const int warmup = short_route ? 8 : 45;
    const int first_pull = short_route ? 5 : 34;
    const int mid_pull = short_route ? 15 : 119;
    const int last_pull = short_route ? 23 : 179;
    auto expected = short_route ? scene.one_cm : initial.refinement == 6 ? scene.three_cm : scene.two_cm;
    const int volume = source_cells_per_cell * source_cells_per_cell * source_cells_per_cell;
    expected.sand /= volume;
    expected.water /= volume;
    const bool timing = mode == "timing" || mode == "reference-timing";
    if (initial.sand != expected.sand || initial.gravel != expected.gravel || initial.water != expected.water) {
        std::cerr << "Map " << map << " failed its initial material inventory check.\n";
        return false;
    }
    std::vector<double> samples;
    if (mode == "reference" && !save_reference(world, folder, map, 0)) return false;
    samples.reserve(count);
    for (int frame = 0; frame < count; ++frame) {
        const double route_time = short_route ? frame * 239.0 / 31.0 : frame;
        const double t = std::clamp((route_time - 72) / 93.0, 0.0, 1.0);
        const bool pulling = route_time >= 34 && route_time < 180;
        world.set_field(scene.start.lerp(scene.target, float(t * t * (3.0 - 2.0 * t))), pulling);
        const auto start = Clock::now();
        for (int step = 0; step < 2; ++step) {
            world.step();
            if (mode == "work") {
                const auto &stats = world.sand_sweep_stats();
                std::cout << "map=" << map << " tick=" << 2 * frame + step + 1 << " pull=" << pulling
                    << " integrated=" << stats.integrated << " parallel_integrated=" << stats.parallel_integrated
                    << " contacts=" << stats.contacts << " parallel_contacts=" << stats.parallel_contacts
                    << " parallel_sand_impulses=" << stats.parallel_sand_impulses << '\n';
            }
        }
        if (mode == "work") continue;
        if (mode == "reference") {
            const int tick = (frame + 1) * 2;
            if ((tick == 24 || frame == mid_pull || frame == last_pull || frame == count - 1)
                    && !save_reference(world, folder, map, tick)) return false;
        } else if (!timing) {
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
    if (timing) {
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
    const bool reference = mode == "reference";
    const bool common_geometry = reference || mode == "reference-timing";
    const bool short_route = common_geometry || SOMEVOXEL_REFINEMENT == 18;
    const int batches = short_route ? 32 : 240;
    const int warmup = short_route ? 8 : 45;
    const int source_cells_per_cell = common_geometry && SOMEVOXEL_REFINEMENT == 9 ? 2 : 1;
    const int count = argc >= 4 && !reference ? number(argv[3]) : batches;
    std::filesystem::path folder;
    if (reference && argc == 4) folder = argv[3];
    const int workers = argc == 5 ? number(argv[4]) : -1;
    if (argc < 3 || argc > 5 || (mode != "check" && mode != "motion" && mode != "timing" && mode != "work" && !common_geometry)
            || (common_geometry && SOMEVOXEL_REFINEMENT != 18 && SOMEVOXEL_REFINEMENT != 9)
            || (reference && (argc != 4 || !std::filesystem::is_directory(folder))) || (argc == 5 && workers < 0)
            || count < 1 || count > batches || ((mode == "timing" || mode == "reference-timing") && count <= warmup)) {
        std::cerr << "Usage: somevoxel_sand_world_bench layout.txt check|motion|timing|work [batches [sand_workers]]\n";
        std::cerr << "       somevoxel_sand_world_bench layout-1cm.txt reference output-directory\n";
        std::cerr << "       somevoxel_sand_world_bench layout-1cm.txt reference-timing [batches [sand_workers]]\n";
        return 2;
    }
    std::array<std::vector<int32_t>, 2> layouts;
    if (!load_layouts(argv[1], layouts, source_cells_per_cell)) {
        std::cerr << "Expected a map ID and seven integer box fields aligned to the selected pitch in " << argv[1] << '\n';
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
        if (!replay(*world, map, layouts[map - 1], mode, count, folder, source_cells_per_cell)) return 1;
    return 0;
}
