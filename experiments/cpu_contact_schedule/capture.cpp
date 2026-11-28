#include "trace.hpp"
#include "experiments/world_replay_digest.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <memory>
#include <set>
#include <string>

namespace {
using Clock = std::chrono::steady_clock;
using somevoxel::World;
using somevoxel::Vec3;
constexpr int checkpoints[] = {2, 12, 32, 48, 64};
constexpr uint64_t goldens[][5] = {
    {0xf1f66a2c7a1c8b39, 0x52bcffec74807f0a, 0xa2aceecf17ca6e1d, 0x014212c1f596a889, 0x9ee97a6010d71fbd},
    {0x6544609f18799cb7, 0x5a8d04657c9984a6, 0x980d3b767e2a10ad, 0x87706a27bd12badb, 0xca23583f657d5192}
};

int capture(int argc, char **argv) {
    if (argc < 4) throw std::runtime_error("usage: capture layout.txt output-directory|off map [tick ...]");
    const int map = std::stoi(argv[3]);
    if (map < 1 || map > 2) throw std::runtime_error("map must be 1 or 2");
    std::set<int> requested;
    for (int i = 4; i < argc; ++i) {
        const int tick = std::stoi(argv[i]);
        if (tick < 1 || tick > 64) throw std::runtime_error("select ticks 1..64");
        requested.insert(tick);
    }
    if (requested.empty()) requested = {12, 40, 49};
    const std::filesystem::path directory = argv[2];
    const bool tracing = directory != "off";
    if (tracing) std::filesystem::create_directories(directory);

    std::ifstream input(argv[1]);
    if (!input) throw std::runtime_error("could not open fixture");
    int id;
    std::vector<int32_t> boxes;
    while (input >> id) {
        std::array<int32_t, 7> box;
        if (id < 1 || id > 2) throw std::runtime_error("invalid fixture map ID");
        for (auto &field : box) if (!(input >> field)) throw std::runtime_error("incomplete fixture box");
        if (id == map) boxes.insert(boxes.end(), box.begin(), box.end());
    }
    if (!input.eof() || boxes.empty()) throw std::runtime_error("invalid fixture");
    auto world = std::make_unique<World>();
    world->set_sand_workers(1);
    if (!world->load_boxes(boxes.data(), boxes.size())) throw std::runtime_error("layout failed");
    const auto inventory = world->status();
    if (inventory.sand != (map == 1 ? 5312952 : 5097168) || inventory.gravel ||
            inventory.water != (map == 1 ? 8328096 : 8398080)) throw std::runtime_error("wrong material inventory");

    const Vec3 start = map == 1 ? Vec3(3.95f, 1.35f, 3.87f) : Vec3(3.30f, 1.45f, 6.57f);
    const Vec3 target = map == 1 ? Vec3(6.42f, 0.47f, 3.87f) : Vec3(3.30f, 0.47f, 4.40f);
    // Same time warp, inputs and interpolation precision as sand_world_replay.cpp.
    for (int frame = 0; frame < 32; ++frame) {
        const double route_time = frame * 239.0 / 31.0;
        const double t = std::clamp((route_time - 72) / 93.0, 0.0, 1.0);
        world->set_field(start.lerp(target, float(t * t * (3.0 - 2.0 * t))), route_time >= 34 && route_time < 180);
        for (int sub = 0; sub < 2; ++sub) {
            const int tick = 2 * frame + sub + 1;
            const bool capture_now = tracing && requested.count(tick);
            if (capture_now) {
                const auto file = directory / ("map" + std::to_string(map) + "-tick" + std::to_string(tick) + ".bin");
                contact_schedule::open(file.string(), map, tick, int(world->status().sand));
            }
            world->set_sand_sweep_profiling(capture_now);
            const auto started = Clock::now();
            world->step();
            if (capture_now) contact_schedule::close();
            const double ms = std::chrono::duration<double, std::milli>(Clock::now() - started).count();
            std::cout << "tick map=" << map << " tick=" << tick << " capture=" << capture_now
                      << " events=" << (capture_now ? contact_schedule::captured.count : 0)
                      << " contact_attempts=" << world->sand_sweep_stats().contacts
                      << " integrated=" << world->sand_sweep_stats().integrated << " ms=" << ms << '\n';
            for (int i = 0; i < 5; ++i) if (tick == checkpoints[i]) {
                const auto digest = somevoxel::WorldReplayDigest().checkpoint(*world);
                std::cout << "golden map=" << map << " tick=" << tick << " hash=" << std::hex << digest << std::dec << std::endl;
                if (digest != goldens[map - 1][i]) throw std::runtime_error("production motion golden mismatch");
            }
        }
    }
    return 0;
}
}
int main(int argc, char **argv) {
    try { return capture(argc, argv); }
    catch (const std::exception &e) { std::cerr << e.what() << '\n'; return 1; }
}
