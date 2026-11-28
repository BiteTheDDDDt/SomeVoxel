#include "core/world.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace fs = std::filesystem;
using namespace somevoxel;
using Clock = std::chrono::steady_clock;

namespace {
struct Crop { Cell lo, size; };
int packed(Cell p, Crop c) {
    p = p - c.lo;
    if (p.x < 0 || p.y < 0 || p.z < 0 || p.x >= c.size.x || p.y >= c.size.y || p.z >= c.size.z)
        throw std::runtime_error("Sand left the fixture crop.");
    return p.x + c.size.x * (p.z + c.size.z * p.y);
}
template<class T>
void save(const fs::path &path, const std::vector<T> &v) {
    std::ofstream out(path, std::ios::binary);
    out.write(reinterpret_cast<const char *>(v.data()), std::streamsize(v.size() * sizeof(T)));
    if (!out) throw std::runtime_error("Failed to write " + path.string());
}
Vec3 target(int map, int tick) {
    const Vec3 start = map == 1 ? Vec3(3.95f,1.35f,3.87f) : Vec3(3.30f,1.45f,6.57f);
    const Vec3 end = map == 1 ? Vec3(6.42f,0.47f,3.87f) : Vec3(3.30f,0.47f,4.40f);
    const double t = std::clamp(((tick / 2) * 239.0 / 31.0 - 72.0) / 93.0, 0.0, 1.0);
    return start.lerp(end, float(t * t * (3.0 - 2.0 * t)));
}
bool pulling(int tick) { const double f = (tick / 2) * 239.0 / 31.0; return f >= 34 && f < 180; }
}

namespace somevoxel {
class WorldReplayDigest {
public:
    static Crop crop(const World &w, int map, bool wide) {
        const Cell dims = World::dimensions();
        Cell lo = dims, hi;
        for (const auto &g : w.grains) {
            const Cell p = w.decode(g.position);
            lo = {std::min(lo.x,p.x), std::min(lo.y,p.y), std::min(lo.z,p.z)};
            hi = {std::max(hi.x,p.x), std::max(hi.y,p.y), std::max(hi.z,p.z)};
        }
        constexpr int pad = 80;
        lo = {std::max(0,lo.x-pad), std::max(0,lo.y-pad), std::max(0,lo.z-pad)};
        hi = {std::min(dims.x,hi.x+1+pad), std::min(dims.y,hi.y+1+pad), std::min(dims.z,hi.z+1+pad)};
        // The level-one pull travels +X and the level-two pull travels -Z.
        // Include the fast tip after release in addition to the seed's envelope.
        if (wide && map == 1) hi.x = std::min(dims.x,hi.x + 180);
        if (wide && map == 2) lo.z = std::max(0,lo.z - 180);
        return {lo, hi - lo};
    }
    static void checkpoint(const World &w, Crop c, const fs::path &dir, bool first) {
        const size_t n = w.grains.size();
        std::vector<int> position(n);
        std::vector<Vec3> velocity(n), travel(first ? n : 0);
        static_assert(sizeof(Vec3) == sizeof(float) * 3);
        for (size_t i = 0; i < n; ++i) {
            const auto &g = w.grains[i];
            position[i] = first ? packed(w.decode(g.position), c) : g.position;
            velocity[i] = g.velocity;
            if (first) travel[i] = g.travel;
        }
        const std::string suffix = first ? "" : std::to_string(w.tick);
        save(dir / ("position" + suffix + ".i32"), position);
        save(dir / ("velocity" + suffix + ".f32"), velocity);
        if (!first) return;
        save(dir / "travel.f32", travel);
        // Each entry is zero (air), a positive stable sand ID + 1 or a negative material kind.
        std::vector<int> cells(size_t(c.size.x) * c.size.y * c.size.z);
        const auto dims = World::dimensions();
        for (int y = 0; y < c.size.y; ++y)
            for (int z = 0; z < c.size.z; ++z)
                for (int x = 0; x < c.size.x; ++x) {
                    const int index = c.lo.x + x + dims.x * (c.lo.z + z + dims.z * (c.lo.y + y));
                    const auto &v = w.voxels[index];
                    cells[x + c.size.x * (z + c.size.z * y)] = v.kind == World::Sand ? v.occupant + 1 : -int(v.kind);
                }
        save(dir / "cells.i32", cells);
    }
};
}

int main(int argc, char **argv) try {
    if (argc != 4 && argc != 5) throw std::runtime_error("Usage: export layout.txt out-dir map(1,2) [narrow]");
    if (argc == 5 && std::string(argv[4]) != "narrow") throw std::runtime_error("Unknown crop option");
    const int map = std::stoi(argv[3]);
    if (map != 1 && map != 2) throw std::runtime_error("Invalid map");
    fs::path dir = argv[2];
    fs::create_directories(dir);
    std::vector<int32_t> boxes;
    std::ifstream input(argv[1]);
    int map_id;
    std::array<int32_t,7> box;
    while (input >> map_id) {
        for (auto &value : box) if (!(input >> value)) throw std::runtime_error("Malformed layout");
        if (map_id == map) boxes.insert(boxes.end(), box.begin(), box.end());
    }
    auto w = std::make_unique<World>();
    if (!w->load_boxes(boxes.data(), boxes.size())) throw std::runtime_error("Layout load failed");
    const auto s = w->status();
    if (s.sand != (map == 1 ? 5312952 : 5097168) || s.water != (map == 1 ? 8328096 : 8398080))
        throw std::runtime_error("Unexpected production inventory");
    std::ofstream meta(dir/"fixture.json");
    meta << std::setprecision(9) << "{\"map\":" << map << ",\"sand\":" << s.sand << ",\"water\":" << s.water << ",\"world\":["
         << World::dimensions().x << ',' << World::dimensions().y << ',' << World::dimensions().z << "],\"fields\":[";
    for (int tick = 24; tick < 64; ++tick) {
        const Vec3 f = target(map,tick);
        if (tick != 24) meta << ',';
        meta << '[' << f.x << ',' << f.y << ',' << f.z << ',' << int(pulling(tick)) << ']';
    }
    std::vector<double> native_ms;
    Crop c{};
    for (int tick = 0; tick < 64; ++tick) {
        w->set_field(target(map,tick), pulling(tick));
        const auto start = Clock::now();
        w->step();
        if (tick >= 24) native_ms.push_back(std::chrono::duration<double,std::milli>(Clock::now()-start).count());
        const int next = tick + 1;
        if (next == 24) {
            c = WorldReplayDigest::crop(*w,map,argc==4);
            meta << "],\"origin\":[" << c.lo.x << ',' << c.lo.y << ',' << c.lo.z << "],\"size\":[" << c.size.x << ',' << c.size.y << ',' << c.size.z << "]}";
            meta.close();
        }
        if (next == 24 || next == 25 || next == 32 || next == 48 || next == 64) {
            WorldReplayDigest::checkpoint(*w,c,dir,next == 24);
            std::cout << "tick=" << next << " moved=" << w->status().moved << std::endl;
        }
    }
    std::ofstream times(dir/"cpu-ticks-ms.json");
    times << '[';
    for (size_t i = 0; i < native_ms.size(); ++i) times << (i ? "," : "") << native_ms[i];
    times << ']';
    return 0;
} catch (const std::exception &e) { std::cerr << e.what() << '\n'; return 1; }
