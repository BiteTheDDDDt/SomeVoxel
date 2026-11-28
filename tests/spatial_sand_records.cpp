#include "core/world.hpp"

#include <cstdio>
#include <set>

namespace somevoxel {
class WorldReplayDigest {
    static bool check(bool result, const char *message) {
        if (!result) std::fprintf(stderr, "%s\n", message);
        return result;
    }

public:
    static bool sand_record_lifecycle() {
        constexpr int count = 65536;
        World::SandRecords dense, sparse;
        std::set<int> occupied;
        for (int id = 0; id < count; ++id) {
            dense.push_back({id, id, 0});
            sparse.push_back({id * 64, id * 64, 0});
            occupied.insert(id);
        }
        dense.enable();
        sparse.enable();
        if (!check(dense.spatial() && !sparse.spatial(), "Incorrect dense or sparse storage choice")) return false;

        const size_t initial_bytes = dense.bytes();
        const auto dimensions = World::dimensions();
        const int farthest = dimensions.x * dimensions.y * dimensions.z - 1;
        dense.push_back({farthest, farthest, 0});
        if (!check(dense.position_at(count) == farthest && dense.bytes() < initial_bytes + count * sizeof(int) + 32768,
                "A distant birth should allocate a single small page")) return false;
        dense.pop_back();

        for (int id = 0; id < 256; ++id) {
            const int from = dense.position_at(id);
            const int to = count + 128 + id;
            dense.ensure(to);
            auto &grain = dense[id];
            grain.previous = from;
            grain.position = to;
            grain.moved = 5;
            grain.velocity.x = float(id);
            dense.relocate(id, from, to);
            occupied.erase(from);
            occupied.insert(to);
            if (!check(dense[id].position == to && dense.slot(to).velocity.x == float(id),
                    "Migration lost an ID or changed motion")) return false;
        }

        const size_t expanded = dense.bytes();
        for (int i = 0; i < 300; ++i) {
            dense.reclaim([&](int begin, int end) {
                const auto first = occupied.lower_bound(begin);
                return first == occupied.end() || *first >= end;
            });
        }
        if (!check(dense.spatial() && dense.bytes() < expanded, "Abandoned pages were not retired")) return false;

        const int last = int(dense.size()) - 1, last_position = dense.position_at(last);
        dense.replace_by_last(7, last);
        dense.pop_back();
        if (!check(dense.position_at(7) == last_position && dense.size() == count - 1,
                "Swap-removal changed stable array order")) return false;

        for (int id = 0; id < 6000; ++id) {
            const int from = dense.position_at(id), to = 2 * count + 256 * id;
            dense.ensure(to);
            dense[id].position = to;
            dense.relocate(id, from, to);
        }
        dense.reclaim([](int, int) { return false; });
        if (!check(!dense.spatial() && dense.position_at(4300) == 2 * count + 256 * 4300,
                "A scattered inventory must recover its original ID order on fallback")) return false;
        dense.clear();
        return check(dense.empty(), "Reload retained old sand records");
    }
};
}

int main() { return somevoxel::WorldReplayDigest::sand_record_lifecycle() ? 0 : 1; }
