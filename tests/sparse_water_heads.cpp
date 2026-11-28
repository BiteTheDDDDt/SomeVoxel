#include "core/detail/voxel_water_spans.hpp"
#include <atomic>
#include <iostream>

// Two independent 24-cubed reservoirs on opposite corners of the 1 cm map.
// Both cross worker bands and row pages. Move the upper reservoir and rebuild
// to check that vacated pages cannot connect components or retain old heads.
int main() {
    constexpr int nx = 1296, ny = 648, nz = 1008, edge = 24;
    somevoxel::WaterSpans<nx, ny, nz> solver(4);
    for (int shift : {0, 8, 16, 0}) {
        std::vector<int> water;
        for (int top : {1 + edge, ny - shift}) {
            const int x0 = top == 1 + edge ? 0 : nx - edge;
            const int z0 = top == 1 + edge ? 0 : nz - edge;
            for (int y = top - edge; y < top; ++y)
                for (int z = z0; z < z0 + edge; ++z)
                    for (int x = x0; x < x0 + edge; ++x)
                        water.push_back(x + nx * (z + nz * y));
        }
        std::vector<int> heads(water.size());
        std::atomic<bool> unexpected{false};
        solver.rebuild(water, [&](int first, int width, int head) {
            const auto found = std::lower_bound(water.begin(), water.end(), first);
            if (found == water.end() || *found != first || water.end() - found < width ||
                    found[width - 1] != first + width - 1) {
                unexpected.store(true, std::memory_order_relaxed);
                return;
            }
            std::fill_n(heads.begin() + (found - water.begin()), width, head);
        });
        for (size_t i = 0; i < water.size(); ++i)
            if (heads[i] != (water[i] / (nx * nz) < ny / 2 ? 1 + edge : ny - shift)) return 1;
        if (unexpected.load(std::memory_order_relaxed)) return 1;
        std::cout << "high_water_shift=" << shift << " cells=" << water.size()
                  << " scratch_bytes=" << solver.scratch_bytes() << '\n';
        if (solver.scratch_bytes() >= 16 * 1024 * 1024) return 1;
    }
}
