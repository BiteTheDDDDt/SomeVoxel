#include "core/detail/voxel_grid.hpp"

#include <iostream>
#include <vector>

int main() {
    // Include a partial last page, a uniform nonempty page and a boundary-spanning edit.
    constexpr size_t region = 65536;
    constexpr size_t count = 2 * region + 47;
    somevoxel::detail::VoxelGrid<int, count, true> grid;
    std::vector<int> expected(count);
    const auto matches = [&] {
        for (size_t i = 0; i < count; ++i)
            if (grid[i] != expected[i]) return false;
        return true;
    };
    const auto fill = [&](size_t first, size_t end, int value) {
        grid.fill(first, end, value);
        std::fill(expected.begin() + first, expected.begin() + end, value);
    };
    const size_t empty_bytes = grid.bytes();
    fill(0, region, 3);
    if (!matches() || grid.bytes() != empty_bytes || grid.uniform_end(3) != region || grid.resident_data(0)) return 1;
    fill(region - 3, region + 4, 7);
    grid.edit(count - 1) = expected.back() = 9;
    if (!matches() || grid.bytes() <= empty_bytes) return 1;
    const int *row = grid.resident_data(region - 8);
    if (!row || !std::equal(row, row + 8, expected.begin() + region - 8)) return 1;
    if (!grid.resident_data(count - 1) || *grid.resident_data(count - 1) != expected.back()) return 1;
    somevoxel::detail::VoxelGrid<int, 16, false> dense;
    dense.edit(15) = 9;
    if (dense.resident_data(8)[7] != 9) return 1;
    fill(region - 3, region, 3);
    fill(region, region + 4, 0);
    grid.edit(count - 1) = expected.back() = 0;
    grid.compact_layout();
    if (!matches() || grid.bytes() != empty_bytes || grid.resident_data(region - 8)) return 1;
    fill(2 * region - 8, count, 1);
    if (!matches() || grid.uniform_end(2 * region) != count) return 1;
    grid.reset();
    std::fill(expected.begin(), expected.end(), 0);
    if (!matches() || grid.bytes() != empty_bytes) {
        std::cerr << "Reset left data or materialized pages behind\n";
        return 1;
    }
    // Three pages contain stale empty values. Each call may inspect only one.
    // Releasing a page must preserve the registry entry for its swapped peer.
    grid.edit(12) = 4;
    grid.edit(region + 5) = -1;
    grid.edit(2 * region + 40) = -1;
    grid.edit(500) = -1;
    for (int i = 0; i < 8; ++i) grid.reclaim_vacant(1, [](int v) { return v <= 0; });
    if (grid[12] != 4 || grid[region+5] || grid[2*region+40] || grid[500]) return 1;
    grid.edit(12) = -1;
    grid.reclaim_vacant(1, [](int v) { return v <= 0; });
    if (grid[12] || grid.uniform_end(0) != region) return 1;
}
