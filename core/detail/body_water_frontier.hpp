#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <type_traits>
#include <unordered_map>
#include <utility>
#include <vector>
#ifdef _MSC_VER
#include <intrin.h>
#endif

namespace somevoxel::detail {

// The only zero-cost edge in the displacement search goes up a wet column,
// increasing the flat cell index. The pair (cost, cell) therefore increases
// along every edge. A radix heap keeps the exact lexicographic pop order.
template <typename Cost>
class BodyWaterFrontier {
    using Entry = std::pair<Cost, int>;
    static constexpr bool compact = sizeof(Cost) <= 4;
    using Key = std::conditional_t<compact, uint64_t, Entry>;
    std::array<std::vector<Key>, compact ? 65 : 97> buckets;
    Key last{};
    std::size_t count = 0;

    static int bit_width(uint64_t difference) {
        if (!difference) return 0;
#ifdef _MSC_VER
        const uint32_t high = uint32_t(difference >> 32);
        unsigned long bit;
        _BitScanReverse(&bit, high ? high : uint32_t(difference));
        return (high ? 33 : 1) + int(bit);
#else
        return 64 - __builtin_clzll(difference);
#endif
    }

    int bucket(Key key) const {
        if constexpr (compact) return bit_width(last ^ key);
        else {
            const uint64_t cost_difference = last.first ^ key.first;
            return cost_difference ? 32 + bit_width(cost_difference) : bit_width(uint32_t(last.second ^ key.second));
        }
    }

public:
    bool empty() const { return !count; }
    void emplace(Cost cost, int cell) {
        Key key;
        if constexpr (compact) key = uint64_t(cost) << 32 | uint32_t(cell);
        else key = {cost, cell};
        buckets[bucket(key)].push_back(key);
        ++count;
    }
    Entry pop() {
        if (buckets[0].empty()) {
            std::size_t index = 1;
            while (buckets[index].empty()) ++index;
            auto &keys = buckets[index];
            last = *std::min_element(keys.begin(), keys.end());
            for (Key key : keys) buckets[bucket(key)].push_back(key);
            keys.clear();
        }
        buckets[0].pop_back();
        --count;
        if constexpr (compact) return {Cost(last >> 32), int(uint32_t(last))};
        else return last;
    }
};

// Nearby searches revisit the same X runs. Cache their pages. The unordered_map
// retains element addresses across a rehash. Both containers die with the search.
template <typename Cost>
class BodyWaterRoutes {
    struct Route { Cost cost = 0; int component = -1; };
    using Page = std::array<Route, 64>;
    struct Cached { int id = -1; Page *page = nullptr; };
    std::array<Cached, 256> recent;
    std::unordered_map<int, Page> pages;

public:
    BodyWaterRoutes() = default;
    BodyWaterRoutes(const BodyWaterRoutes &) = delete;
    BodyWaterRoutes &operator=(const BodyWaterRoutes &) = delete;

    Route &operator[](int cell) {
        const int id = cell / 64;
        Cached &entry = recent[(id ^ (id >> 8) ^ (id >> 16)) & 255];
        if (entry.id != id) entry = {id, &pages.try_emplace(id).first->second};
        return (*entry.page)[cell % 64];
    }
};

} // namespace somevoxel::detail
