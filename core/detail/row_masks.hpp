#pragma once

#include "paged_field.hpp"

#include <algorithm>
#include <cstdint>
#include <type_traits>

namespace somevoxel {

// Each byte covers eight X cells. A water-head worker reads eight contiguous
// Z lines at once, so pages end at those band boundaries.
template <size_t Length, size_t BandSize, bool Paged, size_t Growth = 0>
class RowMasks {
    using Pages = PagedField<uint8_t, Length, true, BandSize>;
    std::conditional_t<Paged, Pages, std::vector<uint8_t>> storage;

public:
    RowMasks() {
        if constexpr (!Paged && !Growth) storage.resize(Length);
    }

    size_t size() const {
        if constexpr (Paged) return Length;
        else return storage.size();
    }

    size_t bytes() const {
        if constexpr (Paged) return storage.bytes();
        else return storage.capacity();
    }

    void clear() {
        if constexpr (Paged || Growth) storage.clear();
        else std::fill(storage.begin(), storage.end(), uint8_t{});
    }

    uint8_t operator[](size_t index) const {
        if constexpr (Paged) return storage.get(index);
        else return storage[index];
    }

    // Callers stay within one band and may skip an absent band entirely.
    const uint8_t *band_data(size_t index) const {
        if constexpr (Paged) return storage.page_data(index);
        else return storage.data() + index;
    }

    // Returns whether the row changed between empty and occupied.
    bool set_bit(size_t index, uint8_t bit, bool enabled) {
        if constexpr (!Paged && Growth) {
            if (index >= storage.size())
                storage.resize(std::min((index / Growth + 1) * Growth, Length));
        }
        const uint8_t before = (*this)[index];
        const uint8_t after = enabled ? uint8_t(before | bit) : uint8_t(before & ~bit);
        if constexpr (Paged) {
            if (before != after) storage.set(index, after);
        } else storage[index] = after;
        return (before == 0) != (after == 0);
    }
};

} // namespace somevoxel
