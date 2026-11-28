#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <memory>
#include <utility>
#include <vector>

namespace somevoxel::detail {

// Keep the flat x/z/y indices used by the solver, particle handles and renderer.
// A read always returns a const reference, including in non-const World methods.
template <class Value, size_t Cells, bool Paged>
class VoxelGrid;

template <class Value, size_t Cells>
class VoxelGrid<Value, Cells, false> {
    std::vector<Value> cells = std::vector<Value>(Cells);

public:
    static constexpr size_t size() { return Cells; }
    size_t bytes() const { return cells.capacity() * sizeof(Value); }
    const Value *resident_data(size_t i) const { return cells.data() + i; }
    const Value &operator[](size_t i) const { return cells[i]; }
    Value &edit(size_t i) { return cells[i]; }
    void reset() { std::fill(cells.begin(), cells.end(), Value{}); }
    void fill(size_t first, size_t end, Value value) {
        std::fill(cells.begin() + first, cells.begin() + end, value);
    }
    void compact_layout() {}
    template <class Vacant>
    void reclaim_vacant(size_t, Vacant) {}
    size_t uniform_end(size_t i) const { return i + 1; }
    template <class Apply>
    void for_each_stored(Apply apply) {
        for (auto &cell : cells) apply(cell);
    }
};

template <class Value, size_t Cells>
class VoxelGrid<Value, Cells, true> {
    static constexpr size_t width = 256, fanout = 256, region_width = width * fanout;
    using Block = std::array<Value, width>;
    struct Page {
        std::unique_ptr<Block> cells;
        Value uniform{};
        size_t resident_slot = 0;
    };
    using Directory = std::array<Page, fanout>;
    struct Region {
        std::unique_ptr<Directory> pages;
        Value uniform{};
    };
    std::vector<Region> regions = std::vector<Region>((Cells + region_width - 1) / region_width);
    std::vector<size_t> resident_pages;
    size_t directories = 0, reclaim_cursor = 0;

    Directory &directory(Region &region) {
        if (!region.pages) {
            region.pages = std::make_unique<Directory>();
            for (auto &page : *region.pages) page.uniform = region.uniform;
            ++directories;
        }
        return *region.pages;
    }
    Page &resident(size_t page_id) { return (*regions[page_id / fanout].pages)[page_id % fanout]; }
    Block &expand(Page &page, size_t page_id) {
        if (!page.cells) {
            auto cells = std::make_unique<Block>();
            cells->fill(page.uniform);
            page.resident_slot = resident_pages.size();
            resident_pages.push_back(page_id);
            page.cells = std::move(cells);
        }
        return *page.cells;
    }
    void collapse(Page &page, Value value) {
        if (page.cells) {
            const size_t moved = resident_pages.back();
            resident_pages[page.resident_slot] = moved;
            resident(moved).resident_slot = page.resident_slot;
            resident_pages.pop_back();
            page.cells.reset();
        }
        page.uniform = value;
    }
    void collapse(Region &region, Value value) {
        if (region.pages) {
            for (auto &page : *region.pages)
                if (page.cells) collapse(page, value);
            region.pages.reset();
            --directories;
        }
        region.uniform = value;
    }
    void merge_directory(size_t index) {
        Region &region = regions[index];
        auto &pages = *region.pages;
        const Value value = pages.front().uniform;
        const size_t count = std::min(fanout, (Cells - index * region_width + width - 1) / width);
        if (std::all_of(pages.begin(), pages.begin() + count, [&](const Page &p) { return !p.cells && p.uniform == value; }))
            collapse(region, value);
    }

public:
    static constexpr size_t size() { return Cells; }
    size_t bytes() const {
        return regions.capacity() * sizeof(Region) + directories * sizeof(Directory) +
            resident_pages.capacity() * sizeof(size_t) + resident_pages.size() * sizeof(Block);
    }
    // Contiguous through the end of this page. Uniform pages have no resident span.
    const Value *resident_data(size_t i) const {
        const Region &region = regions[i / region_width];
        if (!region.pages) return nullptr;
        const Page &page = (*region.pages)[i / width % fanout];
        return page.cells ? page.cells->data() + i % width : nullptr;
    }
    const Value &operator[](size_t i) const {
        const Region &region = regions[i / region_width];
        if (!region.pages) return region.uniform;
        const Page &page = (*region.pages)[i / width % fanout];
        return page.cells ? (*page.cells)[i % width] : page.uniform;
    }
    // An already materialized page has no metadata writes on this path. Worker
    // threads can edit disjoint cells after the caller prepares their pages.
    Value &edit(size_t i) {
        Page &page = directory(regions[i / region_width])[i / width % fanout];
        return expand(page, i / width)[i % width];
    }
    void reset() {
        for (auto &region : regions) {
            region.pages.reset();
            region.uniform = {};
        }
        std::vector<size_t>().swap(resident_pages);
        directories = reclaim_cursor = 0;
    }
    void fill(size_t first, size_t end, Value value) {
        while (first < end) {
            Region &region = regions[first / region_width];
            const size_t region_end = std::min(Cells, (first / region_width + 1) * region_width);
            if (first % region_width == 0 && end >= region_end) {
                collapse(region, value);
                first = region_end;
            } else if (!region.pages && region.uniform == value) {
                first = std::min(end, region_end);
            } else {
                auto &pages = directory(region);
                const size_t limit = std::min(end, region_end);
                while (first < limit) {
                    Page &page = pages[first / width % fanout];
                    const size_t page_end = std::min(Cells, (first / width + 1) * width);
                    const size_t stop = std::min(limit, page_end);
                    if (first % width == 0 && stop == page_end) collapse(page, value);
                    else if (page.cells || !(page.uniform == value)) {
                        auto &block = expand(page, first / width);
                        std::fill_n(block.begin() + first % width, stop - first, value);
                    }
                    first = stop;
                }
            }
        }
    }
    // Coalesce partial box writes after loading, including an entire uniform region.
    void compact_layout() {
        for (size_t i = 0; i < regions.size(); ++i) {
            auto &region = regions[i];
            if (!region.pages) continue;
            auto &pages = *region.pages;
            for (size_t j = 0; j < pages.size(); ++j) {
                auto &page = pages[j];
                if (!page.cells) continue;
                const auto &block = *page.cells;
                const size_t length = std::min(width, Cells - (i * fanout + j) * width);
                if (std::all_of(block.begin() + 1, block.begin() + length, [&](const Value &v) { return v == block[0]; }))
                    collapse(page, block[0]);
            }
            merge_directory(i);
        }
        if (resident_pages.empty()) std::vector<size_t>().swap(resident_pages);
    }
    // Called between simulation steps. The predicate decides which obsolete
    // values may be represented by a default cell (including last tick's stamp).
    template <class Vacant>
    void reclaim_vacant(size_t budget, Vacant vacant) {
        const size_t checks = std::min(budget, resident_pages.size());
        for (size_t i = 0; i < checks && !resident_pages.empty(); ++i) {
            if (reclaim_cursor >= resident_pages.size()) reclaim_cursor = 0;
            const size_t id = resident_pages[reclaim_cursor];
            Page &page = resident(id);
            if (std::all_of(page.cells->begin(), page.cells->end(), vacant)) {
                collapse(page, {});
                merge_directory(id / fanout);
            } else ++reclaim_cursor;
        }
    }
    size_t uniform_end(size_t i) const {
        const Region &region = regions[i / region_width];
        if (!region.pages) return std::min(Cells, (i / region_width + 1) * region_width);
        return (*region.pages)[i / width % fanout].cells ? i + 1 : std::min(Cells, (i / width + 1) * width);
    }
    template <class Apply>
    void for_each_stored(Apply apply) {
        for (auto &region : regions) {
            if (!region.pages) {
                apply(region.uniform);
                continue;
            }
            for (auto &page : *region.pages) {
                if (page.cells) {
                    for (auto &cell : *page.cells) apply(cell);
                } else apply(page.uniform);
            }
        }
    }
};

} // namespace somevoxel::detail
