// Sand IDs retain their public order. A densely occupied centimeter scene stores
// the complete mutable record at the grain's current voxel so that contacts can
// read the adjacent velocity without following an occupant-to-record pointer.
class SandRecords {
public:
    struct Presentation {
        int position, previous;
        uint32_t moved;
    };
    static_assert(sizeof(Presentation) == 12);

private:
    static Presentation presentation_of(const Grain &grain) {
        return {grain.position, grain.previous, grain.moved};
    }

    static constexpr size_t cells = 128;
    using Page = std::array<Grain, cells>;
    std::vector<Grain> linear;
    std::vector<int> positions;
    std::vector<int> previous_positions;
    uint32_t presentation_tick = 0;

    int presented_previous(const Grain &grain) const {
        return grain.moved == presentation_tick ? grain.previous : grain.position;
    }
    std::vector<std::unique_ptr<Page>> pages;
    std::vector<int> residents;
    size_t reclaim_cursor = 0;

    static uint64_t linear_bytes(size_t count) {
        return uint64_t(count) * sizeof(Grain);
    }

    void return_to_linear() {
        std::vector<Grain> restored;
        restored.reserve(positions.size());
        for (int position : positions) restored.push_back(slot(position));
        SandRecords replacement;
        replacement.linear.swap(restored);
        swap(replacement);
    }

public:
    using value_type = Grain;
    bool spatial() const {
        if constexpr (refinement < 18 || sizeof(size_t) < 8) return false;
        return !pages.empty();
    }
    size_t size() const { return spatial() ? positions.size() : linear.size(); }
    size_t capacity() const { return spatial() ? positions.capacity() : linear.capacity(); }
    bool empty() const { return size() == 0; }
    size_t bytes() const {
        return linear.capacity() * sizeof(Grain) + (positions.capacity() + previous_positions.capacity()) * sizeof(int)
            + pages.capacity() * sizeof(std::unique_ptr<Page>) + residents.capacity() * sizeof(int)
            + residents.size() * sizeof(Page);
    }
    void swap(SandRecords &other) {
        linear.swap(other.linear);
        positions.swap(other.positions);
        previous_positions.swap(other.previous_positions);
        std::swap(presentation_tick, other.presentation_tick);
        pages.swap(other.pages);
        residents.swap(other.residents);
        std::swap(reclaim_cursor, other.reclaim_cursor);
    }
    void clear() {
        if (spatial()) SandRecords().swap(*this);
        else linear.clear();
        presentation_tick = 0;
    }
    void reserve(size_t count) { linear.reserve(count); }

    void ensure(int position) {
        const size_t index = size_t(position) / cells;
        if (!pages[index]) {
            auto page = std::make_unique<Page>();
            residents.push_back(int(index));
            pages[index] = std::move(page);
        }
    }
    Grain &slot(int position) { return (*pages[size_t(position) / cells])[position % cells]; }
    const Grain &slot(int position) const { return (*pages[size_t(position) / cells])[position % cells]; }

    void enable() {
        if constexpr (refinement < 18 || sizeof(size_t) < 8) return;
        if (linear.size() < 65536) return;
        // load_boxes creates sand records in increasing flat position.
        int previous = -1;
        size_t count = 0;
        for (const auto &grain : linear) {
            const int page = int(size_t(grain.position) / cells);
            if (page != previous) { ++count; previous = page; }
        }
        // Accept the optional layout only when its complete directory and occupied
        // pages fit in 2.25 times the linear record payload.
        const size_t directory = (size_t(nx) * ny * nz + cells - 1) / cells;
        if (directory * sizeof(std::unique_ptr<Page>) + count * (sizeof(Page) + sizeof(int))
                + linear.size() * 2 * sizeof(int) > linear_bytes(linear.size()) * 9 / 4) return;
        // Leave the live array complete until all optional storage is ready.
        try {
            SandRecords candidate;
            candidate.pages.resize(directory);
            candidate.positions.reserve(linear.size());
            candidate.previous_positions.reserve(linear.size());
            candidate.presentation_tick = presentation_tick;
            candidate.residents.reserve(count);
            for (const auto &grain : linear) candidate.push_back(grain);
            swap(candidate);
        } catch (const std::bad_alloc &) {
            // The original linear inventory is still complete.
        }
    }
    int position_at(size_t id) const { return spatial() ? positions[id] : linear[id].position; }
    Presentation presentation_at(size_t id) const {
        return spatial() ? Presentation{positions[id], previous_positions[id], presentation_tick} : presentation_of(linear[id]);
    }
    void copy_presentation(int32_t *current, int32_t *previous, uint32_t tick) const {
        if (spatial()) {
            std::copy(positions.begin(), positions.end(), current);
            const auto &history = presentation_tick == tick ? previous_positions : positions;
            std::copy(history.begin(), history.end(), previous);
            return;
        }
        for (size_t id = 0; id < linear.size(); ++id) {
            const Grain &grain = linear[id];
            current[id] = grain.position;
            previous[id] = grain.moved == tick ? grain.previous : grain.position;
        }
    }
    // A grain interpolates from its position at the start of the current tick.
    // Ordinary moves only update the current ID slot, even on a second crossed face.
    void begin_tick(uint32_t tick) {
        if (spatial()) {
            std::copy(positions.begin(), positions.end(), previous_positions.begin());
            presentation_tick = tick;
        }
    }
    // Reactions may replace a newly born grain with an existing material's
    // motion at the same cell. Its render history comes from that material.
    void replace_motion(size_t id, const Grain &grain) {
        if (spatial()) {
            slot(positions[id]) = grain;
            previous_positions[id] = presented_previous(grain);
        } else linear[id] = grain;
    }
    Grain &operator[](size_t id) { return spatial() ? slot(positions[id]) : linear[id]; }
    const Grain &operator[](size_t id) const { return spatial() ? slot(positions[id]) : linear[id]; }
    void push_back(Grain grain) {
        if (spatial()) {
            ensure(grain.position);
            // Reserve both columns before adding an ID so a failed allocation
            // cannot leave the stable arrays with different lengths.
            if (positions.size() == positions.capacity())
                positions.reserve(std::max<size_t>(1, positions.size() * 2));
            if (previous_positions.capacity() < positions.capacity())
                previous_positions.reserve(positions.capacity());
            positions.push_back(grain.position);
            previous_positions.push_back(presented_previous(grain));
            slot(grain.position) = grain;
        } else linear.push_back(grain);
    }
    void pop_back() {
        if (spatial()) {
            positions.pop_back();
            previous_positions.pop_back();
        } else linear.pop_back();
    }
    void replace_by_last(int id, int last) {
        if (spatial()) {
            positions[id] = positions[last];
            previous_positions[id] = previous_positions[last];
        } else linear[id] = linear[last];
    }
    void relocate(int id, int from, int to) {
        if (spatial()) {
            slot(to) = slot(from);
            positions[id] = to;
        }
    }
    // The dry workers are joined before reclamation. A move can retain
    // its source record until all collision and occupancy work is complete.
    template <typename Vacant>
    void reclaim(Vacant vacant) {
        if (!spatial()) return;
        // Recheck every resident page only when the moving inventory exceeds
        // the steady-state allowance. A scattered scene then reverts to its
        // compact ID array without waiting to scan the whole logical map.
        const bool over = bytes() > linear_bytes(size()) * 3;
        const size_t checks = over ? residents.size() : std::min<size_t>(32, residents.size());
        if (over) reclaim_cursor = 0;
        for (size_t i = 0; i < checks && !residents.empty(); ++i) {
            if (reclaim_cursor >= residents.size()) reclaim_cursor = 0;
            const int page = residents[reclaim_cursor];
            const int first = int(size_t(page) * cells);
            const int end = int(std::min(size_t(first) + cells, size_t(nx) * ny * nz));
            if (vacant(first, end)) {
                pages[page].reset();
                residents[reclaim_cursor] = residents.back();
                residents.pop_back();
            } else ++reclaim_cursor;
        }
        if (over && bytes() > linear_bytes(size()) * 3) {
            try {
                return_to_linear();
            } catch (const std::bad_alloc &) {
                // The spatial inventory is complete. Retry on the next step.
            }
        }
    }

    struct Iterator {
        const SandRecords &records;
        size_t id;
        const Grain &operator*() const { return records[id]; }
        bool operator!=(const Iterator &other) const { return id != other.id; }
        void operator++() { ++id; }
    };
    Iterator begin() const { return {*this, 0}; }
    Iterator end() const { return {*this, size()}; }
};
