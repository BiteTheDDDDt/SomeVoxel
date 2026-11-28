#include "core/world.hpp"
#include <cmath>
#include <iostream>

static bool sparse_row_masks() {
    constexpr int width = 24, height = 4, depth = 24;
    constexpr int band = 8 * (width / 8), rows = width * height * depth / 8;
    somevoxel::RowMasks<rows, band, true> masks;
    if (masks.bytes() || masks[rows - 1] || masks.band_data(rows - 1)) return false;
    if (!masks.set_bit(band - 1, 1, true) || masks.set_bit(band - 1, 2, true)) return false;
    const size_t one_band = masks.bytes();
    if (masks.set_bit(band - 1, 1, false) || masks[band - 1] != 2) return false;
    if (!masks.set_bit(band, 4, true) || masks.bytes() <= one_band) return false;
    if (!masks.set_bit(band - 1, 2, false) || masks.band_data(band - 1) || masks.bytes() != one_band) return false;
    masks.clear();
    if (masks[band] || masks.band_data(band)) return false;

#ifdef SOMEVOXEL_PARALLEL_WATER_WORKERS
    const int first = width * 7 + 23; // Last X, immediately before the Z-band boundary.
    const int across = first + width;
    const int higher = across + width * depth;
    const int isolated = width * height * depth - 1;
    for (int cell : {first, across, higher, isolated}) masks.set_bit(cell / 8, uint8_t(1u << (cell % 8)), true);
    somevoxel::WaterSpans<width, height, depth> solver(2);
    std::vector<int> heads(width * height * depth);
    const std::unordered_map<int, int> moving;
    solver.rebuild_rows(masks, moving, height, [&](int cell, int head) { heads[cell] = head; });
    if (heads[first] != 2 || heads[across] != 2 || heads[higher] != 2 || heads[isolated] != height ||
            std::count_if(heads.begin(), heads.end(), [](int head) { return head != 0; }) != 4) return false;
    // The cropped box spans absent bands and starts partway through an X line.
    const auto accelerate = [&](const std::vector<uint8_t> &input, int w, int h, int d,
                                std::vector<uint8_t> &output) {
        if (w != 1 || h != height || d != depth - 7) return false;
        std::vector<uint8_t> expected(input.size(), 0);
        output.assign(w * h * d, 0);
        for (int cell : {first, across, higher, isolated}) {
            const int row = cell / (width * depth) * d + cell / width % depth - 7;
            expected[row] = uint8_t(1u << (cell % 8));
            output[row] = uint8_t(heads[cell]);
        }
        return expected == input;
    };
    std::vector<int> published(heads.size());
    if (!solver.try_accelerated_rows(masks, moving, height, accelerate,
            [&](int cell, int head) { published[cell] = head; }) || published != heads) return false;
#endif
    return true;
}

static bool water_head_selection() {
    const auto check = [](bool faster_gpu) {
        somevoxel::detail::BackendTiming selector;
        const int cpu = faster_gpu ? 400 : 100, gpu = faster_gpu ? 100 : 400;
        for (int run = 0; run < 8; ++run) {
            const bool device = selector.use_alternative(1000, 100, 0);
            if (device != bool(run & 1)) return false;
            // Cold-start cost and an isolated outlier cannot pick the winner.
            selector.measured(run < 2 || run == 6 || run == 7 ? 5000 : (device ? gpu : cpu));
        }
        for (int run = 0; run < 16; ++run) {
            if (selector.use_alternative(1000, 100, 0) != faster_gpu) return false;
            selector.measured(1);
        }
        if (selector.use_alternative(2200, 100, 0)) return false;
        selector.measured(cpu);
        if (!selector.use_alternative(2200, 100, 0)) return false;
        selector.reject_alternative();
        for (int run = 0; run < 96; ++run) {
            if (selector.use_alternative(2200, 100, 0)) return false;
            selector.measured(cpu);
        }
        if (selector.use_alternative(2200, 100, 0)) return false;
        selector.measured(cpu);
        return selector.use_alternative(2200, 100, 0);
    };
    return check(true) && check(false);
}

static bool passive_water_sweep(somevoxel::World &world) {
    using somevoxel::Vec3;
    using somevoxel::World;
    // The reservoir touches the world floor and two horizontal boundaries.
    // Draining across x=24 exposes cells within an X row and across chunks.
    const int32_t layout[] = {0, 0, 0, 24, 16, 24, World::Water,
        36, 0, 0, 37, 20, 25, World::Stone, 0, 0, 24, 36, 20, 25, World::Stone,
        12, 16, 8, 16, 18, 12, World::Sand};
    const float scale = world.status().cell_size;
    std::vector<uint8_t> expected;
    for (bool passive : {false, true}) {
        if (!world.load_boxes(layout, std::size(layout))) return false;
        // A distant field selects the individual-parcel sweep without exerting
        // force anywhere in this tank. Replay exactly the same initial state.
        world.set_water_field(Vec3(10.f, 2.f, 8.f), !passive);
        size_t index = 0;
        for (int tick = 0; tick < 16; ++tick) {
            world.step();
            for (int y = 0; y < 20; ++y)
                for (int z = 0; z < 25; ++z)
                    for (int x = 0; x < 37; ++x, ++index) {
                        const auto kind = uint8_t(world.sample(Vec3(x + .5f, y + .5f, z + .5f) * scale));
                        if (!passive) expected.push_back(kind);
                        else if (kind != expected[index]) return false;
                    }
        }
    }
    return true;
}

static bool communicating_vessels(somevoxel::World &world) {
    using somevoxel::World;
    const int stone = World::Stone, water = World::Water;
    const int32_t layout[] = {
        0, 0, 0, 208, 4, 144, stone,
        59, 4, 49, 60, 24, 57, stone,
        73, 4, 49, 74, 24, 57, stone,
        60, 4, 49, 73, 24, 50, stone,
        60, 4, 56, 73, 24, 57, stone,
        66, 4, 50, 67, 24, 56, stone,
        60, 4, 50, 66, 20, 56, water,
        // A separate reservoir keeps the fixture large enough for the
        // packed pressure preflight and must keep its original inventory.
        128, 4, 64, 129, 24, 129, stone,
        193, 4, 64, 194, 24, 129, stone,
        129, 4, 64, 193, 24, 65, stone,
        129, 4, 128, 193, 24, 129, stone,
        129, 4, 65, 193, 18, 128, water,
    };
    if (!world.load_boxes(layout, std::size(layout))) return false;
    const auto start = world.status();
    const auto chamber_volume = [&](int bottom) {
        return world.range_count(water, {67, bottom, 50}, {73, 24, 56});
    };
    for (int i = 0; i < 16; ++i) world.step();
    if (chamber_volume(4) != 0 || world.status().water_volume != start.water_volume) return false;
    const float pitch = start.cell_size;
    if (world.carve({66.f * pitch, 4.5f * pitch, 52.5f * pitch}, 0.92f * pitch) != 1) return false;
    for (int i = 0; i < 480; ++i) world.step();
    return chamber_volume(9) > 0 && world.status().water_volume == start.water_volume &&
        world.range_count(water, {129, 4, 65}, {193, 24, 128}) == 64 * 14 * 63;
}

static bool loaded_sand_fractures(somevoxel::World &world) {
    using somevoxel::World;
    const int32_t layout[] = {
        0, 0, 0, 140, 4, 140, World::Stone,
        70, 4, 48, 72, 32, 72, World::Stone,
    };
    if (!world.load_boxes(layout, std::size(layout))) return false;
    const float pitch = world.status().cell_size;
    const float mass = World::packed_particle_mass(2);
    // A two-cell projectile needs more than 22.7 m/s to break against stone at 1 cm.
    const auto id = world.spawn_packed_particle({52.f * pitch, 15.f * pitch, 60.f * pitch},
        2, {mass * 24.f, 0.f, 0.f});
    if (!id) return false;
    const auto before = world.status();
    for (int i = 0; i < 24; ++i) world.step();
    const auto after = world.status();
    return !world.packed_particle_state(id) && after.sand == 8 &&
        after.sand_mass == before.sand_mass && after.sand_volume == before.sand_volume;
}

static bool loaded_sand_compacts(somevoxel::World &world) {
    using somevoxel::World;
    const int32_t layout[] = {
        0, 0, 0, 120, 4, 120, World::Stone,
        60, 4, 60, 62, 6, 62, World::Sand,
        62, 4, 60, 63, 6, 61, World::Sand,
        63, 4, 59, 66, 9, 64, World::Stone,
        59, 4, 59, 63, 7, 60, World::Stone,
        59, 4, 62, 63, 7, 63, World::Stone,
    };
    const float pitch = world.status().cell_size;
    const float mass = World::packed_particle_mass(2);
    for (const bool strong : {false, true}) {
        if (!world.load_boxes(layout, std::size(layout))) return false;
        const float speed = strong ? 22.f : 2.f;
        // Launch one cell above the floor so the first impact tests the stated speeds.
        if (!world.spawn_packed_particle({58.5f * pitch, 6.f * pitch, 61.f * pitch},
                2, {mass * speed, 0.f, 0.f})) return false;
        const auto before = world.status();
        world.step();
        const auto after = world.status();
        if (after.sand_mass != before.sand_mass || after.packed_sand_blocks != int(strong) ||
                after.sand_volume != before.sand_volume - 2 * int(strong)) return false;
    }
    return true;
}

static bool pressure_api(somevoxel::World &world) {
    using somevoxel::Vec3;
    using somevoxel::World;
    const int32_t shell[] = {
        53, 7, 53, 59, 13, 59, World::Stone,
        54, 8, 54, 56, 10, 56, World::Sand,
        56, 8, 54, 57, 10, 55, World::Sand,
    };
    const Vec3 point = Vec3(55.f, 9.f, 55.f) * world.status().cell_size;
    for (const bool sealed : {false, true}) {
        const auto *layout = shell + (sealed ? 0 : 7);
        if (!world.load_boxes(layout, std::size(shell) - (layout - shell))) return false;
        const auto initial = world.status();
        if (!world.queue_sand_pressure(point, 0.14f, 1000.f)) return false;
        world.step();
        if (world.status().packed_sand_blocks != 0) return false;
        if (!world.queue_sand_pressure(point, 0.14f, 10000000.f) ||
                world.status().packed_sand_blocks != 0) return false;
        world.step();
        const auto after = world.status();
        if (after.sand_mass != initial.sand_mass || after.packed_sand_blocks != (sealed ? 0 : 1)) return false;
    }
    return true;
}

static bool water_recruitment_locality(somevoxel::World &world) {
    using somevoxel::Vec3;
    using somevoxel::World;
    const int32_t layout[] = {
        44, 28, 44, 52, 32, 52, World::Water,
        120, 12, 118, 146, 29, 143, World::Water,
    };
    if (!world.load_boxes(layout, std::size(layout))) return false;
    const auto before = world.status();
    const float pitch = before.cell_size;
    // The nearby parcel is within reach of the handle, far from the tip.
    const Vec3 handle = Vec3(41.f, 30.f, 48.f) * pitch;
    const Vec3 tip = Vec3(104.f, 30.f, 48.f) * pitch;
    world.set_sand_sweep_profiling(true);
    world.set_particle_form(tip, {1.f, 0.f, 0.f}, World::Water, 3, 0.36f, 1.f, handle);
    world.step();
    const auto scanned = world.sand_sweep_stats().water_form_scanned;
    world.set_sand_sweep_profiling(false);
    return world.particle_form_count() >= 10 && scanned > 0 && scanned < before.water_volume / 4 &&
        world.status().water_volume == before.water_volume;
}

static bool sand_locality(somevoxel::World &world) {
    using somevoxel::Vec3;
    using somevoxel::World;
    const int32_t layout[] = {
        0, 0, 0, 130, 8, 130, World::Stone,
        24, 8, 24, 48, 32, 48, World::Sand,
        88, 23, 89, 94, 29, 95, World::Sand,
    };
    if (!world.load_boxes(layout, std::size(layout))) return false;
    const auto initial = world.status();
    world.set_sand_sweep_profiling(true);
    world.step();
    if (world.sand_sweep_stats().settled_skipped == 0) return false;

    const float pitch = initial.cell_size;
    const Vec3 focus = Vec3(91.f, 30.f, 92.f) * pitch;
    world.set_cast_profile(1.f, 1.f);
    world.set_particle_form(focus, {1.f, 0.f, 0.f}, World::Sand, 1, 2.4f, 1.f);
    world.step();
    const auto recruit = world.sand_sweep_stats().form_scanned;
    if (recruit <= 0 || recruit >= initial.sand || world.particle_form_count() != 120) return false;
    world.set_particle_form(focus, {1.f, 0.f, 0.f}, World::Sand, 0, 2.4f, 1.f);

    const Vec3 buried = Vec3(36.5f, 20.5f, 36.5f) * pitch;
    world.set_cast_profile(0.1f, 1.f);
    world.set_field(buried, true);
    world.step();
    const auto sweep = world.sand_sweep_stats();
    const bool valid = sweep.settled_skipped == 0 && sweep.integrated > 0 && world.status().sand_mass == initial.sand_mass;
    world.set_sand_sweep_profiling(false);
    return valid;
}

static bool sustained_compression(somevoxel::World &world) {
    using somevoxel::Vec3;
    using somevoxel::World;
    const int32_t layout[] = {
        0, 0, 0, 130, 4, 130, World::Stone,
        53, 4, 53, 66, 12, 66, World::Sand,
        66, 4, 51, 68, 16, 68, World::Stone,
        53, 4, 51, 66, 15, 53, World::Stone,
        53, 4, 66, 66, 15, 68, World::Stone,
    };
    const Vec3 focus = Vec3(65.5f, 8.5f, 59.5f) * world.status().cell_size;
    for (const bool form : {false, true}) {
        for (const bool strong : {false, true}) {
            if (!world.load_boxes(layout, std::size(layout))) return false;
            const auto initial = world.status();
            const float strength = strong ? 5.f : 0.1f;
            world.set_cast_profile(1.f, strength);
            if (form) world.set_particle_form(focus, {1.f, 0.f, 0.f}, World::Sand, 1, 0.72f, strength);
            else world.set_field(focus, true);
            world.set_charge_gather(1.f);
            bool compacted = false;
            for (int i = 0; i < 180; ++i) {
                world.step();
                const auto state = world.status();
                if (state.sand_mass != initial.sand_mass) return false;
                if (state.packed_sand_blocks > 0 && state.sand_volume < initial.sand_volume) {
                    if (i < 8) return false;
                    compacted = true;
                    break;
                }
            }
            if (compacted != strong) return false;
        }
    }
    return true;
}

static bool packed_sand_forms(somevoxel::World &world) {
    using somevoxel::Vec3;
    using somevoxel::World;
    const int32_t floor[] = {0, 0, 0, 120, 4, 120, World::Stone};
    for (int extent : {2, 4, 8}) {
        if (!world.load_boxes(floor, std::size(floor))) return false;
        const Vec3 source(3.f, 1.5f, 3.f);
        const auto handle = world.spawn_packed_particle(source, extent);
        if (!handle) return false;
        const auto initial = world.packed_particle_state(handle);
        world.set_particle_form(source, {1, 0, 0}, World::Sand, 1, 2.4f, 4.f);
        world.step();
        if (world.particle_form_count() != 1) return false;
        world.set_particle_form(source + Vec3(0, 0.65f, 0), {1, 0, 0}, World::Sand, 1, 2.4f, 4.f);
        for (int tick = 0; tick < 42; ++tick) world.step();
        const auto held = world.packed_particle_state(handle);
        const auto preview = world.particle_form_throw(1.f, 1.f);
        if (!held || held->position.y < initial->position.y + 0.09f || preview.blocks != 1 || preview.count != 1 ||
                std::abs(preview.mass - World::packed_particle_mass(extent)) > 0.0001f) return false;
        if (world.launch_particle_form({1, 0, 0}, 1.f, 1.f) != 1 ||
                world.packed_particle_state(handle)->velocity.x <= held->velocity.x) return false;
    }

    const int32_t pile[] = {
        0, 0, 0, 120, 4, 120, World::Stone,
        60, 4, 60, 62, 6, 62, World::Sand,
        62, 4, 60, 63, 6, 61, World::Sand,
    };
    if (!world.load_boxes(pile, std::size(pile))) return false;
    const float cell_size = world.status().cell_size;
    const Vec3 center = Vec3(61, 5, 61) * cell_size;
    world.set_particle_form(center, {1, 0, 0}, World::Sand, 1, 1.4f, 2.f);
    world.step();
    const auto before = world.particle_form_throw();
    if (before.count != 10 || !world.queue_sand_pressure(center, 0.14f, 10000000.f)) return false;
    if (world.status().packed_sand_blocks != 0) return false;
    world.step();
    if (world.status().packed_sand_blocks != 1) return false;
    const auto packed = world.particle_form_throw();
    if (packed.count != 1 || packed.blocks != 1 || std::abs(packed.mass - before.mass) > 0.0001f) return false;
    // Impact work scales with cell_size³ * strength² and fracture work with cell_size².
    // Preserve their ratio for the same packed body as in the 4.5 cm fixture.
    const float impact_strength = std::sqrt(0.045f / cell_size);
    if (world.impact(center, 0.14f, impact_strength) != 1) return false;
    const auto loose = world.particle_form_throw();
    return loose.count == 10 && loose.blocks == 0 && std::abs(loose.mass - before.mass) <= 0.0001f;
}

static bool compression_below_focus(somevoxel::World &world) {
    using somevoxel::Vec3;
    using somevoxel::World;
    const int32_t layout[] = {
        0, 0, 0, 130, 4, 130, World::Stone,
        53, 4, 53, 66, 16, 66, World::Sand,
        66, 4, 51, 68, 20, 68, World::Stone,
        53, 4, 51, 66, 19, 53, World::Stone,
        53, 4, 66, 66, 19, 68, World::Stone,
    };
    const Vec3 focus = Vec3(62.5f, 10.f, 59.5f) * world.status().cell_size;
    for (const bool shaped : {false, true}) {
        if (!world.load_boxes(layout, std::size(layout))) return false;
        const auto initial = world.status();
        const float strength = shaped ? 3.f : 5.f;
        world.set_cast_profile(1.f, strength);
        if (shaped) world.set_particle_form(focus, {1, 0, 0}, World::Sand, 1, 1.5f, strength);
        else world.set_field(focus, true);
        world.set_charge_gather(1.f);
        bool below = false;
        for (int tick = 0; tick < 160; ++tick) {
            world.step();
            if (world.status().sand_mass != initial.sand_mass) return false;
            if (world.range_count(World::Gravel, {0, 0, 0}, {130, 10, 130}) >= 8) {
                below = true;
                break;
            }
        }
        if (!below) return false;
    }
    return true;
}

static bool sand_cast_strength(somevoxel::World &world) {
    using somevoxel::Vec3;
    using somevoxel::World;
    const int32_t layout[] = {60, 35, 60, 61, 36, 61, World::Sand};
    const float pitch = world.status().cell_size;
    const Vec3 source = Vec3(60.5f, 35.5f, 60.5f) * pitch;
    // Measure the approach before the strongest formed grain has settled at its target.
    const Vec3 focus = source + Vec3(0.2f, 0, 0);
    for (const bool shaped : {false, true}) {
        float previous_travel = 0.f;
        for (const float strength : {1.f, 5.f, 10.f}) {
            if (!world.load_boxes(layout, std::size(layout))) return false;
            world.set_cast_profile(1.f, strength);
            if (shaped) world.set_particle_form(focus, {0, 0, 1}, World::Sand, 1, 2.4f, strength);
            else world.set_field(focus, true);
            for (int tick = 0; tick < 3; ++tick) world.step();
            const auto state = shaped ? world.particle_form_throw() : world.free_sand_throw(focus);
            if (state.count != 1) return false;
            const float travel = state.position.x - source.x;
            if (strength > 1.f && travel <= previous_travel + 0.01f) return false;
            previous_travel = travel;
        }
    }
    return true;
}

static bool connected_stone_layout(somevoxel::World &world) {
    using somevoxel::Cell;
    using somevoxel::Vec3;
    using somevoxel::World;
    // The forward Z bridge joins an initially unsupported run to the pier.
    // The block one diagonal step beyond the bridge stays detached.
    const int32_t layout[] = {
        2, 0, 2, 3, 4, 3, World::Stone,
        8, 3, 2, 13, 4, 3, World::Stone,
        2, 3, 3, 13, 4, 4, World::Stone,
        12, 4, 2, 14, 5, 3, World::Stone,
        14, 4, 3, 16, 5, 4, World::Stone,
    };
    if (!world.load_boxes(layout, sizeof(layout) / sizeof(layout[0]))) return false;
    const float scale = world.status().cell_size;
    const auto at = [&](Cell p) { return world.sample((Vec3(p) + Vec3(0.5f, 0.5f, 0.5f)) * scale); };
    return at({2, 0, 2}) == World::Bedrock && at({8, 3, 2}) == World::Stone &&
        at({13, 4, 2}) == World::Stone && at({14, 4, 3}) == World::Rock;
}

template <typename Cost>
static bool water_frontier_order(Cost start) {
    using Entry = std::pair<Cost, int>;
    std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> ordered;
    somevoxel::detail::BodyWaterFrontier<Cost> radix;
    const auto insert = [&](Cost cost, int cell) {
        ordered.emplace(cost, cell);
        radix.emplace(cost, cell);
    };
    uint32_t seed = 7;
    const auto random_cell = [&]() {
        seed = seed * 1664525u + 1013904223u;
        return int(seed >> 1);
    };
    for (int i = 0; i < 1000; ++i) insert(start + i % 5, random_cell());
    for (int i = 0; !ordered.empty(); ++i) {
        const auto [cost, cell] = ordered.top();
        if (radix.empty() || radix.pop() != ordered.top()) return false;
        ordered.pop();
        if (i < 5000) {
            if (i % 3 == 0) insert(cost, cell | 31);
            else insert(cost + 1, random_cell());
        }
    }
    return radix.empty();
}

static bool moving_body_occupancy(somevoxel::World &world) {
    const int32_t wall[] = {21, 0, 11, 22, 12, 14, somevoxel::World::Stone};
    if (!world.load_boxes(wall, 7)) return false;
    const float s = world.status().cell_size;
    const auto point = [s](float x, float y, float z) { return somevoxel::Vec3(x, y, z) * s; };
    const float radius = 2.3f * s, height = 6.5f * s;
    if (!world.place_body(point(12.5f, 3, 12.5f), radius, height) ||
            !world.place_body(point(15.5f, 4, 12.5f), radius, height) ||
            world.place_body(point(20.5f, 4, 12.5f), radius, height)) return false;
    // Probe the vacated edge, the overlapping area and the newly occupied byte.
    if (!world.spawn_packed_particle(point(11, 6, 13), 2) ||
            world.spawn_packed_particle(point(14, 6, 13), 2) ||
            world.spawn_packed_particle(point(17, 6, 13), 2)) return false;
    world.remove_body();
    return world.spawn_packed_particle(point(17, 6, 13), 2) != 0;
}

static bool resident_handoff(somevoxel::World &world) {
    using somevoxel::World;
    const auto shape = World::dimensions();
    const int layer = shape.x * shape.z;
    const int32_t floor[] = {0, 0, 0, 12, 1, 12, World::Stone};
    const int32_t cells[] = {layer + shape.x * 4 + 4, -1, -1, layer + shape.x * 5 + 8};
    const int32_t kinds[] = {6, 6, 6, 2};
    const float motion[12] = {};
    if (!world.load_resident(floor, 7, cells, kinds, motion, motion, 4)) return false;
    const auto first = world.status();
    const float h = first.cell_size;
    const auto pool = somevoxel::Vec3(8.5f, 1.5f, 5.5f) * h;
    if (first.sand_mass != 3 || first.water != 1 || world.sample(pool) != World::Water) return false;
    const int32_t duplicate[] = {cells[0], cells[0]};
    const int32_t sand[] = {1, 1};
    return !world.load_resident(floor, 7, duplicate, sand, motion, motion, 2) &&
            world.status().sand_mass == first.sand_mass && world.sample(pool) == World::Water;
}

int main() {
    if (!sparse_row_masks()) {
        std::cerr << "Sparse row masks lost occupancy at a band boundary\n";
        return 1;
    }
    if (!water_head_selection()) {
        std::cerr << "Water head backend selection or GPU failure recovery failed\n";
        return 1;
    }
    using somevoxel::World;
    World world;
    if (!resident_handoff(world)) {
        std::cerr << "Resident handoff lost material or modified the world on failure\n";
        return 1;
    }
    if (!water_frontier_order<uint32_t>(0) || !water_frontier_order<uint64_t>(uint64_t(UINT32_MAX) - 2)) {
        std::cerr << "Water displacement candidates diverged from cost and cell order\n";
        return 1;
    }
    if (!moving_body_occupancy(world)) {
        std::cerr << "A moving or rejected body did not preserve occupancy across adjacent rows\n";
        return 1;
    }
    if (!connected_stone_layout(world)) {
        std::cerr << "Layout stone did not follow face connectivity to bedrock\n";
        return 1;
    }
    if (!passive_water_sweep(world)) {
        std::cerr << "Passive water diverged from the parcel sweep through an opening\n";
        return 1;
    }
    const int32_t floor[] = {0, 0, 0, 32, 1, 32, World::Stone};
    if (!world.load_boxes(floor, sizeof(floor) / sizeof(floor[0]))) return 1;
    const auto dry_grid = world.status().dense_grid_bytes;
    if (world.status().chunks != 0) {
        std::cerr << "Static floor scheduled empty chunks\n";
        return 1;
    }
    world.step();
    world.step();
    if (world.status().dense_grid_bytes != dry_grid) {
        std::cerr << "A dry step allocated liquid pressure storage\n";
        return 1;
    }
    const int32_t layout[] = {
        0, 0, 0, 32, 1, 32, World::Stone,
        4, 8, 4, 8, 12, 8, World::Sand,
        16, 8, 4, 20, 12, 8, World::Water,
    };
    if (!world.load_boxes(layout, sizeof(layout) / sizeof(layout[0]))) {
        std::cerr << "Could not load the test scene\n";
        return 1;
    }
    const auto initial = world.status();
    if (initial.chunks != 2) {
        std::cerr << "A sparse load should schedule its two occupied mobile chunks\n";
        return 1;
    }
    const int ticks = int(1.f / initial.step_seconds);
    for (int tick = 0; tick < ticks; ++tick) world.step();
    const auto current = world.status();
    const int falling_sand = world.range_count(World::Sand, {0, 1, 0}, {32, 8, 32});
    const int falling_water = world.range_count(World::Water, {0, 1, 0}, {32, 8, 32});
    if (initial.sand_mass != 64 || initial.water_volume != 64 ||
            current.sand_mass != initial.sand_mass || current.water_volume != initial.water_volume ||
            falling_sand == 0 || falling_water == 0) {
        std::cerr << "Gravity or material conservation failed\n";
        return 1;
    }
    std::cout << "SomeVoxel Core preserved sand and water after settling\n";

    constexpr int extent = 4;
    const float mass = World::packed_particle_mass(extent);
    const auto target = world.spawn_packed_particle({1.02f, 1.f, 0.45f}, extent);
    const auto projectile = world.spawn_packed_particle({0.55f, 1.f, 0.45f}, extent, {mass * 5.f, 0, 0});
    if (!target || !projectile || world.spawn_packed_particle({0.55f, 1.f, 0.45f}, extent) != 0) {
        std::cerr << "Packed particle insertion did not respect occupancy\n";
        return 1;
    }
    const auto before_contact = world.packed_particle_state(target);
    for (int tick = 0; tick < 24; ++tick) world.step();
    const auto after_contact = world.packed_particle_state(target);
    if (!before_contact || !after_contact || after_contact->position.x <= before_contact->position.x ||
            after_contact->velocity.x <= 0 || world.status().sand_mass != initial.sand_mass + 2 * 64) {
        std::cerr << "Packed particles did not transfer momentum or conserve material\n";
        return 1;
    }
    if (!world.load_boxes(layout, sizeof(layout) / sizeof(layout[0])) || world.packed_particle_state(target)) {
        std::cerr << "A world reload must invalidate packed particle handles\n";
        return 1;
    }
    std::cout << "Tracked packed particles transferred momentum and conserved material\n";
    if (!communicating_vessels(world)) {
        std::cerr << "Opening a pressure gate failed to raise the water level or changed the total volume\n";
        return 1;
    }
    std::cout << "Communicating vessels conserved water and raised the receiving chamber\n";
    if (!loaded_sand_fractures(world)) {
        std::cerr << "A packed body failed to fracture from contact or lost mass\n";
        return 1;
    }
    std::cout << "A contact fractured a packed projectile and conserved its sand\n";
    if (!loaded_sand_compacts(world)) {
        std::cerr << "Compaction did not distinguish weak and strong contact loads\n";
        return 1;
    }
    std::cout << "Only the strong contact compacted sand, preserving its mass\n";
    if (!pressure_api(world)) {
        std::cerr << "External pressure changed sand without a simulation step, exposure, or adequate load\n";
        return 1;
    }
    std::cout << "External pressure compacted exposed sand only after a simulation step\n";
    if (!sand_locality(world)) {
        std::cerr << "Sand locality lost recruitment or failed to wake a disturbed interior\n";
        return 1;
    }
    std::cout << "Sand locality skipped stable interiors and recruited from nearby chunks\n";
    if (!water_recruitment_locality(world)) {
        std::cerr << "Water recruitment missed the whip handle or swept a distant reservoir\n";
        return 1;
    }
    std::cout << "Water recruitment found the whip handle using local chunks\n";
    if (!sustained_compression(world)) {
        std::cerr << "Sustained contact failed to distinguish gentle and strong compression\n";
        return 1;
    }
    std::cout << "Sustained bearing loads compacted held sand without changing its mass\n";
    if (!packed_sand_forms(world)) {
        std::cerr << "Mixed-size forms lost control, mass or release momentum\n";
        return 1;
    }
    std::cout << "Forms lifted and launched every packed size and retained control across packing and fracture\n";
    if (!compression_below_focus(world)) {
        std::cerr << "Convergence failed to compact sand below the focus\n";
        return 1;
    }
    std::cout << "Free and shaped convergence compacted supported sand below the focus\n";
    if (!sand_cast_strength(world)) {
        std::cerr << "Increasing cast strength did not accelerate loose or shaped sand\n";
        return 1;
    }
    std::cout << "Higher cast strength moved loose and shaped sand farther in the same time\n";
}
