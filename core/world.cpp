#include "world.hpp"
#ifdef _MSC_VER
#include <intrin.h>
#endif

namespace somevoxel {

static void prefetch_particle(const void *address) {
#if defined(__clang__) || defined(__GNUC__)
    __builtin_prefetch(address, 0, 3);
#elif defined(_MSC_VER) && (defined(_M_X64) || defined(_M_IX86))
    _mm_prefetch(static_cast<const char *>(address), _MM_HINT_T0);
#else
    (void)address;
#endif
}

// Callers skip empty masks.
static int next_row_cell(unsigned row, bool descending) {
#ifdef _MSC_VER
    unsigned long index;
    if (descending) _BitScanReverse(&index, row);
    else _BitScanForward(&index, row);
    return int(index);
#else
    return descending ? 31 - __builtin_clz(row) : __builtin_ctz(row);
#endif
}

void World::sweep_bulk_water_row(I3 row, int row_id, unsigned pending, bool reverse_x) {
    constexpr unsigned full = (1u << block) - 1;
    while (pending) {
        const unsigned bulk = bulk_water_rows[row_id];
        unsigned blocked = row.y ? bulk & bulk_water_rows[row_id - slice / block] : bulk;
        if (blocked) {
            const unsigned left = row.x ? (bulk_water_rows[row_id - 1] >> (block - 1)) : 1u;
            const unsigned right = row.x + block < nx ? (bulk_water_rows[row_id + 1] & 1u) : 1u;
            blocked &= ((bulk << 1) | left) & ((bulk >> 1) | (right << (block - 1))) &
                (row.z ? bulk_water_rows[row_id - bx] : full) &
                (row.z + 1 < nz ? bulk_water_rows[row_id + bx] : full);
        }
        unsigned candidates = pending & ~blocked;
        const auto revision = water_topology_version;
        while (candidates) {
            const int x = next_row_cell(candidates, reverse_x);
            const unsigned bit = 1u << x;
            pending &= reverse_x ? bit - 1 : ~(2 * bit - 1);
            candidates &= ~bit;
            const int cell = row_id * block + x;
            if (voxels[cell].stamp != voxel_stamp)
                step_bulk_liquid({row.x + x, row.y, row.z}, cell, Water, water_flow);
            // A transfer can expose an adjacent lane later in this same row.
            if (water_topology_version != revision) break;
        }
        if (water_topology_version == revision) return;
    }
}

int World::ChunkActivity::next_slab(int first) const {
    for (int word = first / 32; word < y_words; ++word) {
        unsigned mask = directory[word].load(std::memory_order_relaxed);
        if (word == first / 32) mask &= ~0u << (first % 32);
        if (mask) return word * 32 + next_row_cell(mask, false);
    }
    return by;
}

void World::ChunkActivity::collect(int y, bool reverse_x, bool reverse_z, std::vector<I3> &out) const {
    out.clear();
    for (int zi = 0; zi < z_words; ++zi) {
        const int group = reverse_z ? z_words - 1 - zi : zi;
        unsigned zs = directory[y_words + y * z_words + group].load(std::memory_order_relaxed);
        while (zs) {
            const int lane = next_row_cell(zs, reverse_z);
            zs &= ~(1u << lane);
            const int z = group * 32 + lane;
            for (int xi = 0; xi < words_per_row; ++xi) {
                const int wi = reverse_x ? words_per_row - 1 - xi : xi;
                unsigned xs = word(y, z, wi);
                while (xs) {
                    const int x = next_row_cell(xs, reverse_x);
                    xs &= ~(1u << x);
                    out.emplace_back(wi * 32 + x, y, z);
                }
            }
        }
    }
}

void World::ChunkActivity::clear() {
    for (int y = next_slab(0); y < by; y = next_slab(y + 1)) {
        for (int group = 0; group < z_words; ++group) {
            auto &entry = directory[y_words + y * z_words + group];
            for (unsigned zs = entry.load(std::memory_order_relaxed); zs; zs &= zs - 1) {
                const int z = group * 32 + next_row_cell(zs, false);
                std::fill_n(rows.begin() + (y * bz + z) * words_per_row, words_per_row, uint32_t(0));
            }
            entry.store(0, std::memory_order_relaxed);
        }
    }
    for (int i = 0; i < y_words; ++i) directory[i].store(0, std::memory_order_relaxed);
}

void World::recruit_form_particles() {
    int available_cells = form_capacity() - held_form_cells();
    const int limit = std::min({available_cells, int(form_motion_limit - form_motion.size()), 120});
    if (limit <= 0) return;

    form_candidates.clear();
    const float reach_squared = particle_form.radius * particle_form.radius;
    const bool whip = particle_form.style == WhipForm;
    const V3 line = particle_form.point - particle_form.handle;
    const float inverse_length = whip ? 1.f / std::max(0.000001f, line.length_squared()) : 0.f;
    const auto consider = [&](int i, int extent, float search_squared) {
        if (profile_sand_sweep) {
            if (particle_form.material == Water) ++sand_sweep.water_form_scanned;
            else ++sand_sweep.form_scanned;
        }
        if (voxels[i].formed || cube_cells(extent) > available_cells) return;
        const V3 sample = particle_center(decode(i), extent);
        const float nearest = whip ? std::clamp((sample - particle_form.handle).dot(line) * inverse_length, 0.f, 1.f) : 1.f;
        const float distance = sample.distance_squared_to(particle_form.handle + line * nearest);
        if (distance > search_squared) return;
        form_candidates.emplace_back(distance, i);
    };
    const Kind material = particle_form.material;
    const bool water = material == Water;
    const auto &chunk_counts = water ? water_chunk_counts : sand_chunk_counts;
    if ((water ? water_positions.size() : grains.size()) <= 4096) {
        if (water) {
            for (int i : water_positions) consider(i, 1, reach_squared);
        } else {
            for (const Grain &grain : grains) consider(grain.position, 1, reach_squared);
        }
    } else {
        // A full shortlist inside this radius cannot be displaced by
        // farther unit grains. Packed bodies are considered separately.
        const V3 origin = whip ? particle_form.handle : particle_form.point;
        const V3 tip = particle_form.point;
        const V3 minimum(std::min(origin.x, tip.x), std::min(origin.y, tip.y), std::min(origin.z, tip.z));
        const V3 maximum(std::max(origin.x, tip.x), std::max(origin.y, tip.y), std::max(origin.z, tip.z));
        for (float radius = std::min(particle_form.radius, block * scale);;) {
            form_candidates.clear();
            const V3 reach(radius, radius, radius);
            const I3 lo = grid(minimum - reach), hi = grid(maximum + reach);
            const float search_squared = radius * radius;
            const float capsule_bound = radius + 0.867f * block * scale;
            for (int cy = std::max(0, lo.y) / block; cy <= std::min(ny - 1, hi.y) / block; ++cy)
                for (int cz = std::max(0, lo.z) / block; cz <= std::min(nz - 1, hi.z) / block; ++cz)
                    for (int cx = std::max(0, lo.x) / block; cx <= std::min(nx - 1, hi.x) / block; ++cx) {
                        const I3 chunk(cx, cy, cz);
                        if (!chunk_counts[chunk_id(chunk)]) continue;
                        const I3 start = chunk * block;
                        if (whip) {
                            const V3 midpoint = particle_center(start, block);
                            const float t = std::clamp((midpoint - origin).dot(line) * inverse_length, 0.f, 1.f);
                            if (midpoint.distance_squared_to(origin + line * t) > capsule_bound * capsule_bound) continue;
                        } else if (chunk_distance_squared(chunk, tip) > search_squared) continue;
                        for (int y = start.y; y < std::min(ny, start.y + block); ++y)
                            for (int z = start.z; z < start.z + block; ++z) {
                                const int base = flat({start.x, y, z});
                                for (unsigned bits = mobile_rows[base / block]; bits; bits &= bits - 1) {
                                    const int id = base + next_row_cell(bits, false);
                                    if (voxels[id].kind == material) consider(id, 1, search_squared);
                                }
                            }
                    }
            if (int(form_candidates.size()) >= limit || radius == particle_form.radius) break;
            radius = std::min(radius * 2.f, particle_form.radius);
        }
    }
    if (!water)
        for (const Grain &grain : gravel) consider(grain.position, grain.extent, reach_squared);
    if (int(form_candidates.size()) > limit) {
        std::nth_element(form_candidates.begin(), form_candidates.begin() + limit, form_candidates.end());
        form_candidates.resize(limit);
    }
    if (particle_form.material == Sand && !gravel.empty())
        std::sort(form_candidates.begin(), form_candidates.end());
    for (const auto &candidate : form_candidates) {
        const int i = candidate.second;
        const int cells = voxels[i].kind == Gravel ? cube_cells(gravel[voxels[i].occupant].extent) : 1;
        if (cells > available_cells) continue;
        FormMotion motion;
        motion.anchor = form_anchor(uint32_t(i) + tick * 0x9e3779b9u, particle_form.style);
        motion.style = particle_form.style;
        if (particle_form.material == Water) ensure_liquid_motion(i);
        attach_form_motion(i, motion);
        available_cells -= cells;
    }
}

World::FreeSandCandidates World::free_sand_candidates(V3 point) const {
    FreeSandCandidates candidates;
    if (!pulling || !point.is_finite() || point.distance_squared_to(field) > 4.f * scale * scale)
        return candidates;

    constexpr double nominal_pitch = layout_cell_size / refinement;
    constexpr double grain_kg = sand_density * nominal_pitch * nominal_pitch * nominal_pitch;
    // Round down to complete grains. The tolerance absorbs binary rounding
    // when the physical budget fits an exact number of cells.
    constexpr size_t fine_limit = std::max(size_t(1), size_t(free_sand_mass_budget_kg / grain_kg + 1e-7));
    constexpr size_t block_limit = 32;
    const float reach = free_sand_focus_reach();
    const float reach_squared = reach * reach;
    const auto trim = [](auto &nearest, size_t limit) {
        if (nearest.size() <= limit) return;
        std::nth_element(nearest.begin(), nearest.begin() + limit, nearest.end());
        nearest.resize(limit);
    };
    const auto consider = [&](auto &nearest, const Voxel &voxel, I3 position, int extent) {
        if (voxel.formed) return;
        const float distance = free_sand_focus_distance_squared(field, particle_center(position, extent));
        if (distance < reach_squared) nearest.emplace_back(distance, voxel.occupant);
    };

    // The bounds include each candidate center before the exact ellipsoid
    // test. The world can be mostly empty or contain distant reservoirs of sand.
    const V3 bounds(reach, reach / 1.4f, reach);
    const I3 low = grid(field - bounds) - I3(1, 1, 1);
    const I3 high = grid(field + bounds) + I3(1, 1, 1);
    const I3 first(std::max(0, low.x), std::max(0, low.y), std::max(0, low.z));
    const I3 last(std::min(nx - 1, high.x), std::min(ny - 1, high.y), std::min(nz - 1, high.z));
    if (first.x > last.x || first.y > last.y || first.z > last.z) return candidates;
    const size_t row_count = size_t(last.x / block - first.x / block + 1) *
        (last.y - first.y + 1) * (last.z - first.z + 1);

    candidates.fine.reserve(std::min(fine_limit, grains.size()));
    if (refinement <= 4 || grains.size() <= row_count) {
        for (const Grain &grain : grains)
            consider(candidates.fine, voxels[grain.position], decode(grain.position), grain.extent);
    } else {
        const auto scan = [&](int begin_y, int end_y, auto emit) {
            for (int y = begin_y; y < end_y; ++y) {
                for (int z = first.z; z <= last.z; ++z) {
                    const int start = flat({first.x / block * block, y, z});
                    for (int base = start, x = first.x / block * block; x <= last.x; base += block, x += block) {
                        for (unsigned bits = mobile_rows[base / block]; bits != 0; bits &= bits - 1) {
                            const int lane = next_row_cell(bits, false);
                            const Voxel &voxel = voxels[base + lane];
                            if (voxel.kind != Sand || voxel.formed) continue;
                            const float distance = free_sand_focus_distance_squared(field, particle_center({x + lane, y, z}, 1));
                            if (distance < reach_squared) emit(distance, voxel.occupant);
                        }
                    }
                }
            }
        };
        const auto append = [&](float distance, int id) {
            candidates.fine.emplace_back(distance, id);
            if (candidates.fine.size() == 2 * fine_limit) trim(candidates.fine, fine_limit);
        };
#ifdef SOMEVOXEL_PARALLEL_WATER_WORKERS
        if (row_count >= 32768 && water_worker_count() > 1) {
            auto &pool = water_solver().worker_pool();
            static constexpr int buckets = 128;
            const float to_bucket = buckets / reach_squared;
            const auto bucket = [to_bucket](float distance) { return std::min(buckets - 1, int(distance * to_bucket)); };
            std::vector<std::array<size_t, buckets>> histogram(pool.count);
            const int layers = last.y - first.y + 1;
            const auto visit_band = [&](int worker, auto emit) {
                scan(first.y + layers * worker / pool.count, first.y + layers * (worker + 1) / pool.count, emit);
            };
            pool.run([&](int worker) {
                visit_band(worker, [&](float distance, int) { ++histogram[worker][bucket(distance)]; });
            });
            // Distances in lower buckets are always nearer. Only the bucket
            // containing the cutoff needs selection by the exact (distance, id).
            size_t nearer = 0;
            int cutoff = 0;
            for (; cutoff < buckets; ++cutoff) {
                size_t count = 0;
                for (const auto &counts : histogram) count += counts[cutoff];
                if (nearer + count > fine_limit) break;
                nearer += count;
            }
            std::vector<size_t> interior_offsets(pool.count + 1), boundary_offsets(pool.count + 1);
            for (int k = 0; k < pool.count; ++k) {
                interior_offsets[k + 1] = interior_offsets[k];
                for (int b = 0; b < cutoff; ++b) interior_offsets[k + 1] += histogram[k][b];
                boundary_offsets[k + 1] = boundary_offsets[k] + (cutoff < buckets ? histogram[k][cutoff] : 0);
            }
            candidates.fine.resize(nearer);
            decltype(candidates.fine) boundary(boundary_offsets.back());
            pool.run([&](int worker) {
                size_t near_index = interior_offsets[worker], boundary_index = boundary_offsets[worker];
                visit_band(worker, [&](float distance, int id) {
                    const int index = bucket(distance);
                    if (index < cutoff) candidates.fine[near_index++] = {distance, id};
                    else if (index == cutoff) boundary[boundary_index++] = {distance, id};
                });
            });
            trim(boundary, fine_limit - nearer);
            candidates.fine.insert(candidates.fine.end(), boundary.begin(), boundary.end());
        } else
#endif
        {
            scan(first.y, last.y + 1, append);
        }
    }
    trim(candidates.fine, fine_limit);

    // Packed bodies keep their separate selection rule and contribute their
    // actual packed mass to the charge energy budget.
    candidates.blocks.reserve(std::min(block_limit, gravel.size()));
    for (const Grain &grain : gravel)
        consider(candidates.blocks, voxels[grain.position], decode(grain.position), grain.extent);
    trim(candidates.blocks, block_limit);
    return candidates;
}

void World::settle_unanchored_layout(int layout_end) {
    // A horizontal run is one connected component before considering the
    // preceding Z and Y rows. Empty regions can span many complete rows.
    struct Run { int first, end, parent, size; bool grounded; };
    std::vector<Run> runs;
    const auto root = [&](int i) {
        while (i != runs[i].parent) {
            runs[i].parent = runs[runs[i].parent].parent;
            i = runs[i].parent;
        }
        return i;
    };
    const auto connect = [&](int a, int b) {
        a = root(a);
        b = root(b);
        if (a == b) return;
        if (runs[a].size < runs[b].size) std::swap(a, b);
        runs[b].parent = a;
        runs[a].size += runs[b].size;
        runs[a].grounded |= runs[b].grounded;
    };
    int previous_z = 0, previous_y = 0;
    for (int i = slice; i < layout_end;) {
        if (voxels[i].kind != Stone) {
            i = int(voxels.uniform_end(i));
            continue;
        }
        const int first = i, row_end = (i / nx + 1) * nx;
        do {
            i = std::min(row_end, int(voxels.uniform_end(i)));
        } while (i < row_end && voxels[i].kind == Stone);
        const int id = int(runs.size());
        bool grounded = false;
        if (first / slice == 1) {
            for (int below = first - slice; below < i - slice; below = int(voxels.uniform_end(below))) {
                if (voxels[below].kind == Bedrock) { grounded = true; break; }
            }
        }
        runs.push_back({first, i, id, 1, grounded});
        const auto join_row = [&](int stride, int &cursor) {
            while (cursor < id && runs[cursor].end <= first - stride) ++cursor;
            for (int j = cursor; j < id && runs[j].first < i - stride; ++j) connect(id, j);
        };
        if (first / nx % nz) join_row(nx, previous_z);
        join_row(slice, previous_y);
    }
    // Preserve the original flat order of newly detached rock particles.
    for (int id = 0; id < int(runs.size()); ++id) {
        if (runs[root(id)].grounded) continue;
        for (int i = runs[id].first; i < runs[id].end; ++i) set_rock(i);
    }
}

bool World::load_boxes(const int32_t *layout, size_t length) {
    return load_resident(layout, length, nullptr, nullptr, nullptr, nullptr, 0);
}

bool World::load_resident(const int32_t *layout, size_t length, const int32_t *positions,
        const int32_t *materials, const float *velocities, const float *travel, size_t count) {
    if (length % 7 != 0 || (length != 0 && !layout)) return false;
    if (count && (!positions || !materials || !velocities || !travel)) return false;
    int layout_height = 0, stone_height = 0;
    for (size_t i = 0; i < length; i += 7) {
        const I3 lo(layout[i], layout[i + 1], layout[i + 2]);
        const I3 hi(layout[i + 3], layout[i + 4], layout[i + 5]);
        const int kind = layout[i + 6];
        const int extent = preset_extent(kind);
        if (!inside(lo) || hi.x <= lo.x || hi.y <= lo.y || hi.z <= lo.z ||
                !inside(hi - I3(1, 1, 1)) ||
                (extent == 0 && (kind < Empty || (kind > Water && !element_kind(kind))))) return false;
        if (extent > 0 && ((lo.x | lo.y | lo.z | hi.x | hi.y | hi.z) & (extent - 1))) return false;
        if (kind != Empty) layout_height = std::max(layout_height, hi.y);
        if (kind == Stone) stone_height = std::max(stone_height, hi.y);
    }
    // Validate incoming particle occupancy before replacing an existing world.
    auto incoming = count ? std::make_unique<decltype(voxels)>() : nullptr;
    auto &layout_grid = incoming ? *incoming : voxels;
    if (!incoming) layout_grid.reset();
    const auto fill_box = [&](I3 lo, I3 hi, Kind kind) {
        const Voxel value(kind, 0, -1);
        if (lo.x == 0 && hi.x == nx && lo.z == 0 && hi.z == nz) {
            layout_grid.fill(lo.y * slice, hi.y * slice, value);
            return;
        }
        for (int y = lo.y; y < hi.y; ++y) {
            if (lo.x == 0 && hi.x == nx) {
                layout_grid.fill(flat({0, y, lo.z}), flat({0, y, hi.z}), value);
                continue;
            }
            for (int z = lo.z; z < hi.z; ++z) {
                const int row = flat({0, y, z});
                layout_grid.fill(row + lo.x, row + hi.x, value);
            }
        }
    };
    for (size_t i = 0; i < length; i += 7) {
        I3 lo(layout[i], layout[i + 1], layout[i + 2]);
        const I3 hi(layout[i + 3], layout[i + 4], layout[i + 5]);
        const Kind kind = Kind(layout[i + 6]);
        if (kind == Stone && lo.y == 0) {
            fill_box(lo, {hi.x, 1, hi.z}, Bedrock);
            ++lo.y;
        }
        if (lo.y < hi.y) fill_box(lo, hi, kind);
    }
    // The fixed geometry is already in the grid. Rebuild the original solver's
    // indices from the live GPU cells so switching spells keeps the edited map.
    int packed_origin = -1;
    size_t packed_donors = 0, packed_id = 0;
    std::vector<int> released_cells;
    for (size_t id = 0; id < count; ++id) {
        const int at = positions[id], material = materials[id];
        if (at < 0 && material == 6) { ++packed_donors; continue; }
        if (at < 0 && material == 0) continue;
        if (at < 0 || size_t(at) >= size_t(slice) * ny || layout_grid[at].kind != Empty) return false;
        for (int axis = 0; axis < 3; ++axis) {
            if (!std::isfinite(velocities[3 * id + axis]) || !std::isfinite(travel[3 * id + axis])) return false;
        }
        Kind kind;
        switch (material) {
            case 1: kind = Sand; break;
            case 2: kind = Water; break;
            case 3: case 8: kind = Stone; break;
            case 4: case 7: kind = Wood; break;
            case 5: case 9: kind = Ice; break;
            case 6:
                if (packed_origin >= 0) return false;
                kind = Sand; packed_origin = at; packed_id = id; break;
            default: return false;
        }
        layout_grid.edit(at) = {kind, 0, -1};
        const int height = at / slice + 1;
        layout_height = std::max(layout_height, height);
        if (kind == Stone) stone_height = std::max(stone_height, height);
    }
    if (packed_donors && packed_origin < 0) return false;
    // A resident compact has one occupied cell and several retained grain IDs.
    // Release those donors into the nearest free cells when entering native physics.
    for (int shell = 1; packed_donors && shell < std::max(nx, std::max(ny, nz)); ++shell) {
        const I3 origin = decode(packed_origin);
        for (int y = std::max(0, origin.y - shell); packed_donors && y <= std::min(ny-1, origin.y + shell); ++y)
            for (int z = std::max(0, origin.z - shell); packed_donors && z <= std::min(nz-1, origin.z + shell); ++z)
                for (int x = std::max(0, origin.x - shell); packed_donors && x <= std::min(nx-1, origin.x + shell); ++x) {
                    if (std::max(std::abs(x-origin.x), std::max(std::abs(y-origin.y), std::abs(z-origin.z))) != shell) continue;
                    const int at = flat({x,y,z});
                    if (layout_grid[at].kind != Empty) continue;
                    layout_grid.edit(at) = {Sand, 0, -1};
                    layout_height = std::max(layout_height, y+1);
                    released_cells.push_back(at);
                    --packed_donors;
                }
    }
    if (packed_donors) return false;
    if (incoming) voxels = std::move(*incoming);
    stone_patch_heights.clear();
    mobile_rows.clear();
    mobile_row_groups.clear();
    bulk_water_rows.clear();
    std::fill(water_chunk_counts.begin(), water_chunk_counts.end(), 0);
    std::fill(sand_chunk_counts.begin(), sand_chunk_counts.end(), 0);
    sand_rows.clear();
    std::fill(settled_sand_chunks.begin(), settled_sand_chunks.end(), 0);
    liquid_head.clear();
    grains.clear();
    gravel.clear();
    reset_sand_tiles();
    tracked_packed_particles.clear();
    rock_fragments.clear();
    water_positions.clear();
#ifdef SOMEVOXEL_PARALLEL_WATER_WORKERS
    water_scan_end = 0;
    water_spans.reset();
    pressure_surfaces.clear();
    pressure_surface_version = -1;
    accelerated_head_rebuilds = 0;
    accelerator_attempts = 0;
    accelerator_time_us = 0;
    head_selection = {};
#endif
    head_times = {head_times.automatic};
    liquid_motion.clear();
    reset_particle_forms();
    charge_gather = 0.f;
    for (auto &positions : element_positions) positions.clear();
    for (auto &particles : element_grains) particles.clear();
    detached_vines.clear();
    vine_roots.clear();
    stone_support_pending.clear();
    earth_wave = {};
    airborne_earth_ejecta.clear();
    pulling = false;
    remove_body();
    support_seen.clear();
    support_epoch = 0;
    water_displaced = 0;
    tick = voxel_stamp = 0;
#if SOMEVOXEL_PARALLEL_SAND_WORKERS > 1
    sand_sweep_timings = {};
#endif
    awake.clear();
    next_awake.clear();
    voxels.compact_layout();
    // The grid was cleared before applying the boxes, so all cells above
    // the highest authored material remain empty even on a world reload.
    const int layout_end = layout_height * slice;
    // Classify an aligned preset once. An existing body occupies the rest
    // of its X run, including when a later inventory scan revisits this row.
    const auto classify_preset = [&](int i, Kind authored, int extent) {
        const int occupant = voxels[i].occupant;
        if (occupant >= 0) {
            const int width = int(gravel[occupant].extent);
            return width - (i % width);
        }
        const I3 p = decode(i);
        if (((p.x | p.y | p.z) & (extent - 1)) == 0) {
            bool full = true;
            each_cube(i, extent, [&](int cell) { full &= voxels[cell].kind == authored; });
            if (full) {
                const int id = int(gravel.size());
                gravel.push_back({i, i, 0, extent});
                awake.set_for_cell(p);
                each_cube(i, extent, [&](int cell) { voxels.edit(cell) = {Gravel, 0, id}; });
                return extent;
            }
        }
        // Overlapping authoring boxes can leave an incomplete cobble.
        voxels.edit(i).kind = Sand;
        return 0;
    };
    if constexpr (paged_voxels) {
        // Count the final authored layout after overlaps. Large deposits often
        // occupy uniform pages here, before assigning per-particle handles.
        size_t sand = 0, water = 0;
        for (int i = 0; i < layout_end;) {
            const Kind authored = voxels[i].kind;
            const int extent = preset_extent(authored);
            if (extent) {
                const int width = classify_preset(i, authored, extent);
                if (width) { i += width; continue; }
                ++sand;
                ++i;
                continue;
            }
            const int end = std::min(layout_end, int(voxels.uniform_end(i)));
            if (authored == Sand) sand += end - i;
            if (authored == Water) water += end - i;
            i = end;
        }
        const auto reserve_inventory = [](auto &items, size_t count) {
            using List = std::decay_t<decltype(items)>;
            if (count < items.capacity() / 4 && items.capacity() * sizeof(typename List::value_type) > 1024 * 1024)
                List().swap(items);
            items.reserve(count);
        };
        reserve_inventory(grains, sand);
        reserve_inventory(water_positions, water);
    }
    for (int i = 0; i < layout_end; ++i) {
        const Kind authored = voxels[i].kind;
        if constexpr (paged_voxels) {
            if (authored == Empty || authored == Stone || authored == Bedrock) {
                i = int(voxels.uniform_end(i)) - 1;
                continue;
            }
        }
        const int extent = preset_extent(authored);
        if (extent > 0) {
            const int width = classify_preset(i, authored, extent);
            if (width) {
                i += width - 1;
                continue;
            }
        }
        if (voxels[i].kind == Water) {
            voxels.edit(i).occupant = int(water_positions.size());
            water_positions.push_back(i);
            ++water_chunk_counts[chunk_at(decode(i))];
            sync_bulk_water(i);
        } else if (voxels[i].kind == Sand) {
            voxels.edit(i).occupant = int(grains.size());
            add_sand_grain({i, i, 0});
        } else if (element_kind(voxels[i].kind)) {
            attach_element(i, voxels[i].kind);
        } else {
            continue;
        }
        if (initially_mobile(voxels[i].kind)) {
            set_mobile(i, true);
            awake.set_for_cell(decode(i));
        }
    }
    grains.enable();
    settle_unanchored_layout(stone_height * slice);
    for (size_t id = 0; id < count; ++id) {
        const int at = positions[id];
        if (at < 0) continue;
        if (materials[id] == 8 && voxels[at].kind == Stone) set_rock(at);
        Grain *grain = nullptr;
        if (voxels[at].kind == Sand) grain = &grains[voxels[at].occupant];
        if (voxels[at].kind == Rock) grain = &rock_fragments[voxels[at].occupant];
        if (grain) {
            grain->velocity = {velocities[3*id], velocities[3*id+1], velocities[3*id+2]};
            grain->travel = {travel[3*id], travel[3*id+1], travel[3*id+2]};
        }
    }
    for (int at : released_cells) {
        grains[voxels[at].occupant].velocity = {velocities[3 * packed_id], velocities[3 * packed_id + 1],
                velocities[3 * packed_id + 2]};
    }
    for (int i : element_cells(Vine))
        vine_roots[voxels[i].occupant] = vine_touches_anchor(decode(i));
    reset_terrain_fractures();
    reset_elements();
    reset_fire_jet();
    reset_humidity();
    element_support_dirty = true;
    refresh_element_support();
    refresh_vine_support();
    for (auto &revision : element_versions) ++revision;
    ++elements_version;
    ++stone_version;
    std::fill(stone_dirty.begin(), stone_dirty.end(), 1);
    ++water_version;
    ++water_topology_version;
    std::fill(water_dirty.begin(), water_dirty.end(), 1);
    active_count = 0;
    for (int cy = awake.next_slab(0); cy < by; cy = awake.next_slab(cy + 1)) {
        awake.collect(cy, false, false, slab_chunks);
        active_count += int(slab_chunks.size());
        // Loaded sand starts at rest; only scheduled chunks can contain it.
        for (const I3 &chunk : slab_chunks) {
            const int id = chunk_id(chunk);
            settled_sand_chunks[id] = sand_chunk_counts[id] == block * block * block;
        }
    }
    moved_grains = 0;
    moved_gravel = 0;
    moved_rock = 0;
    ++sand_revision;
    ++rock_revision;
    return true;
}

float World::packed_particle_mass(int extent) {
    if (extent != 2 && extent != 4 && extent != 8) return 0.f;
    return particle_mass(Gravel, extent);
}

int64_t World::spawn_packed_particle(Vec3 position, int extent, Vec3 impulse) {
    const float mass = packed_particle_mass(extent);
    if (mass == 0.f || !position.is_finite() || !std::isfinite(impulse.length_squared()) ||
            next_packed_handle == std::numeric_limits<int64_t>::max()) return 0;
    const float offset = (extent - 1) * scale * 0.5f;
    const I3 origin = grid(position - V3(offset, offset, offset));
    const I3 edge(extent - 1, extent - 1, extent - 1);
    if (!inside(origin) || !inside(origin + edge)) return 0;
    const int index = flat(origin);
    bool free = true;
    each_cube(index, extent, [&](int i) { free &= voxels[i].kind == Empty && !body_at(i); });
    if (!free) return 0;

    const int slot = int(gravel.size());
    gravel.emplace_back(index, index, tick, extent, (impulse / mass).limit_length(maximum_swept_speed),
        position - particle_center(origin, extent));
    mark_gravel_tile(origin);
    each_cube(index, extent, [&](int i) { voxels.edit(i) = {Gravel, voxel_stamp, slot}; });
    const int64_t handle = next_packed_handle++;
    tracked_packed_particles.emplace(handle, slot);
    wake_box(origin, origin + edge, awake);
    ++sand_revision;
    return handle;
}

std::optional<PackedParticleState> World::packed_particle_state(int64_t handle) const {
    const auto entry = tracked_packed_particles.find(handle);
    if (entry == tracked_packed_particles.end()) return std::nullopt;
    const Grain &grain = gravel[entry->second];
    const Vec3 center = particle_center(decode(grain.position), grain.extent);
    const Vec3 previous = grain.moved == tick ? particle_center(decode(grain.previous), grain.extent) : center;
    return PackedParticleState{center, previous, grain.velocity, grain.extent};
}

#if SOMEVOXEL_PARALLEL_SAND_WORKERS > 1
#include "detail/voxel_dry_flight.hpp"

HeadWorkers &World::sand_worker_pool() {
#if defined(SOMEVOXEL_PARALLEL_WATER_WORKERS) && SOMEVOXEL_PARALLEL_SAND_WORKERS == SOMEVOXEL_PARALLEL_WATER_WORKERS
    if (requested_water_workers == -1 && requested_sand_workers == -1) return water_solver().worker_pool();
#endif
    if (!sand_workers) sand_workers = std::make_unique<HeadWorkers>(sand_worker_count());
    return *sand_workers;
}

// A parcel that stays inside its cell has no contact or occupancy writes.
// Workers can integrate its axes immediately. Earlier impulses revoke
// the result before reading the receiver's momentum.
bool World::integrate_within_cell(Grain &grain, SandPrediction &saved) {
    const V3 acceleration = V3(0, -gravity, 0) + saved.pull.acceleration(grain.velocity);
    const V3 velocity(integrated_speed(grain.velocity.x, acceleration.x),
                      integrated_speed(grain.velocity.y, acceleration.y),
                      integrated_speed(grain.velocity.z, acceleration.z));
    const V3 distance = velocity * dt;
    const V3 travel = grain.travel + distance;
    uint8_t faces = grain.blocked_faces;
    for (int axis = 0; axis < 3; ++axis) {
        if (distance[axis] == 0.f) continue;
        if (std::abs(travel[axis]) >= scale ||
                (faces & grain_face_bit(axis, distance[axis] > 0.f ? 1 : -1))) return false;
        faces &= uint8_t(~grain_axis_faces(axis));
    }
    if (velocity.length_squared() <= 0.0009f && acceleration.length_squared() <= 0.01f) return false;
    saved.old_velocity = grain.velocity;
    saved.old_travel = grain.travel;
    saved.old_blocked = grain.blocked_faces;
    grain.velocity = velocity;
    grain.travel = travel;
    grain.blocked_faces = faces;
    return true;
}

bool World::sand_support_permits_flight(I3 p) const {
    int support = -1;
    return can_enter(p + I3(0, -1, 0), Sand, &support) ||
        (support >= 0 && (voxels[support].kind == Sand || voxels[support].kind == Gravel));
}

void World::restore_sand_prediction(I3 p) {
    if (p.y < sand_band_first || p.y >= sand_band_end) return;
    const int slot = sand_band_columns[(p.z / block) * bx + p.x / block];
    if (slot < 0) return;
    const size_t row = (size_t(slot) * (sand_band_end - sand_band_first) + p.y - sand_band_first) * block + p.z % block;
    const unsigned bit = 1u << (p.x % block);
    if (!(sand_ready_rows[row] & bit)) return;
    sand_ready_rows[row] &= uint8_t(~bit);
    const auto &plan = sand_pull_cache[row * block + p.x % block];
    Grain &grain = grains.spatial() ? grains.slot(flat(p)) : grains[voxels[flat(p)].occupant];
    grain.velocity = plan.old_velocity;
    grain.travel = plan.old_travel;
    grain.blocked_faces = plan.old_blocked;
}

int World::select_sand_chunks() {
    constexpr int minimum_grains = 4096;
    sand_band_end = 0;
    if (!pulling || winding || !airborne_earth_ejecta.empty() || grains.size() < minimum_grains ||
            (requested_sand_workers == 1)) return 0;
    const float radius = granular_material(Sand).attraction_range * cast_radius_scale + 2.f * scale;
    if (sand_band_columns.empty()) sand_band_columns.resize(size_t(bx) * bz, -1);
    for (I3 chunk : sand_pull_chunks) sand_band_columns[chunk.z * bx + chunk.x] = -1;
    sand_pull_chunks.clear();
    sand_pull_offsets.assign(slab_chunks.size(), -1);
    size_t population = 0;
    for (size_t entry = 0; entry < slab_chunks.size(); ++entry) {
        const I3 chunk = slab_chunks[entry];
        const int count = sand_chunk_counts[chunk_id(chunk)];
        if (count < block * block || chunk_distance_squared(chunk, field) > radius * radius) continue;
        sand_pull_offsets[entry] = int(sand_pull_chunks.size());
        sand_band_columns[chunk.z * bx + chunk.x] = int(sand_pull_chunks.size());
        sand_pull_chunks.push_back(chunk);
        population += count;
    }
    if (population < minimum_grains) return 0;
    // Bound temporary storage to the active horizontal band. Very tall
    // volumes stream through the same buffer and never disable the solver.
    constexpr size_t budget = 16 * 1024 * 1024;
    const size_t plane_bytes = sand_pull_chunks.size() * block * block * sizeof(SandPrediction);
    return int(std::clamp<size_t>(budget / plane_bytes, 1, block));
}

void World::prepare_sand_band(int first_y, int layers) {
    const int cells = layers * block * block;
    sand_pull_cache.resize(sand_pull_chunks.size() * cells);
    sand_ready_rows.assign(sand_pull_chunks.size() * (cells / block), 0);
    sand_band_first = first_y;
    sand_band_end = first_y + layers;
    auto &pool = sand_worker_pool();
    pool.run([&](int worker) {
        for (size_t task = worker; task < sand_pull_chunks.size(); task += pool.count) {
            const I3 start = sand_pull_chunks[task] * block;
            SandPrediction *window = sand_pull_cache.data() + task * cells;
            for (int dy = 0; dy < layers; ++dy) {
                for (int z = 0; z < block; ++z) {
                    const I3 row(start.x, first_y + dy, start.z + z);
                    const int base = flat(row);
                    for (unsigned bits = sand_rows[base / block]; bits; bits &= bits - 1) {
                        const int x = next_row_cell(bits, false);
                        const Voxel &voxel = voxels[base + x];
                        Grain &grain = grains.spatial() ? grains.slot(base + x) : grains[voxel.occupant];
                        auto &prediction = window[(dy * block + z) * block + x];
                        const I3 p = row + I3(x, 0, 0);
                        prediction.pull = free_particle_pull(grain, p, Sand, false);
                        if (voxel.formed || voxel.stamp == voxel_stamp || !prediction.pull.active()) continue;
                        // A support can change acceleration before a grid face is crossed.
                        const float ay = -gravity + (prediction.pull.offset.y * prediction.pull.spring -
                            grain.velocity.y * prediction.pull.damping);
                        if (grain.velocity.y <= 0.f && ay <= 0.f && !sand_support_permits_flight(p)) continue;
                        if (integrate_within_cell(grain, prediction)) {
                            sand_ready_rows[task * (cells / block) + dy * block + z] |= uint8_t(1u << x);
                        }
                    }
                }
            }
        }
    });
}
#endif

#ifdef SOMEVOXEL_EXPERIMENTAL_SWEEP_REPLAY
void World::step() {
    advance_step();
    finish_step();
}

void World::replay_voxel_order(Cell p) {
    uint32_t phase = tick;
#ifdef SOMEVOXEL_EXPERIMENTAL_WATER_SWEEP_PHASE
    if (water_tick) phase = uint32_t(uint64_t(tick) * bulk_water_hz / simulation_hz);
#endif
    const int x = phase & 1u ? nx - p.x - 1 : p.x;
    const int z = phase & 2u ? nz - p.z - 1 : p.z;
    // Match the scan's Y, chunk Z/X, then voxel Z/X order within each row.
    const uint64_t visit = ((((p.y * bz + z / block) * bx + x / block) * block + z % block) * block + x % block);
    replay_order = (uint64_t(1) << 48) | (visit << 8);
}
void World::advance_step() {
#else
void World::step() {
#endif
    sand_sweep = {};
    ++tick;
    grains.begin_tick(tick);
    if constexpr (paged_voxels) {
        // The preceding tick has finished using its stamps. Only resident
        // pages enter this bounded scan, irrespective of the logical map size.
        voxels.reclaim_vacant(32, [](const Voxel &cell) { return cell.kind == Empty; });
    }
    // This tag only distinguishes changes within the current step. Clear
    // stale marks before reusing a tag, leaving the physics clock intact.
    if (voxel_stamp == voxel_stamp_max) {
        voxels.for_each_stored([](Voxel &voxel) { voxel.stamp = 0; });
        voxel_stamp = 0;
    }
    ++voxel_stamp;
    // Separate update rates retain responsive fine sand without evaluating
    // the dense reservoir's connected water head twice per rendered frame.
    // A water update occurs when the cumulative schedule crosses a whole tick.
    // This also supports ratios such as 90 updates in 120 simulation ticks.
    const uint64_t water_phase = uint64_t(tick) * bulk_water_hz;
    water_tick = water_phase % simulation_hz < bulk_water_hz;
    uint32_t sweep_phase = tick;
#ifdef SOMEVOXEL_EXPERIMENTAL_WATER_SWEEP_PHASE
    // A fixed stride can sample the same orientation on every water tick.
    // This probe advances the shared sweep using the water tick index.
    if (water_tick) sweep_phase = uint32_t(water_phase / simulation_hz);
#endif
    const bool reverse_x = (sweep_phase & 1u) != 0;
    const bool reverse_z = (sweep_phase & 2u) != 0;
    const bool passive_bulk_water = !pulling_water && !winding;
    const bool defer_bulk_water = !water_tick && passive_bulk_water;
    moved_grains = 0;
    moved_gravel = 0;
    moved_rock = 0;
    moved_water_form = 0;
    debris_moved.fill(false);
    next_awake.clear();
    prepare_particle_forms();
    if (pulling) wake_field();
    if (water_tick) refresh_liquid_head();
    bool parallel_sand = false;
#if SOMEVOXEL_PARALLEL_SAND_WORKERS > 1
    // Include discovery, rejected plans and worker barriers in the choice.
    // An ordinary sweep pays none of those costs after the serial path wins.
    detail::BackendTiming *sand_sample = nullptr;
    std::chrono::steady_clock::time_point sand_sample_start;
    if (requested_sand_workers != 1 && grains.size() >= (pulling ? 4096u : 32768u) && sand_worker_count() > 1) {
        const bool scheduled_water = water_tick && !water_positions.empty();
        auto &timing = sand_sweep_timings[2 * int(pulling) + int(scheduled_water)];
        const bool adaptive = sand_schedule == SandSchedule::Adaptive;
        parallel_sand = !adaptive || timing.use_alternative(int64_t(grains.size()), active_count, 0);
        if (adaptive && timing.sampling()) {
            sand_sample = &timing;
            sand_sample_start = std::chrono::steady_clock::now();
        }
    }
#endif
    sample_sand_field_pressure(parallel_sand);
    sample_sand_pressure_pulses();
    active_count = 0;
    step_gravel();
    const auto sweep_start = profile_sand_sweep ? std::chrono::steady_clock::now() : std::chrono::steady_clock::time_point{};
    // Reuse the horizontal worklist for all eight voxel rows of a slab.
    // The traversal within each row stays bottom-up and alternates X/Z.
    const bool allow_settled_sand = !winding && airborne_earth_ejecta.empty();
#if SOMEVOXEL_PARALLEL_SAND_WORKERS > 1 && !defined(SOMEVOXEL_EXPERIMENTAL_SWEEP_REPLAY)
    const bool dry_flight = parallel_sand && !pulling;
#endif
    std::chrono::steady_clock::duration collect_time{};
    for (int cy = awake.next_slab(0); cy < by; cy = awake.next_slab(cy + 1)) {
        const auto collect_start = profile_sand_sweep ? std::chrono::steady_clock::now()
                                                     : std::chrono::steady_clock::time_point{};
        awake.collect(cy, reverse_x, reverse_z, slab_chunks);
        const int count = int(slab_chunks.size());
        if (profile_sand_sweep) collect_time += std::chrono::steady_clock::now() - collect_start;
        if (allow_settled_sand)
            for (int entry = 0; entry < count; ++entry) certify_settled_sand(slab_chunks[entry]);
        active_count += count;
        const int end_y = std::min(ny, (cy + 1) * block);
#if SOMEVOXEL_PARALLEL_SAND_WORKERS > 1
        const int band_height = parallel_sand && pulling ? select_sand_chunks() : 0;
        int band_start = cy * block, band_end = band_start;
#endif
        for (int y = cy * block; y < end_y; ++y) {
#if SOMEVOXEL_PARALLEL_SAND_WORKERS > 1 && !defined(SOMEVOXEL_EXPERIMENTAL_SWEEP_REPLAY)
            if (dry_flight && step_dry_layer(y, reverse_x, reverse_z)) continue;
            size_t dry_range = 0;
#endif
#if SOMEVOXEL_PARALLEL_SAND_WORKERS > 1
            if (band_height && y == band_end) {
                band_start = y;
                band_end = std::min(y + band_height, end_y);
                prepare_sand_band(y, band_end - y);
            }
#endif
            for (int entry = 0; entry < count; ++entry) {
#if SOMEVOXEL_PARALLEL_SAND_WORKERS > 1 && !defined(SOMEVOXEL_EXPERIMENTAL_SWEEP_REPLAY)
                if (dry_flight && dry_range < dry_ranges.size() && dry_ranges[dry_range].first == entry) {
                    const int end = dry_ranges[dry_range++].second;
                    if (publish_dry_range(y, entry, end, reverse_x, reverse_z)) {
                        entry = end - 1;
                        continue;
                    }
                }
#endif
                const I3 chunk = slab_chunks[entry];
                const int chunk_index = chunk_id(chunk);
                if (settled_sand_chunks[chunk_index]) {
                    if (allow_settled_sand && full_sand_neighborhood(chunk)) {
                        if (profile_sand_sweep) sand_sweep.settled_skipped += block * block;
                        continue;
                    }
                    settled_sand_chunks[chunk_index] = false;
                }
                if (!mobile_row_groups[(y * bz + chunk.z) * bx + chunk.x]) {
                    if (profile_sand_sweep) sand_sweep.empty_rows += block;
                    continue;
                }
                if (passive_bulk_water && skip_bulk_water_layer(chunk, chunk_index, y, defer_bulk_water)) continue;
#if SOMEVOXEL_PARALLEL_SAND_WORKERS > 1
                const int field_chunk = band_height ? sand_pull_offsets[entry] : -1;
#endif
                for (int z = 0; z < block; ++z) {
                    const I3 row(chunk.x * block, y, chunk.z * block + (reverse_z ? block - 1 - z : z));
                    const int row_start = flat(row);
                    const int row_id = row_start / block;
                    // Moving grains lose the spatial locality of their original IDs.
                    // Fetch the records for the row two visits ahead in this chunk.
                    if (paged_voxels && !grains.spatial() && z + 2 < block) {
                        const int upcoming = row_start + (reverse_z ? -2 : 2) * nx;
                        unsigned bits = sand_rows[upcoming / block];
                        if (bits) {
                            const Voxel *cells = voxels.resident_data(upcoming);
                            if (cells) {
                                for (; bits; bits &= bits - 1) {
                                    const int dx = next_row_cell(bits, false);
                                    prefetch_particle(&grains[cells[dx].occupant]);
                                }
                            }
                        }
                    }
                    unsigned mask = mobile_rows[row_id];
                    if (!mask) {
                        if (profile_sand_sweep) ++sand_sweep.empty_rows;
                        continue;
                    }
                    if (passive_bulk_water && bulk_water_rows[row_id]) {
                        if (defer_bulk_water) {
                            // These cells can only keep this chunk scheduled
                            // until the next bulk update. Moving water is still integrated.
                            next_awake.set(chunk);
                            mask &= ~unsigned(bulk_water_rows[row_id]);
                        } else if (mask == bulk_water_rows[row_id]) {
                            sweep_bulk_water_row(row, row_id, mask, reverse_x);
                            continue;
                        }
                    }
#if SOMEVOXEL_PARALLEL_SAND_WORKERS > 1
                    const SandPrediction *field_row = nullptr;
                    uint8_t *ready = nullptr;
                    if (field_chunk >= 0) {
                        const size_t layer = size_t(field_chunk) * (band_end - band_start) + y - band_start;
                        field_row = sand_pull_cache.data() + (layer * block + row.z % block) * block;
                        ready = &sand_ready_rows[layer * block + row.z % block];
                    }
#endif
                    while (mask) {
                        const uint32_t revision = sand_occupancy_revision;
                        const unsigned enclosed = enclosed_sand_row(row, row_id);
                        // Any earlier move can change a face in the remaining lanes.
                        do {
#if SOMEVOXEL_PARALLEL_SAND_WORKERS > 1
                            if (ready && (*ready & mask)) {
                                const unsigned pending = mask & ~unsigned(*ready);
                                unsigned done = mask;
                                if (pending) {
                                    const unsigned first = 1u << next_row_cell(pending, reverse_x);
                                    done &= reverse_x ? ~(2 * first - 1) : first - 1;
                                }
                                if (done) {
                                    *ready &= uint8_t(~done);
                                    mask &= ~done;
                                    next_awake.set(chunk);
                                    if (profile_sand_sweep) {
                                        for (unsigned bits = done; bits; bits &= bits - 1) {
                                            ++sand_sweep.parallel_integrated;
                                            ++sand_sweep.integrated;
                                        }
                                    }
                                    if (!mask) break;
                                }
                            }
#endif
                            const int x = next_row_cell(mask, reverse_x);
                            const unsigned bit = 1u << x;
                            mask &= ~bit;
                            const I3 cell(row.x + x, row.y, row.z);
                            const SandPull *pull = nullptr;
#if SOMEVOXEL_PARALLEL_SAND_WORKERS > 1
                            if (field_row) pull = &field_row[x].pull;
#endif
                            update_voxel(cell, row_start + x, (enclosed & bit) != 0, pull);
                        } while (mask && revision == sand_occupancy_revision);
                    }
                }
            }
        }
    }
#if SOMEVOXEL_PARALLEL_SAND_WORKERS > 1
    sand_band_end = 0;
    if (sand_sample) {
        const auto elapsed = std::chrono::steady_clock::now() - sand_sample_start;
        sand_sample->measured(std::chrono::duration_cast<std::chrono::nanoseconds>(elapsed).count());
    }
#endif
    if (profile_sand_sweep) {
        sand_sweep.collect_us = std::chrono::duration_cast<std::chrono::microseconds>(collect_time).count();
        sand_sweep.time_us = std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now() - sweep_start).count();
    }
    awake.swap(next_awake);
    finish_packed_fractures();
#ifdef SOMEVOXEL_EXPERIMENTAL_SWEEP_REPLAY
}

void World::finish_step() {
#endif
    finish_contact_compaction();
    finish_terrain_fractures();
    step_earth_wave();
    step_fire_jet();
    step_elements();
    step_humidity();
    refresh_element_support();
    refresh_vine_support();
    if constexpr (refinement >= 18) {
        grains.reclaim([&](int first, int end) {
            for (int row = first / block; row <= (end - 1) / block; ++row)
                if (sand_rows[row]) return false;
            return true;
        });
    }
    if (moved_grains || moved_gravel) ++sand_revision;
    if (moved_rock) ++rock_revision;
    if (moved_water_form) ++water_form_revision;
}

} // namespace somevoxel
