// Included in world.cpp inside namespace somevoxel. Each layer sees the
// completed lower layers, exactly as in the ordered bottom-up sweep.
bool World::plan_dry_support(I3 from, int index, const Grain &grain, DryChunk &plan, DryRow &row, int x,
        bool closed_diagonals) const {
    const int support = index - slice;
    const auto &lower = voxels[support];
    const bool sand = lower.kind == Sand;
    const bool fixed = !sand && retains_grain_face(support);
    if ((!sand && !fixed) || lower.formed) return false;
    // The published range can remove a horizontal neighbor and add sand
    // below it, but cannot remove an already occupied lower diagonal. Only
    // rely on an upper neighbor when it is an immobile obstacle.
    if (!closed_diagonals) {
        for (I3 side : cardinal()) {
            const I3 neighbor = from + side;
            if (!can_enter(neighbor + I3(0, -1, 0), Sand)) continue;
            if (can_enter(neighbor, Sand) || mobile_at(flat(neighbor))) return false;
        }
    }
    if constexpr (sand_density * 0.12f * gravity > sand_yield_pressure) {
        if (fixed && sample_sand_pressure_at(from)) return false;
    }
    auto &lane = row.lanes[x];
    lane = {0.f, 0.f, 0, uint8_t(grain.blocked_faces & ~grain_axis_faces(1)), false};
    if (fixed) lane.blocked |= grain_face_bit(1, -1);
    if (grain.velocity.y != 0.f || winding || !airborne_earth_ejecta.empty()) ++plan.integrated;
    else lane.velocity = grain.velocity.y; // The resting exit preserves signed zero.
    if (grain.velocity.y >= -0.3f) return true;

    ++plan.contacts;
    if (fixed) return grain.velocity.y >= -2.4f; // Strong impacts can fracture terrain.
    const auto &other = grains[lower.occupant];
    if (other.velocity.y > 0.f) return false;
    const float closing = other.velocity.y - grain.velocity.y;
    if (closing >= minimum_sand_compaction_speed) return false;
    float speed = grain.velocity.y;
    if (closing > 0.f) {
        speed = shared_sand_speed(speed, other.velocity.y);
        // The support receives the shared impulse before subsequent integration.
        if (speed != integrated_speed(speed, 0.f)) return false;
        row.shared_impulses |= uint8_t(1u << x);
        ++plan.impulses;
    }
    lane.velocity = integrated_speed(speed, 0.f);
    lane.travel = lane.velocity * dt;
    if (std::abs(lane.travel) >= scale) return false; // A second face needs arbitration.
    lane.integrated_axes = true;
    plan.wake |= lane.velocity * lane.velocity > 0.0009f;
    return true;
}

bool World::plan_dry_chunk(I3 chunk, int y, DryChunk &plan) const {
    plan.integrated = plan.faces = plan.moved = plan.empty_rows = plan.contacts = plan.impulses = 0;
    plan.wake = false;
    if (settled_sand_chunks[chunk_id(chunk)]) return false;
    for (int z = 0; z < block; ++z) {
        const int first = flat({chunk.x * block, y, chunk.z * block + z});
        auto &row = plan.rows[z];
        row.particles = mobile_rows[first / block];
        row.departures = row.shared_impulses = 0;
        if (!row.particles) { ++plan.empty_rows; continue; }
        row.arrivals.fill(0);
        int closed_diagonals = -1;
        for (unsigned bits = row.particles; bits; bits &= bits - 1) {
            const int x = next_row_cell(bits, false);
            const int index = first + x;
            const auto &voxel = voxels[index];
            if (voxel.kind != Sand || voxel.formed || voxel.stamp == voxel_stamp || body_at(index - slice)) return false;
            const auto &grain = grains[voxel.occupant];
            if (grain.velocity.x != 0.f || grain.velocity.z != 0.f || grain.velocity.y > 0.f) return false;
            const I3 from(chunk.x * block + x, y, chunk.z * block + z);
            if ((winding && wind_pressure(particle_center(from, grain.extent)) > 0.f) ||
                    (!airborne_earth_ejecta.empty() && airborne_earth_ejecta.count(index))) return false;
            if (voxels[index - slice].kind != Empty) {
                if (closed_diagonals == -1) {
                    // Prove all four diagonal lower cells occupied eight lanes at a time.
                    const int below = (first - slice) / block;
                    const unsigned center = sand_rows[below];
                    const unsigned left = (center << 1) | (chunk.x ? sand_rows[below - 1] >> 7 : 1);
                    const unsigned right = (center >> 1) | (chunk.x + 1 < bx ? (sand_rows[below + 1] & 1) << 7 : 128);
                    const unsigned north = from.z ? sand_rows[below - bx] : 255;
                    const unsigned south = from.z + 1 < nz ? sand_rows[below + bx] : 255;
                    closed_diagonals = int(left & right & north & south);
                }
                if (!plan_dry_support(from, index, grain, plan, row, x, (closed_diagonals & (1u << x)) != 0)) return false;
                continue;
            }
            if (grain.blocked_faces & grain_face_bit(1, -1)) return false;
            Grain trial = grain;
            int direction = 0;
            float interval = 0.f;
            float crossing = integrate_axis(trial, 1, -gravity, direction, interval);
            int drop = 0;
            while (crossing <= 1.000001f) {
                ++drop;
                if (drop > dry_max_drop || drop > y || (drop > 1 &&
                        (voxels[index - drop * slice].kind != Empty || body_at(index - drop * slice))))
                    return false;
                trial.travel.y += scale;
                crossing += interval;
            }
            row.lanes[x] = {trial.velocity.y, trial.travel.y, uint8_t(drop), trial.blocked_faces, true};
            const uint8_t bit = uint8_t(1u << x);
            if (drop) {
                // The ordered move also transports heat/wetting records and
                // exposes grains to adjacent water. Leave such moves in place
                // in the ordering, even when the destination itself is empty.
                const int target = index - drop * slice;
                const I3 to(from.x, y - drop, from.z);
                if ((!water_positions.empty() && water_in_contact_chunks(to) && has_water_contact(to)) ||
                        (!wet_sand.empty() && wet_sand.count(index)) ||
                        (!reaction_cells.empty() && (reaction_cells.count(index) || reaction_cells.count(target))) ||
                        (!wetted_fuel.empty() && (wetted_fuel.count(index) || wetted_fuel.count(target))) ||
                        (!airborne_earth_ejecta.empty() && airborne_earth_ejecta.count(target))) return false;
                row.arrivals[drop] |= bit;
                row.departures |= bit;
                ++plan.moved;
            }
            plan.wake |= trial.velocity.y * trial.velocity.y > 0.0009f;
            ++plan.integrated;
            plan.faces += drop;
        }
    }
    return true;
}

void World::plan_dry_range(int y, int first, int end) {
    auto &pool = sand_worker_pool();
    pool.run([&](int worker) {
        const int limit = first + (end - first) * int64_t(worker + 1) / pool.count;
        for (int i = first + (end - first) * int64_t(worker) / pool.count; i < limit; ++i) {
            auto &plan = dry_layer[i];
            plan.valid = plan_dry_chunk(slab_chunks[i], y, plan);
        }
    });
}

bool World::step_dry_layer(int y, bool reverse_x, bool reverse_z) {
    dry_ranges.clear();
    if (!y || slab_chunks.size() < 32) return false;
    // A reservoir or a mature pile may have many active rows and very few
    // falling grains. Probe one open lane per candidate chunk before dispatch.
    bool occupied = false;
    int promising = 0;
    for (I3 chunk : slab_chunks) {
        unsigned rows = mobile_row_groups[(y * bz + chunk.z) * bx + chunk.x];
        if (!rows) continue;
        occupied = true;
        if (!sand_chunk_counts[chunk_id(chunk)]) continue;
        for (; rows; rows &= rows - 1) {
            const int z = chunk.z * block + next_row_cell(rows, false);
            const int row = (y * nz + z) * bx + chunk.x;
            const unsigned sand = sand_rows[row];
            if (!sand) continue;
            const unsigned open = sand & ~unsigned(mobile_rows[row - slice / block]);
            const int i = row * block + next_row_cell(open ? open : sand, false);
            const Voxel &v = voxels[i];
            const Grain &g = grains[v.occupant];
            if (!v.formed && v.stamp != voxel_stamp &&
                    g.velocity.x == 0.f && g.velocity.z == 0.f && g.velocity.y <= 0.f &&
                    (voxels[i - slice].kind == Empty || g.velocity.y < -0.3f)) ++promising;
            break;
        }
        if (promising >= 12) break;
    }
    if (!occupied) {
        if (profile_sand_sweep) sand_sweep.empty_rows += int64_t(block) * slab_chunks.size();
        return true;
    }
    if (promising < 12) return false;
    dry_layer.resize(slab_chunks.size());
    const int count = int(dry_layer.size());
    plan_dry_range(y, 0, count);
    int start = 0, population = 0, contacts = 0;
    for (int i = 0; i <= count; ++i) {
        if (i < count && dry_layer[i].valid) {
            population += dry_layer[i].integrated;
            contacts += dry_layer[i].contacts;
            continue;
        }
        if (start == 0 && i == count) return publish_dry_range(y, start, i, reverse_x, reverse_z);
        if (population >= 1024 || (contacts && population >= 256)) dry_ranges.emplace_back(start, i);
        start = i + 1;
        population = contacts = 0;
    }
    return false;
}

bool World::publish_dry_range(int y, int first, int end, bool reverse_x, bool reverse_z) {
    // An earlier ordered contact can change a neighboring grain or open a
    // cell. Validate the range again after any such prefix has committed.
    if (first) {
        plan_dry_range(y, first, end);
        for (int i = first; i < end; ++i) if (!dry_layer[i].valid) return false;
    }

    // Publish the shared masks on the caller. A byte represents eight X
    // lanes, so matching departures and arrivals take one write per row.
    for (int i = first; i < end; ++i) {
        const auto &plan = dry_layer[i];
        const I3 chunk = slab_chunks[i];
        if (plan.wake) next_awake.set(chunk);
        if (plan.impulses) {
            const I3 lower(chunk.x, (y - 1) / block, chunk.z);
            next_awake.set(lower);
            settled_sand_chunks[chunk_id(lower)] = false;
        }
        if (profile_sand_sweep) {
            sand_sweep.integrated += plan.integrated;
            sand_sweep.parallel_integrated += plan.integrated;
            sand_sweep.tested_faces += plan.faces;
            sand_sweep.crossed_faces += plan.faces;
            sand_sweep.empty_rows += plan.empty_rows;
            sand_sweep.contacts += plan.contacts;
            sand_sweep.parallel_contacts += plan.contacts;
            sand_sweep.parallel_sand_impulses += plan.impulses;
        }
        if (!plan.moved) continue;
        moved_grains += plan.moved;
        sand_occupancy_revision += uint32_t(2 * plan.moved);
        for (int zi = 0; zi < block; ++zi) {
            const int z = reverse_z ? block - 1 - zi : zi;
            const auto &row = plan.rows[z];
            if (!row.departures) continue;
            const I3 from(chunk.x * block, y, chunk.z * block + z);
            const int row_start = flat(from);
            const auto set_rows = [&](int drop, unsigned bits, bool add) {
                const int cell = row_start - drop * slice;
                set_mobile_mask(cell / block, uint8_t(bits), add);
                sand_rows.set_bit(cell / block, uint8_t(bits), add);
                const I3 lo(from.x + next_row_cell(bits, false), y - drop, from.z);
                const I3 hi(from.x + next_row_cell(bits, true), y - drop, from.z);
                wake_box(lo, hi, next_awake);
            };
            set_rows(0, row.departures, false);
            for (int drop = 1; drop <= dry_max_drop; ++drop) {
                const unsigned arrivals = row.arrivals[drop];
                if (!arrivals) continue;
                set_rows(drop, arrivals, true);
                if constexpr (paged_voxels) {
                    // The eight aligned X lanes share a page. Allocate it before
                    // workers write disjoint destinations in that page.
                    voxels.edit(row_start - drop * slice);
                    if (grains.spatial()) grains.ensure(row_start - drop * slice);
                }
                const int cy = (y - drop) / block;
                if (chunk.y != cy) {
                    int count = 0;
                    for (unsigned bits = arrivals; bits; bits &= bits - 1) ++count;
                    change_sand_count(chunk_id(chunk), -count);
                    change_sand_count(chunk_id({chunk.x, cy, chunk.z}), count);
                }
            }
            if (!sand_tile_dirty.empty()) {
                for (unsigned bits = row.departures; bits;) {
                    const int x = next_row_cell(bits, reverse_x);
                    bits &= ~(1u << x);
                    mark_sand_tiles({from.x + x, y, from.z});
                    mark_sand_tiles({from.x + x, y - row.lanes[x].drop, from.z});
                }
            }
        }
    }
    auto &pool = sand_worker_pool();
    pool.run([&](int worker) {
        const int limit = first + (end - first) * int64_t(worker + 1) / pool.count;
        for (int i = first + (end - first) * int64_t(worker) / pool.count; i < limit; ++i) {
            const auto &plan = dry_layer[i];
            const I3 chunk = slab_chunks[i];
            for (int z = 0; z < block; ++z) {
                const auto &row = plan.rows[z];
                const int row_start = flat({chunk.x * block, y, chunk.z * block + z});
                for (unsigned bits = row.particles; bits; bits &= bits - 1) {
                    const int x = next_row_cell(bits, false), index = row_start + x;
                    const auto &lane = row.lanes[x];
                    Grain &grain = grains[voxels[index].occupant];
                    if (row.shared_impulses & (1u << x))
                        grains[voxels[index - slice].occupant].velocity.y = lane.velocity;
                    grain.velocity.y = lane.velocity;
                    if (lane.integrated_axes) {
                        // Match the scalar integration of signed-zero horizontal travel.
                        grain.velocity.x = grain.velocity.z = 0.f;
                        grain.travel.x += 0.f;
                        grain.travel.z += 0.f;
                    }
                    grain.travel.y = lane.travel;
                    grain.blocked_faces = lane.blocked;
                    if (lane.drop) {
                        const int target = index - lane.drop * slice;
                        if (grain.moved != tick) grain.previous = index;
                        grain.position = target;
                        grain.moved = tick;
                        grains.relocate(voxels[index].occupant, index, target);
                        Voxel &source = voxels.edit(index), &arrival = voxels.edit(target);
                        std::swap(source, arrival);
                        source.stamp = arrival.stamp = voxel_stamp;
                    }
                }
            }
        }
    });
    return true;
}
