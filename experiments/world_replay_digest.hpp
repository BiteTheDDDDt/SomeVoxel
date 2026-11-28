#pragma once

#include "core/world.hpp"

#include <cstring>

namespace somevoxel {
// Hash the simulation's actual motion state in stable particle order. Following the
// material inventories avoids walking hundreds of millions of empty cells at 1 cm.
class WorldReplayDigest {
    uint64_t hash = 14695981039346656037ull;
    void add(uint32_t value) { hash = (hash ^ value) * 1099511628211ull; }
    void vector(Vec3 v) {
        for (int axis = 0; axis < 3; ++axis) {
            uint32_t bits;
            static_assert(sizeof(bits) == sizeof(float));
            std::memcpy(&bits, &v[axis], sizeof(bits));
            add(bits);
        }
    }
    void grain(const World::Grain &g) {
        add(g.position);
        add(g.previous);
        add(g.moved);
        add(g.extent);
        add(g.blocked_faces);
        add(g.sand_units);
        vector(g.velocity);
        vector(g.travel);
    }

public:
    uint64_t checkpoint(const World &w) {
        add(w.tick);
        const auto add_records = [&](const auto &particles) {
            add(uint32_t(particles.size()));
            for (const auto &g : particles) {
                grain(g);
                add(w.voxels[g.position].kind);
                add(w.voxels[g.position].occupant);
            }
        };
        add_records(w.grains); add_records(w.gravel); add_records(w.rock_fragments);
        add(uint32_t(w.water_positions.size()));
        for (int p : w.water_positions) {
            add(p);
            add(w.voxels[p].kind);
            add(w.voxels[p].occupant);
            add(w.liquid_head.get(p));
            if (w.voxels[p].liquid_moving) grain(w.liquid_particle(p));
        }
        const auto peak = w.sand_impact_peak(World::Stone);
        if (peak) vector({peak->speed, peak->impulse, 0.f});
        return hash;
    }
};
} // namespace somevoxel
