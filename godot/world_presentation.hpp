#pragma once

#include "../core/world.hpp"
#include <godot_cpp/variant/array.hpp>
#include <godot_cpp/variant/aabb.hpp>
#include <godot_cpp/variant/packed_byte_array.hpp>
#include <godot_cpp/variant/packed_color_array.hpp>
#include <godot_cpp/variant/packed_float32_array.hpp>
#include <godot_cpp/variant/packed_int32_array.hpp>
#include <godot_cpp/variant/packed_vector3_array.hpp>
#include <godot_cpp/variant/variant.hpp>
#include <godot_cpp/variant/vector3.hpp>
#include <godot_cpp/variant/vector3i.hpp>

namespace somevoxel {

inline godot::Vector3 to_godot(Vec3 v) { return {v.x, v.y, v.z}; }
inline Vec3 from_godot(godot::Vector3 v) { return {v.x, v.y, v.z}; }
inline Cell from_godot(godot::Vector3i v) { return {v.x, v.y, v.z}; }

class WorldPresentation final : public World {
    using V3 = Vec3;
    using I3 = Cell;
    uint32_t sand_visibility_tick = 0;
    bool sand_visibility_moved = false;
    std::unordered_set<int> published_water_patches, published_stone_patches;

    static void remember_patch(std::unordered_set<int> &published, int id, const godot::Array &mesh) {
        if (mesh.is_empty()) published.erase(id);
        else published.insert(id);
    }

#ifdef SOMEVOXEL_PARALLEL_RENDER_WORKERS
    mutable std::unique_ptr<HeadWorkers> render_workers;
    std::array<std::vector<int>, SOMEVOXEL_PARALLEL_RENDER_WORKERS> worker_visibility;
#endif

public:
    bool load_boxes(const int32_t *layout, size_t length) {
        if (!World::load_boxes(layout, length)) return false;
        // First clear draws that survived the previous map. The input boxes
        // bound every initially wet patch and every patch containing terrain.
        std::fill(water_dirty.begin(), water_dirty.end(), 0);
        std::fill(stone_dirty.begin(), stone_dirty.end(), 0);
        for (int id : published_water_patches) water_dirty[id] = 1;
        for (int id : published_stone_patches) stone_dirty[id] = 1;
        stone_patch_heights.assign(stone_dirty.size(), 0);
        for (size_t i = 0; i < length; i += 7) {
            const bool stone = layout[i + 6] == Stone;
            if (!stone && layout[i + 6] != Water) continue;
            const int width = stone ? stone_patch_width : patch_width;
            const int columns = stone ? stone_patch_x : patch_x;
            auto &dirty = stone ? stone_dirty : water_dirty;
            for (int z = layout[i + 2] / width; z <= (layout[i + 5] - 1) / width; ++z) {
                for (int x = layout[i] / width; x <= (layout[i + 3] - 1) / width; ++x) {
                    const int id = z * columns + x;
                    dirty[id] = 1;
                    if (stone) stone_patch_heights[id] = std::max(stone_patch_heights[id], uint16_t(layout[i + 4]));
                }
            }
        }
        return true;
    }

    godot::PackedFloat32Array sand_buffer(float alpha) const {
        return build_particle_buffer(Sand, alpha, grain_count(), nullptr);
    }

    template <typename Motion>
    V3 grain_render_position(const Motion &grain, float blend) const {
        const V3 destination = center(decode(grain.position));
        return grain.moved == tick && grain.previous != grain.position
            ? center(decode(grain.previous)).lerp(destination, blend) : destination;
    }

    godot::PackedFloat32Array rock_buffer(float alpha) const {
        return build_particle_buffer(Rock, alpha, int(rock_fragments.size()), nullptr);
    }

    godot::Array visible_sand_buffer(float alpha, int previous_capacity) {
        return particle_batch(Sand, alpha, previous_capacity, true);
    }

    godot::Array particle_batch(int material, float alpha, int previous_capacity, bool cull) {
        const bool debris = structure_kind(material);
        if (material != Sand && material != Rock && material != Water && !debris) return {};
        const bool filter = material == Sand && cull;
        if (filter) update_sand_visibility();
        int count = material == Water ? formed_water_count : material == Rock ? int(rock_fragments.size())
            : filter ? int(visible_sand.size() + gravel.size()) : grain_count();
        if (debris) {
            const auto &particles = element_grains[element_grain_slot(Kind(material))];
            count = int(std::count_if(particles.begin(), particles.end(), [&](const Grain &grain) {
                return mobile_at(grain.position);
            }));
        }
        int capacity = count;
        if (count > 0 && (material != Sand || filter)) {
            const int padded = (count + 511) & ~511;
            capacity = previous_capacity < count || previous_capacity > padded + std::max(padded / 2, 512)
                ? padded : previous_capacity;
        }
        godot::Array result;
        result.push_back(count);
        result.push_back(capacity);
        result.push_back(build_particle_buffer(material, alpha, capacity, filter ? &visible_sand : nullptr));
        return result;
    }

    void update_sand_visibility() {
        if (visibility_revision != sand_revision || (sand_visibility_moved && sand_visibility_tick != tick)) {
            visible_sand.clear();
            const auto select = [&](int start, int end, std::vector<int> &visible) {
                int previous_row = -1;
                unsigned enclosed = 0;
                const auto is_enclosed = [&](int position) {
                    const int row = position / block;
                    if (row != previous_row) {
                        enclosed = enclosed_sand_row(decode(row * block), row);
                        previous_row = row;
                    }
                    return (enclosed & (1u << (position % block))) != 0;
                };
                if (grains.spatial()) {
                    for (int i = start; i < end; ++i) {
                        const auto motion = grains.presentation_at(i);
                        if (!grain_interpolates(motion) && is_enclosed(motion.position)) continue;
                        visible.push_back(i);
                    }
                    return;
                }
                for (int i = start; i < end; ++i) {
                    const Grain &grain = grains[i];
                    if (!grain_interpolates(grain) && is_enclosed(grain.position)) continue;
                    visible.push_back(i);
                }
            };
#ifdef SOMEVOXEL_PARALLEL_RENDER_WORKERS
            if (grains.size() >= 65536) {
                constexpr int count = SOMEVOXEL_PARALLEL_RENDER_WORKERS;
                if (!render_workers) render_workers = std::make_unique<HeadWorkers>(count);
                render_workers->run([&](int worker) {
                    auto &visible = worker_visibility[worker];
                    visible.clear();
                    select(int(grains.size() * worker / count), int(grains.size() * (worker + 1) / count), visible);
                });
                for (const auto &visible : worker_visibility)
                    visible_sand.insert(visible_sand.end(), visible.begin(), visible.end());
            } else
#endif
                select(0, int(grains.size()), visible_sand);
            visibility_revision = sand_revision;
            sand_visibility_tick = tick;
            sand_visibility_moved = moved_grains != 0;
        }
    }

    template <typename Motion>
    bool grain_interpolates(const Motion &grain) const { return grain.moved == tick && grain.previous != grain.position; }

    bool exposed_sand(I3 p, int i) const {
        // Only stationary grains buried behind six sand neighbors are invisible.
        return p.x == 0 || p.x == nx - 1 || p.y == 0 || p.y == ny - 1 || p.z == 0 || p.z == nz - 1 ||
            voxels[i - 1].kind != Sand || voxels[i + 1].kind != Sand ||
            voxels[i - nx].kind != Sand || voxels[i + nx].kind != Sand ||
            voxels[i - slice].kind != Sand || voxels[i + slice].kind != Sand;
    }

    static V3 sand_color(float tint) {
        return V3(0.56f + tint * 0.19f, 0.29f + tint * 0.14f, 0.115f + tint * 0.093f);
    }

    static V3 gravel_color(int extent, bool compacted, float tint) {
        const V3 base = extent == 8 ? V3(0.24f, 0.104f, 0.065f) :
            extent == 4 ? V3(0.33f, 0.153f, 0.075f) : V3(0.41f, 0.218f, 0.11f);
        const V3 color = base + V3(tint * 0.09f, tint * 0.06f, tint * 0.04f);
        return color * (compacted ? 0.74f : 1.f);
    }

    godot::PackedByteArray sand_palette() const {
        godot::PackedFloat32Array values;
        values.resize(256 * 8 * 4);
        float *out = values.ptrw();
        for (int style = 0; style < 8; ++style) {
            for (int tint = 0; tint < 256; ++tint) {
                const int extent = 1 << (style & 3);
                const V3 color = extent == 1 ? sand_color(tint / 255.f) :
                    gravel_color(extent, (style & 4) != 0, tint / 255.f);
                *out++ = color.x;
                *out++ = color.y;
                *out++ = color.z;
                *out++ = 1.0f;
            }
        }
        return values.to_byte_array();
    }

    static constexpr int coordinate_bits(int axis_size) {
        int bits = 0;
        for (int last = axis_size - 1; last > 0; last >>= 1) ++bits;
        return bits;
    }

#include "detail/sand_tiles.hpp"

    // Full endpoint indices avoid a range-dependent format change when spells move
    // a particle across a long distance. Each coarse record keeps its palette style.
public:
    godot::Array sand_draw_state() const {
        const size_t fine = grains.size(), coarse = gravel.size(), count = fine + coarse;
        godot::PackedByteArray current, previous, styles;
        if (current.resize(count * sizeof(int32_t)) != godot::OK ||
            previous.resize(count * sizeof(int32_t)) != godot::OK ||
            styles.resize(coarse * sizeof(uint32_t)) != godot::OK) return {};
        if (count) {
            auto *p = reinterpret_cast<int32_t *>(current.ptrw());
            auto *q = reinterpret_cast<int32_t *>(previous.ptrw());
            grains.copy_presentation(p, q, tick);
            auto *style = coarse ? reinterpret_cast<uint32_t *>(styles.ptrw()) : nullptr;
            for (size_t i = 0; i < coarse; ++i) {
                const Grain &g = gravel[i];
                p[fine+i] = g.position;
                q[fine+i] = grain_interpolates(g) ? g.previous : g.position;
                style[i] = (g.extent == 8 ? 3u : g.extent == 4 ? 2u : 1u) | (g.sand_units ? 4u : 0u);
            }
        }
        godot::Array result;
        result.push_back(godot::Vector3i(nx, ny, nz));
        result.push_back(int(fine));
        result.push_back(int(coarse));
        result.push_back(current);
        result.push_back(previous);
        result.push_back(styles);
        return result;
    }

    // Both encodings preserve grain order and interpolation endpoints. A short
    // packet stores the flat cell, palette entry and signed XYZ displacement.
    template <bool Compact = false>
    godot::Array sand_snapshot(bool cull, int previous_rows) {
        if (cull) update_sand_visibility();
        const int sand_count = int(cull ? visible_sand.size() : grains.size());
        const int count = sand_count + int(gravel.size());
        constexpr int width = 1024;
        const int needed = count / width + int(count % width != 0);
        if (needed > 16384) return {};
        const int reserve = Compact && previous_rows < needed ? needed / 8 : 0;
        const int padded = std::min(16384, (needed + reserve + 3) & ~3);
        int rows = padded;
        if (count != 0 && previous_rows >= needed && previous_rows <= 16384 &&
                previous_rows <= padded + std::max(padded / 2, 4))
            rows = previous_rows;
        constexpr I3 bits = sand_texture_layout();
        constexpr size_t texel_bytes = Compact ? 4 * sizeof(uint16_t) : 4 * sizeof(float);
        godot::PackedByteArray data;
        if (data.resize(size_t(rows) * width * texel_bytes) != godot::OK) return {};
        uint8_t *cells = data.ptrw();
        const auto write_grain = [&](size_t instance, const auto &grain, int index, int style) {
            if constexpr (Compact) {
                uint32_t flags = (hash(uint32_t(index)) & 255u) | (uint32_t(style) << 8);
                if (grain_interpolates(grain)) {
                    const I3 delta = decode(grain.previous) - decode(grain.position);
                    if (delta.x < -64 || delta.x > 63 || delta.y < -64 || delta.y > 63 ||
                            delta.z < -64 || delta.z > 63) return false;
                    flags |= ((uint32_t(delta.x) & 127) << 11) | ((uint32_t(delta.y) & 127) << 18) |
                        ((uint32_t(delta.z) & 127) << 25);
                }
                const uint32_t cell = uint32_t(grain.position);
                const uint16_t texel[4] = {uint16_t(cell), uint16_t(cell >> 16), uint16_t(flags), uint16_t(flags >> 16)};
                std::memcpy(cells + instance * texel_bytes, texel, sizeof(texel));
                return true;
            }
            const I3 current = decode(grain.position);
            const I3 previous = grain_interpolates(grain) ? decode(grain.previous) : current;
            float texel[4];
            write_sand_texel(texel, current, previous, bits, index, style);
            std::memcpy(cells + instance * texel_bytes, texel, sizeof(texel));
            return true;
        };
        const auto pack_sand = [&](int start, int end) {
            if (grains.spatial()) {
                for (int i = start; i < end; ++i) {
                    const int index = cull ? visible_sand[i] : i;
                    if (!write_grain(i, grains.presentation_at(index), index, 0)) return false;
                }
                return true;
            }
            for (int i = start; i < end; ++i) {
                const int index = cull ? visible_sand[i] : i;
                if (!write_grain(i, grains[index], index, 0)) return false;
            }
            return true;
        };
        bool packed = true;
#ifdef SOMEVOXEL_PARALLEL_RENDER_WORKERS
        if (sand_count >= 65536) {
            constexpr int workers = SOMEVOXEL_PARALLEL_RENDER_WORKERS;
            if (!render_workers) render_workers = std::make_unique<HeadWorkers>(workers);
            std::array<uint8_t, workers> valid{};
            render_workers->run([&](int id) {
                valid[id] = pack_sand(int(int64_t(sand_count) * id / workers), int(int64_t(sand_count) * (id + 1) / workers));
            });
            packed = std::all_of(valid.begin(), valid.end(), [](uint8_t ok) { return ok != 0; });
        } else
#endif
            packed = pack_sand(0, sand_count);
        for (int i = 0; i < int(gravel.size()); ++i) {
            const Grain &grain = gravel[i];
            const int style = (grain.extent == 8 ? 3 : grain.extent == 4 ? 2 : 1) | (grain.sand_units ? 4 : 0);
            packed &= write_grain(sand_count + i, grain, i, style);
        }
        if constexpr (Compact) {
            if (!packed) {
                // Public operations can move a particle repeatedly in one tick.
                // Keep those endpoints exact by returning a wide snapshot.
                data.clear();
                auto wide = sand_snapshot<false>(cull, previous_rows);
                if (!wide.is_empty()) wide.push_back(false);
                return wide;
            }
        }
        if (rows * width > count)
            std::memset(cells + size_t(count) * texel_bytes, 0, size_t(rows * width - count) * texel_bytes);
        godot::Array result;
        result.push_back(count);
        result.push_back(width);
        result.push_back(rows);
        result.push_back(data);
        result.push_back(Compact ? godot::Vector3i(-nx, ny, nz) : godot::Vector3i(bits.x, bits.y, bits.z));
        if constexpr (Compact) result.push_back(true);
        return result;
    }

    template <typename Motion>
    void append_particle_transform(float *&data, const Motion &grain, float blend, float size_factor, int extent) const {
        const float half_cell_offset = (extent - 1) * 0.5f * scale;
        const V3 p = grain_render_position(grain, blend) + V3(half_cell_offset, half_cell_offset, half_cell_offset);
        const float size = size_factor * scale * extent;
        const std::array<float, 12> transform = {size, 0, 0, p.x, 0, size, 0, p.y, 0, 0, size, p.z};
        std::copy(transform.begin(), transform.end(), data);
        data += transform.size();
    }

    template <bool Colored, typename Palette, typename Particles>
    void append_particle_instances(float *&data, const Particles &particles,
            const std::vector<int> *selection, float blend, float size_factor, Palette color,
            int start = 0, int end = -1) const {
        if (end < 0) end = selection == nullptr ? int(particles.size()) : int(selection->size());
        const auto append = [&](int i, const auto &grain, int extent) {
            append_particle_transform(data, grain, blend, size_factor, extent);
            if constexpr (Colored) {
                const V3 rgb = color(grain, (hash(uint32_t(i)) & 255u) / 255.f);
                *data++ = rgb.x;
                *data++ = rgb.y;
                *data++ = rgb.z;
                *data++ = 1.0f;
            }
        };
        if constexpr (std::is_same_v<Particles, SandRecords>) {
            if (particles.spatial()) {
                for (int entry = start; entry < end; ++entry) {
                    const int i = selection == nullptr ? entry : (*selection)[entry];
                    append(i, particles.presentation_at(i), 1);
                }
                return;
            }
        }
        for (int entry = start; entry < end; ++entry) {
            const int i = selection == nullptr ? entry : (*selection)[entry];
            const Grain &grain = particles[i];
            append(i, grain, grain.extent);
        }
    }

    godot::PackedFloat32Array build_particle_buffer(int material, float alpha, int capacity,
            const std::vector<int> *selection) const {
        godot::PackedFloat32Array buffer;
        const float blend = std::isfinite(alpha) ? std::clamp(alpha, 0.f, 1.f) : 1.f;
        if (material == Water) {
            buffer.resize(capacity * 12);
            float *data = buffer.ptrw();
            for (const auto &entry : form_motion) {
                if (voxels[entry.first].kind != Water) continue;
                const auto &grain = liquid_particle(entry.first);
                append_particle_transform(data, grain, blend, 0.98f, grain.extent);
            }
        } else if (material == Rock) {
            buffer.resize(capacity * 12);
            float *data = buffer.ptrw();
            append_particle_instances<false>(data, rock_fragments, nullptr, blend, 0.99f, nullptr);
        } else if (structure_kind(material)) {
            buffer.resize(capacity * 12);
            float *data = buffer.ptrw();
            for (const Grain &grain : element_grains[element_grain_slot(Kind(material))])
                if (mobile_at(grain.position)) append_particle_transform(data, grain, blend, 0.985f, grain.extent);
        } else {
            buffer.resize(capacity * 16);
            float *data = buffer.ptrw();
            const auto sand_color = [](const auto &, float tint) {
                return WorldPresentation::sand_color(tint);
            };
#ifdef SOMEVOXEL_PARALLEL_RENDER_WORKERS
            const size_t grain_count = selection ? selection->size() : grains.size();
            if (grain_count >= 65536) {
                constexpr int count = SOMEVOXEL_PARALLEL_RENDER_WORKERS;
                if (!render_workers) render_workers = std::make_unique<HeadWorkers>(count);
                render_workers->run([&](int worker) {
                    const int start = int(grain_count * worker / count);
                    const int end = int(grain_count * (worker + 1) / count);
                    float *output = data + size_t(start) * 16;
                    append_particle_instances<true>(output, grains, selection, blend, 0.974f, sand_color, start, end);
                });
                data += grain_count * 16;
            } else
#endif
                append_particle_instances<true>(data, grains, selection, blend, 0.974f, sand_color);
            append_particle_instances<true>(data, gravel, nullptr, blend, 0.98f, [](const Grain &grain, float tint) {
                return WorldPresentation::gravel_color(grain.extent, grain.sand_units != 0, tint);
            });
        }
        return buffer;
    }

    godot::Array build_surface(int material, const std::vector<int> &water_selection, int stone_patch = -1, bool pack_water = false) const {
        using namespace godot;
        struct Face { I3 normal; I3 origin; I3 u; I3 v; };
        struct VisibleFace { I3 voxel; uint8_t face; uint8_t length; };
        const std::array<Face, 6> faces = {{
            {{1,0,0}, {1,0,0}, {0,0,1}, {0,1,0}},
            {{-1,0,0},{0,0,0}, {0,1,0}, {0,0,1}},
            {{0,1,0}, {0,1,0}, {1,0,0}, {0,0,1}},
            {{0,-1,0},{0,0,0}, {0,0,1}, {1,0,0}},
            {{0,0,1}, {0,0,1}, {0,1,0}, {1,0,0}},
            {{0,0,-1},{0,0,0}, {1,0,0}, {0,1,0}}
        }};
        const bool liquid = material == Water;
        const bool static_structure = structure_kind(material);
        std::vector<VisibleFace> visible;
        if (liquid) visible.reserve(water_selection.size());
        const auto water_top_matches = [&](I3 p, bool deep) {
            if (!surface_water_at(p)) return false;
            const I3 above = p + I3(0, 1, 0);
            if (inside(above) && (surface_water_at(above) || rock_surface(kind_at(above)))) return false;
            return surface_water_at(p + I3(0, -1, 0)) == deep;
        };
        const auto append_faces = [&](int i) {
            const I3 p = decode(i);
            for (uint8_t face = 0; face < faces.size(); ++face) {
                const I3 other = p + faces[face].normal;
                const Kind neighbor = kind_at(other);
                const bool same_surface = liquid ? surface_water_at(other) : neighbor == material &&
                    (!static_structure || (inside(other) && !mobile_at(flat(other))));
                if (inside(other) && (same_surface || (liquid && rock_surface(neighbor)) ||
                        (material == Stone && intact_stone(neighbor)))) continue;
                uint8_t length = 1;
                if (liquid && face == 2) {
                    // Join coplanar water tops with the same depth shading.
                    // Bound strips to eight cells so shading still samples wave
                    // geometry and dirty patches own separate complete strips.
                    const bool deep = surface_water_at(p + I3(0, -1, 0));
                    if (p.x % block != 0 && water_top_matches(p - I3(1, 0, 0), deep)) continue;
                    const int limit = block - p.x % block;
                    while (length < limit && water_top_matches(p + I3(length, 0, 0), deep)) ++length;
                }
                visible.push_back({p, face, length});
            }
        };
        if (liquid) {
            for (int i : water_selection)
                if (!voxels[i].formed) append_faces(i);
        } else if (element_kind(material)) {
            for (int i : element_cells(Kind(material)))
                if (!static_structure || !mobile_at(i)) append_faces(i);
        } else if (stone_patch >= 0) {
            const int x0 = (stone_patch % stone_patch_x) * stone_patch_width;
            const int z0 = (stone_patch / stone_patch_x) * stone_patch_width;
            const int x1 = std::min(nx, x0 + stone_patch_width);
            const int z1 = std::min(nz, z0 + stone_patch_width);
            const int height = stone_patch_heights.empty() ? ny : stone_patch_heights[stone_patch];
            for (int y = 0; y < height; ++y)
                for (int z = z0; z < z1; ++z)
                    for (int i = flat({x0, y, z}), end = i + x1 - x0; i < end; ++i) {
                        if (intact_stone(voxels[i].kind)) append_faces(i);
                        else if constexpr (paged_voxels) i = std::min(end, int(voxels.uniform_end(i))) - 1;
                    }
        } else {
            for (int i = 0; i < int(voxels.size()); ++i) {
                if (voxels[i].kind == material || (material == Stone && intact_stone(voxels[i].kind))) append_faces(i);
                else if constexpr (paged_voxels) i = int(voxels.uniform_end(i)) - 1;
            }
        }
        if (visible.empty()) return {};

        if (pack_water) {
            // One RG32F texel per original quad. High and low parts of the flat
            // index are exact even on maps exceeding a float's integer range.
            int width = 128;
            while (visible.size() > size_t(width) * 16384 && width < 16384) width *= 2;
            if (visible.size() > size_t(width) * 16384) return {};
            const int rows = (int(visible.size()) + width - 1) / width;
            const int padded = rows > 4 ? (rows + 3) & ~3 : rows;
            PackedByteArray bytes;
            if (bytes.resize(int64_t(padded) * width * 2 * sizeof(float)) != OK) return {};
            uint8_t *out = bytes.ptrw();
            I3 low(nx, ny, nz), high(0, 0, 0);
            for (const VisibleFace &entry : visible) {
                const int cell = flat(entry.voxel);
                const bool deep = surface_water_at(entry.voxel + I3(0, -1, 0));
                const int flags = (cell & 255) | (entry.face << 8) | ((entry.length - 1) << 11) | (int(deep) << 14);
                const float texel[2] = {float(cell >> 8), float(flags)};
                std::memcpy(out, texel, sizeof(texel));
                out += sizeof(texel);
                const Face &face = faces[entry.face];
                const I3 from = entry.voxel + face.origin;
                const I3 to = from + face.u * entry.length + face.v;
                low = {std::min(low.x, from.x), std::min(low.y, from.y), std::min(low.z, from.z)};
                high = {std::max(high.x, to.x), std::max(high.y, to.y), std::max(high.z, to.z)};
            }
            std::memset(out, 0, (size_t(padded) * width - visible.size()) * 2 * sizeof(float));
            const auto begin = to_godot(V3(low) * scale);
            return Array::make(int(visible.size()), width, padded, bytes, AABB(begin, to_godot(V3(high) * scale) - begin));
        }
        PackedVector3Array vertices, normals;
        PackedColorArray colors;
        PackedInt32Array indices;
        vertices.resize(visible.size() * 4);
        normals.resize(visible.size() * 4);
        colors.resize(visible.size() * 4);
        indices.resize(visible.size() * 6);
        godot::Vector3 *positions = vertices.ptrw();
        godot::Vector3 *directions = normals.ptrw();
        Color *tints = colors.ptrw();
        int32_t *triangles = indices.ptrw();
        int base = 0;
        for (const VisibleFace &entry : visible) {
            const I3 p = entry.voxel;
            const Face &f = faces[entry.face];
            const I3 root = p + f.origin;
            const float depth = liquid && surface_water_at(p + I3(0, -1, 0)) ? 0.46f : 0.15f;
            const Color tint = liquid ? Color(depth, 0.07f, 0, 1)
                                      : Color(0.04f, 0, 0, 1);
            const V3 direction(f.normal);
            const I3 width = f.u * entry.length;
            for (I3 point : {root, root + width, root + f.v, root + width + f.v}) {
                *positions++ = to_godot(V3(point) * scale);
                *directions++ = to_godot(direction);
                *tints++ = tint;
            }
            for (int index : {0, 1, 2, 1, 3, 2}) *triangles++ = base + index;
            base += 4;
        }
        Array data;
        data.resize(13);
        data[0] = vertices;
        data[1] = normals;
        data[3] = colors;
        data[12] = indices;
        return data;
    }

    godot::Array surface(int material) const { return build_surface(material, water_positions); }

    godot::Array take_stone_patches() {
        godot::Array result;
        for (int id = 0; id < int(stone_dirty.size()); ++id) {
            if (!stone_dirty[id]) continue;
            const auto mesh = build_surface(Stone, water_positions, id);
            remember_patch(published_stone_patches, id, mesh);
            result.push_back(id);
            result.push_back(mesh);
        }
        std::fill(stone_dirty.begin(), stone_dirty.end(), 0);
        return result;
    }

    void set_water_patch_tracking(bool enabled) {
        track_water_patches = enabled;
        std::fill(water_dirty.begin(), water_dirty.end(), enabled);
    }

    godot::Array water_face_snapshot() const { return build_surface(Water, water_positions, -1, true); }

    godot::Array take_water_patches(bool pack_water = false) {
        godot::Array result;
        if (std::none_of(water_dirty.begin(), water_dirty.end(), [](bool dirty) { return dirty; })) return result;
        std::unordered_map<int, std::vector<int>> moving;
        for (const auto &entry : liquid_motion) {
            const int index = entry.first;
            if (voxels[index].formed) continue;
            const int id = patch_id(decode(index));
            if (water_dirty[id]) moving[id].push_back(voxels[index].occupant);
        }
        std::vector<int> dirty;
        for (int id = 0; id < int(water_dirty.size()); ++id)
            if (water_dirty[id]) dirty.push_back(id);
        std::vector<godot::Array> meshes(dirty.size());
        const auto collect = [&](size_t index, std::vector<int> &selection) {
            if (water_positions.empty()) return;
            constexpr int patch_chunks = patch_width / block;
            static_assert(patch_width % block == 0);
            constexpr int plane_rows = slice / block;
            const int id = dirty[index];
            selection.clear();
            const auto found = moving.find(id);
            if (found != moving.end()) selection.assign(found->second.begin(), found->second.end());
            const int first_x = id % patch_x * patch_chunks;
            const int first_z = id / patch_x * patch_chunks;
            const int end_x = std::min(bx, first_x + patch_chunks);
            const int end_z = std::min(bz, first_z + patch_chunks);
            for (int cy = 0; cy < by; ++cy) {
                for (int cz = first_z; cz < end_z; ++cz) {
                    for (int cx = first_x; cx < end_x; ++cx) {
                        if (!water_chunk_counts[chunk_id({cx, cy, cz})]) continue;
                        for (int y = cy * block; y < std::min(ny, (cy + 1) * block); ++y) {
                            for (int z = cz * block; z < (cz + 1) * block; ++z) {
                                const int row = cx + bx * z + plane_rows * y;
                                unsigned candidates = bulk_water_rows[row];
                                if (!candidates) continue;
                                if (y > 0 && y + 1 < ny && z > 0 && z + 1 < nz) {
                                    // Six neighboring bits prove a voxel cannot have a face.
                                    // Moving water is absent from the mask and checked by build_surface.
                                    const unsigned left = cx > 0 ? bulk_water_rows[row - 1] : 0u;
                                    const unsigned right = cx + 1 < bx ? bulk_water_rows[row + 1] : 0u;
                                    const unsigned submerged = ((candidates << 1) | (left >> (block - 1))) &
                                        ((candidates >> 1) | (right << (block - 1))) & bulk_water_rows[row - bx] &
                                        bulk_water_rows[row + bx] & bulk_water_rows[row - plane_rows] &
                                        bulk_water_rows[row + plane_rows];
                                    candidates &= ~submerged;
                                }
                                for (int x = 0; candidates; ++x, candidates >>= 1) {
                                    if (candidates & 1u) selection.push_back(voxels[row * block + x].occupant);
                                }
                            }
                        }
                    }
                }
            }
            // Keep the same face and triangle order as surface(Water).
            std::sort(selection.begin(), selection.end());
            for (int &index : selection) index = water_positions[index];
            meshes[index] = build_surface(Water, selection, -1, pack_water);
        };
        const auto collect_band = [&](int worker, int count) {
            std::vector<int> selection;
            for (size_t i = worker; i < dirty.size(); i += count) collect(i, selection);
        };
#ifdef SOMEVOXEL_PARALLEL_RENDER_WORKERS
        constexpr int workers = SOMEVOXEL_PARALLEL_RENDER_WORKERS;
        if (!water_positions.empty() && dirty.size() >= workers * 2 && water_positions.size() >= 4096) {
            if (!render_workers) render_workers = std::make_unique<HeadWorkers>(workers);
            render_workers->run([&](int worker) { collect_band(worker, workers); });
        } else
#endif
            collect_band(0, 1);
        for (size_t i = 0; i < dirty.size(); ++i) {
            remember_patch(published_water_patches, dirty[i], meshes[i]);
            result.push_back(dirty[i]);
            result.push_back(meshes[i]);
        }
        std::fill(water_dirty.begin(), water_dirty.end(), 0);
        return result;
    }


    godot::PackedFloat32Array fire_buffer() const {
        godot::PackedFloat32Array result;
        if (burning_count <= 0) return result;
        result.resize(burning_count * 12);
        float *out = result.ptrw();
        for (const auto &[i, cell] : reaction_cells) {
            if (!cell.burning) continue;
            const float variation = float(hash(uint32_t(i)) & 0xffu) / 255.f;
            const float height = scale * (2.7f + 2.6f * variation);
            const float width = scale * (1.10f + 0.36f * variation);
            const V3 p = center(decode(i)) + V3(0, 0.2f * height + 0.25f * scale, 0);
            const std::array<float, 12> instance = {
                width, 0, 0, p.x, 0, height, 0, p.y, 0, 0, width, p.z
            };
            std::copy(instance.begin(), instance.end(), out);
            out += instance.size();
        }
        return result;
    }

    godot::PackedFloat32Array fire_jet_buffer(float alpha) const {
        godot::PackedFloat32Array result;
        if (fire_packets.empty()) return result;
        result.resize(fire_jet_capacity * 12);
        float *output = result.ptrw();
        for (const auto &packet : fire_packets) {
            const float age = packet.age / packet.lifetime;
            const float fade = 1.f - age * age;
            const float width = packet.width * (0.62f + age * 1.3f) * fade;
            const V3 direction = packet.velocity.normalized();
            const V3 reference = std::abs(direction.y) > 0.95f ? V3(1, 0, 0) : V3(0, 1, 0);
            const V3 right = direction.cross(reference).normalized() * width;
            const V3 up = direction * (width * 3.6f);
            const V3 forward = right.normalized().cross(direction) * width;
            const V3 center = packet.previous.lerp(packet.position, std::clamp(alpha, 0.f, 1.f));
            const std::array<float, 12> instance = {
                right.x, up.x, forward.x, center.x,
                right.y, up.y, forward.y, center.y,
                right.z, up.z, forward.z, center.z
            };
            std::copy(instance.begin(), instance.end(), output);
            output += instance.size();
        }
        return result;
    }
};

} // namespace somevoxel
