# Native simulation and Godot integration

[Project overview](../README.md) · [CMake configuration](../CMakeLists.txt) · [C++ API](../core/world.hpp) · [Godot bindings](../godot/voxel_world.hpp)

The C++17 core simulates a fixed grid on the CPU. Use it from a CMake target or install the optional Godot extension, which registers `VoxelWorld`. The native world owns its simulation state even when using GPU drawing or water acceleration. The standalone GPU modules in [`godot/gpu/resident`](../godot/gpu/resident/) have their own entry points, material IDs and state.

## Build and test the core

Run these commands from the repository root with CMake 3.24 or later and a C++17 compiler. The default build requires no Godot installation.

```sh
cmake -S . -B build/core -DCMAKE_BUILD_TYPE=Release
cmake --build build/core --config Release
ctest --test-dir build/core -C Release --output-on-failure
```

CTest covers the voxel grid, world simulation, sand contacts and replay fixtures. The sparse water test requires the parallel water backend. The spatial sand test uses a dedicated refinement-18 layout on 64-bit targets. See the [experiment index](../experiments/README.md) for separate solver comparisons and the [rate and precision fixtures](../experiments/performance_precision.md) for physical measurements.

## Embed a world

Add this repository as a subdirectory and link the exported target to inherit the same layout settings and thread dependencies. In a consuming project with a target named `my_simulation` and this source tree at `third_party/SomeVoxel`, use the following lines.

```cmake
add_subdirectory(third_party/SomeVoxel)
target_link_libraries(my_simulation PRIVATE SomeVoxel::Core)
```

The following example drops 64 grains onto a stone base on the default grid.

```cpp
#include <cstdint>
#include <iterator>
#include <memory>
#include "core/world.hpp"

int main() {
    using somevoxel::World;
    auto world = std::make_unique<World>();
    const std::int32_t boxes[] = {
        0, 0, 0, 16, 1, 16, World::Stone,
        4, 5, 4,  8, 9,  8, World::Sand
    };
    if (!world->load_boxes(boxes, std::size(boxes))) return 1;
    for (int tick = 0; tick < 120; ++tick) world->step();
    return world->status().sand_mass == 64 ? 0 : 1;
}
```

`load_boxes` takes the number of integers in the flat array. Each group of seven contains minimum XYZ (inclusive), maximum XYZ (exclusive) and a `World::Kind` material ID. Bounds are in simulation cells. Later boxes overwrite earlier ones. Stone at Y = 0 becomes bedrock. Position queries use metres.

| Input | Sand | Water | Stone |
| --- | ---: | ---: | ---: |
| Native `load_boxes` | 2 | 3 | 1 |
| GPU resident particle kinds | 1 | 2 | 3 |

`World::load_resident` and the Godot method `load_resident_state` accept native fixed boxes plus separate resident particle arrays. The loader validates positions and translates supported particle kinds. See [`World::load_resident`](../core/world.cpp) for accepted combinations. Native box presets `Gravel`, `Preset18` and `Preset36` span 2, 4 and 8 cells per edge respectively. Both bounds must align to the preset extent.

One `step()` advances `status().step_seconds`. Drive it with a fixed-step accumulator if rendering at a different rate. `sand_mass` counts equivalent loose grains, so a packed body can have more mass units than occupied cells. Use `packed_particle_mass(extent)` for the mass of a packed cube in kilograms.

## Configure the world

Pass `-DNAME=value` at CMake configure time. Use a fresh build directory when comparing configurations, as CMake caches worker defaults.

| Setting | Default | Effect |
| --- | --- | --- |
| `SOMEVOXEL_LAYOUT_X`, `SOMEVOXEL_LAYOUT_Y`, `SOMEVOXEL_LAYOUT_Z` | 72, 36, 56 | Physical dimensions in 18 cm layout cells |
| `SOMEVOXEL_REFINEMENT` | 4 | Subdivisions along each axis of a layout cell |
| `SOMEVOXEL_PARALLEL_WATER_WORKERS` | 4 on desktop, 8 at refinement ≥ 18 | Connected water head rebuilds |
| `SOMEVOXEL_PARALLEL_SAND_WORKERS` | 4 on desktop | Loose-sand motion and field sampling |
| `SOMEVOXEL_PARALLEL_RENDER_WORKERS` | 4 on desktop | Sand render preparation |
| `SOMEVOXEL_BUILD_GODOT` | OFF | Build the Godot GDExtension |
| `SOMEVOXEL_BUILD_EXPERIMENTS` | OFF | Build the additional experiment executables |
| `BUILD_TESTING` | ON | Register CTest fixtures and build their targets |
| `SOMEVOXEL_WIDE_GRID` | OFF | Widen grid metadata for profiling |

The default grid is 288 × 144 × 224 cells at 4.5 cm per cell. Read `World::dimensions()` in C++ or `status().dimensions` in Godot. X and Z cell counts must be multiples of 8. Y is capped at 65,535 cells, and total cell count must fit a signed 32-bit index. These limits describe the index format. Check actual memory usage before increasing the dimensions.

The default simulation frequency is 30 times the refinement, giving 120 Hz at refinement 4. Bulk water runs at half that frequency for refinement ≥ 4 and at the full frequency below it. Experimental overrides are `SOMEVOXEL_EXPERIMENTAL_SIMULATION_HZ` (at least 60 and a multiple of 30) and `SOMEVOXEL_EXPERIMENTAL_WATER_HZ` (a positive multiple of 15 up to the simulation frequency). `SOMEVOXEL_EXPERIMENTAL_WATER_SWEEP_PHASE=ON` advances sweep orientation on bulk-water ticks.

### Workers and profiling

The desktop defaults apply to Windows, Linux and macOS. Worker settings accept 1–16, including the calling thread. An empty value selects the serial implementation. A build with `SOMEVOXEL_PARALLEL_SAND_WORKERS=1` also compiles out sand parallelism.

Call `set_water_workers(n)` or `set_sand_workers(n)` on each world. Use 1 for the ordered reference, 0 for detected logical processors and −1 to restore the build default. C++ exposes `water_worker_count()` and `sand_worker_count()`. In Godot read `status().water_workers` and `status().sand_workers`.

Sand workers can advance independent vertical trajectories. The caller publishes occupancy and chunk changes in sweep order. Lateral collisions, water displacement and contacts that can compact or fracture material retain ordered processing. The scheduler measures discovery and synchronization costs and can skip worker preparation for faster serial sweeps.

Enable `set_sand_sweep_profiling(true)` and inspect `sand_sweep_stats()` after a step. It reports row visits, integrations, face attempts, crossings, contacts and time. `parallel_integrated`, `parallel_contacts` and `parallel_sand_impulses` count completed worker integrations, support contacts and grain-to-grain momentum transfers.

### Reproduce a parallel replay

Use the [scale replay](../experiments/world_scale.cpp) to compare a single-worker world with two fresh worlds that use up to four sand workers. From the directory containing the executable, run the following commands.

```sh
./somevoxel_scale_bench mixed 4 48 2 --profile
./somevoxel_scale_bench mixed 4 48 2 --verify-parallel
./somevoxel_scale_bench flight 4 0 2 --verify-parallel
```

`--profile` measures the normal adaptive schedule. `--verify-parallel` uses `World::SandSchedule::ParallelWhenEligible` for the comparison runs, which keeps eligible work on the worker path even when the timing probes would otherwise favor a serial sweep. The minimum workload, safety checks and worker limit still apply. The replay checks material inventories on every tick and compares a cumulative motion digest at the midpoint and end. The flight case also checks that workers transfer momentum on impact.

The solver build prevents different multiply-add contraction decisions in the ordered and worker paths. Compare the digests within the same executable. Different toolchains and architectures can produce different reference values.

### Storage

`status()` reports `dense_grid_bytes`, `particle_record_bytes` and `sand_workspace_bytes`. At refinement ≥ 9 or at least 105,815,808 logical cells, the grid switches to a two-level page directory. Uniform regions of 65,536 cells share a material value. Writes expand individual 256-cell pages. A bounded scan reclaims empty pages between ticks.

On 64-bit builds at refinement ≥ 18, loading at least 65,536 loose grains can enable [spatial records](../core/detail/spatial_sand_records.hpp). They use pages of 128 flat cell indices plus current and previous positions in particle ID order for interpolation. The layout must fit within 2.25 times the linear payload at load. If it exceeds three times the payload after reclaiming empty pages, the core attempts to switch back to linear storage.

## Materials and contacts

- **Water.** Settled liquids use a cell-transfer pass. Material profiles control cadence, downhill reach and pressure. Connected water uses component heights, while the local-column profile tests the material immediately above the cell. Active parcels share the swept integrator with material-specific forces and drag.
- **Pressure and fracture.** `queue_sand_pressure(point, radius, pascals, extent)` schedules a one-tick compressive load on accessible granular faces. A successful return means the command was accepted. The next step checks resistance, donor mass and geometry. Sustained field loads and dissipated contact work also contribute to packing. Packed fractures are processed after the sweep, conserving mass and parent momentum.
- **Packed bodies.** `spawn_packed_particle(position, extent, impulse)` accepts an edge length of 2, 4 or 8 cells and an optional impulse in N·s. It returns zero on failure. Query a valid handle with `packed_particle_state(handle)`. Reloading the world or fracturing the cube invalidates the handle.
- **Fields.** Forms can recruit loose grains and packed bodies. A packed body uses its occupied volume in the form budget and retains an anchor binding. Packing and fracture can transfer bindings. The free-sand selection budget is 131.22 kg rounded down to whole cells, with packed bodies tracked separately.
- **Body motion.** Cylindrical occupancy checks scan X spans and update cells entering or leaving the footprint. When a body displaces water, the solver commits the move only if each connected component can accommodate its displaced volume.

## Install the Godot GDExtension

The [extension build](../godot/CMakeLists.txt) requires Python and fetches a SHA-256-pinned archive of `godot-cpp`. [The manifest](../godot/somevoxel.gdextension) declares Godot 4.6 as its minimum and maps Windows x86-64 and Linux x86-64 binaries. Use Godot 4.7 for the GPU examples. The following shell commands assume an existing Godot project outside this source tree.

```sh
PROJECT=/absolute/path/to/godot-project
cmake -S . -B build/godot -DSOMEVOXEL_BUILD_GODOT=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build/godot --config Release
cmake --install build/godot --config Release --prefix "$PROJECT"
godot --headless --path "$PROJECT" --editor --import
```

CMake installs the native library, manifest, presentation helpers, GPU scripts and shaders, and `godot-cpp-LICENSE.md` under `addons/somevoxel`. The full install includes the resident solver sources. Use a clean project when testing it alongside projects that install only selected GPU modules.

After import, the same box layout works in GDScript.

```gdscript
extends Node

func _ready() -> void:
    var world = ClassDB.instantiate("VoxelWorld")
    var boxes := PackedInt32Array([
        0, 0, 0, 16, 1, 16, 1,
        4, 5, 4,  8, 9,  8, 2
    ])
    if world == null or not world.load_boxes(boxes):
        push_error("Could not initialize VoxelWorld")
        return
    for tick in 120:
        world.step()
    print(world.status().sand_mass) # 64
```

### Render CPU sand

For GPU culling and indirect draws, instantiate [`authoritative_sand.gd`](../godot/presentation/authoritative_sand.gd) as a child node. Call `initialize(world, world.status().cell_size)` and check `last_error` if it fails. Call `present(world, alpha, cull)` each frame with the interpolation fraction and visibility setting. The [render fixture](../tests/godot_authoritative_sand.gd) compares the CPU position stream with GPU output.

For custom rendering, use `particle_batch()` or one of these texture interfaces. The [sand shader](../godot/presentation/sand_instances.gdshader) decodes the positions and interpolates them in the vertex shader. Use an origin-aligned MultiMesh with a custom AABB covering its contents. Update the data whenever the full `particle_motion(2)` value or the visibility setting changes. Update the interpolation fraction each frame.

| Godot method | Return format |
| --- | --- |
| `sand_snapshot(cull, previous_rows)` | Instance count, width, height, RGBA32F bytes (16 per slot), coordinate descriptor for `grid_shift` |
| `compact_sand_snapshot(cull, previous_rows)` | The same fields plus a flag indicating the compact 8-byte format |
| `take_sand_tiles(cull)` | Reset flag, coordinate descriptor, texture width and changed 64³-cell tiles for one renderer |

For grids with up to 4,096 cells on each axis, the descriptor contains the coordinate bit shifts. Larger grids use `(-nx, ny, nz)` and store two 31-bit flat indices across the first three channels. Use `sand_palette()` for colours.

When the compact flag is true, upload `Image.FORMAT_RGBA16I` bytes to `grain_cells` and enable `compact_cells`. Each slot holds a flat index, a palette entry and three signed offsets to the previous cell. An offset outside −64 through 63 changes the entire snapshot to RGBA32F and clears the flag. Set `grain_offset` to the first slot of each draw when sharing a texture.

For tiles, discard the cache on reset. A nonempty update contains the tile ID, count, padded texture bytes, minimum and exclusive maximum bounds in cells, and an interpolation flag. A zero count after the ID removes that tile.

### Accelerate connected water heads with Vulkan

This optional path requires a build with the parallel water backend. It accelerates ordinary connected-head rebuilds in a CPU world. Pressure transfers, small volumes and failed attempts use the CPU.

```gdscript
const ConnectedHeads = preload("res://addons/somevoxel/gpu/connected_heads.gd")
var heads := ConnectedHeads.new()

func attach_heads(world) -> void:
    if heads.prepare():
        world.set_water_head_accelerator(heads.solve_compact, true)

func detach_heads(world) -> void:
    world.set_water_head_accelerator(Callable())
    heads.close()
```

Keep the helper alive while registered. `prepare()` warms up the device and pipeline. The callback runs synchronously on the simulation caller. It reads a cropped occupancy snapshot and returns the height of the face-connected component for each occupied X run.

- Acceleration becomes eligible at 1,000,000 water cells. The cropped box can contain up to 2,000,000 packed eight-cell rows.
- For volumes under 255 cells tall, `solve_compact` returns one byte per row if all its runs share a height. Otherwise it returns four bytes per row. Taller volumes and `solve` use four little-endian 16-bit heights per row.
- The second argument to `set_water_head_accelerator` enables automatic backend selection. It compares ordinary CPU and GPU rebuild times, including transfer and publication, and resamples as the workload changes. Inspect `status().water_head_backend`, `water_head_cpu_time_us`, `water_head_gpu_time_us`, `water_head_accelerator_attempts` and `water_head_accelerated_rebuilds`. The [workgroup benchmark](../experiments/gpu_water_heads/README.md) separates computation and readback.

## Run the Godot integration tests

Use the project from the install step with its default grid and the repository root as your working directory. These scripts are separate from CTest. Each runs as a SceneTree and returns a nonzero exit code on failure.

```sh
godot --headless --path "$PROJECT" --script "$PWD/tests/godot_sand_snapshot.gd"
godot --headless --path "$PROJECT" --script "$PWD/tests/godot_compact_sand.gd"
godot --headless --path "$PROJECT" --script "$PWD/tests/godot_surface_patches.gd"
godot --headless --path "$PROJECT" --script "$PWD/tests/godot_water_faces.gd"
godot --headless --path "$PROJECT" --script "$PWD/tests/godot_authoritative_sand.gd"
```

The headless sand test checks the native position stream. For indirect drawing and water encoding, run the two GPU checks on a Vulkan device.

```sh
godot --path "$PROJECT" --rendering-driver vulkan --script "$PWD/tests/godot_authoritative_sand.gd"
godot --path "$PROJECT" --rendering-driver vulkan --script "$PWD/tests/gpu_connected_heads_smoke.gd"
```
