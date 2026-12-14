# Godot resident GPU modules

[SomeVoxel](../README.md) · [Source](../godot/gpu/resident/) · [GPU test runner](../tests/verify-resident.ps1)

The resident solvers keep occupancy, particle motion and rigid state on Godot's main RenderingDevice. A host project supplies the scene, material layout, control inputs and time budget. Particle drawing uses GPU buffers directly. The host supplies meshes for rigid bodies and updates them from pose packets.

## Choose and install a module

| Installer argument | Entry script | Use case | Steps per second |
| --- | --- | --- | --- |
| `Structure` | [structure.gd](../godot/gpu/resident/structure.gd) | Rigid voxels, bonds, terrain and a compound body with optional rolling supports | 720 |
| `Regions` | [regions.gd](../godot/gpu/resident/regions.gd) | Independently activated sand or water deposits, optional structures and particle rendering | 120, with 6 solid substeps when coupled |
| `World` (default) | [solver.gd](../godot/gpu/resident/solver.gd) | General materials, small grids, reactions, global edits, queries and all region functionality | 120, with 6 solid substeps when coupled |

The tested setup is Godot 4.7.2 with Vulkan. Use Forward+ or Mobile with a main RenderingDevice. Compatibility mode and a headless runtime cannot run these solvers. The modules work independently of the native GDExtension.

From the SomeVoxel root, point the [installer](../godot/install-resident.ps1) at an existing Godot project. Choose a fresh destination when changing modules. The script follows relative inheritance, script loads and shader includes. It leaves unrelated files already in the destination in place.

```powershell
$project = (Resolve-Path 'C:/Projects/MyProject').Path
$addon = Join-Path $project 'addons/somevoxel/gpu/resident'
./godot/install-resident.ps1 -Module World -Destination $addon
```

Let Godot finish importing the project before running a scene. After changing a shader include, run the installer again and reimport. For a scripted import, run `godot --headless --path $project --editor --import` followed by `./tests/verify-resident-imports.ps1 -Project $project`.

## A small coupled world

This example uses **World**. Attach it to a Node3D in a scene. It launches a 0.2 m rigid voxel at a grain of sand above a solid base. The [exchange tests](../tests/godot_resident_exchange.gd) check the impulse on each side of this contact.

```gdscript
extends Node3D

const Solver = preload("res://addons/somevoxel/gpu/resident/solver.gd")
const Assembly = preload("res://addons/somevoxel/gpu/resident/solid_assembly.gd")

var world := Solver.new()

func _ready() -> void:
    add_child(world)
    world.state_updated.connect(_on_state)
    var solid := Assembly.new()
    solid.add_voxel(Vector3(0.67, 0.15, 0.55), 0.2, 11.0, Vector3(12, 0, 0))
    var seed := {
        "structure": solid,
        "floor_layers": 1,
        "positions": PackedInt32Array([8 + 32 * (5 + 32 * 1)]),
        "kinds": PackedInt32Array([1])
    }
    if not world.initialize(Vector3i(32, 32, 32), 0.1, 1, seed):
        push_error(world.last_error)
        return
    world.step(1, {}, Vector3.ZERO, false)

func _on_state(packet: Dictionary) -> void:
    print(packet.gpu_tick, " ", packet.structure.tick, " ", packet.structure.exchange)
```

### Lifecycle and timing

1. Add the solver to the tree before calling `initialize`. Check its boolean result and `last_error`. Initializing again shuts down the previous simulation first.
2. Submit positive integer step counts. The host decides when to step. For example, a 60 Hz physics callback can submit two grid ticks or twelve standalone solid substeps. A batch uses the same inputs throughout.
3. Use `state_updated` for presentation. The node's `tick` counts submissions. A grid packet's `gpu_tick` and a standalone structure packet's `tick` identify completed work. Several readbacks can overlap. When the queue fills, simulation continues and some intermediate snapshots are skipped.
4. Call `shutdown()` when done. Leaving the scene tree also shuts down the solver. Synchronous inspection and initialization wait for GPU work, so keep them out of the normal frame loop.

## Structure

Use `Structure.new()` and `initialize(assembly)` for rigid physics alone. To couple the same assembly to materials, put it in the grid seed as `structure`. The grid owns the solid steps in that case.

### Geometry and materials

An [Assembly](../godot/gpu/resident/solid_assembly.gd) accepts up to 4,096 rigid voxels and one optional [compound](../godot/gpu/resident/compound.gd). It must contain at least one voxel or a valid compound. The pair mask grows quadratically.

- `add_voxel(center, side, kg, velocity, spin)` returns the new body index or −1. Use `bond` for explicit joints or `masonry` for alternating brick courses with preloaded bed joints.
- `add_lattice` derives masses from density and bonds face neighbours. It uses the weaker failure limit in each mode across material boundaries. The [material spec](../godot/gpu/resident/solid_material.gd) defines axial and shear strains, bending in radians, compression strain, yield and permanent deformation.
- `set_compound(spec)` installs a counterclockwise XY profile extruded along Z. The host defines the centre of mass, inertia per kilogram and collision geometry. A profile supports up to 16 vertices, a deformable +X panel of up to 32 nodes, eight rollers, eight breakaway parts and eight sensors. Detached parts retain independent poses. Small chips take mass from their parent and collide with the floor.

For example, the following replaces the single `add_voxel` call in the sample with three bonded cells of two materials.

```gdscript
var skin := Assembly.MaterialSpec.new(1000.0, 0.8, Vector4(0.11, 0.18, 0.3, 0.2), 0.3, 0.12)
var core := Assembly.MaterialSpec.new(650.0, 0.5, Vector4(0.1, 0.2, 0.4, 0.2), 0.4, 0.18)
var sites := {Vector3i.ZERO: core, Vector3i.UP: skin, Vector3i.RIGHT: skin}
solid.add_lattice(Vector3(0.4, 0.1, 0.4), 0.2, sites, Vector3(12, 0, 0))
```

See the [lattice](../tests/godot_resident_lattice.gd) and [structure](../tests/godot_resident_structure.gd) fixtures for joint failure and pose sampling.

### Controls and contact work

Standalone calls use `step(steps, publish, controls, force, torque, strikes)`. The last five arguments are optional. Set `publish` to false to skip an asynchronous snapshot. Coupled worlds accept `controls`, `force`, `torque` and `strikes` in their command dictionary.

| Input | Format |
| --- | --- |
| `controls` | A `PackedVector3Array` in roller order. Each entry gives steering around +Y in radians, signed drive acceleration in m/s² and brake fraction in [0, 1]. Missing entries are neutral. |
| Optional fourth component | Use a `PackedVector4Array` to add signed tread overspeed in m/s. Zero preserves rolling contact. |
| `force`, `torque` | World-space vectors in N and N·m, with torque about the centre of mass. |
| `strikes` | Up to eight `PackedVector4Array` entries containing model-space XYZ and dissipated watts. These attribute work from the supplied force and torque without applying them twice. |

`Compound.roller` can latch full braking on first contact with `contact_brake`. Setting `0 < lock_start < 1` blends toward locked sliding as brake pressure rises. Both endpoints disable locking. Locked sliding uses up to 70% of local traction. With matching drive direction and no brake, tread overspeed blends toward sliding friction over 0–1.5 m/s, limited to 75% of local traction and available drive. Grid exchange uses the same tread speed.

`Compound.part` optionally takes rupture energy in J, spread in m, minimum closing speed in m/s and absorbed fraction in its `failure` vector. Drive force alone does not damage a mount. For external obstacles, `Structure.PlanarContact` exposes CPU queries against a moving plane or another oriented footprint. The host supplies geometry, motion and response settings. See the [actuation tests](../tests/godot_resident_actuation.gd).

### Terrain

`assembly.set_terrain(origin, pitch, size, cells, particle_bed)` describes a row-major XZ height field. Each vertex stores four floats for height in metres, loose fraction, water depth in metres and friction scale. The field stays fixed unless a Regions seed enables sand surface sampling. Rolling contacts, the profile, detached parts, voxels and chips use the bilinear surface.

The final optional `footprint_area` argument to `Compound.roller` is the effective contact area in m². With a positive area, granular bearing is the previous normal force divided by the area and an 80 kPa reference pressure. Below that pressure, shear contributes proportionally less to sinkage. The default of zero keeps the original static weight reference.

Set `particle_bed` to true when coupled water IDs provide immersion and fluid drag. Leave it false for analytical resistance from the field. Match the grid's solid columns to the continuous terrain. See the [terrain tests](../tests/godot_resident_terrain.gd).

## Material grids

Both grid modules use `initialize(grid, pitch, capacity, seed)`. Supply positive dimensions in cells, pitch in metres and a positive ID capacity. Volume is limited to 2³⁰ logical cells. At 2²⁸ cells the [occupancy grid](../godot/gpu/resident/resident_grid.gd) switches to paged 8³ tiles. Actual capacity also depends on buffer and texture limits.

- Use parallel `PackedInt32Array` fields `positions` and `kinds`. The array index is the stable particle ID. Encode a cell as `x + grid.x * (z + grid.z * y)`. Optional `velocities` are interleaved XYZ in a `PackedFloat32Array`.
- `grid_origin` defaults to zero and places the grid's lower corner in assembly coordinates. Align the rendered node with this origin. Command fields and cell queries use storage coordinates. Coupling, culling and drawing account for physical region offsets.
- A dense World can supply `static_cells`, one integer per grid cell with zero for air and negative material IDs for fixed geometry. `floor_layers` specifies a uniform solid base. For excavation, use `editable_floor = true` and 1–32 base layers. The bottom layer stays fixed.
- Paged grids can instead supply `floor_columns`, a `PackedInt32Array` of solid heights in cells, indexed by `x + grid.x * z`. Each value must be in [0, grid.y]. Omit both `floor_layers` and `editable_floor` when using columns.

### Two-way coupling

With a `structure` in the seed, each grid tick advances materials, [exchanges impulses](../godot/gpu/resident/grid_exchange.glsl) on the GPU, then runs six solid substeps. Without an assembly the solver skips the coupling and rigid passes.

The optional `coupling` vector defaults to `Vector4(1550, 1000, 2450, 5)`. Components are sand, water and rock densities in kg/m³, followed by the fracture speed threshold for supported stone in m/s. Fine sand, water and loose rock exchange momentum and can move into free cells. Supported stone can transmit loads to terrain. Fractured stone keeps its ID. The pass resolves one dominant contact per ID per tick, limits depenetration and approximates water drag and buoyancy. Coarse grains, held forms and other elements have separate grid passes.

### Externally driven boxes

For a coupled world, set `kinematic_count` in the seed to reserve 1–64 moving boxes. The default of zero keeps the original packet layout. Each call to `step` accepts a `kinematics` command with four consecutive entries per box in a `PackedVector4Array`.

| Entry | XYZ | W |
| --- | --- | --- |
| 0 | Initial centre in structure coordinates (m) | Inverse mass (1/kg) |
| 1 | Unit quaternion XYZ | Quaternion W |
| 2 | Linear velocity in the same frame (m/s) | Reserved, set to zero |
| 3 | Positive local half extents (m) | Reserved, set to zero |

The solver translates each box at constant velocity during the batch and holds its orientation fixed. A zero inverse mass, a missing record or invalid geometry disables that slot for this batch. Active grains can be pushed forward or escape around the sides. Sleeping deposits skip the exchange. Boxes interact with the media only. The host handles their motion and any solid contacts.

Both the normal structure packet and `debug_structure(false)` include `kinematic_impulses`, a `PackedVector3Array` of cumulative reaction impulses (N·s) since initialization. Subtract the previous totals to get the impulse over all intervening material steps, even when a frame skipped publication. Use the corresponding elapsed time for a mean force. The sixteen `exchange` counters and the principal carrier's load slots keep their original indices.

## Regions

Use Regions when the material inventory is fixed and the host can decide which deposits need simulation. For mixed materials, small grids or global editing, use World without `region_ends`.

### Seed contract

1. Use a **paged grid** with `floor_columns`. Set `regions` to a `PackedVector3Array` of 1–16 finite physical lower corners. Each region owns an equal depth of storage along Z, so `grid.z` must divide evenly by the number of regions.
2. At every Z boundary, for each X, fill at least one of the two columns touching the boundary to `grid.y`. This prevents flow between deposits that are adjacent only in storage.
3. Fill the entire ID capacity with at least **131,072 IDs in total**. Each region needs one contiguous, nonempty interval of either fine sand (1) or water (2). Its particle positions must lie in the matching storage slab.
4. Set `region_ends` to a `PackedInt32Array` of increasing exclusive upper bounds ending at capacity. The [standalone fixture](../tests/godot_resident_regions.gd) demonstrates two deposits in a 512 × 1024 × 512 grid with a split at ID 65,539.

World selects the same isolated solver if `region_ends` is present. In this mode global body, action and form commands are ignored. Supplying only `regions` to World sets up physical placement without activating the isolated solver.

### Sand surface sampling

With a coupled structure, set `sand_surface_mask` to a bit mask of pure sand regions to let their settled grains support rolling contacts, hulls and loose bodies. Provide the initial upper surface through `set_terrain`. The default mask of zero keeps the supplied height field.

An initially filled column owns each covered terrain vertex. Overlaps use the lowest enabled region index. After each active step the GPU samples the contiguous stacks above `floor_columns` around that vertex. Clearing a stack exposes its floor. Airborne grains do not raise the surface. Sleeping regions keep the latest height, and initially bare vertices retain the original terrain. The other three terrain channels remain host-supplied. For these worlds `debug_structure(true).terrain` returns the field with its eight-float header.

### Activation and circulation

Bit *i* of `active_regions` advances material interval *i*. Omit the mask to run all regions. These examples assume two regions and an initialized solver.

```gdscript
world.step(2, {"active_regions": 1 << 1}, Vector3.ZERO, false)
world.step(1, {"active_regions": 0}, Vector3.ZERO, false)
```

The first submission advances only the second deposit. The second leaves both deposits asleep. Structures advance in both submissions. Sleeping material keeps its occupancy, velocity and fractional travel, stays visible, and skips contact exchange and water-loop timers.

To recirculate a stream, reserve a half-open range of global particle IDs in one water interval. Set `water_loops` before initialization. Keep ordinary pool IDs outside this range.

```gdscript
seed.water_loops = [{
    "first": stream_begin, "end": stream_end,
    "source": Vector3(8.0, 9.0, 3.0), "size": Vector3i(80, 3, 1),
    "velocity": Vector3(0.0, -0.8, 5.0), "spread": Vector3(0.2, 0.4, 0.6),
    "drain_y": 1.3, "delay": 0.1
}]
```

`source` is the physical centre of an outlet measured in metres. `size` counts cells. The outlet must fit above the drain in the same slab. Ranges must be disjoint. After `delay` seconds at or below the drain height (default 0.1 s), the particle tries one random outlet cell each active tick. A blocked outlet leaves it in place. Successful transfer keeps its ID, resets travel and interpolation, and starts it with the supplied velocity in m/s plus independent ± spread (default zero). See [region_water.gd](../godot/gpu/resident/region_water.gd).

## World

### General seeds

For individual particles, kinds 1–5 represent sand, water, stone, wood and ice. Kinds 11–17 represent grass, ash, steam, lava, vine, mud and char. Sand kinds 18, 19 and 20 occupy cubes with sides of 2, 4 and 8 cells. A cube root needs a contiguous block of side³ initialized IDs including itself. Each following donor has position −1 and kind 0. Spare uninitialized slots cannot stand in for donors. The grid reserves the full footprint across tile boundaries. See [particle grain tests](../tests/godot_resident_particle_grains.gd).

For large volumes, supply `boxes` as a `PackedInt32Array` of eight integers per box. Store minimum XYZ, exclusive maximum XYZ, material ID and first particle ID. Use non-overlapping boxes inside the grid and align both corners to the grain side. Start at ID zero and advance by each box's cell volume. Set `id_count` to the resulting total and omit particle arrays. Extra capacity can accommodate new particles.

Box IDs run in X, then Z, then Y order. `tiled_sand = true` groups fine sand by clipped 16 × 8 tiles in each layer. Add [SeedLayout.sand_offset(local, size, tiled)](../godot/gpu/resident/seed_layout.gd) to the box's first ID for a zero-based coordinate. Choose a layout before recording IDs. The ID order also affects colour variation.

### Commands and queries

Use `world.step(ticks, commands, field, pull)`. `Vector3.ZERO, false` leaves the separate sand pull disabled. To attract fine sand, pass the local focus in metres as `field` and set `pull` to true. For other materials the dictionary supplies the field parameters.

| Feature | Command fields |
| --- | --- |
| Material forces | `field_active`, `field_point`, `field_radius`, `field_strength`, `wind_direction`, `pull_mask`. Select water, lava, vine and mud with bits 2, 14, 15 and 16 respectively. |
| Heat | A finite `field_point`, signed `heat_delta` and optional `heat_period` in seconds. The fixed-step clock schedules pulses across batches. |
| Body and actions | `body`, `step_height`, `remove_body`. Give a new action a distinct `action_id`. [interactions.gd](../godot/gpu/resident/interactions.gd) encodes compaction, release, launch, impact and form commands. |
| Aim | `ray_origin`, `ray_direction`, `ray_length`, `include_water` (default true). |
| Extra probes | Up to six `probes` entries of `[origin, direction, length, include_water, tag]`. The last two entries default to false and 0. Tags range from 0 to 7. |

Aim and probes query the same settled grid. `probe_ranges` and `probe_tags` retain request order. A range of −1 means a miss. Check tags before acting on delayed results when reusing a slot. See the [ray](../tests/godot_resident_rays.gd), [element](../tests/godot_resident_elements.gd) and [mixed grain](../tests/godot_resident_mixed.gd) fixtures.

### Linear impact model

The optional `linear_impactor` seed models translation along +X into masonry. Supply a local `front` point, positive `speed` (m/s), `mass` (kg), `length` (m) and one to three `bands`. Each band is a Vector4 of bottom height, top height, half width and front setback in metres. `max_crush` must be smaller than length. Optional `brake` sets post-contact deceleration in m/s². `density` (kg/m³) and `fracture_work` (J/kg) describe the stone.

Each sweep deducts fracture work and transfers longitudinal momentum to detached cells. Later pushes can move debris without a second fracture charge. Feedback includes `impact_front`, `impact_speed`, `impact_crush`, `impact_tick` (zero before contact), `impact_broken` and `impact_work` in joules. This is a [one-axis approximation](../tests/godot_resident_linear_impact.gd). Use an assembly for rotating bodies and joint failure.

## Feedback and display

### Pose packets

Standalone `state_updated` delivers a structure packet directly. Coupled worlds place the same packet in `packet.structure`, with `packet.structure.tick == 6 * packet.gpu_tick`. Use `Structure.sample(previous, current, fraction)` on two structure packets for display interpolation.

- `rig` contains the compound state. Four floats at `Compound.PATCH + 4*i` report load in N, slip in m/s, depth and sink in metres. `Compound.ROLL + 4*i` gives tread speed, signed travel, effective overspeed and a valid flag. `Compound.DAMAGE + 4*i` gives failure fraction, absorbed joules, peak impulse and most recent hit tick.
- `bodies` uses 24 floats per voxel. The six groups of four contain centre and inverse mass, quaternion, velocity and first failure tick, angular velocity and split tick, half extents and peak collision speed, then rest centre and first compound contact.
- `spalls` contains three chip poses per voxel. Each holds a centre, radius and quaternion.
- `place_compound(center_world, q)` repositions the primary mass at rest. Detached parts, material state and accumulated strains persist. Discard asynchronous poses up to and including the returned structure tick.

The 16 integer `exchange` counters are cumulative. Diagnostic quantization is independent of the solver's load buffers.

| Indices | Meaning |
| --- | --- |
| 0–2 | Contacts with sand, water and rock |
| 3–4 | Rock failures and successful material displacements |
| 5–6 | Voxel contacts and compound contacts |
| 7–9 | Impulse magnitudes by medium, in units of 1/256 N·s |
| 10–12 | Signed total body impulse XYZ, in units of 1/4096 N·s |
| 13–15 | Sand and water reactions on the primary compound, followed by their summed absolute impulse in units of 1/256 N·s |

### Particle presentation

For one viewport, call `set_draw_camera(camera)` with its current Camera3D after initialization. The solver repacks when a paused camera moves. Leave the camera unset for shared views. `set_step_fraction(fraction)` blends the last two simulation states for display only. `set_fine_surface(true)` shades grains and spray using motion and exposed faces. `set_water_tint(side, top)` adjusts the water colours.

The [packer](../godot/gpu/resident/pack.glsl) uses one indirect draw with batches of 32 cubes or 96 individual faces. `drawn` counts distinct cells. Camera culling and intact stone interior skipping only affect rendering. The editable floor's `floor_material()` supports the transition from intact geometry to excavated voxels. For a small unculled World, `set_masonry(color, course_height, cast_shadows)` applies stone tint, courses and optional shadows.

### Inspection and performance

For large stone deposits, `stone_interior_skipped` counts particle IDs that can be omitted from surface work. A fracture can invalidate the cached shell and bring the count back to zero while the solver rebuilds it. The [shell rebuild regression](../tests/godot_resident_stone_rebuild.gd) compares the output with a full scan.

| Call | Synchronous result |
| --- | --- |
| Grid `debug_snapshot(cells)` | Counters and cell probes. `probe_cells` contains zero for air or a positive particle ID plus one for occupied dynamic cells. `probe_kinds` reports materials. |
| Grid `debug_particles(ids)` | Requested particles in order. Invalid IDs are skipped. A valid hidden donor has cell −1. |
| Grid `export_state()` | Initialized positions, kinds, interleaved XYZ velocities, residual travel and coarse membership. |
| Grid `debug_structure(true)` or standalone `debug_snapshot(true)` | Full rigid state including links, plasticity and chips. |

Cell and particle probes preserve duplicates and gather up to 1,024 entries per transfer. Use `occupancy_bytes`, `initial_pages` and `reserve_pages` to inspect grid storage. If `occupancy_exhausted` is set, a move could not reserve a destination page. The source stays occupied. The paged solver recycles unused tiles periodically.

In ordinary World mode, pools with at least 1,024 groups of 128 ID slots use scheduled contacts. The GPU tracks active groups and performs four rounds of axis passes. `contact_groups_used` and `contact_group_capacity` help compare workloads. Water connectivity, stone support, contact scheduling and export share scratch storage. The live material inventory controls shortcuts for pure sand prefixes, water spans and intact stone shells. Fracture, phase changes and excavation can expand the work even at constant capacity. See the [contact scheduler](../tests/godot_resident_contact_schedule.gd), [hydraulics](../tests/godot_resident_hydraulics.gd) and [stone shell](../tests/godot_resident_stone_rebuild.gd) tests.

## Verification

Run a module suite from the repository root in a Windows desktop session with a Vulkan GPU. Pass an explicit `-Godot` path if `godot` is unavailable on PATH.

```powershell
./tests/verify-resident.ps1 -Module Structure
./tests/verify-resident.ps1 -Module Regions
./tests/verify-resident.ps1 -Module World
```

Each run installs the selected module into a fresh project, checks compute shader imports, then runs Vulkan tests on an inactive desktop. Structure runs the structure, lattice, actuation and terrain cases. Regions runs the regions and actuation cases. World discovers all `tests/godot_resident_*.gd` cases, including both subsets. Inspect the per-stage logs and `results.csv` in the printed `build/resident-<guid>/` directory. The [regression guide](../tests/godot_resident_interactions.md) describes individual cases and manual runs.
