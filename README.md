# SomeVoxel

SomeVoxel is a C++17 library for simulating deformable 3D voxel materials. It provides fixed-step sand and liquid motion, material contacts, fracture, structural support, heat transfer, and phase changes. The optional Godot GDExtension registers `VoxelWorld`.

## Build and test the core

```sh
cmake -S . -B build/core -DCMAKE_BUILD_TYPE=Release
cmake --build build/core --config Release
ctest --test-dir build/core -C Release --output-on-failure
```

In a CMake consumer, use `add_subdirectory` and link `SomeVoxel::Core`. Include `core/world.hpp` and construct a `somevoxel::World`. Pass `load_boxes` an array and its element count. Each box is encoded as seven integers: inclusive minimum X/Y/Z, exclusive maximum X/Y/Z, and a material ID from `World::Kind`. Position queries use metres. `status().step_seconds` gives the simulated duration of one `step()`.

The default grid has 4.5 cm cells and runs at 120 Hz. Its dimensions and refinement are build settings. The API is experimental.

`SOMEVOXEL_LAYOUT_X`, `SOMEVOXEL_LAYOUT_Y`, and `SOMEVOXEL_LAYOUT_Z` set the physical bounds in units of 18 cm, with defaults of 72, 36, and 56. Each layout cell has `SOMEVOXEL_REFINEMENT` simulation cells on each axis. `World::dimensions()` returns the resulting cell counts. X and Z counts must be multiples of eight. The 32-bit flat index supports up to 2,147,483,647 total cells and a water head supports up to 65,535 vertical cells. The Godot bridge exposes the cell counts in `status().dimensions`.

At refinement 9 and higher, or at 105,815,808 logical cells and above, the world uses a two-level page directory. Uniform regions of 65,536 cells share one material value. Edits expand individual 256-cell pages. A bounded scan between ticks reclaims vacated pages. Row masks allocate bands where material is present. Stone support during loading follows face-connected horizontal runs. The simulation schedules occupied activity rows and wakes nearby chunks when material moves.

Settled liquids share one cell-transfer pass. Each material supplies the flow cadence, downhill reach and pressure approximation. The connected-head profile uses the existing parallel water-head backend. The local-column profile tests the material immediately above the cell. Active parcels use the common swept integrator with their own force and drag settings.

Compaction consumes a finite work budget. Applied pressure and eligible high-energy contacts pass work into the same packing check. Contact and pressure-pulse fracture accumulate work against material resistance. The solver queues packed fractures until the sweep finishes, then preserves mass and parent momentum during subdivision.

The runtime queues external pressure with `queue_sand_pressure(point, radius, pascals, extent)`. A call schedules a one-tick compressive load on accessible granular faces in the region. The return value tells whether the command was accepted. Occupancy changes only when `step()` resolves a load against material resistance, available donor mass, and compatible geometry.

Field-constrained particles use the same sustained pressure estimator. Before particles move, it samples connected grains on opposite sides of the contact, using the actual elastic acceleration at each end. A weaker inward load limits the pressure, and a fixed surface can supply a reaction. The source determines its elastic force and where it acts. The material solver owns pressure history, yield, and packing geometry. Short impacts contribute dissipated contact work to the same packing pass.

Sand forms can recruit loose grains and packed bodies. Packed bodies consume their occupied volume in the form budget and retain one binding at their anchor. Packing a region mostly held by a form transfers its binding to the new body. Fracture passes the binding to the resulting pieces within the motion-record budget.

Sand chunks track their loose occupancy. Recruitment searches nearby occupied chunks first and stops when more distant grains cannot enter the shortlist. The field pressure sampler skips known runs of solid sand. The sweep skips certified stationary interiors with a complete sand neighborhood and uses live occupancy bits to find enclosed grains eight cells at a time.

Geometric forms shrink their target envelope at finer cell sizes when the active volume budget is smaller. The spring response is normalized by the envelope scale. Stronger holds add inward confinement through the same contact path as charge. A small porous packing region may consume nearby donor grains to fill its voids if it has accumulated the additional work.

The 64-bit core can store loose sand in 128-cell X pages at refinement 18 and above. Loading considers this layout for at least 65,536 grains. A collision reads the neighbouring velocity by cell position. Drawing reads two contiguous arrays in particle ID order. Each physics step copies the current positions to the previous-position array before moving any grains, preserving the interpolation endpoints even when a grain moves several times. The directory, occupied pages and both ID arrays must fit within 2.25 times the linear grain payload at load. If particles spread, the core reclaims empty pages between steps and returns to a linear array when storage still exceeds three times the payload. `status().particle_record_bytes` includes the storage in use.

Character collision scans contiguous X spans of the body's cylinder. Movement updates the cells entering or leaving its previous footprint. When a move displaces water, a radix heap visits candidate exits in order of travel cost and cell index. The world commits the move once every connected water component has room for the displaced volume.

Fresh Windows, Linux and macOS builds default to four workers for water-head rebuilds and sand rendering. At refinement 18 and higher, water-head rebuilds default to eight. Override `SOMEVOXEL_PARALLEL_WATER_WORKERS` and `SOMEVOXEL_PARALLEL_RENDER_WORKERS` at configure time, or set either to an empty string for its serial implementation. At runtime, `set_water_workers(n)` selects a limit per world, with 0 for all detected logical processors and −1 for the build default. `water_worker_count()` includes the calling thread. Pressure checks can reuse the packed component surfaces until the water topology changes. When a connected surface can discharge, the solver uses the original sequential parcel routes.

On these platforms the sand solver also defaults to four workers. Within a horizontal layer, workers advance independent vertical trajectories and exchange momentum between vertically stacked grains in separate columns. The caller publishes shared occupancy masks, chunk counts and presentation changes in sweep order. A later batch rechecks its cells after an intervening contact. In a radial field, workers can finish motion that stays within a cell. If an earlier collision reaches the grain, the solver restores its incoming momentum before resolving the contact. The scheduler compares complete sweep times, including work discovery and thread synchronization. It tracks the presence of a radial field and scheduled water separately, and skips worker preparation when the ordered sweep measures faster. Lateral collisions, displacements involving water, and impacts that can compact or fracture material retain their ordered solver path.

`set_sand_workers(n)` sets the per-world limit. Use 1 for the ordered reference, 0 for the available logical processors and −1 for the configured default. `sand_worker_count()` includes the caller. Set `SOMEVOXEL_PARALLEL_SAND_WORKERS=1` at configure time for a serial-only sand build. Direct builds that define only the water worker count use it as the sand default.

Enable `set_sand_sweep_profiling(true)` and read `sand_sweep_stats()` for the latest step's row visits, integrations, face attempts, face crossings, contacts and sweep time. The worker counts `parallel_integrated`, `parallel_contacts` and `parallel_sand_impulses` report completed integrations, support impacts and momentum transfers between two grains, respectively. The Godot bridge exposes the same counters. `status()` reports the sand and water worker limits and separate byte counts for grid storage, particle records and sand worker buffers.

Alternative CPU and GPU solvers can be tested independently using the [simulation experiments](experiments/README.md).

`spawn_packed_particle` inserts a cube of packed material with an edge of 2, 4, or 8 cells and an optional impulse in newton-seconds. It returns a handle on success or zero if the volume is unavailable. Use `packed_particle_state` to query its grid position and velocity. Reloading the world or fracturing the packed cube invalidates its handle.

`free_sand_throw()` and `launch_free_sand()` select up to 131.22 kg of loose sand within the active focus, rounded down to whole cells. Packed bodies have a separate selection limit and contribute their actual mass to the charge work calculation. The [rate and precision fixtures](experiments/performance_precision.md) report outflow, impact impulse and fracture volume in physical units.

## Build the Godot extension

Godot 4.7 projects with a main RenderingDevice can use the GPU material solver in
`godot/gpu/resident/`. SomeAvatar uses the same resident world for mixed grains, elemental
reactions and all six spells. The 1 cm canal covers 1296 × 648 × 1008 logical cells.
Fine grains and multi-cell sand blocks share occupancy with water, destructible stone,
the character and elemental materials. Connected liquid surfaces exchange water in response
to head differences. An indirect draw presents visible material directly from GPU storage.
The native `VoxelWorld` provides a CPU reference and fallback for devices without compute support.

Add an instance of `addons/somevoxel/gpu/resident/solver.gd` to the scene tree and call
`initialize(grid, cell_size, capacity, seed)`. The seed takes parallel `PackedInt32Array`
values for `positions` and `kinds`. The position index is `x + grid.x * (z + grid.z * y)`.
Material IDs 1 through 5 are sand, water, stone, wood and ice. The optional `static_cells`
array uses zero for air and negative material IDs for fixed geometry. World positions supplied
to the solver are local metres. Each `step(ticks, commands, field, pull)` schedules fixed
1/120-second ticks. The command is uploaded once per submission. The asynchronous
`state_updated` signal delivers a complete packet with the accepted pose, aim queries,
material counters, element feedback and indirect draw count. Check `gpu_tick` for the
completed step. Several packets may be in flight, and the solver skips new readbacks
while its frame queue is full. Simulation continues independently.
The aim ray and up to six probes query the same settled grid in parallel.
Each entry in `probes` is `[origin, direction, length]` with two optional
trailing fields, `include_water` (default false) and `tag` (0–7, default 0).
The aim ray has its own water filter. Feedback returns `probe_ranges` in
request order (−1 for a miss) and matching `probe_tags`. Check the tag
before using a delayed distance if a slot can switch between camera,
ground and hand queries.

For particle arrays, authored sand materials 18, 19 and 20 are cubes of
side 2, 4 and 8 cells. Each root occupies the first ID in a contiguous block
of `side³` initialized IDs. Each following donor has position -1 and kind 0.
Spare capacity beyond the seed cannot serve as a donor. The initial grid
reserves the entire footprint, even when a cube straddles several pages.
Moving or splitting a cube preserves its reserved IDs.

Box seeds use X, then Z, then Y order by default. Set `seed.tiled_sand`
to true to group fine sand within each layer in 16 × 8 tiles. The last
tiles are clipped to the box. All other materials retain their ID order.
For a probe at a zero-based coordinate inside a sand box, add
`SeedLayout.sand_offset(local, size, tiled)` from `seed_layout.gd` to the
box's first ID. Choose the order before recording stable IDs. Changing
the order also redistributes the small colour variations keyed by ID.

Large box-seeded pools initially integrate only the ID groups that can contain
loose grains. This includes mud, lava and every donor ID in a coarse grain.
The GPU checks for fractures, lost support and excavated floor cells after
material updates on each tick. Any such event expands the range permanently
before integration. Arbitrary particle seeds start with the full range.

At 1,024 workgroups of 128 IDs or more, the GPU builds a list of active
groups for each axis. Smaller pools use dense GPU passes.
Scheduled contacts only look up a neighbour when
the particle can cross the active face. Each mover consumes its own displacement.
If all sand IDs form a prefix and no authored mud or coarse grains can supply
other IDs, the GPU can identify a fine neighbour by ID while the live fine
count covers the entire prefix. Complete groups of 128 inside that prefix
also skip the per-grain material read. Remaining groups test displacement
before looking up the material. Wetting or packing reduces the count and
restores ordinary material lookups. Debris always uses its current material.
Integration checks support and all four slide directions every tick. On a
level surface, a still grain with no vertical residual and no pending cell
crossing can leave its velocity and residual buffers untouched. A new gap
can start a slide immediately, in the same order as the scalar slope test.
When two particles meet head-on, an immutable direction mask gives the positive
mover sole responsibility for the impulse. The four rounds preserve the dense
solver's parity order. The first round launches up to 16,384 workgroups per
face pass. Each successive round halves that limit as fewer particles have
enough travel left to cross a cell. Workers stride through the entire list
using the dispatched grid size, including when every group is still moving.
The GPU stores velocity and remaining displacement in
separate X, Y and Z planes. Each plane spans the full ID capacity so newly
created particles keep the same addresses as the pool fills. Seeds, particle
probes and exported states keep their original XYZ order per particle.

Water connectivity, stone support, contact scheduling and explicit state exports
reuse a single scratch buffer in sequence. It holds one 32-bit word per particle
slot plus three words for alignment and the live contact count. Only an explicit
export gathers XYZ triples into this buffer, in at most three batches per field.

Initial velocity, spills, fields and released water shapes activate motion.
Gravity still checks the grid every tick. For water already at its interpolation
origin, the flow pass reads velocity and form membership only for a possible
transfer. Mobile droplets reset an old origin even if the next cell is blocked.

For a single water box of at least 262,144 cells, 64 to 1,024 cells wide and
at least five layers deep, the GPU checks each X row against its original
positions, interpolation origins and material IDs each tick. One scratch word
per row tracks changes. A row with two complete layers above and below it
cannot move vertically during the two sweeps. Lateral flow still examines
the outgoing edge and any neighbouring row that could have opened up.
Active water fields and expanded water ID spans use full sweeps.
When the water inventory matches the length of the entire water ID span,
every ID in that span is water. A gap or a frozen droplet restores the
per-ID material checks. Each exchange reuses the destination slot from
the occupancy check and reserves a missing page before moving either ID.

Releasing or breaking a shape marks the ID pages of its water droplets, including
on ticks with no new input. The next integration consumes the pending page flags
and marks pages again only if needed. Field movement totals are reduced per
workgroup before updating the global counters. The motion list flags a
1,024-ID page as water-only when its conservative material mask has only
the water bit. The initial climate scan disqualifies pages with unlisted
non-water grains. Conversions add the new material to the mask, so even
one frozen grain disqualifies the page from this shortcut.
Sand can absorb water even when the seed omits material counts or water first
appears through condensation. Mud formed in an ordinary sand bed continues
moving without a prior water cast.
Counts and ID ranges may describe only part of a seed. The solver checks
the supplied particle kinds or boxes for additional materials at startup.
When filtering by page, it derives the bounds from these records if available.
Standalone callers with only GPU buffers get independent support storage
for every page. The first climate scan adds missing material and fracture
bits before wetting, support or water motion can skip a page.
Water from melted ice then participates in
gravity and pressure even in a world that started with no liquid.

On each pressure check, the GPU builds vertical water runs in segments of
up to eight cells. The segments link down to the true column bottoms.
Horizontal unions always link a larger bottom ID to a smaller one, so
renumbering particles cannot split a column. The next pass excludes fast
water before looking for potential outlets.

For scheduled wetting checks a table of up to 64 KiB marks 32-cell tiles
containing water. Sand tests its own tile and any face-adjacent tiles that
could contain a donor. A hash collision only adds exact neighbour checks.
Steam and ash select the water directly above them before any vertical
swap commits. This prevents a droplet sinking through multiple layers of
steam or ash in one density pass.

Editable floors trigger an initial support check for stone. After a fracture the
next check processes the current live IDs and detaches unsupported components
on that same check. Loose stone participates in contacts even without any sand.
When box-seeded stone occupies one contiguous ID span and has more interior
cells than surface cells, the draw pass visits a list of boundary IDs for those
boxes. Fracture or lost support restores the full scan before the next draw.
On large pools the next pack with no further damage rebuilds the list on the
GPU. Only intact stones surrounded on all six sides by other intact stones
from the original range can be omitted. The list reserves up to 1 MiB for
debris and newly exposed surfaces. Overflow keeps the full scan. The counter
`stone_interior_skipped` reports the number of IDs eligible to skip on the
next pack. Physics always retains every cell.

When box IDs are ordered by fine sand, water and stone, the GPU can use
the sand and stone boundaries to classify particles and opaque neighbours.
Each draw checks the live counts and the original stone range. Freezing,
wetting, compaction, new particles, fractures or lost support invalidate
that shortcut before drawing the affected frame.

The editable floor uses the box mesh's hardware depth while it is intact.
The first excavation switches the whole slab to per-pixel voxel traversal
on that frame. Cameras inside the slab always use traversal. The switch
uses a reserved bit in the display texture. The physics mask and the
immutable bottom layer stay unchanged.

For a single viewport, call `set_draw_camera(camera)` with the active `Camera3D`.
The GPU rejects off-screen grains during packing, including a conservative bound for
interpolation. At current positions the GPU also skips water and intact stone
when all three faces toward the camera are covered by opaque water or stone.
The test keeps near-plane neighbours and never treats grains with gaps as
occluders. A paused camera can refresh the draw without advancing the world.
The GPU packs 96 independent faces per batch. A water or stone cell with
one exposed face takes one slot. A cell with two exposed faces can use
one extra slot freed by an unallocated particle ID or a skipped stone
interior. Once these slots run out the GPU keeps the cell in a batch of
32 cubes, each with three faces oriented towards the viewer. Both formats
share one indirect draw. The reported count still measures distinct cells.
Water and stone vertices meet at exact grid corners. Four consecutive
vertices form each quad. The vertex shader derives its slot and normal
from the vertex index and packed face data. Four shared corner codes
preserve the BoxMesh diagonals without per-vertex normal or UV2 arrays.
Leave the camera unset for worlds shared between viewports. They use the
three-face path, as do interpolated views. For a shared view the GPU can
mark covered faces on both sides of each axis. The vertex shader hides
those quads at the current position to keep internal edges from winning
depth ties. Interpolation, near-plane cuts and displacements over 15
cells on any axis keep the full cube. Both offset formats preserve
the exact interpolation displacement up to the usual 63-cell limit.

Adjacent authored sand volumes share a dispatch when their 8-ID strides
are contiguous. A weak field can skip pressure sampling while its maximum
possible stress stays below 14 kPa and no previous compression needs aging.
After a stronger field or explicit compaction, pressure history stays active
until the world is reset. Expiring a site preserves the lookup chain for
other grains that share its hash slot.

### Installing an independent physics component

Run `./godot/install-resident.ps1 -Module Regions -Destination <project>/addons/somevoxel/gpu/resident`.
Use a fresh generated addon directory when switching modules. The installer
follows local inheritance, preloads and shader includes.

| Module | Entry point | Scope |
| --- | --- | --- |
| `Structure` | `structure.gd` | Rigid structures, terrain and rolling supports |
| `Regions` | `regions.gd` | Isolated sand and water slabs, optional structures, two-way contacts and particle rendering |
| `World` (default) | `solver.gd` | General materials, reactions, global interactions and all region functionality |

On Windows, run `tests/verify-resident.ps1 -Module Regions` or specify
either other module. Each run builds a blank Godot project and exercises
the installed component on Vulkan without an application checkout.

Games own controller state, input bindings and action selection.
`Compound.roller(..., contact_brake=false, lock_start=1.0)` can latch
full braking on first contact via `contact_brake`. Set `lock_start`
strictly between 0 and 1 to blend from rolling traction at that brake
pressure to sliding at full pressure. A locked roller opposes its ground
velocity with up to 70% of the local traction limit. Both 0 and 1 disable
locking.

For controlled motion pass `structure.step(steps, publish, controls, force, torque, strikes)`.
`controls` is a PackedVector3Array in roller order. Each entry is steering
angle around +Y in radians, signed drive acceleration in m/s² and brake
fraction in [0,1]. World-space force (N) and torque about the centre of
mass (N m) act for this batch only. The world solver accepts the same
four optional fields in its command dictionary. Use at most eight
`strikes` (PackedVector4Array of model-space xyz and dissipated watts)
to attribute contact work already included in that wrench. A drive
force alone never damages a mount. `Compound.part` accepts an optional
failure rule in joules, spread in metres, minimum speed in m/s and
absorbed fraction. `rig[Compound.DAMAGE+4*i .. +3]` reports failure
fraction, absorbed work, peak impulse and most recent hit tick.

Both solvers also accept a `PackedVector4Array` of controls. The fourth
component is signed tread speed in excess of rolling speed, in m/s.
Zero selects the original rolling contact. With a matching drive
direction and no brake, overspeed up to 1.5 m/s blends toward sliding
friction along the relative tread velocity. Sliding uses at most 75%
of local traction, with forward thrust limited by available drive.
The four floats at `Compound.ROLL+4*i` give tread speed (m/s), signed
tread travel (m), effective overspeed (m/s) and a valid flag. Material
exchange uses the same tread speed, including under brake lock.

`Assembly.set_terrain(origin, pitch, size, cells, particle_bed)` takes
a row-major XZ field with height in metres, loose fraction, water depth
and friction scale per vertex. Rolling patches, profiles, loose parts,
rigid voxels and chips use its bilinear surface. Each support writes
load in N, slip in m/s, water depth and sink in metres to four floats
starting at `Compound.PATCH+4*i`. On a coupled particle bed set the last
argument true. Roller immersion then comes from contacting water IDs
and the grid supplies the fluid drag. A standalone field uses analytical
water resistance. See [terrain tests](tests/godot_resident_terrain.gd).

For scene geometry outside the rigid assembly, `Structure.PlanarContact`
provides stateless CPU contact queries for an oriented footprint against
a moving plane or another box. Feed the resulting forces and moments into
the next step. Applications own the obstacle geometry, trajectory and
response settings. See the [actuation tests](tests/godot_resident_actuation.gd)
for steering, braking, external force and contact symmetry examples.

For material fields, pass `field_active`, `field_point`, `field_radius`,
`field_strength`, a bitwise `pull_mask` of material IDs or a
`wind_direction`. A heat command specifies a signed `heat_delta` and
optional `heat_period` in seconds. The application sets the magnitudes
and timing of elemental actions.

### Coupling structures to the resident grid

Give the resident [solver](godot/gpu/resident/solver.gd) an optional
`structure` in the same seed as the loose materials. Each 1/120 s tick
advances the grid, [exchanges impulses](godot/gpu/resident/grid_exchange.glsl)
with the structure on the RenderingDevice, then takes six 1/720 s solid
substeps. The grid, bonds and bodies retain their own representations.
No contact or velocity needs a CPU round trip. Omitting the assembly
skips allocation and dispatch of the coupling and solid passes.

```gdscript
const Solver = preload("res://addons/somevoxel/gpu/resident/solver.gd")
const Assembly = preload("res://addons/somevoxel/gpu/resident/solid_assembly.gd")
var world := Solver.new()

func build_sample() -> void:
    add_child(world)
    var solid := Assembly.new()
    var skin := Assembly.MaterialSpec.new(1000., .8, Vector4(.11,.18,.3,.2), .3, .12)
    var core := Assembly.MaterialSpec.new(650., .5, Vector4(.1,.2,.4,.2), .4, .18)
    var sites := {Vector3i.ZERO: core, Vector3i.UP: skin, Vector3i.RIGHT: skin}
    solid.add_lattice(Vector3(.4,.2,.4), .2, sites, Vector3(12,0,0))
    var seed := {"structure": solid, "grid_origin": Vector3.ZERO,
        "positions": PackedInt32Array([8+32*(5+32*3)]), "kinds": PackedInt32Array([1])}
    if world.initialize(Vector3i(32,32,32), .1, 1, seed):
        world.step(1, {}, Vector3.ZERO, false)
```

For paged worlds with relief, `seed.floor_columns` optionally supplies
a PackedInt32Array of solid layer counts indexed by x + grid.x * z.
Counts range from zero to grid.y. Use this in place of the uniform or
editable floor fields. Match these steps to the continuous surface on
the assembly when simulating rolling supports on a granular bed.
For separated material deposits, `seed.regions` can assign 1–16 physical
lower corners to equal Z slabs of a single paged grid. Supply origins in
assembly coordinates, and seal adjacent slabs with full-height columns.
The solver's material IDs, cell indices and fields use storage coordinates.
Coupling, camera culling and drawing translate to physical coordinates.
A rolling support can redirect material toward the free surface. It
receives recoil from the final velocity change of the same particle ID.
`set_fine_surface(true)` uses motion and exposed faces to shade loose
grains and spray. It does not change the physics or spawn particles.

For isolated single-material deposits, pass `seed.region_ends` as
exclusive upper ID bounds. Each interval must contain only fine sand
or only water in the corresponding slab, with at least 131,072 total
IDs filling the allocated capacity. This opts into a stable inventory
with region-limited settling, flow, support response and structure
exchange. Global material edits and conversions require the ordinary
solver. The Regions entry point requires these bounds. Both entry points
use the same isolated solver whenever the bounds are supplied. It ignores
global body, action and form commands, including when all regions sleep.
Set bit i in the step command `active_regions` to advance slab
i. Omitting the mask advances every slab. Zero advances structures
alone. Inactive material retains its velocity, fractional travel and
occupancy, and remains available to the camera. `place_compound`
repositions only the principal mass. Discard pending poses up to its
returned structure stamp when using asynchronous delivery.

An isolated water slab can recirculate part of its inventory. For example,
keep the pool outside this half-open range of global water IDs and seed
the stream with its initial positions and velocities.

```gdscript
seed.water_loops = [{
    "first": stream_begin, "end": stream_end,
    "source": Vector3(8., 9., 3.), "size": Vector3i(80, 3, 1),
    "velocity": Vector3(0., -.8, 5.), "spread": Vector3(.2, .4, .6),
    "drain_y": 1.3, "delay": .1
}]
```

`source` is the outlet centre in the same metres as `seed.regions`.
`size` counts cells. The box must fit above `drain_y` in the same slab.
Velocity is in m/s with optional independent ± spread (default zero).
After a particle spends `delay` seconds at or below the drain height
(default 0.1), it tries a random outlet cell each active tick. A blocked
outlet leaves the particle in place. A successful transfer keeps its ID,
resets fractional travel and interpolation, and resumes ordinary water
motion and contacts. Ranges must be disjoint. Sleeping pauses the timer.

`grid_origin` is the lower corner of the grid in assembly coordinates.
Align the rendered grid node to this origin. The optional `coupling`
vector defaults to `Vector4(1550,1000,2450,5)`. Its components specify
sand, water and rock density in kg/m³ and the speed threshold in m/s
for turning a supported stone cell into loose rock. Rock keeps its ID.
Fine sand, water and loose rock take momentum and can move into free
cells. Loads on the body include the moment about its centre and local
panel loads. A supported stone can transfer a reaction to the terrain.
The pass uses one dominant contact per material ID per tick and limited
depenetration into free cells. Water uses approximate drag and buoyancy.
Coarse grains, held forms and other elements stay in their own grid
passes and do not exchange impulses with these bodies.

[Assembly](godot/gpu/resident/solid_assembly.gd) accepts multiple rigid
voxels or sparse lattices and one optional [compound](godot/gpu/resident/compound.gd).
An assembly can also contain just the compound. `add_lattice` takes a
lower corner, cell size, integer sites with [material properties](godot/gpu/resident/solid_material.gd),
linear velocity and spin. It derives masses and joins face neighbours.
The weaker failure limit applies in each mode across a material boundary.
Yield and hardening leave a permanent offset before a bond breaks.
`add_voxel` and `bond` allow explicit masses, velocities, joint limits
and anchors. `masonry` builds alternating half bricks with preloaded
bed joints. Separated cells retain their own contacts and rotations.

The compound is an extruded XY polygon with optional rolling supports,
a deformable +X panel of up to 32 nodes, breakaway parts and contact
sensors. Supply geometry, inertia per kg, connections and material data
in the application. The engine does not infer them from a mesh.
The former vehicle preset and `packet.car` have been replaced by
`set_compound(spec)` and `packet.rig` in the structure API. The pair
mask grows quadratically and limits an assembly to 4,096 rigid voxels.
Small chips carry mass away from a parent and collide only with the floor.

Connect `state_updated` for asynchronous snapshots. `packet.structure.tick`
is six times `packet.gpu_tick`. `rig`, `bodies` and `spalls` hold poses.
Each body has six vec4 slots for centre and inverse mass, quaternion,
velocity and first failure tick, angular velocity and split tick, half
extents and peak collision speed, rest centre and first compound contact.
The three chip poses per body each hold a centre, radius and quaternion.
`exchange` includes cumulative contact counts by medium (0–2), rock
failures (3), successful displacements (4), voxel and compound contacts
(5–6), impulse magnitudes by medium (7–9, units of 1/256 N s) and signed
total body impulse (10–12, units of 1/4096 N s). Slots 13–14 count sand
and water reactions on the primary compound only. Slot 15 sums their
absolute impulses in units of 1/256 N s. The counters are
quantized separately from solver loads. Use `debug_structure()` to
inspect the full bond, plasticity and chip state synchronously.

The standalone [structure solver](godot/gpu/resident/structure.gd)
still accepts `initialize(assembly)` and `step(substeps)` at 720 Hz.
Use `Structure.sample(previous,current,fraction)` for display interpolation
only. See the [exchange](tests/godot_resident_exchange.gd),
[lattice](tests/godot_resident_lattice.gd) and
[impact](tests/godot_resident_structure.gd) fixtures.

For a simpler straight-line impact, a resident seed may include one optional
`linear_impactor` for a positive-X masonry impact. Specify a local front point `front`, `speed`
(m/s), `mass` (kg), `length` (m), optional `max_crush` (m) and `brake`
(m/s² after contact). Each of the one to three `bands` is a Vector4 of
bottom height, top height, half width and front setback in metres.
`density` (kg/m³) and `fracture_work` (J/kg) describe the stone.
The solver sweeps the body each 1/120 s, deducts fracture work and shares
longitudinal momentum with newly detached cells. Existing rubble can be
pushed again without a second fracture charge. The solver keeps the original
stone IDs and sends the pieces through ordinary support and contact passes.
This is a one-axis demonstration model with approximate fragment scatter,
braking and crush. It does not model vehicle structures or occupant safety.

Feedback adds `impact_front` (local X before crush), `impact_speed`,
`impact_crush`, `impact_tick` (first contact, zero before impact),
`impact_broken` (direct fractures) and `impact_work` (joules).
Use `set_step_fraction` to render between the last two steps. For small
unculled scenes, `set_masonry` can set a stone tint, brick courses and shadows.

The [resident regression runner](tests/godot_resident_interactions.md) runs
these GPU tests on inactive Windows desktops and writes logs and a CSV report.

`debug_snapshot(cells)` and `debug_particles(ids)` wait for the GPU and are intended
for tests. They gather up to 1,024 entries per transfer, retaining duplicates and order.
Out-of-range cells read as air. Invalid particle IDs are skipped, while a valid hidden
donor has cell -1. Both dense and paged probes use the simulation's occupancy lookup.

Large original maps can instead initialize the GPU from non-overlapping integer boxes.
Each box supplies its minimum XYZ, exclusive maximum XYZ, material ID and first particle ID.
The solver chooses paged occupancy for large grids. `seed.id_count` separates initialized
material from spare slots. `seed.floor_layers` describes the basal slab and `seed.editable_floor`
enables excavation above its bedrock layer. When dynamic tiles fill, moves preserve their
source cells and an on-device pass recycles empty tiles. A spell change updates commands
against the same world. `export_state()` explicitly reads back particle positions, material,
velocity and residual travel for inspection.

Native worlds can also use `godot/presentation/authoritative_sand.gd` to draw the same
interpolated fine grains and packed blocks with GPU culling and indirect draws.

The extension build requires Python in addition to CMake and a C++ compiler. CMake fetches and verifies a pinned archive of the Godot 4.6 bindings. Build and install the addon into a Godot project:

```sh
cmake -S . -B build/godot -DSOMEVOXEL_BUILD_GODOT=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build/godot --config Release
cmake --install build/godot --config Release --prefix /path/to/godot-project
```

Open or reimport the Godot project after installation. The addon is installed under `addons/somevoxel`. Example smoke check:

```gdscript
var world = ClassDB.instantiate("VoxelWorld")
assert(world.load_boxes(PackedInt32Array([0, 0, 0, 16, 1, 16, 1, 4, 5, 4, 8, 9, 8, 2])))
for tick in 120:
    world.step()
assert(world.status().sand_mass == 64)
```

### Rendering sand from the CPU world

`VoxelWorld.sand_snapshot(cull, previous_rows)` packs the CPU world's current and previous cell indices into an RGBA32F texture, using 16 bytes per slot. It returns the visible instance count, width, height, texture bytes, and a coordinate descriptor for the shader uniform `grid_shift`. At up to 4,096 cells on each axis the descriptor contains the three coordinate bit shifts. Larger axes use `(-nx, ny, nz)` and split two 31-bit flat indices across the first three channels. Each cell index decodes exactly before conversion to a floating-point render position. The installed `presentation/sand_instances.gdshader` decodes the positions, interpolates in the vertex shader, and samples the colors returned by `sand_palette()`. Use an origin-aligned MultiMesh with a custom AABB that covers the world. Update the snapshot when the full `particle_motion(2)` value or visibility settings change and supply the render interpolation fraction every frame. The regular `particle_batch()` output remains available for conventional rendering.

`VoxelWorld.compact_sand_snapshot(cull, previous_rows)` adds a sixth field to the snapshot, a boolean that identifies the texture format. When true, upload the bytes as `Image.FORMAT_RGBA16I`, bind the texture to `grain_cells` and enable `compact_cells` on the sand shader. Each eight-byte slot stores a flat cell index, palette entry and three signed offsets to its previous cell. If any offset falls outside −64 through 63 cells, the method returns the RGBA32F representation with the flag set to false. Set the instance shader parameter `grain_offset` to the first snapshot slot when several MultiMesh draws share the texture. Each draw can then reuse the same fixed-size transform buffer.

`VoxelWorld.take_sand_tiles(cull)` exposes the same texture format as stateful deltas for a single renderer. The result contains a reset flag, the coordinate descriptor, the texture width, and an array of changed 64³-cell tiles. Each nonempty tile includes its ID, instance count, padded texture bytes, minimum and exclusive maximum bounds in cells, and whether its endpoints need interpolation. An empty tile returns its ID and an instance count of zero. Drop cached tiles when the reset flag is set. Use the returned bounds for each origin-aligned MultiMesh. Poll when the full motion value or culling setting changes.

### Vulkan water heads in the CPU world

For builds with the parallel water-head solver enabled, create a `RefCounted` from `addons/somevoxel/gpu/connected_heads.gd` and register its `solve_compact` callable with `VoxelWorld.set_water_head_accelerator()`. Keep a reference while registered. The callback receives an immutable, cropped occupancy snapshot and returns the exact height of the face-connected component containing each occupied X run. It runs synchronously on the simulation caller. Clear it with an empty `Callable()`.

In water volumes under 255 cells tall, `solve_compact` first reads one height byte per eight-cell row. When separate runs in a row have different heights, it reads four individual height bytes per row. Taller volumes and the original `solve` method return four little-endian 16-bit heights per row. The CPU validates every occupied run before applying the result to the world.

Register the callback with `set_water_head_accelerator(solve, true)` for automatic selection. On successive ordinary rebuilds the world measures both backends, including upload, readback and publication. It excludes the first run on each backend, compares the median of three runs and reuses the faster backend. It samples again after sustained work or a substantial change in the water volume or topology. `status()` reports the last backend and the most recent CPU and GPU times. During map loading, `ConnectedHeads.prepare()` can warm the Vulkan device and pipeline before the first interactive frame.

The solver attempts acceleration at one million or more water cells. The packed box is limited to two million rows. The CPU solver handles pressure transfer, small workloads, and failed acceleration. `status()` reports rebuilds completed by the accelerator, attempts, and cumulative microseconds for those attempts including packing, execution, and publication. The [workgroup benchmark](experiments/gpu_water_heads/README.md) separates GPU computation and readback.
