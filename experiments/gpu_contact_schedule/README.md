# Resident Vulkan sand contacts on the 1 cm game maps

This probe forks the actual SomeAvatar sand state at tick 24 of the 32-frame-per-map pull route. It advances every loose sand ID on Godot's Vulkan compute device and compares ticks 25, 32, 48 and 64 to a continuation from the production CPU solver. The contact operator is an alternative physics model. On map 1 the four-round version reproduced 85.53% of the occupied cells after 40 ticks, with an average 18.23 cm of positional error for the same grain ID.

## Workload and state ownership

The [map 1 measurements](results.json) retain per-run host, device and transfer timings and checkpoint accuracy. The [map 2 four-round comparison](map2-four-rounds.json) contains the corresponding production-state checks on the second map.

| Authored 1 cm map | Sand IDs | Water in complete CPU world | Occupancy crop XYZ | Resident buffers |
| --- | ---: | ---: | --- | ---: |
| 1 | 5,312,952 | 8,328,096 | 667 × 224 × 505 | 471,818,656 bytes |
| 2 | 5,097,168 | 8,398,080 | 526 × 224 × 665 | 476,521,248 bytes |

The exporter links the actual centimetre game core or builds the same configuration from source. It loads the checked-in level boxes and runs both 120 Hz simulation ticks for each frame, with the original field time, positions and 60 Hz bulk water. It saves each grain's position, velocity and residual travel at tick 24. The crop contains the real non-sand obstacles at that instant. Both crops cover all corresponding CPU reference positions through tick 64. The final wide runs recorded zero attempts to cross an artificial boundary. Neither map's sand crop contains water at the fork, and the independent production checkpoints reported no grains touching water. A separate impact fixture exercises frozen water.

The compute device owns six storage buffers. Current/previous cell indices use eight bytes per stable ID. Velocity and residual travel use six FP32 scalars per ID. Each crop cell is a signed 32-bit occupancy entry. Positive entries encode stable sand IDs, negative entries encode material kinds, and zero denotes air. Small counters accumulate contact impulses, face crossings, blocked moves and out-of-crop attempts. There is no per-tick ID list upload or CPU integration in the GPU run.

The machine exposed an AMD Radeon 610M and an NVIDIA GeForce RTX 5070 Ti Laptop GPU. The game runtime and the measured probe both selected the discrete NVIDIA device. The probe creates a local RenderingDevice and compiles GLSL to SPIR-V. It needs no CUDA runtime. The measured crop buffers require up to 313.4 MB in a single storage binding. Larger worlds or devices with a smaller binding limit need a paged or split occupancy representation. The existing [paged material-motion probe](../paged_material_motion.md) tested another GPU representation with a different material model.

The integration dispatch applies gravity and the production loose-sand spring, damping and radial falloff once per 1/120 s. Each round then visits even and odd world-coordinate faces of X, Y and Z. Each phase comprises disjoint cell pairs. On a sand/sand approach the lower cell's invocation updates both normal velocities by an equal-mass inelastic impulse. A grain enters an empty neighbour if its residual travel reaches one cell. A static obstacle cancels approaching normal motion. Four rounds allow up to eight crossings per axis without reapplying forces. The support variant also suppresses supported gravity, applies grounded horizontal damping, and checks the production hash-selected downhill directions against the phase-start occupancy.

This schedule changes production's ordered, swept contact timing. It approximates supporting-face history and short-contact cascades. Dynamic water, density exchange, pressure, fracture, forms, coarse grains and streamed tile activation are outside the solver. Rendering and readback ownership have a separate probe in [gpu_resident_draw](../gpu_resident_draw/).

## Comparison with the production solver

The following results use the wider crops. Changed-cell IoU compares the sets of cells that switched between sand and non-sand since tick 24. Occupied-cell overlap is the intersection divided by the total grain count. Per-ID error compares the same physical grain on both sides. Each of the four checkpoints independently passed unique-ID, finite velocity and fixed-obstacle checks. At tick 64 all occupied cells mapped back to their exact IDs and every original static material cell was unchanged.

| Map 1, 40 ticks after the fork | Same ID in same cell | Occupied overlap | Changed-cell IoU | Mean ID position error | Mean ID velocity error | Specific kinetic energy |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Production CPU reference | 100% | 100% | 100% | 0 | 0 | 11.12 J/kg |
| 1 round | 2.23% | 77.98% | 27.58% | 19.60 cm | 6.56 m/s | 42.69 J/kg |
| 1 round + support | 2.47% | 78.57% | 26.41% | 20.27 cm | 1.57 m/s | 15.85 J/kg |
| 4 rounds + support | 2.51% | 85.53% | 35.98% | 18.23 cm | 0.79 m/s | 11.68 J/kg |
| 8 rounds + support | 2.51% | 85.53% | 35.98% | 18.21 cm | 0.79 m/s | 11.66 J/kg |

| Map | Ticks after fork | Same ID in same cell, 4 rounds | Occupied overlap | Changed-cell IoU | Mean ID position error |
| --- | ---: | ---: | ---: | ---: | ---: |
| 1 | 1 | 87.92% | 94.35% | 41.43% | 2.81 mm |
| 1 | 8 | 78.00% | 93.95% | 40.04% | 12.92 mm |
| 1 | 24 | 2.88% | 87.80% | 33.60% | 114.28 mm |
| 1 | 40 | 2.51% | 85.53% | 35.98% | 182.30 mm |
| 2 | 1 | 86.16% | 93.36% | 41.59% | 3.17 mm |
| 2 | 8 | 71.19% | 92.35% | 37.93% | 15.44 mm |
| 2 | 24 | 7.36% | 89.37% | 40.56% | 84.38 mm |
| 2 | 40 | 4.42% | 89.76% | 48.48% | 132.83 mm |

On map 2 the one-round baseline produced 27.20% changed-cell IoU and 176.52 mm mean error after 40 ticks. On map 1, neither doubling the face iterations beyond four nor matching the final kinetic energy restored the reference grain trajectories. An exact-replay backend needs a closer treatment of production's contact order and carrying of contact state. Four rounds are a useful comparison point for further physics work.

The six-grain micro fixture includes free 12 m/s flight, a stone wall, a water obstacle, two contacting grains travelling at +3 and −3 m/s, and an explicit crop edge. The pair transferred normal momentum once and both stopped. With eight rounds the free grain moved ten 1 cm cells in a tick, the stone and water obstacles stopped their projectiles in the preceding cell, and exactly one out-of-crop attempt was recorded. With one round the free grain moved two cells.

## Timing protocol

Each timing run uploads the fork once, runs 40 ticks, and fences after each batch. The first two one-tick batches establish the first checkpoint. The remaining 19 batches each contain two physics ticks, as in the game route. The matrix runs each configuration twice in reversed order. It times command recording, submission and the completed fence on the host. A separate run uses Vulkan device timestamps around each dispatch and barrier. A third mode reads current and previous positions, velocities and the final occupancy for validation. Disk I/O and readbacks occur outside the resident batch interval. Four cumulative-counter reads occur at checkpoints in every mode. The first basic tick processed 5,184,129 attracted IDs, 11,991,920 approaching sand/sand impulses and 1,013,273 successful cell crossings.

Godot 4.7.2 used Vulkan 1.4.357 on the RTX 5070 Ti Laptop GPU. The table uses the boundary-free map 1 crop and 38 two-tick batches per variant. The timestamp run records each stage separately, which changes its command stream. The GPU intervals and the single-command-list host measurements come from distinct runs.

| Operator | Two ticks, completed host P50 / P95 | One tick, GPU timestamps P50 / P95 | Integrate / all faces, GPU P50 |
| --- | ---: | ---: | ---: |
| 1 round | 8.93 / 9.65 ms | 4.33 / 4.65 ms | 0.51 / 3.82 ms |
| 1 round + support | 7.95 / 8.50 ms | 4.50 / 4.74 ms | 0.64 / 3.83 ms |
| 4 rounds + support | 16.66 / 19.55 ms | 8.18 / 9.59 ms | 0.51 / 7.56 ms |
| 8 rounds + support | 25.45 / 28.57 ms | 12.56 / 14.30 ms | 0.51 / 12.05 ms |

For four rounds, the host spent a median 0.17 ms recording, 0.16 ms submitting and 16.42 ms waiting for two completed ticks. Allocating and uploading the initial buffers with a fence took 74.54 and 79.03 ms in the two trials after file input. Synchronous reads of the two 21.25 MB draw buffers took 9.51 ms at P50 across four checkpoints. A 32-byte counter read took 1.73 ms at P50, including the fixed transfer/synchronization cost. Keeping the position history on the render device avoids the full download at each visual update. The timings cover simulation and explicit transfers. The separate resident-draw probe measures presentation.

The independent OpenMP implementation runs the same basic operator on the same 5,312,952 stable IDs, previous-position buffer and event counters. Eight threads on the 16-core Ryzen 9 8945HX needed 214.77 / 341.54 ms P50 / P95 per two ticks, compared with 8.93 / 9.65 ms for the GPU. The P50 ratio was 24.1×. At the first tick every grain landed in the same cell. By tick 32, three of the 5,312,952 IDs had different positions in the eight-tick trace. At tick 64, 1,065 differed after the full 40 ticks (99.980% agreement). The full runs produced 106,094,497 CPU and 106,094,495 GPU face crossings. This comparison isolates the hardware and implementation cost of the alternate operator. The production-trajectory comparison in the preceding section measures the physics change.

A preliminary narrower crop reached its +X boundary after tick 48 for four and eight rounds. Expanding map 1 along +X and map 2 along −Z by 180 cells eliminated those contacts. The quoted physical results and the final timings above use those expanded crops.

## Reproduction

The Windows example uses LLVM-MinGW, Godot 4.7.2 with Vulkan, Python and NumPy. The CPU object used for the reported game reference was built from SomeVoxel `b58fdc080ce692f32193e7a66ce0485b300a9ac6`. Its SHA-256 was `301C226F0AA0A28930BA55E001F2C23CDA73BFFE547E94019395B706F2FAD4C1`. Set the paths below to the checked-out repositories or your installed tools.

```powershell
$exp = (Resolve-Path experiments/gpu_contact_schedule).Path
$build = [IO.Path]::GetFullPath('build/gpu-contact-schedule')
$runtime = (Resolve-Path '../SomeSide/tools/runtime').Path
$toolbin = Join-Path $runtime 'llvm-mingw-20261020-ucrt-x86_64/bin'
$cc = Join-Path $toolbin 'clang++.exe'
$godot = Join-Path $runtime 'Godot_v4.7.2-stable_win64_console.exe'
$env:Path = "$toolbin;$env:Path"
& "$exp/prepare.ps1" -Compiler $cc -Build $build -ReleaseCoreObject ../SomeAvatar/build/somevoxel-centimeter-core.obj
& "$exp/matrix.ps1" -Godot $godot -Fixture "$build/map1-wide" -Output "$build/wide"
foreach ($case in '1-basic','1-support','4-support','8-support') {
    python "$exp/compare.py" "$build/map1-wide" "$build/wide/$case/audit"
}
foreach ($pass in 'a','b') {
    python "$exp/matched_cpu.py" "$build/matched-cpu.exe" "$build/map1-wide" "$build/matched-final/$pass" "$build/wide/1-basic/audit" --threads 8 --steps 40
}
python "$exp/summarize.py" "$build/wide" --matched "$build/matched-final"
```

Omit `-ReleaseCoreObject` to compile `core/world.cpp` from the checkout. Use `-Maps 1` for a single-map export. For map 2, repeat the matrix/compare commands using `map2-wide` and a separate output directory. The raw output includes the field timeline, CPU reference positions and velocities at each checkpoint, CPU step times, all timing batches, GPU phase intervals and each audited position/velocity snapshot. CPU reference positions use the global grid's flat index. The GPU snapshots use the padded crop's flat index. Both use X fastest, then Z, then Y. All binary arrays are little-endian.

```powershell
python "$exp/micro.py" make "$build/micro"
foreach ($rounds in 1,4,8) {
    & $godot --rendering-driver vulkan --path "$build/wide/project" --script res://bench.gd -- "$build/micro" "$build/micro$rounds" resident $rounds support
    python "$exp/micro.py" verify "$build/micro$rounds" $rounds
}
```
