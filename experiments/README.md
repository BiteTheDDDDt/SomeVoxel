# Parallel simulation experiments

The scale, rate and SomeAvatar replays exercise the production solver. The CPU tile and GPU experiments compare alternative solvers. Measurements below used a Ryzen 9 8945HX and a GeForce RTX 5070 Ti Laptop GPU.

[Follow-up experiments on rate, CPU reconstruction and numeric precision](performance_precision.md)

[SomeAvatar 0.21.29 architecture experiments on two five-million-grain maps](architecture_selection.md)

### Single-world scale and contact replay

Build `somevoxel_scale_bench` in Release with the default `BUILD_TESTING=ON` or with `SOMEVOXEL_BUILD_EXPERIMENTS=ON`. Each invocation runs a one-sand-worker reference followed by the requested number of fresh-world replays at the selected worker limit. Water uses the same build setting throughout.

```sh
somevoxel_scale_bench sparse 4 64 2
somevoxel_scale_bench dense 4 64 2
somevoxel_scale_bench mixed 4 96 2
somevoxel_scale_bench mixed 4 48 2 --profile
somevoxel_scale_bench contact 4
somevoxel_scale_bench mixed 4 48 2 --verify-parallel
somevoxel_scale_bench flight 4 0 2 --verify-parallel
somevoxel_scale_bench distant 4 0 2 --verify-parallel
somevoxel_scale_bench terrain 4 2 1
```

The arguments after the scene are the sand-worker limit, tick count, and number of comparison runs. A zero tick count uses the scene default. The `sparse` scene suspends two small sand deposits near opposite map corners, one near the top. It also reloads an empty map and checks the old inventory. Use refinement 18 to exercise 846,526,464 logical cells. The `dense` scene suspends 40 horizontal sheets at the default dimensions, giving 1,105,920 loose grains room to fall. The `mixed` scene drops sand into a tank of water while a moving field pulls and releases the grains. The `contact` scene drops a slab onto stationary sand across chunk boundaries and checks the settled layers and shaft walls after 0.65 simulated seconds.

For a larger physical map at the original 4.5 cm pitch, configure with `-DSOMEVOXEL_LAYOUT_X=1024 -DSOMEVOXEL_LAYOUT_Y=33 -DSOMEVOXEL_LAYOUT_Z=384 -DSOMEVOXEL_REFINEMENT=4`. This yields a 184.32 × 5.94 × 69.12 m world with a partial top chunk. The two-map SomeAvatar replay and historical rate experiments use their original authored dimensions to reproduce published figures.

The `terrain` scene fills the bottom half of the map with stone and places a separate nine-cell slab above it. The replay checks the bedrock, the top of the anchored formation and the detached slab.

Rows report construction and load time, tracked storage after the last step, and P50/P95 wall time per production `World::step()` after warmup. The storage columns distinguish grid structures, particle records and sand worker buffers. Whole-process memory also includes other solver state, allocator overhead and rendering when attached. `moved_peak` is the maximum loose-sand move count reported for one tick. Each tick checks sand and water inventories. Midpoint and final checksums cover ordered granular motion records, backing material and occupant IDs, water positions, heads and active liquid motion. A mismatch against the serial reference exits with a failure.

`--profile` reports sweep counters with the usual adaptive scheduler. Depending on worker overhead, a replay can switch back to ordered sweeps before impact.

`--verify-parallel` collects the same counters and selects the worker path on every eligible sweep in the comparison runs. Contact safety and minimum work thresholds still apply. The default CTest suite exercises both scheduling policies against a one-worker reference. The mixed regression uses 27,648 sand grains and 17,500 water cells. On multi-worker builds the parallel tests check that workers integrate sand and, in the sheet scenes, transfer momentum on impact. Both modes compare the same bitwise motion digest.

The `flight` regression drops twelve 64 × 64 sand sheets past a narrow stone pier onto a solid floor. Workers must reproduce the serial reference as unsupported grains pass neighboring columns that have already made contact.

The `distant` regression adds a water pocket at the edge of the sheets, a player body beneath them, and a distant packed body above an 18,432-cell reservoir. The water volume and head digest check interaction with the liquid solver. `parallel_contacts` counts supported impacts handled by workers and `parallel_sand_impulses` counts their momentum transfers between two grains.

Windows Release measurements on the Ryzen 9 8945HX used 120 Hz simulation, 60 Hz water and four water workers. Run `dense 4 64 2` at the default dimensions. For the 1 cm replay configure `SOMEVOXEL_REFINEMENT=18`, `SOMEVOXEL_EXPERIMENTAL_SIMULATION_HZ=120`, `SOMEVOXEL_EXPERIMENTAL_WATER_HZ=60` and `SOMEVOXEL_PARALLEL_WATER_WORKERS=4`, then run `dense 4 40 2`. Each dense replay started with 1,105,920 suspended grains. The first eight ticks were excluded from timings. The single-thread and both four-thread runs matched the midpoint and final state checksums. Profiling counters were disabled for timing.

| Dense replay | Measured ticks | P50 per step, 1 worker | P50 per step, 4 workers | P95 per step, 1 worker | P95 per step, 4 workers |
| --- | ---: | ---: | ---: | ---: | ---: |
| 4.5 cm, 288 × 144 × 224 | 56 | 90.0 ms | 16.7–17.0 ms | 112.3 ms | 46.0–46.1 ms |
| 1 cm, 1296 × 648 × 1008 | 32 | 135.4 ms | 49.9–50.9 ms | 169.2 ms | 88.4–90.1 ms |

The 1 cm run recorded 21,939,400 sand moves in 40 ticks. At the last tick its tracked grid structures occupied 59.55 MiB, its particle records 42.19 MiB and its four-worker sand buffers 0.71 MiB. The four-thread 4.5 cm `distant` replay processed 318,260 support contacts in 45 ticks, including 233,210 transfers of momentum between two sand grains. Its particle and water checksum matched the ordered reference.

On the 4096 × 132 × 1536 map, `terrain 4 2 1` loaded the 415,236,096-cell anchored half and the loose slab in 6.8–9.7 ms. The grid occupied 8.81 MiB. In `sparse 4 64 2`, two distant pockets with a total of 1,728 grains used 14.22 MiB of grid storage after 64 ticks. Both scenes exercised the same production `load_boxes` and `step` entry points.

On the SomeAvatar 3 cm mixed-material route, the released game measured 54.6 ms whole-frame P95 at 1280 × 800 in Vulkan Forward+. An intermediate four-worker build measured 67.2 ms. In the release phase of the two maps, only 3.8% and 0.6% of initially planned chunk layers committed particles. Scheduling those batches consumed 4.5 and 2.3 ms per physics tick. The final scheduler measures the whole sweep and skips planning when the ordered path wins.

Two runs of the adaptive scheduler alone measured 55.8 and 53.4 ms whole-frame P95, and 50.8 and 48.9 ms for the two physics steps, compared with 49.6 ms for physics in the released game. Each run took 390 samples and ended with 126,384 loose grains, 6,337 gravel particles and 311,040 water cells. On this mixed gameplay route the scheduler alone produced frame times overlapping the released game's result. Subsequent changes specialize the ordered sweep and contact response for loose unit sand and provide compact instanced water faces to the game renderer. SomeAvatar 0.21.27 also trains its native builds separately for each grid pitch.

### Local sand work

`somevoxel_local_sand_bench` replays settling, a local radial pull, forming and releasing a shot, and impact with a timber wall in a dry slope with 2,851,848 loose grains. Build Release with `SOMEVOXEL_BUILD_EXPERIMENTS=ON`, `SOMEVOXEL_REFINEMENT=18`, `SOMEVOXEL_EXPERIMENTAL_SIMULATION_HZ=120`, `SOMEVOXEL_EXPERIMENTAL_WATER_HZ=60`, and `SOMEVOXEL_EXPERIMENTAL_WATER_SWEEP_PHASE=ON`. The report measures whole simulation steps with diagnostic counters enabled.

| Phase | Baseline P95 step (ms) | Local sampling P95 step (ms) |
| --- | ---: | ---: |
| Settling | 66.7–67.5 | 55.6–57.8 |
| Radial pull | 159.7–161.6 | 155.0–161.3 |
| Forming | 195.1–196.6 | 162.2 |
| Impact | 168.4–171.6 | 155.4–166.5 |

Two sequential runs per build on a Ryzen 9 8945HX. The baseline was `54bf549` with a counter added to its existing recruitment loop. Recruitment visited 19,956,294 candidates in the baseline and 118,044 after indexing. The settling phase skipped 1,492,480 visits to fully enclosed, motionless sand. Counts entering the integrator, swept faces tested, contacts, sand mass, packed occupancy in both height bands and wall fractures matched. Both builds launched 464 bodies and measured a 0.051103 N·s peak face impulse.

### Physical-unit replay

Build `somevoxel_rate_bench` with `-DSOMEVOXEL_BUILD_EXPERIMENTS=ON` and the grid and tick-rate settings to compare. Run `launch-budget` to check the selected loose-sand mass against the 131.22 kg reference with a full supply. Run `wall-sweep` to check that a shot that clears the wall plane in one tick without an obstacle still stops at the face of a one-cell wall. An acceptance check exits with a nonzero status on failure.

`mixed` replays five simulated seconds of reservoir flow and a charged shot. The report gives the mass at release in kilograms, the impulse of the fastest qualifying sand contact in N·s and N·s per square meter of the contact face, and stone fracture volume in liters. As an estimate of the impulse applied at release, `cast_impulse_ns` multiplies released mass by the mass-weighted velocity increment. Use `water`, `water-mirrored`, `water-narrow`, and `water-narrow-mirrored` to compare tank outlets. `water_net_flow_l_s` is the final water volume beyond the fixed outlet plane divided by elapsed simulated seconds. It measures net discharge over the test window.

`release_ms` measures selection, throw summary and impulse application separately from the physics-step samples. In seven alternating runs of the 4.5 cm sand fixture, the median fell from 0.440 ms with preview followed by launch to 0.250 ms with a single release. The number launched, mass, contact impulse and fracture volume matched.

`paged_material_grid.py` checks initial occupancy on CUDA for fixed scene
bounds. It accepts JSON lines with a `layout` identifier and flat
`boxes` records in `[x0,y0,z0,x1,y1,z1,kind]` order. Uniform static pages
use a single directory word. Mixed pages and pages containing a dynamic
material have storage. The probe checks material lookup against the
original boxes. Its memory figures cover initial occupancy only.

[CUDA material movement and cross-page updates](paged_material_motion.md)

[Exact Vulkan water heads from immutable packed CPU occupancy](gpu_water_heads/README.md)

## Matched sand fixture

Sand starts above a floor and beside an internal wall. A local spring acceleration field pulls it toward a moving point for 0.4 seconds. The field then switches off for another 0.8 seconds. The 3 cm fixtures use the same initial grain positions across solvers. Timings are P95 per **1/60 second of simulated time**, excluding the first eight frames. CUDA timings include submission and a completion fence. Rendering, setup and validation are outside the timings. Contact order, material behavior and velocity limits differ between models.

| 3 cm fixture | 109,200 grains | 1,055,832 grains |
| --- | ---: | ---: |
| CPU tiles, regroup every sweep, 8 threads | 5.8–5.9 ms | 46.3–47.3 ms |
| CPU tiles, persistent membership, 8 threads | 2.2–2.3 ms | 17.7–17.9 ms |
| CPU tiles, persistent membership, 16 threads | 1.8–1.9 ms | 15.3–16.2 ms |
| CUDA lattice, impulses, friction and slip | 0.39 ms | 3.6–4.3 ms |
| CUDA APIC/MPM, 6 cm transfer grid, 2 substeps | 1.1 ms | 21–22 ms |
| CUDA APIC/MPM, 6 cm transfer grid, 4 substeps | 3.5 ms | 42 ms |
| CUDA APIC/MPM, 6 cm transfer grid, 8 substeps | 4.0 ms | 82 ms |

### Isolated production-solver replay

`somevoxel_isolated_sweep_bench` uses the production solver to replay four dry sand and stone fixtures. It compares one serial world containing all four fixtures with four independent worlds stepped by 1, 2 or 4 workers. Each fixture preserves its original coordinates. Timing includes worker synchronization and both physics steps per 1/60-second sample. Loading, launch submission and final occupancy checks are outside the samples.

At 3 cm and 120 Hz, three runs with 179,712 loose grains measured 47.7–50.1 ms P95 in the merged world and 54.1–61.6, 28.0–29.2 and 15.0–17.3 ms for 1, 2 and 4 workers in the partitioned replay. Partitioned results match across worker counts, including the final occupancy checksum, but differ from the merged world. Both conserve mass and report a 1.332 N·s peak contact impulse. The merged world fractures 180 cells and the partitions fracture 176. A diagnostic run raising the global compaction job limit reduced the discrepancy. Sorting packed bodies by position in the same diagnostic matched final sand volume and fracture counts, while occupancy still differed.

Build Release with `SOMEVOXEL_BUILD_EXPERIMENTS=ON`, `SOMEVOXEL_REFINEMENT=6`, `SOMEVOXEL_EXPERIMENTAL_SIMULATION_HZ=120`, `SOMEVOXEL_EXPERIMENTAL_WATER_HZ=90` and `SOMEVOXEL_EXPERIMENTAL_WATER_SWEEP_PHASE=OFF` for this replay. The sweep-phase setting affects admission order even in a dry scene. Use `--require-merged-parity` to make the mismatch fail the benchmark. The experiment duplicates the dense grid and can only schedule isolated worlds.

Run `somevoxel_isolated_sweep_bench --shared-budget` to use the coordinated replay. The workers gather sand-compaction events, a coordinator applies the production limit once in sweep order, and the replay reconstructs the serial gravel order from packed-body additions and swap-erases. Every worker starts with the same static terrain. Final comparison composes all changes to that terrain over the entire grid and rejects overlapping writes.

In three 3 cm runs, tick 31 generated 817 candidates and admitted 8, 12, 24 and 20 across the four regions. The first rejected contact was (57, 14, 51). Both worker counts matched the merged reference's 180 fractured cells, mass, and peak impulse, with zero differences across 31,352,832 final material cells. For the coordinated replay, P95 per two steps was 42.9–47.0 ms with one worker and 12.6–13.2 ms with four, including admission, worker barriers and gravel ordering. This dry fixture duplicates world storage and has no worker-to-worker dynamic contact or terrain mutation synchronization. The benchmark has its own instrumented core build.

### Single-world sand replay

`somevoxel_sand_world_bench` runs the two mixed-material layouts and sand field trajectory from SomeAvatar's fixed-camera benchmark at commit `b9ecd51`. Each layout has one connected sand and gravel mound, an open reservoir and stone walls. Each line of [the fixture](fixtures/sand_world_3cm.txt) is a map ID (1 or 2) and the seven integers passed to the production `World::load_boxes`. Use Release, refinement 6, 120 Hz simulation, 90 Hz water and `SOMEVOXEL_EXPERIMENTAL_WATER_SWEEP_PHASE=ON` for both builds. Keep water workers identical.

```sh
somevoxel_sand_world_bench experiments/fixtures/sand_world_3cm.txt check
somevoxel_sand_world_bench experiments/fixtures/sand_world_3cm.txt timing
```

For the 2 cm SomeAvatar maps use refinement 9, 120 Hz physics, 60 Hz water, the same sweep phase, and `experiments/fixtures/sand_world_2cm.txt`. Both resolutions also accept `motion` to check the ordered particle records, positions, subcell motion, water heads and peak stone impact at the five checkpoints per map. This mode follows the live material inventories and can run separately from full-grid occupancy checks and timing.

Compare the complete `check` output between revisions or worker limits. It reports a full-grid material hash, sand and water inventories, particle movement counts, fractures and peak stone-contact impulse at ticks 2, 70, 240, 360 and 480 in each map. The independent `timing` run reports the wall time of two `World::step()` calls per sample, after the first 45 batches of each map. The default is 240 batches per map. The optional arguments after the mode are batch count and per-world sand-worker limit. For example, `timing 240 1` and `timing 240 4` use the same binary and water solver.

For the 1 cm game benchmark use refinement 18, 120 Hz physics, 60 Hz water, the same sweep phase, and `experiments/fixtures/sand_world_1cm.txt`. This fixture uses the game's default fine-sand layout. It starts with 5,312,952 and 5,097,168 sand particles respectively. Each map runs 32 frames of two steps each, including 19 frames of attraction. The timing run skips the first eight frames of each map. The five full-route checkpoints are at ticks 2, 12, 32, 48 and 64.

Two alternating Release runs per build on a Ryzen 9 8945HX measured the following ranges. The baseline was `d185842`, water used four workers, and each map contributed 195 samples per run.

| Map | Baseline P50 / P95 (ms) | 4 sand workers P50 / P95 (ms) |
| --- | ---: | ---: |
| 1 | 33.4–35.2 / 42.6–51.3 | 28.9–33.3 / 41.0–56.5 |
| 2 | 30.5–32.2 / 44.1–44.7 | 29.5–32.1 / 40.7–51.4 |

The four-worker build lowered the average of the two run medians by 9% in map 1 and 2% in map 2. P95 varied across runs in both maps. All ten checkpoints agreed with the baseline.

Vulkan Forward+ integration runs used SomeAvatar `b9ecd51`, the same two maps, 1280 × 800, the default 3 cm water mesh settings and an RTX 5070 Ti Laptop GPU. Across two runs per build, whole-frame P50 was 44.6–47.4 ms on `d185842` and 45.4–47.1 ms with the parallel field batch. P95 was 56.3–60.3 ms and 61.3–61.7 ms respectively. Both builds matched the final material counts and drew the same median number of grains.

### CPU tile migration

The persistent mode keeps tile membership across sweeps. After the sorted boundary pass, it removes departing IDs and merges sorted arrivals in affected tiles. Retaining the same ID order preserves the collision order. Two runs at each of 1, 4, 8 and 16 threads produced identical final hashes in both modes for each fixture and particle count. The hash includes grain IDs, occupancy, velocity and subcell travel. The mean time spent on grouping or migration in the dense field test at 8 threads fell from 27.5–29.6 ms to 1.3–1.4 ms per frame.

```sh
somevoxel_parallel_tiles 8 dense regroup pull
somevoxel_parallel_tiles 8 dense persistent pull
```

### CUDA lattice with contact

The lattice keeps velocity and subcell travel for every grain. Disjoint pairs transfer equal-mass momentum with a Coulomb-limited tangential impulse. Downward-moving grains blocked by a neighbor can propose a slip into a clear downhill diagonal. Repeated runs with and without per-frame readback produced the same final hash. Checks covered unique grain IDs, occupancy, static floor and wall, and cleared diagonal reservations.

- The isolated 2.4 m/s impact matched its free-flight position within 2.1 mm at the first checkpoint and rebounded at −0.60 m/s.
- The oblique two-grain test yielded normal velocities of 1.20 and 1.20 m/s, and tangential velocities of 0.66 and 0.54 m/s, matching the equal-mass and friction calculation.
- A passive 12 × 44 × 12-cell column spread to a central span of 40 × 6 × 41 cells in two seconds, measured using the 5th and 95th percentiles per axis. Including ejecta, its bounds were 85 × 9 × 79 cells.
- In the sparse fixture, attraction moved the mean X position 0.55 m farther than the gravity-only control. Mean Z velocity was 0.70 m/s at release and 0.69 m/s 0.2 seconds later. The gravity-only control had zero wall collisions.
- The 12 m/s isolated impact rebounded at −3 m/s with eight substeps. Advancing the full dense fixture at eight substeps measured 14.4 ms P95. The two-substep speed cap is 3.6 m/s per axis.
- Reading back all 1,055,832 positions every frame raised the combined P95 to 7.2 ms. In one instrumented frame, paired contact and transport took 2.52 of the 3.58 ms across the CUDA kernels. Fusing contact and transport removed six dispatches per substep, with overlapping dense timings across both schedules.

| CUDA lattice with contact, friction and slip | Pitch | Substeps | P95 |
| --- | ---: | ---: | ---: |
| Smaller block at finer pitch | 1.5 cm | 4 | 6.5 ms at 873,600 grains |
| Dense block at finer pitch | 1.5 cm | 4 | 78.8 ms at 8,446,656 grains |
| Smaller block at finer pitch | 1 cm | 6 | 30.3 ms at 2,948,400 grains |
| Local 1.0 × 0.6 × 1.4 m block | 1 cm | 6 | 10.1–11.1 ms at 840,000 grains |

The fine-pitch tests retain the same 3.6 m/s per-axis cap by increasing the substep count. Occupancy and slip reservations are dense buffers. The prototype covers single-resolution sand and static bounds.

```sh
python -m pip install warp-lang==1.19.0
python experiments/matched_cuda.py lattice dense --contact --slip --fused --friction 0.45
python experiments/matched_cuda.py lattice dense --contact --slip --fused --friction 0.45 --readback
python experiments/matched_cuda.py lattice local --scale 3 --substeps 6 --contact --slip --fused --friction 0.45
```

Use `--passive` to disable attraction and `--profile` to time individual kernels for an additional frame outside the benchmark interval.

### CUDA APIC/MPM

This solver uses quadratic APIC transfers, compressive pressure, scalar irreversible compaction and projected static collisions. Positions stayed finite, grid mass matched particle mass, and isolated rebound passed. The material model has no shear yield. At four substeps, changing the transfer grid pitch from 6 cm to 3 cm or 12 cm measured 37.6 ms and 42.2 ms P95. In an instrumented two-substep frame, particle-to-grid transfer took 18.32 of 18.88 ms across the measured stages. The direct scatter updates mass and momentum at 27 grid points for every particle.

```sh
python experiments/matched_cuda.py mpm dense --substeps 2 --profile
python experiments/matched_cuda.py mpm dense --substeps 4 --grid-factor 1
python experiments/matched_cuda.py mpm dense --substeps 8
```

### Engineering decision

Persistent tiles are the next CPU change to validate against the production solver. The CUDA results favor a GPU lattice for dense active granular matter, with active spatial tiles and GPU-resident draw data. Fine pitch needs a spatial budget, since the fully active dense volume exceeds the 60 Hz budget at 1.5 cm. APIC/MPM remains suitable for experiments with a separate material model and a smaller active population.

## Earlier solver-specific fixtures

The following timings use distinct workloads and should be compared within each probe.

## CPU tile ownership

Each sweep groups particles by tile. Workers integrate and commit local moves inside exclusive tiles. Cross-tile attempts are sorted by grain ID before the serial boundary pass. The probe covers gravity, a horizontal field, occupied destinations and wall contacts. It uses one crossing per axis per tick, with inelastic blocking and a 120 Hz timestep.

```sh
cmake -S . -B build/experiments -DSOMEVOXEL_BUILD_EXPERIMENTS=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build/experiments --config Release
```

Run `somevoxel_parallel_tiles <threads> <sparse|dense>` from the build output. Compare the final hash, which covers particle IDs, positions, velocities and subcell travel. Occupancy and wall checks are included.

| Particles | 1 thread P95 | 2 threads | 4 threads | 8 threads |
| ---: | ---: | ---: | ---: | ---: |
| 109,200 | 2.36–3.12 ms | 2.90 ms | 2.47 ms | 2.61 ms |
| 1,055,832 | 28.75–29.25 ms | 24.46 ms | 19.94 ms | 18.61 ms |

All thread counts produced identical hashes for each fixture. For the dense fixture, the worker phase fell from 11.1 to 3.9 ms on average while serial regrouping cost 12.0 ms on eight threads. Boundary resolution took 0.23 ms on average.

## GPU block cellular automaton

The retired SomeAvatar F10 solver and its replay fixtures are archived alongside this experiment in `gpu_ca/`. To replay an old case, import that Godot project and run `godot --path experiments/gpu_ca --script res://gpu_world_smoke.gd`.

The Vulkan compute probe uses four shifted partitions of disjoint 2×2×2 blocks per tick. Its cells carry IDs. Gravity and the field choose local swaps. Momentum, damage and cross-material exchange are outside the probe's model.

```sh
godot --path experiments/gpu_ca --script res://bench.gd -- small
godot --path experiments/gpu_ca --script res://bench.gd -- large
```

Use a rendering backend with compute support. P95 for four dispatches and a GPU fence was 0.28 ms at 163,392 grains and 2.43 ms at 1,307,136 grains. Both runs preserved every ID and the barrier. Timings exclude initialization and validation readback.

## GPU material point method

The Warp probe uses quadratic APIC transfers, compressive pressure, irreversible volume change, gravity and floor friction. Eight substeps advance 1/60 of a simulated second. The probe uses a scalar compaction model. Shear yield, internal walls and gameplay contacts are outside its scope.

```sh
python -m pip install warp-lang==1.19.0
python experiments/gpu_mpm.py --particles 109200 --grid 48 --substeps 8
python experiments/gpu_mpm.py --particles 1055832 --grid 96 --substeps 8
```

The CUDA probe measured 4.28 and 55.17 ms P95 per batch, respectively. Positions remained finite and grid mass differed from particle mass by less than 0.00003% in both measurements. Timings include submission and completion, with JIT compilation and validation readback excluded.

References. [Space subdivision and parallel contact processing](https://developer.nvidia.com/gpugems/gpugems3/part-v-physics-simulation/chapter-32-broad-phase-collision-detection-cuda) · [Block cellular automata](https://futhark-lang.org/blog/2016-12-04-diving-beet.html) · [MLS-MPM and grid coupling](https://yuanming.taichi.graphics/publication/2018-mlsmpm/mls-mpm-cpic.pdf)
