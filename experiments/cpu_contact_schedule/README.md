# Ordered sand contact scheduling on a connected pile

The 1 cm production route contains millions of contacts that can be evaluated concurrently **once their endpoints, external velocity updates and order are known**. On the two maps at tick 40, eight CPU threads evaluated 13.23M and 11.97M contacts in 23.8 and 24.6 ms. The fastest serial control took 41.7 and 45.9 ms. Constructing the dependency graph took another 210 and 248 ms per world step. The measurements support parallel evaluation of a reused contact topology. A live solver also needs to discover these inputs as the world evolves.

## Reproduce

From the repository root, build the experiment and export both maps. On Windows use the LLVM MinGW C++ compiler from the game's build environment and append `.exe` to executable names. Linux builds can use GCC or Clang with C++17 support. The writer and reader use the same native binary format. The ten traces occupy about 2.27 GiB. Raw traces and binaries belong in the build directory.

```sh
python experiments/cpu_contact_schedule/build.py --cxx clang++ --build build/cpu-contact-schedule
build/cpu-contact-schedule/capture experiments/fixtures/sand_world_1cm.txt build/cpu-contact-schedule/traces 1 4 12 40 49 64
build/cpu-contact-schedule/capture experiments/fixtures/sand_world_1cm.txt build/cpu-contact-schedule/traces 2 4 12 40 49 64
python experiments/cpu_contact_schedule/measure.py --exe build/cpu-contact-schedule/schedule --traces build/cpu-contact-schedule/traces --samples 7 --output build/cpu-contact-schedule/scaling.log
build/cpu-contact-schedule/capture experiments/fixtures/sand_world_1cm.txt off 1
build/cpu-contact-schedule/capture experiments/fixtures/sand_world_1cm.txt off 2
```

For a single input, run `schedule trace.bin 7 1 4 8 16`. Synthetic inputs `chain:250000` and `independent:250000` exercise a dependency chain and disjoint pairs of equal size. The measurement script includes both.

## Production capture and numerical contract

The build script instruments a private copy of `World::share_sand_contact`. The deterministic scalar sand sweep and eight configured water workers run the default 1 cm game layouts with 120 Hz physics, 60 Hz bulk water and the game's 32-frame attraction route. Its five production motion hashes per map must match the release reference. Trace export records every attempted loose-sand-to-loose-sand contact at the selected ticks, including separating pairs. Each record contains the two stable IDs, axis, direction, target cell, incoming and outgoing FP32 normal velocities, approach flag and compaction-threshold flag.

For each particle and axis, the planner links a contact input to the last observed output when their float bits agree. A first use or different value becomes an external input. Gravity, attraction, support, other materials and non-contact integration can all produce such inputs. A same-value external rewrite may add a conservative edge. An external result may itself depend on prior collisions, so the graph omits dependencies that would have to be discovered in a live simulation. The planner uses production-recorded outputs to infer these boundaries. A change to geometry, the route or physical coefficients requires a fresh trace.

Both endpoints of an event produce private outputs. An event's level is one greater than the deepest predecessor, or zero when both inputs are external. The planner packs levels contiguously and rewrites predecessor indices. Within each level, the existing `HeadWorkers` thread pool solves disjoint ranges and joins before the next level. Narrow levels with fewer than 512 events per worker run on the caller. Every implementation recalculates the approach decision and both velocities. The verifier checks their exact bits and flags for every event and reads compaction work and target cells back in the original event order. Timings exclude verification. The physical fluid, field, terrain, motion and compaction work outside this pair kernel still belongs to the original world.

## Measurements

Ryzen 9 8945HX, 16 physical cores, 32 logical processors, Windows 11, LLVM MinGW Clang 23.1.4, `-O3`, commit `b58fdc0`. Each kernel warmed once then ran seven times in a rotating and reversing order. The table gives median milliseconds for one immutable trace. The two serial controls either update velocities by stable ID or consume predecessor values in original event order. The latter already has its input dependency information. The 1-thread level column isolates the memory-layout and traversal change. Plan time measures a separate single build without any auxiliary serial controls. Raw per-case P50, P95, hashes, contact counts, memory, full-step observations and golden values are in [observations.txt](observations.txt). With seven samples the nearest-rank P95 is their maximum.

| Map / tick | Attempts, M | Levels | ID serial | Source-order dependencies | Level 1 | Level 4 | Level 8 | Level 16 | Build, ms |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 1 / 12, pull starts | 9.20 | 101 | 27.3 | 22.9 | 24.8 | 14.0 | 15.7 | 14.8 | 114 |
| 2 / 12 | 8.63 | 137 | 27.4 | 22.3 | 23.5 | 14.6 | 13.8 | 15.2 | 107 |
| 1 / 40, moving focus | 13.23 | 179 | 62.0 | 41.7 | 46.6 | 23.9 | 23.8 | 24.3 | 210 |
| 2 / 40 | 11.97 | 267 | 63.6 | 45.9 | 52.3 | 26.6 | 24.6 | 25.6 | 248 |
| 1 / 49, just released | 10.91 | 301 | 66.5 | 46.8 | 54.7 | 24.9 | 21.8 | 22.5 | 299 |
| 2 / 49 | 10.55 | 280 | 76.1 | 54.4 | 60.8 | 28.6 | 23.4 | 22.4 | 249 |
| 1 / 64, settling | 5.79 | 294 | 38.9 | 22.7 | 25.6 | 13.9 | 12.2 | 12.6 | 132 |
| 2 / 64 | 5.79 | 276 | 42.3 | 23.8 | 25.6 | 13.5 | 12.3 | 12.6 | 131 |

At tick 40, the engine counted 13,232,669 and 11,971,283 loose-sand contact attempts across **all** obstacle kinds. Of these, 13,232,314 and 11,970,689 were sand-to-sand and entered this graph. That high coverage of *contact counts* says nothing about the fraction of full-step CPU time. Only 24.9% and 33.9% of graph inputs linked to a prior contact output. The rest were first touches or changed external inputs. The sorted nodes, level offsets and pair results alone occupied 454 and 411 MiB. Raw capture, construction scratch and validation maps add to that memory. In separate recording-disabled scalar runs the full steps took 585 and 1,040 ms, one observation each.

At tick 4 the worlds integrated 138,098 and 134,354 sand particles and emitted zero pair contacts. Allocating the planner's ID lookup table still took 6.9–7.5 ms in this prototype. A caller that knows the event count can bypass the planner entirely. The synthetic 250k-contact chain had 250k levels of width one and took 1.30 ms with either eight or sixteen requested workers, comparable to 1.31 ms for the fastest serial control. The disjoint case had one level and took 0.182 ms with eight workers and 0.178 ms with sixteen, against 0.545 ms in the fastest serial control. Both synthetic cases exercised compaction-threshold work on every event. None of the captured game ticks reached that threshold.

The production captures matched all ten whole-world motion checkpoints. The parallel stage separately matched every recorded contact outcome. For the moving-focus cases, graph construction alone exceeded the savings from a single solve by more than a factor of ten against the fastest preplanned serial control. Dividing the same already-known work across sixteen workers also failed to improve over eight on those two ticks. A deployable architecture would need cheaper online discovery, a smaller representation or demonstrable reuse across evolving topology. The trace changes between steps. Measuring reusable work and replacing the serial detection sweep remain open questions.
