# GPU contact output drawn by Godot

This probe binds the GPU contact experiment's output directly to a spatial material through Godot's main Vulkan RenderingDevice. It compares the direct path with a synchronous texture readback and re-upload. Both paths use the same contact kernel, draw shader, geometry, camera and particle count.

## Result

On a GeForce RTX 5070 Ti Laptop GPU, Windows, Godot 4.7.2 Forward+, 960 × 600, direct presentation drew 5,312,952 particles at median frame intervals of 5.82 and 6.77 ms. Synchronous readback and re-upload produced median frame intervals of 25.97 and 25.20 ms. The modes ran in ABBA order on map 1. Each run advanced a real 1 cm sand fixture from tick 24 to 64, one tick per rendered frame, and excluded the first eight ticks as warmup.

| Order and path | Frame interval P50 / P95, ms | GPU contact + pack P50 / P95, ms | GPU viewport P50 / P95, ms | CPU read + wait P50 / P95, ms | CPU re-upload P50 / P95, ms |
|---|---:|---:|---:|---:|---:|
| 1 — resident | 5.82 / 6.72 | 4.33 / 5.17 | 1.11 / 1.12 | 0 / 0 | 0 / 0 |
| 2 — roundtrip | 25.97 / 73.43 | 4.96 / 5.17 | 1.13 / 1.17 | 19.17 / 66.94 | 4.49 / 5.09 |
| 3 — roundtrip | 25.20 / 26.95 | 4.95 / 5.17 | 1.13 / 1.17 | 18.80 / 19.83 | 4.37 / 4.71 |
| 4 — resident | 6.77 / 7.27 | 5.22 / 5.57 | 1.12 / 1.37 | 0 / 0 | 0 / 0 |

Each transfer is 42,516,480 bytes. Direct binding eliminates 85,032,960 bytes of host traffic per measured tick. The roundtrip P95 varied between runs. The isolated render shader draws one point per stable sand ID, interpolating the exact two position endpoints at 0.75. It does not reproduce the full game's cubes, water, HUD, player or postprocessing. The kernel is the separate seven-phase GPU sand experiment with one contact round and support rules disabled. Matching this GPU solver across rendering paths does not imply identical physics to the released CPU solver.

## Verification

The ordered position texture matched the independent local-device baseline's tick-64 current and previous positions for every ID. The GPU pack emits each 32-bit endpoint as two unsigned 16-bit channels, retaining all bits. The last spare texel carries the simulation tick. A second rendered material samples this same texture and draws an eight-bit marker at the upper left. The harness reads the viewport immediately following the submitted frame and verifies tick 25, tick 26 and tick 64. The first two captures occur during warmup, and the final capture follows the last timed submission.

All four final viewport images were byte-identical. The particle image contained 3,649 foreground samples on a four-pixel stride outside the tick marker. The full output texture hash was `203b620577b1d68f087c3f4fcd6592a3c5c307f1b4f6b34bc6f54a098d7af863`. The uncoded RGB viewport hash was `d56c7744fbd4b38ab9adb5624c0fb76eb43a5631425c7e47dc1007bd96ac9b79`. Per-run percentile values, sample counts and solver event totals are in [results.json](results.json). The final submitted frame is [frame64.png](frame64.png).

## Running

Supply the map-1 fixture directory exported by [the GPU contact experiment](../gpu_contact_schedule/). For independent verification, also supply its one-round basic run's tick-64 endpoint files. Start in the SomeVoxel repository root.

```powershell
python experiments/gpu_resident_draw/run.py --godot <Godot-console> --fixture build/gpu-contact-schedule/map1 --reference build/gpu-contact-schedule/final/1-basic/audit --output build/gpu-resident-draw/repeat
```

The output directory must be new. The runner saves the individual frame timings and a screenshot per run, checks the phase counts and all four screenshot and texture hashes, and writes one ABBA summary. Frame intervals use the 31 intervals between 32 measured submissions. GPU viewport timing comes from Godot's viewport timer. Main-device timestamp queries bracket the seven simulation dispatches plus one packing dispatch. These returned 31 usable samples in each direct run and 32 in each roundtrip run. One direct timestamp near the final image capture was unavailable. The host read timer includes the wait for previous GPU work and the actual copy.

## Resource flow

1. Upload the fixture's position, velocity, travel and occupancy buffers once. On each frame, submit the seven contact phases to the main RenderingDevice with a barrier between phases.
2. Pack current and previous positions into a 2048 × 2595 `R16G16B16A16_UINT` storage/sampling texture. Both modes execute the same pack kernel.
3. Direct mode gives this texture to `Texture2DRD` once. Roundtrip mode calls `texture_get_data()` on it and `texture_update()` on a second, identical, draw-bound texture each frame. Godot tracks the compute-to-sampling dependency on its main device.
4. The same MultiMesh spatial shader draws one point per stable ID and decodes the same integer channels in both modes. GPU-only interpolation needs no CPU copy. Both modes perform the separate reads described above for verification outside the measured frames.

GPU-owned collision and ray query measurements for this same running world are in [queries.md](queries.md).
