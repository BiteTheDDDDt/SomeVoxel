# Queries against GPU-owned voxel occupancy

This experiment uses the same [map-1 contact and draw workload](README.md), main Vulkan RenderingDevice, and 1 cm crop of 5,312,952 stable sand IDs. Between contact simulation and drawing, the owner dispatches 18 gameplay queries against the just-completed occupancy buffer. The queries neither move an actor nor write to the world.

## Measured on the 1 cm map

Windows, GeForce RTX 5070 Ti Laptop GPU, Godot 4.7.2 Vulkan Forward+, 960 × 600, uncapped. Each run simulates and renders all 5,312,952 sand IDs. All six runs returned the same 720 per-request answers, SHA-256 `fca6cdd54d97d19ebb6f66bc35d1fa150b0e58a76af5f651364004ab15319bcc`. A fixed cell lost its grain between ticks 25 and 64. A stationary full-size cylinder at crop coordinates (100,18,24) first became obstructed at tick 56. The diagonal aiming ray produced 39 distinct hits across 40 ticks. A separate standing position stayed clear. Stone, bedrock, an occupied pile, empty space, missed rays and requests leaving the crop returned their expected values.

| Path / run order | Returned bytes / batch | Read-call blocking P50 / P95 (ms) | Front-end receipt P50 / P95 (ms) | Age in completed frames P50 / P95 |
|---|---:|---:|---:|---:|
| Full occupancy, 1 | 220,357,760 | 81.26 / 84.58 | 88.74 / 92.41 | 0 / 0 |
| Small async, 2 | 288 | 0.005 / 0.008 | 17.02 / 17.67 | 1 / 1 |
| Small sync, 3 | 288 | 7.59 / 7.86 | 8.01 / 8.42 | 0 / 0 |
| Small sync, 4 | 288 | 7.60 / 7.91 | 8.07 / 8.37 | 0 / 0 |
| Small async, 5 | 288 | 0.004 / 0.009 | 15.35 / 16.11 | 1 / 1 |
| Full occupancy, 6 | 220,357,760 | 82.55 / 89.56 | 90.35 / 96.90 | 0 / 0 |

The full control's blocking time includes CPU evaluation. Its actual whole-grid read took 57.27 / 60.87 ms and 58.06 / 64.55 ms (P50 / P95); the independent CPU queries added medians of 24.90 and 25.21 ms. The small synchronous read still waits for queued simulation and GPU work. Async had a maximum of two outstanding requests and returned the requested tick's data one rendered frame later, at this experiment's observed 7.65–8.53 ms median frame intervals. The exact operating frame rate affects wall-clock response latency. Per-run samples and per-query coverage are in [query_results.json](query_results.json).

## What gets queried

Cell probes return empty, stone, bedrock or the exact positive stable sand ID. The ray query traverses the voxel grid from a cell center in an arbitrary integer direction, compares exact crossing ratios, and reports the first occupancy within its maximum number of cell visits. Ties resolve in X/Y/Z order. The stance probe checks a cylinder with the SomeAvatar player's 0.21 m radius and 1.48 m height against the 1 cm cells. The input is an integer foot cell. Its rejection names the first blocking cell in linear address order. Water, grass, steam and air are passable. Outside the exported crop returns a distinct sentinel, so callers can request another region.

The requests include a moving cursor, changing diagonal aim and moving foot position. They also repeat a fixed stance at a location where moving sand enters the cylinder. Each batch uploads 576 bytes of arguments. The 288-byte response contains four signed integers per request: request ID, physics tick, raw occupant and hit cell. This small response can carry authority for hit tests and advisory placement checks. Committing a placement, enforcing continued clearance, displacing water, and returning collision impulses require ordered world mutations at a specified later physics tick.

## Comparing paths

* **Small synchronous** records the GPU query dispatch and immediately reads its result buffer. The consumer receives answers for the current physics frame, including any wait for earlier GPU work.
* **Small asynchronous** enqueues Godot's asynchronous buffer read on the same device. Its callback delivers an immutable copy tagged with the originating physics tick. The main loop drains completed requests after each rendered frame. The prototype detects outstanding readbacks above eight batches. A caller can discard obsolete hover/aim results by sequence number. Commands that alter the world must revalidate against the current authoritative state.
* **Full synchronous control** reads the entire 220,357,760-byte occupancy buffer at that exact point in GPU execution and evaluates each request independently on the CPU. The CPU ray uses floating crossing distances, the GPU integer cross-products. The CPU traverses curved stance rows in ascending address order, and the GPU reduces the minimum witness in parallel. Both evaluate the same requests for all 40 ticks. The benchmark compares every response, including the exact stable ID or material, hit index, sequence and tick.

The direct renderer runs in every mode. Reports distinguish the time blocking the read-call thread, the time until a reply exists and the time at which the main loop consumes it. Issued-to-available and issued-to-frontend include the submitted simulation tick. Frame age is the number of subsequent rendered submissions at the time of consumption. The final few iterations allow pending callbacks to complete after physics stops. Each timed run excludes eight warmup frames. A full-grid read's CPU lookup time is reported separately; it uses GDScript and its cost is specific to this implementation.

```powershell
python experiments/gpu_resident_draw/run_queries.py --godot <Godot-console> --fixture build/gpu-contact-schedule/map1 --output build/gpu-resident-draw/query-repeat
```

This uses the order full/async/sync/sync/async/full and requires a new output directory. Every raw frame and reply is saved. A deterministic comparison covers all 720 queries per run.
