# Godot simulation-owner probe

This experiment runs the installed SomeAvatar GDExtension under the game's Vulkan lab scene. It compares the same calls on the Godot main thread and on one dedicated simulation thread. It loads the game's default sand and water inventories at the requested resolution. Both runs use CPU water heads and the same native worker configuration. No game or engine source files are replaced.

## Running

From the SomeVoxel root, supply your Godot console executable and SomeAvatar project.

```powershell
./experiments/async_world/run.ps1 -Godot <godot-console> -Project <SomeAvatar-directory> -Output build/async-world/run-1
```

Use a fresh output directory for each run. The defaults select both 1 cm maps at 1280 脳 800, limit the front end to 60 Hz, and run sync/async on one map and async/sync on the other. `-GridMm 20` selects the 2 cm world. The script checks matching inventories, final data and placement replies at the specified checkpoints, payload volumes and completion of all batches. These checks cover observable state and presentation counts. They do not compute the complete voxel replay digest.

## Measured 1 cm results

Godot 4.7.2, Vulkan Forward+, RTX 5070 Ti Laptop GPU, 1280 × 800, Windows. Core `b58fdc0`, release extension SHA-256 `3D870C6FD7E6E336B93189199A9AB778C7C8E688AD25978CD9B06DD6FE53B40D`. Both maps contained over five million sand and eight million water cells. Each map/mode was run once. The before/after order was reversed on map 2. Each measurement covers 48 post-warmup physics steps. The front end rendered the actual scene at each opportunity.

| Map, mode | Main frame P50 / P95 (ms) | Input service P50 / P95 (ms) | Presented physics steps/s | Snapshot age P50 / P95 (ms) | Authoritative reply P50 / P95 (ms) |
|---|---:|---:|---:|---:|---:|
| 1, synchronous | 916 / 1535 | 499 / 1174 | 2.00 | 519 / 1191 | 1867 / 2717 |
| 1, asynchronous | 16.7 / 35.5 | 15.5 / 23.8 | 1.85 | 573 / 1302 | 2100 / 2973 |
| 2, synchronous | 1012 / 1690 | 545 / 1237 | 1.83 | 572 / 1261 | 2146 / 2863 |
| 2, asynchronous | 16.7 / 31.4 | 14.1 / 23.9 | 1.42 | 746 / 1639 | 2534 / 3620 |

Both modes returned the same five observable checkpoints per map, the same accepted/accepted/rejected placements, and identical packet byte totals. The two maps transferred 254.0 MiB and 284.4 MiB of packed CPU payload over their measured sections. Peak single packets were 27.1 and 25.1 MiB. The conservative three-packet CPU bounds are 81.3 and 75.3 MiB, respectively. Map 2 peak Windows working set was approximately 2.24 GiB synchronous and 2.26 GiB asynchronous. This OS figure includes the rest of the game. P95 native two-step times rose from 1499 to 1622 ms and 1643 to 1951 ms. Asynchronous P95 main-thread upload times were 1.90 and 3.60 ms. This prototype gives the front end frequent opportunities to accept input while the renderer displays earlier states. Its physics throughput and collision response both worsened on these runs. See [raw output](results.json) for every percentile and checkpoint.

## Workload and ownership

* A route consists of 32 batches, each with two fixed 1/120 s world steps, using the original short-route attraction coordinates. The first eight batches are warmup. Frames 5 and 15 submit ordered body placements near the player spawn. Frame 23 tests a rejected placement below the map. A separate outstanding read-only body-clear probe measures the return trip of a collision query.
* Scene construction and initial layout loading occur on the main thread. Before timed work starts, the harness disables scene processing, disconnects its focus callback, and gives the world reference to the simulation owner. The main thread retains a facade that only exposes the immutable current sand packet to the game's texture presenter. Every later world query, mutation, sand pack and water/stone patch collection occurs on the owner thread. The owner never touches a Node, RenderingDevice, GPU texture or other scene resource.
* The worker applies one numbered command before each two-tick batch. The one-entry command mailbox may contain the following command while the current one executes. The front end never waits for physics to answer; it can move a local marker each displayed frame. One outstanding collision query is latched at a batch boundary and acknowledged in its snapshot. A real movement controller would carry the sequence of its last accepted pose, reserve predicted movement for the camera, and reconcile with the next authoritative reply. Impacts, placement, and other world mutations must retain command order. Map replacement must drain or cancel outstanding commands and packets before handing off the next world.
* Each result carries a complete, compact sand snapshot and every fourth batch carries the stone/water changes accumulated since their previous collection. The result mailbox holds one entry and the producer waits if the main thread has not consumed it. This preserves incremental patch order under backpressure. Each packed array transfers by Godot's reference-counted, copy-on-write handle. Neither owner edits shared bytes after publication. The main thread calls the shipped sand and water presentation code to create or update GPU textures. The benchmark keeps the initial static scenery and omits unrelated live player, HUD, particle, and element updates.

## Interpreting the measurements

The JSON arrays contain nearest-rank P50 and P95 in milliseconds. Wall-clock observation begins when warmup batch 7 has been submitted to the renderer and ends after presenting batch 31. Initial map loading and shader/scene setup are outside this interval.

* `main_frame_ms` measures real Godot main-loop callback intervals. `input_service_ms` measures time to the next such callback for **every** event in a synthetic timestamped 60 Hz stream, including events that would queue up during a long sync step. The local marker is updated by the callback. These are input-service estimates, not physical device-to-photon measurements.
* `displayed_snapshot_age_ms` samples at fixed 60 Hz wall-clock intervals and uses the physics completion timestamp of the last snapshot submitted to the renderer. It includes intervals during which the main thread was blocked. GPU scanout is outside this measurement.
* `collision_apply_ms` and `collision_visible_ack_ms` measure a distinct, rate-limited body query from its synthetic input deadline to authoritative application and to receipt/submission of the answering snapshot. A responsive camera or marker does not make a collision authoritative sooner.
* `physics_batch_ms` measures only the two native steps. `ticks_per_second` counts completed, presented fixed steps per real second. `pack_ms` includes sand packing, status and any water/stone patch collection; `mailbox_to_main_ms` covers handoff and main-loop scheduling; `upload_ms` covers main-thread submission, not GPU completion.
* `total_payload_bytes`, `peak_packet_bytes` and `max_adjacent_packets_bytes` count actual sand and water CPU payload lengths. The last is an upper bound on the combined sizes of adjacent packets being processed or submitted; with one mailbox entry, one packet being produced and one being consumed can briefly coexist if the GPU/front end stalls. The conservative three-packet payload upper bound is three times the observed maximum single packet. GPU textures, Godot staging, object metadata, the world, and static initial geometry are additional memory. The stock game uses the same GPU upload and the experiment does not copy the world.
