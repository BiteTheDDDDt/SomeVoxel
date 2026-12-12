# Resident GPU regressions

The Windows runner discovers every `tests/godot_resident_*.gd` file and runs the cases in name order. Use a Windows desktop session with Godot 4.7.2 and a Vulkan device. From the SomeVoxel root, run the following command if `godot` is on your PATH.

```powershell
.\tests\verify-resident.ps1
```

To select a specific Godot executable, including the regular Windows build, pass its path directly.

```powershell
.\tests\verify-resident.ps1 -Godot 'C:\Game tools\Godot_v4.7.2-stable_win64.exe'
```

Each run creates a fresh project under `build/resident-<guid>/` so Godot recompiles shader includes. The runner imports headlessly, then runs the tests with Vulkan at 1280×800 with vsync disabled. Every process uses a separate, inactive Windows desktop. The runner stops if it cannot create that desktop.

The printed run directory contains `results.csv` and a log for each stage. The runner retries an editor import that exits with `0xC0000005` once, keeping both logs. A test fails on a nonzero exit, a missing or empty log, an `ERROR:` or `SCRIPT ERROR:` entry, or a four-minute timeout. The draw and floor cases inspect rendered pixels.

For manual runs on other platforms, copy the resident scripts and shaders from `godot/gpu/resident/` to `addons/somevoxel/gpu/resident/` in a new Godot project. Copy the test scripts to the project root. From there, run `godot --headless --editor --import` and launch each test with `godot --rendering-driver vulkan --resolution 1280x800 --disable-vsync --script res://godot_resident_interactions.gd`, substituting the desired filename.

| Regression | Evidence |
| --- | --- |
| `draw` | Checks all six sides of a grain and camera switches while paused. Compares pixels for 8³ and 16³ blocks in eight octants, both projections and both grid encodings. Checks the split-face batch boundary at 13 and 14 spare slots, a near plane cutting stone in front of water, and interpolation at 15 and 16 cells. |
| `flow_rows` | Freezes and thaws an airborne droplet in a water span starting at a nonzero ID. Compares 26 ticks of row filtering with full water sweeps. Checks interpolation origins, particle state and inventory on a paged pool with open sides, a missing strip of floor, displaced IDs, sand, fracture, an active field and condensation. Defers pressure in both runs to isolate the flow sweeps. |
| `integration_span` | Checks meltwater outside the initial liquid range with complete, partial and missing seed metadata. Compares fine sand contacts against direct material lookups before, during and after compaction. Skips a large stone prefix, expands across a worker boundary when debris forms and checks that no tail IDs are missed or integrated twice. Includes sand-free support loss and newly excavated floor IDs. |
| `interactions` | Walks across water at 1 cm, stops at a solid wall, verifies submerged foot support, and rejects placement in a sealed tank without changing occupancy. Exercises the original eight-word interaction protocol, including its explicit packed root, hidden donor IDs, release, deduplication and timber fracture. Checks initialized IDs, unused slots and interpolation origins for landing and field-driven droplets. |
| `paging` | On the original 1 cm dimensions, crosses an unallocated page past global cell 548,715,383 and forces one allocation to fail. Checks ordered batches across the 1,024-entry boundary, two complete asynchronous packets, both original IDs, the exhaustion flag, and restart after an overlapping seed. Two freely launched grains retain opposite transverse velocities and diverge into different occupied cells. The production solver rejects underfilled compaction and exports the root velocity and all constituent IDs of a separately created 125% packed projectile. |
| `contact_schedule` | Checks all 16 combinations of open slopes against the original direction order with both dense and scheduled contacts. Checks eight crossings in both directions for 4,097 active groups sharing 2,048 workers in the last round, including the final partial group. Forces a page allocation failure, a move on a different axis, then two impacts with distinct neighbours. Exercises a fourth-round impact against a resting group and condensation, freezing and fracture in the last slot. Compares 789 stable IDs over 12 ticks against dense contacts, including occupancy, velocity, residual travel, mass, head-on and diagonal crossings. Checks initial support loss and the XYZ motion upload, probe and export formats across batch boundaries. |
| `particle_grains` | Loads 2³, 4³ and 8³ grains from particle arrays, checks missing or overlapping donors, moves cubes across page seams, then splits the last cube and checks gravity on all eight children. |
| `seed_layout` | Compares tiled and linear sand IDs by their original positions on a paged grid. Exercises a partial first group, narrow edge tiles and eight moving ticks with dense and scheduled contacts. |
| `mixed` | Stacks authored multi-cell grains, verifies complete footprints, compacts ten fine units into a 2×2×2 body and checks them through release, relaunch and wall impact. |
| `wall_contact` | Launches the same ten-grain body at 12.59 m/s on a 4 cm grid. Checks the four wood or ice IDs on the contact face, adjacent undamaged cells, the eight occupied projectile cells, inventory and normal momentum and energy bounds. Detached fragments move into free space and stop against a backing wall. Stone withstands one hit, fractures on immediate re-impact, and withstands a second hit after four seconds. A downward shot preserves the fixed floor. |
| `pressure` | Compares ordinary and strong force fields at 1 cm, including automatic creation of pressure-formed blocks, splitting and recruitment by a held shape. Checks the same total mass throughout. |
| `floor` | Checks pixels and occupancy in dense and paged worlds before and after excavation. Overflows the dirty queue, checks the corner opening on the first frame, and verifies bedrock and conserved stone inventory. |
| `rays` | Compares ordered probe distances, water and solid aim hits, misses, truncated rays and changing probe counts in dense and paged grids. |
| `hydraulics` | Checks U-tube equalization, connected and plugged conduits with offset floors, page reclamation and ledge support. Verifies the root of every water particle across five disconnected bodies with shuffled IDs and long vertical runs in dense and paged storage. |
| `elements` | Exercises water phase changes, heat shielding, fuel, moisture, wind, vines and water forces. Checks spontaneous water motion, retirement of active pages, mud motion, wetting across tile boundaries, single-step density swaps and frozen droplets on a newly allocated page. Checks water-only motion flags on a complete page and a partial page before and after freezing one droplet. Tests GPU-only seeds with incomplete range and count hints for wetting and independent support pages. Omits the last stone from the seed ranges and checks that pulling water leaves it in place. |
| `stone_shell` | Compares a box seed with individual particles. Verifies that 1,000 interior stone IDs can be skipped while the shell is intact. Checks that impact or initial support loss restores the full draw range without changing particle IDs or inventory. |
| `stone_rebuild` | Compares a large paged pool with a full scan after a floor hit and two successive cuts. Detaching floating stone tests both a filled reserve and overflow while a supported core remains. Checks when ordered sand, water and stone IDs can replace material lookups across freezing, thawing, fracture and support loss. |
| `techniques` | Checks stable IDs and motion for sand and water shots, blades and a water whip. Covers live GPU aim with a deliberately stale host target, collision-driven wall fracture, an earth wave, recruitment of a packed root and the different momentum responses of fine sand, 36 cm gravel and fixed rock overhead. |
