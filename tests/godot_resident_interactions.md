# Resident GPU regressions

Run the eleven standalone regressions from the SomeVoxel root with Godot 4.7.2 and a Vulkan RenderingDevice. The tests create their own material fixtures. The draw and floor tests also check rendered pixels. Use a fresh project on each run so changes to a shader include are recompiled.

```powershell
$godot = (Get-Command godot -ErrorAction Stop).Source
$project = Join-Path ([IO.Path]::GetTempPath()) ("somevoxel-rules-" + [guid]::NewGuid().ToString("N"))
$assets = New-Item -ItemType Directory -Force (Join-Path $project 'addons/somevoxel/gpu/resident')
Set-Content -Encoding ascii (Join-Path $project 'project.godot') 'config_version=5'
Get-ChildItem godot/gpu/resident -File | Where-Object Extension -in '.gd','.glsl','.glslinc','.gdshader' | Copy-Item -Destination $assets.FullName
$rules = @('interactions','paging','draw','contact_schedule','mixed','wall_contact','pressure','floor','hydraulics','elements','techniques')
foreach ($rule in $rules) {
    Copy-Item -LiteralPath "tests/godot_resident_$rule.gd" -Destination $project
}
& $godot --headless --editor --path $project --import
if ($LASTEXITCODE -ne 0) { throw 'Shader import failed' }
foreach ($rule in $rules) {
    & $godot --rendering-driver vulkan --path $project --script "res://godot_resident_$rule.gd"
    if ($LASTEXITCODE -ne 0) { throw "GPU regression failed in $rule" }
}
```

On Windows, `$godot` may instead point to the full path of the Godot console executable. Only the import step runs headless. Every regression reads back GPU state and exits with a nonzero status when an assertion fails.

| Regression | Evidence |
| --- | --- |
| `draw` | Views all six sides of a grain, checks a fully enclosed cell at a page boundary, switches projections and cameras while paused, and verifies the draw count for a translated and rotated world. Covers packed coordinates and the wide-grid fallback. |
| `interactions` | Walks across water at 1 cm, stops at a solid wall, verifies submerged foot support, and rejects placement in a sealed tank without changing occupancy. Exercises the original eight-word interaction protocol, including its explicit packed root, hidden donor IDs, release, deduplication and timber fracture. Checks initialized IDs and unused slots. |
| `paging` | On the original 1 cm dimensions, crosses an unallocated page past global cell 548,715,383 and forces one allocation to fail. Checks ordered batches across the 1,024-entry boundary, two complete asynchronous packets, both original IDs, the exhaustion flag, and restart after an overlapping seed. Two freely launched grains retain opposite transverse velocities and diverge into different occupied cells. The production solver rejects underfilled compaction and exports the root velocity and all constituent IDs of a separately created 125% packed projectile. |
| `contact_schedule` | Exercises a fourth-round impact against a resting group and condensation, freezing and fracture in the last slot. Compares 789 stable IDs over 12 ticks against dense contacts, including occupancy, velocity, residual travel, mass, head-on and diagonal crossings. |
| `mixed` | Stacks authored multi-cell grains, verifies complete footprints, compacts ten fine units into a 2×2×2 body and checks them through release, relaunch and wall impact. |
| `wall_contact` | Launches the same ten-grain body at 12.59 m/s on a 4 cm grid. Checks the four wood or ice IDs on the contact face, adjacent undamaged cells, the eight occupied projectile cells, inventory and normal momentum and energy bounds. Detached fragments move into free space and stop against a backing wall. Stone withstands one hit, fractures on immediate re-impact, and withstands a second hit after four seconds. A downward shot preserves the fixed floor. |
| `pressure` | Compares ordinary and strong force fields at 1 cm, including automatic creation of pressure-formed blocks, splitting and recruitment by a held shape. Checks the same total mass throughout. |
| `floor` | Runs dense and full-size paged fixtures. Checks the GPU occupancy and rendered pixels before and after excavating an overlying stone layer, intact bedrock and conserved stone inventory. |
| `hydraulics` | Checks U-tube equalization, connected and plugged conduits with offset channel floors, water IDs, empty-page reclamation under pressure, a supported rock ledge and its detachment after the last support is cut. |
| `elements` | Exercises water phase changes, shielding of heat packets, wet and dry fuel, atmospheric moisture, and wind, vine and water forces against material inventories. Also checks spontaneous water motion from initial velocity and spill, active page retirement, and sand pull on newly formed mud without counting it as water. |
| `techniques` | Checks stable IDs and motion for sand and water shots, blades and a water whip. Covers live GPU aim with a deliberately stale host target, collision-driven wall fracture, an earth wave, recruitment of a packed root and the different momentum responses of fine sand, 36 cm gravel and fixed rock overhead. |
