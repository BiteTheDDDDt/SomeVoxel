# Resident interaction regression

This standalone Godot script exercises the production interaction shader on a local Vulkan RenderingDevice. It needs Godot 4.7.2 with Vulkan support. It builds its own fixtures and can run without a game project, GDExtension DLL, or imported game assets.

From the SomeVoxel root, use a fresh temporary project. The editor import compiles the production compute shader. The actual regression starts with a Vulkan renderer.

```powershell
$project = Join-Path ([IO.Path]::GetTempPath()) ("somevoxel-rules-" + [guid]::NewGuid().ToString("N"))
$assets = New-Item -ItemType Directory -Force (Join-Path $project 'addons/somevoxel/gpu/resident')
Set-Content -Encoding ascii (Join-Path $project 'project.godot') 'config_version=5'
Copy-Item godot/gpu/resident/interactions.gd,godot/gpu/resident/interactions.glsl $assets.FullName
Copy-Item tests/godot_resident_interactions.gd $project
godot --headless --editor --path $project --import
godot --rendering-driver vulkan --path $project --script res://godot_resident_interactions.gd
```

A successful run exits with zero. The 4 cm fixture checks accepted and blocked character movement, a ray hit on timber, water displacement, sinking sand, compaction, action deduplication, release, projectile travel, and creation of timber debris. Every live particle must map back to its unique occupied voxel. Total sand, timber and water are checked before and after transformations.

The 1 cm fixture starts the character 3.542 mm above a submerged floor and verifies ground contact while walking through water. A third, full, sealed tank requires the attempted placement to fail with its occupancy buffer byte-identical to the original. Spare particle slots deliberately contain plausible water material IDs to test the initialized high-water limit.
