# SomeVoxel

[![Core tests](https://github.com/BiteTheDDDDt/SomeVoxel/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/BiteTheDDDDt/SomeVoxel/actions/workflows/ci.yml)

SomeVoxel simulates granular materials, liquids and breakable structures on a 3D voxel grid. Use the GPU modules in an existing Godot project or embed the C++17 core in a native application.

[Godot GPU guide](docs/resident.md) · [C++ and GDExtension guide](docs/native.md) · [Experiments](experiments/README.md)

## Choose a starting point

| What you want to simulate | Where to start |
| --- | --- |
| Bonded voxels, deformable bodies, rolling supports and breakaway parts | [Structure](docs/resident.md#structure) runs the solid solver independently at 720 Hz. |
| Separate sand and water deposits that wake near moving bodies | [Regions](docs/resident.md#regions) keeps each deposit on the GPU and lets the host activate it with a bit mask. |
| A small sandbox, mixed materials, reactions or global edits | [World](docs/resident.md#world) provides the general GPU grid. Start with the [coupled example](docs/resident.md#a-small-coupled-world). |
| CPU simulation in a C++ program or a headless test | Link [`SomeVoxel::Core`](docs/native.md#embed-a-world) and construct `somevoxel::World`. |
| Access to the CPU simulation from GDScript | Build the [Godot GDExtension](docs/native.md#install-the-godot-gdextension) to register `VoxelWorld`. |

The host application supplies the initial layout, input, simulation clock and presentation. SomeVoxel computes contacts, motion and fracture. [SomeCar](https://github.com/BiteTheDDDDt/SomeCar) is a separate example of a host using Regions for tire contacts, loose sand and recirculating water.

## Run on the GPU in Godot

The resident modules contain GDScript and shaders. They run on Godot’s main RenderingDevice and keep simulation state on the GPU between steps. They work without a C++ build or the native extension. The tested configuration uses Godot 4.7.2, Forward+ and Vulkan.

From the SomeVoxel root, run the following in PowerShell. Replace the project path with an existing Godot project.

```powershell
$project = (Resolve-Path 'C:/Projects/MyProject').Path
$addon = Join-Path $project 'addons/somevoxel/gpu/resident'
./godot/install-resident.ps1 -Module World -Destination $addon
```

Open the destination project in Godot and let the shaders import. Attach the [small coupled world example](docs/resident.md#a-small-coupled-world) to a `Node3D`. It launches one rigid voxel at a grain of sand and prints the contact data.

- Choose `-Module Structure` or `-Module Regions` for a smaller installation. The [installer](godot/install-resident.ps1) follows script and shader dependencies. Use a fresh destination when switching modules.
- World and Regions advance materials at 120 Hz. Each material step advances coupled solids by six substeps. Read completed results through `state_updated`. See [timing and readback](docs/resident.md#lifecycle-and-timing).
- Regions requires a paged grid and at least 131,072 particle IDs across its deposits. For a smaller pool, choose World. See the [region layout requirements](docs/resident.md#seed-contract).

## Build the C++ core

Use CMake 3.24 or later and a C++17 compiler. The default build runs independently of Godot and the GPU.

```sh
cmake -S . -B build/core -DCMAKE_BUILD_TYPE=Release
cmake --build build/core --config Release
ctest --test-dir build/core -C Release --output-on-failure
```

The default grid uses 4.5 cm cells and a 120 Hz simulation step. The [native guide](docs/native.md) includes a complete 64-grain example, grid dimensions, worker settings, the optional GDExtension and the Vulkan water-head accelerator.

**Material IDs differ between APIs.** Native box layouts use stone, sand and water for IDs 1, 2 and 3. Resident GPU particle arrays use sand, water and stone in the same slots. See the [input format table](docs/native.md#embed-a-world) before sharing a layout.

## Verification

| Check | How to run it | What it verifies |
| --- | --- | --- |
| [Core CI](.github/workflows/ci.yml) | Run the CMake and CTest commands above | Linux and Windows builds, storage, material conservation, contacts and serial versus parallel replay |
| [Godot GPU suites](docs/resident.md#verification) | `./tests/verify-resident.ps1 -Module World` | Installation, shader imports and Vulkan simulation in a temporary Godot project on Windows |
| [Native Godot tests](docs/native.md#run-the-godot-integration-tests) | Run the scripts in a project with the GDExtension installed | CPU state, rendering, surface updates and optional GPU water heads |
| [Replay benchmarks](experiments/README.md) | Run `somevoxel_scale_bench` from the build output | Motion checksums, worker participation and timings for individual scenes |

The CI badge covers the native core. The Godot GPU suites require a graphics device and run separately. Use a module-specific suite to check a standalone installation before integrating it into a host project.
