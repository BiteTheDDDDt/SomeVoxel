param(
    [Parameter(Mandatory)][string]$Compiler,
    [Parameter(Mandatory)][string]$Build,
    [string]$ReleaseCoreObject,
    [ValidateSet(1,2)][int[]]$Maps = @(1,2)
)
$ErrorActionPreference = 'Stop'
$repo = (Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
$Build = [IO.Path]::GetFullPath($Build)
New-Item -ItemType Directory -Force $Build | Out-Null
$core = if ($ReleaseCoreObject) { (Resolve-Path $ReleaseCoreObject).Path } else { Join-Path $repo 'core/world.cpp' }
# This matches the game binary's centimetre variant, including the native C++ namespace.
$flags = @('-std=c++17','-O3','-DNDEBUG',"-I$repo",'-DSOMEVOXEL_REFINEMENT=18',
    '-Dsomevoxel=somevoxel_centimeter','-DSOMEVOXEL_EXPERIMENTAL_SIMULATION_HZ=120',
    '-DSOMEVOXEL_EXPERIMENTAL_WATER_HZ=60','-DSOMEVOXEL_EXPERIMENTAL_WATER_SWEEP_PHASE',
    '-DSOMEVOXEL_PARALLEL_WATER_WORKERS=8','-DSOMEVOXEL_PARALLEL_RENDER_WORKERS=4')
$exporter = Join-Path $Build 'export.exe'
& $Compiler @flags (Join-Path $PSScriptRoot 'export.cpp') $core -pthread -static -o $exporter
if ($LASTEXITCODE) { throw "Failed to build fixture exporter." }
& $Compiler -std=c++17 -O3 -fopenmp -ffp-contract=off (Join-Path $PSScriptRoot 'matched_cpu.cpp') -o (Join-Path $Build 'matched-cpu.exe')
if ($LASTEXITCODE) { throw "Failed to build matched CPU probe." }
foreach ($map in $Maps) {
    & $exporter (Join-Path $repo 'experiments/fixtures/sand_world_1cm.txt') (Join-Path $Build "map$map-wide") $map
    if ($LASTEXITCODE) { throw "Map $map export failed." }
}
