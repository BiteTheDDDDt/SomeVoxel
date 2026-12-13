param([string]$Godot = 'godot', [ValidateSet('World','Structure','Regions')][string]$Module = 'World')

$ErrorActionPreference = 'Stop'
if ($env:OS -ne 'Windows_NT') { throw 'This runner requires a Windows desktop session.' }
. (Join-Path $PSScriptRoot 'background-window.ps1')

$binary = if (Test-Path -LiteralPath $Godot -PathType Leaf) {
    (Get-Item -LiteralPath $Godot).FullName
} else {
    (Get-Command -Name $Godot -CommandType Application | Select-Object -First 1).Source
}
$cases = @(Get-ChildItem -LiteralPath $PSScriptRoot -File -Filter 'godot_resident_*.gd' | Sort-Object Name)
if ($Module -eq 'Structure') {
    $cases = @($cases | Where-Object BaseName -in 'godot_resident_structure','godot_resident_lattice','godot_resident_actuation','godot_resident_terrain')
}
if ($Module -eq 'Regions') {
    $cases = @($cases | Where-Object BaseName -in 'godot_resident_regions','godot_resident_actuation')
}
if (-not $cases.Count) { throw 'No resident tests found.' }

$root = Split-Path -Parent $PSScriptRoot
$run = Join-Path $root ('build\resident-' + [guid]::NewGuid().ToString('N'))
$project = Join-Path $run 'project'
$assets = [IO.Directory]::CreateDirectory((Join-Path $project 'addons\somevoxel\gpu\resident'))
$report = Join-Path $run 'results.csv'
Write-Host "Resident test logs and results in $run"
# Serialize editor imports on Windows. Parallel cold GLSL imports can crash
# the editor. Runtime simulation and rendering keep their usual threading.
Set-Content -LiteralPath (Join-Path $project 'project.godot') -Encoding Ascii -Value @(
    'config_version=5', '[editor]', 'import/use_multiple_threads=false'
)
& (Join-Path $root 'godot/install-resident.ps1') -Destination $assets.FullName -Module $Module
$files = Get-ChildItem -LiteralPath $assets.FullName -File
if ($Module -eq 'Structure' -and ($files.Name -contains 'solver.gd' -or @($files | Where-Object Extension -eq '.glsl').Count -ne 1)) {
    throw 'The standalone structure component depends on unrelated grid passes.'
}
if ($Module -eq 'Regions') {
    $unexpected = $files.Name -match '^(solver\.gd$|interaction|techniques|head_contact|free_throw|elements|mixed_grains|linear_impact|stone_support|grain_pressure|floor_surface|seed_layout)'
    if ($unexpected) { throw "Unrelated general world components in Regions: $unexpected" }
}
# No game scene, project path, input binding or spell selector is part of the runtime.
$coupled = $files | Select-String -CaseSensitive -Pattern '\bInput\.|OS\.get_cmdline|res://|user://|\.tscn\b|["'']spell["'']|\bSome(?:Avatar|Car)\b'
if ($coupled) { throw "Unexpected application dependency: $($coupled[0])" }
$cases | Copy-Item -Destination $project

function Invoke-ResidentStage([string]$Name, [string[]]$Options, [switch]$RetryImport) {
    $log = Join-Path $run "$Name.log"
    $clock = [Diagnostics.Stopwatch]::StartNew()
    $status = 'failed'
    $code = $null
    try {
        $flags = @('--path', $project, '--log-file', $log) + $Options
        $code = Invoke-BackgroundLab -Executable $binary -Options $flags -TimeoutMs 240000
        if ($RetryImport -and $code -eq -1073741819) { # 0xC0000005 during editor import
            $status = 'retry'
            Write-Warning "Godot import crashed. Retrying once. First log at $log"
            return $false
        }
        if ($code -ne 0 -or -not (Test-Path -LiteralPath $log -PathType Leaf) -or
            (Get-Item -LiteralPath $log).Length -eq 0 -or
            (Select-String -LiteralPath $log -SimpleMatch 'ERROR:' -Quiet)) {
            throw "Resident stage $Name failed with exit code $code. See $log"
        }
        if ($Options -contains '--import') {
            & (Join-Path $PSScriptRoot 'verify-resident-imports.ps1') -Project $project
        }
        $status = 'passed'
        Write-Host "Passed $Name"
        return $true
    } finally {
        [pscustomobject]@{
            stage = $Name
            status = $status
            exit_code = $code
            elapsed_ms = $clock.ElapsedMilliseconds
            log = "$Name.log"
        } | Export-Csv -LiteralPath $report -Append -Encoding UTF8
    }
}

$import = @('--headless', '--editor', '--import')
if (-not (Invoke-ResidentStage -Name 'import-1' -Options $import -RetryImport)) {
    [void](Invoke-ResidentStage -Name 'import-2' -Options $import)
}
foreach ($case in $cases) {
    $options = @('--rendering-driver', 'vulkan', '--resolution', '1280x800', '--disable-vsync',
                 '--script', "res://$($case.Name)")
    [void](Invoke-ResidentStage -Name $case.BaseName -Options $options)
}
Write-Host "Passed all $($cases.Count) resident tests. Report at $report"
