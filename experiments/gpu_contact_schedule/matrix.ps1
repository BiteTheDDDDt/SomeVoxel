param(
    [Parameter(Mandatory)][string]$Godot,
    [Parameter(Mandatory)][string]$Fixture,
    [Parameter(Mandatory)][string]$Output,
    [ValidateSet('all','timing','accuracy')][string]$Part = 'all'
)
$ErrorActionPreference = 'Stop'
$Fixture = (Resolve-Path -LiteralPath $Fixture).Path
$Output = [IO.Path]::GetFullPath($Output)
$project = Join-Path $Output 'project'
New-Item -ItemType Directory -Force $project | Out-Null
Copy-Item (Join-Path $PSScriptRoot 'project.godot'),(Join-Path $PSScriptRoot 'bench.gd'),(Join-Path $PSScriptRoot 'contact.glsl.txt') $project -Force
$variants = @('1-basic','1-support','4-support','8-support')
function Invoke-ContactRun([string]$case, [string]$pass, [string]$mode) {
    $rounds,$support = $case.Split('-')
    $dest = Join-Path (Join-Path $Output $case) $pass
    New-Item -ItemType Directory -Force $dest | Out-Null
    & $Godot --rendering-driver vulkan --path $project --script res://bench.gd -- $Fixture $dest $mode $rounds $support *> (Join-Path $dest 'godot.log')
    if ($LASTEXITCODE -or !(Test-Path (Join-Path $dest 'timing.json'))) { throw "Failed $case $pass. See $dest/godot.log." }
    "$case $pass done"
}
if ($Part -ne 'accuracy') {
    foreach ($case in $variants) { Invoke-ContactRun $case 'a' 'timing' }
    for ($i=$variants.Count-1; $i -ge 0; --$i) { Invoke-ContactRun $variants[$i] 'b' 'timing' }
    foreach ($case in $variants) { Invoke-ContactRun $case 'timestamps' 'profile' }
}
if ($Part -ne 'timing') {
    foreach ($case in $variants) { Invoke-ContactRun $case 'audit' 'resident' }
}
