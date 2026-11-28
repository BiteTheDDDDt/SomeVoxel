param(
    [string]$Fixture = "build/gpu-contact-schedule/map1-wide",
    [string]$Output = "build/mpm-world",
    [switch]$Repeat
)
$ErrorActionPreference = 'Stop'
$runner = Join-Path $PSScriptRoot 'world_transfer.py'
function Invoke-Transfer([int]$pitch, [int]$substeps, [int]$ticks, [string]$pass) {
    $file = Join-Path $Output ("{0}cm-{1}sub-{2}.json" -f $pitch,$substeps,$pass)
    & python $runner $Fixture $file --grid-cm $pitch --substeps $substeps --ticks $ticks
    if ($LASTEXITCODE -ne 0) { throw "Failed APIC transfer, grid $pitch cm, substeps $substeps, pass $pass" }
}
Invoke-Transfer 2 1 40 a
Invoke-Transfer 4 1 8 a
Invoke-Transfer 4 2 8 a
Invoke-Transfer 2 2 8 a
Invoke-Transfer 2 8 8 a
if ($Repeat) {
    Invoke-Transfer 2 2 8 b
    Invoke-Transfer 4 2 8 b
    Invoke-Transfer 4 1 8 b
    Invoke-Transfer 2 1 8 b
}
