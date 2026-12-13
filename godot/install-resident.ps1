# Install a closed set of local resources, without a game, a native plugin,
# the editor cache, or another checkout. Only relative dependencies are valid.
param(
    [Parameter(Mandatory)][string]$Destination,
    [ValidateSet('World','Structure','Regions')][string]$Module = 'World'
)
$ErrorActionPreference = 'Stop'
$src = Join-Path $PSScriptRoot 'gpu/resident'
$dest = [IO.Directory]::CreateDirectory($Destination).FullName
if ($dest -eq (Get-Item -LiteralPath $src).FullName) { throw 'Select a separate addon directory.' }
$seen = @{}
function Register-ResidentSource([string]$Name) {
    if ($seen.ContainsKey($Name)) { return }
    if ($Name -cnotmatch '^[a-zA-Z0-9_]+\.(gd|gdshader|gdshaderinc|glsl|glslinc)$') {
        throw "Non-local resident dependency: $Name"
    }
    $file = Get-Item -LiteralPath (Join-Path $src $Name)
    $seen[$Name] = $file
    $code = [IO.File]::ReadAllText($file.FullName)
    foreach ($m in [regex]::Matches($code,'(?m)(?:^\s*#\s*include\s+|\bextends\s+|\b(?:pre)?load\s*\(\s*)["'']([^"'']+)["'']')) {
        Register-ResidentSource $m.Groups[1].Value
    }
}
switch ($Module) {
    'World' { Register-ResidentSource 'solver.gd' }
    'Regions' { Register-ResidentSource 'regions.gd' }
    'Structure' { Register-ResidentSource 'structure.gd' }
}
foreach ($file in $seen.Values) {
    if ($file.Extension -ne '.glsl') {
        Copy-Item -LiteralPath $file.FullName -Destination $dest -Force
    }
}
& (Join-Path $PSScriptRoot 'sync-resident-shaders.ps1') -Source $src -Destination $dest -Shaders @($seen.Keys)
Write-Host "Installed SomeVoxel resident $Module ($($seen.Count) files)"
