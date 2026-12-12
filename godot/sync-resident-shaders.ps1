param(
    [Parameter(Mandatory)][string]$Destination,
    [string]$Source = $Destination,
    [string[]]$Shaders = @()
)
$ErrorActionPreference = 'Stop'
$root = (Get-Item -LiteralPath $Source).FullName
$hashes = @{}

# Godot keys an imported compute resource by its parent file. Append just
# that shader's include hashes, following nested includes in source order.
function Get-IncludeHashes([string]$Text, [string]$Folder, [hashtable]$Seen) {
    foreach ($match in [regex]::Matches($Text, '(?m)^\s*#\s*include\s+"([^"]+)"')) {
        $path = [IO.Path]::GetFullPath((Join-Path $Folder $match.Groups[1].Value))
        if ($Seen.ContainsKey($path)) { continue }
        $Seen[$path] = $true
        if (!$hashes.ContainsKey($path)) {
            $hashes[$path] = (Get-FileHash -LiteralPath $path -Algorithm SHA256).Hash
        }
        $hashes[$path]
        Get-IncludeHashes ([IO.File]::ReadAllText($path)) (Split-Path -Parent $path) $Seen
    }
}

foreach ($file in (Get-ChildItem -LiteralPath $root -Filter '*.glsl' -File)) {
    if ($Shaders.Count -and $Shaders -notcontains $file.Name) { continue }
    $path = Join-Path $Destination $file.Name
    $text = [IO.File]::ReadAllText($file.FullName)
    # Direct import can run again after a generated include has been edited.
    # Also accepts the previous generator's all-includes footer.
    $text = $text -creplace '\r?\n// Included sources [A-F0-9]{64}(?: [A-F0-9]{64})*\r?\n\z',''
    $includes = @(Get-IncludeHashes $text $root @{}) -join ' '
    if ($includes) { $text += "`n// Included sources $includes`n" }
    if (![IO.File]::Exists($path) -or [IO.File]::ReadAllText($path) -cne $text) {
        [IO.File]::WriteAllText($path, $text)
    }
}
