param([Parameter(Mandatory)][string]$Project)
$ErrorActionPreference='Stop'
$directory = Join-Path $Project 'addons/somevoxel/gpu/resident'
$shaders = @(Get-ChildItem -LiteralPath $directory -Filter '*.glsl' -File)
if (!$shaders.Count) { throw 'No resident compute shader sources.' }
foreach ($shader in $shaders) {
    # A resumed import can leave half-written or obsolete cache entries.
    # Follow the remap used at runtime instead of matching .res by glob.
    $entry = Select-String -LiteralPath ($shader.FullName + '.import') -Pattern '^path="res://(.+\.res)"$'
    if (!$entry) { throw "Missing import for $($shader.Name)." }
    $target = Join-Path $Project $entry.Matches[0].Groups[1].Value
    $stamp = [IO.File]::ReadAllText([IO.Path]::ChangeExtension($target,'md5'))
    $sourceHash = (Get-FileHash -Algorithm MD5 -LiteralPath $shader.FullName).Hash
    $targetHash = (Get-FileHash -Algorithm MD5 -LiteralPath $target).Hash
    if ($stamp -notmatch ('source_md5="' + $sourceHash + '"') -or
        $stamp -notmatch ('dest_md5="' + $targetHash + '"')) {
        throw "Stale compute shader import for $($shader.Name)."
    }
}
Write-Host "Verified $($shaders.Count) resident compute import hashes."
