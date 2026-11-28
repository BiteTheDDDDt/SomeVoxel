param(
    [Parameter(Mandatory)][string]$Godot,
    [Parameter(Mandatory)][string]$Project,
    [Parameter(Mandatory)][string]$Output,
    [ValidateSet("sync","async")][string[]]$Modes = @("sync","async"),
    [ValidateSet(1,2)][int[]]$Maps = @(1,2),
    [ValidateSet(10,20)][int]$GridMm = 10
)
$ErrorActionPreference = "Stop"
$script = (Resolve-Path "$PSScriptRoot/probe.gd").Path
$outDir = [IO.Directory]::CreateDirectory($Output).FullName
$previous = $null
foreach ($map in $Maps) {
    # Reverse the order on the second map to limit simple order effects.
    $order = $Modes.Clone()
    if ($map -eq 2) { [array]::Reverse($order) }
    foreach ($mode in $order) {
        $name = "map-$map-$mode-$GridMm"
        $log = Join-Path $outDir "$name.log"
        if (Test-Path $log) { throw "Choose a fresh output directory: $log exists." }
        $flags = @("--rendering-driver","vulkan","--resolution","1280x800","--path",$Project,
            "--script",$script,"--","--overview","--cpu-water-heads")
        $flags += if ($GridMm -eq 10) {"--centimeter-grid"} else {"--two-centimeter-grid"}
        if ($mode -eq "async") { $flags += "--async" }
        if ($map -eq 2) { $flags += "--second-map" }
        Write-Host "$(Get-Date -Format HH:mm:ss) $name"
        & $Godot @flags *> $log
        if ($LASTEXITCODE -or (Select-String -LiteralPath $log -Pattern 'SCRIPT ERROR|^ERROR:|SHADER ERROR')) {
            Get-Content $log -Tail 12
            throw "Probe failed: $log"
        }
        $match = Select-String -LiteralPath $log -Pattern '^ASYNC_WORLD (.+)$' | Select-Object -Last 1
        if (!$match) { throw "No probe output in $name" }
        $r = $match.Matches[0].Groups[1].Value | ConvertFrom-Json
        if ($r.physics_batches -ne 24 -or $r.checkpoints.Count -ne 5 -or $r.placement_replies.Count -ne 3 -or $r.collision_acks -lt 1) {
            throw "Incomplete work: $name"
        }
        if ($previous -and $previous.map -eq $r.map) {
            foreach ($field in @('checkpoints','placement_replies','total_payload_bytes','peak_packet_bytes')) {
                if ((ConvertTo-Json -Depth 8 -Compress -InputObject $previous.$field) -cne
                    (ConvertTo-Json -Depth 8 -Compress -InputObject $r.$field)) { throw "Different $field in $name" }
            }
        }
        $previous = $r
        Write-Host "$name ticks/s $($r.ticks_per_second) main $($r.main_frame_ms) input $($r.input_service_ms)"
    }
}
