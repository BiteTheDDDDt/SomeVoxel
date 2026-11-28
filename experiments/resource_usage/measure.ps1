param([Parameter(Mandatory)][string]$Godot, [Parameter(Mandatory)][string]$Game,
    [Parameter(Mandatory)][string]$Output)
$ErrorActionPreference = 'Stop'
$runtime = (Resolve-Path -LiteralPath $Godot).Path
$project = (Resolve-Path -LiteralPath $Game).Path
$folder = (New-Item -ItemType Directory -Path $Output -Force).FullName
$gameLog = Join-Path $folder 'game.log'
$samplesFile = Join-Path $folder 'samples.jsonl'
$report = Join-Path $folder 'summary.json'
foreach ($file in $gameLog,$samplesFile,$report) {
    if (Test-Path -LiteralPath $file) { throw "Use a fresh output directory: $file" }
}
$engines = [Diagnostics.PerformanceCounterCategory]::new('GPU Engine')
$null = $engines.ReadCategory()
$route = (Resolve-Path "$PSScriptRoot/route.gd").Path
$arguments = @('--rendering-driver','vulkan','--resolution','1280x800','--path',('"{0}"' -f $project),
    '--log-file',('"{0}"' -f $gameLog),'--script',('"{0}"' -f $route),'--','--centimeter-grid','--short-route')
# Use the actual Windows editor binary. The console launcher starts a child with another PID.
$process = Start-Process -FilePath $runtime -ArgumentList $arguments -PassThru -WindowStyle Hidden
$samples = [IO.StreamWriter]::new($samplesFile, $false)
try {
    while (!$process.HasExited) {
        $process.Refresh()
        $threads = @{}
        foreach ($thread in $process.Threads) {
            try { $threads[[string]$thread.Id] = $thread.TotalProcessorTime.TotalSeconds }
            catch [System.ComponentModel.Win32Exception] { continue }
            catch [System.InvalidOperationException] { continue }
        }
        if ($process.HasExited) { break }
        $cpu = $process.TotalProcessorTime.TotalSeconds
        $rss = $process.WorkingSet64
        $time = [DateTimeOffset]::UtcNow.ToUnixTimeMilliseconds() / 1000.0
        $running = @{}
        $gpuTime = $null
        $prefix = "pid_$($process.Id)_"
        foreach ($instance in $engines.ReadCategory()['Running Time'].Values) {
            if ($instance.InstanceName.StartsWith($prefix)) {
                $running[$instance.InstanceName.Substring($prefix.Length)] = $instance.RawValue / 1e7
                $gpuTime = $instance.Sample.TimeStamp100nSec / 1e7
            }
        }
        $sample = [ordered]@{time=$time; cpu=$cpu; threads=$threads; gpu_time=$gpuTime; engines=$running; rss=$rss}
        $samples.WriteLine(($sample | ConvertTo-Json -Depth 3 -Compress))
        $samples.Flush()
        Start-Sleep -Milliseconds 450
    }
    $process.WaitForExit()
    if ($process.ExitCode) { throw "Game exited with $($process.ExitCode). See $gameLog" }
} finally {
    $samples.Dispose()
    if (!$process.HasExited) { $process.Kill(); $process.WaitForExit() }
}
python "$PSScriptRoot/summarize.py" $folder
if ($LASTEXITCODE) { throw 'Resource sampling validation failed' }
