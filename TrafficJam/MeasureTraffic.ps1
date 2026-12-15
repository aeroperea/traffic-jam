# Run from Windows PowerShell or pwsh on an otherwise idle machine.
# Keep the same worker count, Unity version and source of the benchmark for both revisions.
[CmdletBinding()]
param(
    [switch] $CheckOnly,
    [ValidatePattern('^[A-Za-z0-9_-]+$')]
    [string] $Label = (Get-Date -Format 'yyyyMMdd-HHmmss')
)

$ErrorActionPreference = 'Stop'
Push-Location -LiteralPath $PSScriptRoot
try {
    $log = "Logs/Traffic-$Label.log"
    if (!$CheckOnly -and (Test-Path -LiteralPath $log)) { throw "Log already exists at $log" }
    $editors = unity editors running --format json | ConvertFrom-Json
    if ($LASTEXITCODE -ne 0 -or !$editors.success) { throw 'Cannot establish Unity Editor state.' }
    $cpu = [System.Diagnostics.PerformanceCounter]::new('Processor', '% Processor Time', '_Total')
    try {
        [void]$cpu.NextValue()
        $samples = for ($i = 0; $i -lt 5; $i++) {
            Start-Sleep -Seconds 1
            $cpu.NextValue()
        }
    }
    finally { $cpu.Dispose() }
    $peak = ($samples | Measure-Object -Maximum).Maximum
    $busy = $editors.data.count -ne 0 -or $peak -gt 10 -or $peak -lt 0 -or
        [double]::IsNaN($peak) -or (Test-Path -LiteralPath 'Temp/UnityLockfile')
    Write-Output ("Other Editors {0}, peak CPU over five seconds {1:F1}%, quiet {2}" -f $editors.data.count, $peak, (!$busy))
    if ($CheckOnly) { return }
    if ($busy) { throw 'Timing skipped because the machine is busy.' }
    $run = unity run . --timeout 360 --format json -- -nographics -executeMethod TrafficCityBenchmark.Run -logFile $log |
        ConvertFrom-Json
    if ($LASTEXITCODE -ne 0 -or !$run.success) { throw "Unity failed. Inspect $log" }
    $after = unity editors running --format json | ConvertFrom-Json
    if ($LASTEXITCODE -ne 0 -or !$after.success -or $after.data.count -ne 0) {
        throw "Discard this run. Cannot confirm a quiet Editor session in $log"
    }
    $loads = @(Select-String -LiteralPath $log -Pattern '^BENCHLOAD ')
    $summaries = @(Select-String -LiteralPath $log -Pattern '^(CITY)?BENCH summary ')
    $loads.Line
    if ($loads.Count -ne 2 -or ($loads.Line -notmatch 'quiet=True') -or $summaries.Count -ne 2 -or
        !(Select-String -LiteralPath $log -Pattern '^BENCH synthetic .*Burst=True,' -Quiet)) {
        throw "Discard this run. Missing results or competing activity in $log"
    }
    $summaries.Line
    Write-Output "Raw samples and workload checks in $log"
}
finally { Pop-Location }
