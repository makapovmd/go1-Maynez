param([Parameter(Mandatory)] [string] $RequestPath)

$ErrorActionPreference = 'Stop'
$PSNativeCommandArgumentPassing = 'Standard'
if ($PSVersionTable.PSVersion.Major -lt 7) { throw 'PowerShell 7 is required to preserve native Docker argument quoting.' }
$request = Get-Content -Raw -Encoding utf8 -LiteralPath $RequestPath | ConvertFrom-Json
foreach ($property in $request.ProcessEnvironment.PSObject.Properties) { [Environment]::SetEnvironmentVariable($property.Name, $property.Value, 'Process') }
$statusPath = $request.StatusPath
$logPath = if ($request.RunnerLogPath) { $request.RunnerLogPath } else { Join-Path $PSScriptRoot "results/$($request.RunName).runner.log" }
function Write-DetachedState($state) {
    $encoded=$state | ConvertTo-Json -Depth 10
    foreach ($path in @($statusPath,$request.MirrorStatusPath)) {
        if (-not $path) { continue }
        for ($attempt=0; $attempt -lt 3; $attempt++) {
            try { [IO.File]::WriteAllText($path,$encoded,[Text.UTF8Encoding]::new($false)); break }
            catch { Start-Sleep -Milliseconds 50 }
        }
    }
}
Add-Type @'
using System; using System.Runtime.InteropServices;
public static class T5ProcessJob {
    [DllImport("kernel32.dll")] public static extern IntPtr GetCurrentProcess();
    [DllImport("kernel32.dll", SetLastError=true)] public static extern bool IsProcessInJob(IntPtr process, IntPtr job, out bool result);
}
'@
$inJob = $false
$jobCheck = [T5ProcessJob]::IsProcessInJob([T5ProcessJob]::GetCurrentProcess(), [IntPtr]::Zero, [ref]$inJob)
$initial=[pscustomobject]@{run_name=$request.RunName; participant_image=$request.ParticipantImage; process_id=$PID; phase='starting'; utc=[DateTime]::UtcNow.ToString('o'); job_check_succeeded=$jobCheck; process_in_job=$inJob; primary_status=$statusPath; log=$logPath; userprofile=$env:USERPROFILE; docker_config=$env:DOCKER_CONFIG}
Write-DetachedState $initial
$exitCode = 0
Start-Transcript -LiteralPath $logPath -Append | Out-Null
try {
    if (-not $jobCheck -or $inJob) { throw 'Detached runner is still in a Windows process job; refusing a fragile long validation.' }
    $dockerOSType = docker info --format '{{.OSType}}'
    if ($LASTEXITCODE -ne 0 -or $dockerOSType -ne 'linux') { throw 'Detached runner cannot reach the Linux Docker engine.' }
    $dockerContext = docker context show
    if ($LASTEXITCODE -ne 0) { throw 'Detached runner cannot read Docker context.' }
    $status = Get-Content -Raw -Encoding utf8 -LiteralPath $statusPath | ConvertFrom-Json
    $status | Add-Member -Force NoteProperty docker_os_type $dockerOSType
    $status | Add-Member -Force NoteProperty docker_context $dockerContext
    Write-DetachedState $status
    if ($request.ProbeOnly) {
        for ($index=0; $index -lt 6; $index++) {
            $status.phase='probe_running'; $status.utc=[DateTime]::UtcNow.ToString('o')
            $status | Add-Member -Force NoteProperty heartbeat_index $index
            Write-DetachedState $status
            Start-Sleep -Seconds 5
        }
        $status.phase='probe_completed'; $status.utc=[DateTime]::UtcNow.ToString('o')
        Write-DetachedState $status
    } else {
    $arguments = @{}
    foreach ($property in $request.PSObject.Properties) {
        if ($property.Name -notin @('ProcessEnvironment', 'ProbeOnly', 'RunnerLogPath')) { $arguments[$property.Name] = $property.Value }
    }
    & (Join-Path $PSScriptRoot 'run.ps1') @arguments
    }
}
catch {
    $exitCode = 1
    Write-Output ($_ | Out-String)
    $status = Get-Content -Raw -Encoding utf8 -LiteralPath $statusPath | ConvertFrom-Json
    $status | Add-Member -Force NoteProperty phase 'failed'
    $status | Add-Member -Force NoteProperty error $_.Exception.Message
    $status | Add-Member -Force NoteProperty utc ([DateTime]::UtcNow.ToString('o'))
    Write-DetachedState $status
}
finally {
    Stop-Transcript | Out-Null
    try { Copy-Item -LiteralPath $logPath -Destination (Join-Path $PSScriptRoot "results/$($request.RunName).runner.log") -Force } catch {}
}
exit $exitCode
