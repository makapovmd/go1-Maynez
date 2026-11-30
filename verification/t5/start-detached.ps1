param(
    [Parameter(Mandatory)] [ValidatePattern('^[a-z0-9-]+$')] [string] $RunName,
    [string] $ParticipantImage = 'go1-t5:ready',
    [double] $GoalX = 22.7,
    [double] $GoalY = 0.0,
    [double] $GoalYaw = 0.0,
    [double] $LimitSim = 600.0,
    [double] $ExpectedBodyHeight = .34,
    [string] $NavigationReadyTopic = '/go1/navigation_ready',
    [switch] $DirectContacts,
    [ValidateRange(1,16)] [int] $RendererThreads = 4,
    [switch] $ProbeOnly
)

$ErrorActionPreference = 'Stop'
$evaluation = (Resolve-Path -LiteralPath $PSScriptRoot).Path
$results = Join-Path $evaluation 'results'
New-Item -ItemType Directory -Force -Path $results | Out-Null
$requestPath = Join-Path $results "$RunName.request.json"
if (Test-Path -LiteralPath $requestPath) { throw "Request already exists: $requestPath. Choose a fresh RunName." }
$localControl = Join-Path $env:LOCALAPPDATA "Codex/T5-evaluation/$RunName"
New-Item -ItemType Directory -Force -Path $localControl | Out-Null
$request = [ordered]@{
    RunName = $RunName; ParticipantImage = $ParticipantImage
    GoalX = $GoalX; GoalY = $GoalY; GoalYaw = $GoalYaw; LimitSim = $LimitSim
    ExpectedBodyHeight = $ExpectedBodyHeight; NavigationReadyTopic = $NavigationReadyTopic
    DirectContacts = [bool]$DirectContacts; RendererThreads = $RendererThreads
    StatusPath = (Join-Path $localControl 'status.json')
    MirrorStatusPath = (Join-Path $results "$RunName.status.json")
    RunnerLogPath = (Join-Path $localControl 'runner.log')
    ProbeOnly = [bool]$ProbeOnly
    ProcessEnvironment = [ordered]@{USERPROFILE=$env:USERPROFILE; DOCKER_CONFIG=$(if ($env:DOCKER_CONFIG) { $env:DOCKER_CONFIG } else { Join-Path $env:USERPROFILE '.docker' })}
}
$request | ConvertTo-Json | Set-Content -LiteralPath $requestPath -Encoding utf8
$workerPath = Join-Path $evaluation 'detached-run.ps1'
$powershellPath = (Get-Command pwsh -ErrorAction Stop).Source
$command = '"' + $powershellPath + '" -NoLogo -NoProfile -NonInteractive -ExecutionPolicy Bypass -WindowStyle Hidden -File "' + $workerPath + '" -RequestPath "' + $requestPath + '"'
$startup = New-CimInstance -CimClass (Get-CimClass -ClassName Win32_ProcessStartup) -ClientOnly -Property @{ShowWindow=[uint16]0}
# WMI launches through its service, outside the current Codex process job. Ordinary
# Start-Process inherits that job and is killed when the tool environment resets.
$created = Invoke-CimMethod -ClassName Win32_Process -MethodName Create -Arguments @{
    CommandLine = $command; ProcessStartupInformation = $startup; CurrentDirectory = $evaluation
}
if ($created.ReturnValue -ne 0) { throw "Detached process creation failed: $($created.ReturnValue)" }
[ordered]@{run_name=$RunName; process_id=$created.ProcessId; request=$requestPath; status=$request.StatusPath} | ConvertTo-Json
