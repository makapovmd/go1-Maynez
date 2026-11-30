param(
    [string] $ParticipantImage = 'go1-t5:local',
    [string] $SimulatorImage = 'registry.cookcloud.ru/go1-hackathon-remote-stage/go1-sim:v1.0',
    [double] $GoalX = 22.7,
    [double] $GoalY = 0.0,
    [double] $GoalYaw = 0.0,
    [double] $LimitSim = 600.0,
    [ValidatePattern('^[a-z0-9-]+$')] [string] $RunName = 'course',
    [switch] $ReuseSimulator,
    [switch] $DiagnosticPosture,
    [switch] $DiagnosticHoldUntilEnd,
    [double] $ExpectedBodyHeight = 0.0,
    [string] $NavigationReadyTopic = '',
    [switch] $DirectContacts,
    [ValidateRange(1,16)] [int] $RendererThreads = 4,
    [string] $StatusPath = '',
    [string] $MirrorStatusPath = ''
)

$ErrorActionPreference = 'Stop'
if ($DiagnosticHoldUntilEnd -and -not $DiagnosticPosture) { throw 'DiagnosticHoldUntilEnd requires DiagnosticPosture.' }
$ownership = [guid]::NewGuid().ToString('N')
$prefix = 't5-eval-' + $RunName
$sim = if ($ReuseSimulator) { 't5-eval-course-sim' } else { $prefix + '-sim' }
$participant = $prefix + '-participant'
$judge = $prefix + '-judge'
$network = 't5-evaluation-isolated'
$evaluation = (Resolve-Path -LiteralPath $PSScriptRoot).Path
$results = Join-Path $evaluation 'results'
New-Item -ItemType Directory -Force -Path $results | Out-Null
$invariant = [System.Globalization.CultureInfo]::InvariantCulture
function Check-Exit { if ($LASTEXITCODE -ne 0) { throw "Docker operation failed with code $LASTEXITCODE" } }
function Write-RunStatus([string] $phase, [hashtable] $details = @{}) {
    if (-not $StatusPath) { return }
    try { $status=Get-Content -Raw -Encoding utf8 -LiteralPath $StatusPath | ConvertFrom-Json }
    catch { $status=[pscustomobject]@{run_name=$RunName; process_id=$PID; participant_image=$ParticipantImage; primary_status=$StatusPath} }
    $status | Add-Member -Force NoteProperty phase $phase
    $status | Add-Member -Force NoteProperty utc ([DateTime]::UtcNow.ToString('o'))
    foreach ($key in $details.Keys) { $status | Add-Member -Force NoteProperty $key $details[$key] }
    $encoded=$status | ConvertTo-Json -Depth 10
    foreach ($path in @($StatusPath,$MirrorStatusPath)) {
        if (-not $path) { continue }
        for ($attempt=0; $attempt -lt 3; $attempt++) {
            try { [IO.File]::WriteAllText($path,$encoded,[Text.UTF8Encoding]::new($false)); break }
            catch { Start-Sleep -Milliseconds 50 }
        }
    }
}
Write-RunStatus 'preparing'

docker network inspect $network *> $null
if ($LASTEXITCODE -ne 0) { docker network create --internal $network; Check-Exit }
$networkInfo = docker network inspect $network | ConvertFrom-Json
$gateway = $networkInfo[0].IPAM.Config[0].Gateway
$simIP = $gateway -replace '\.\d+$', '.2'
$participantIP = $gateway -replace '\.\d+$', '.3'
$judgeIP = $gateway -replace '\.\d+$', '.4'
$dds = '<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="eth0"/></Interfaces><AllowMulticast>false</AllowMulticast></General><Discovery><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>120</MaxAutoParticipantIndex><Peers><Peer address="' + $simIP + '"/><Peer address="' + $participantIP + '"/><Peer address="' + $judgeIP + '"/></Peers></Discovery></Domain></CycloneDDS>'
$environment = @('-e', 'ROS_DOMAIN_ID=185', '-e', 'RMW_IMPLEMENTATION=rmw_cyclonedds_cpp', '-e', "CYCLONEDDS_URI=$dds", '-e', 'ROS_LOCALHOST_ONLY=0')
$contactPID = Join-Path $results "$RunName.contact.pid"
$contactLog = Join-Path $results "$RunName.contacts.jsonl"
$startedContact = $false
$reportPath = Join-Path $results "$RunName.json"
foreach ($path in @($reportPath, $contactLog, (Join-Path $results "$RunName.external-interventions.jsonl"))) {
    if (Test-Path -LiteralPath $path) { throw "Run artifacts already exist: $path. Choose a fresh RunName." }
}
[ordered]@{
    run_name = $RunName; started_utc = [DateTime]::UtcNow.ToString('o')
    participant_image = $ParticipantImage; simulator_image = $SimulatorImage
    goal = @($GoalX, $GoalY, $GoalYaw); limit_sim_s = $LimitSim
    diagnostic_posture = [bool]$DiagnosticPosture; reused_simulator = [bool]$ReuseSimulator
    diagnostic_hold_until_end = [bool]$DiagnosticHoldUntilEnd
    expected_body_height_m = if ($ExpectedBodyHeight -gt 0.0) { $ExpectedBodyHeight } else { $null }
    navigation_ready_topic = $NavigationReadyTopic
    software_renderer = 'llvmpipe'; mesa_glthread = $false; lp_num_threads = $RendererThreads
    contact_observer = if ($DirectContacts) { 'Gazebo ContactManager direct read-only SystemPlugin' } else { 'Gazebo transport contact stream' }
    cameras = 5; lockstep = $true; network = $network
    sim_ip = $simIP; participant_ip = $participantIP; judge_ip = $judgeIP; ros_domain_id = 185
} | ConvertTo-Json -Depth 5 | Set-Content -Encoding utf8 (Join-Path $results "$RunName.run.json")
$evaluatorSnapshot = Join-Path $results "$RunName.evaluator"
New-Item -ItemType Directory -Path $evaluatorSnapshot | Out-Null
$evaluatorHashes = [ordered]@{}
foreach ($file in (Get-ChildItem -LiteralPath $evaluation -File)) {
    if ($file.Extension -in @('.py', '.ps1', '.cpp', '.sh', '.so', '.xml') -or $file.Name -eq 'contact_monitor') {
        $evaluatorHashes[$file.Name] = (Get-FileHash -LiteralPath $file.FullName -Algorithm SHA256).Hash.ToLowerInvariant()
        Copy-Item -LiteralPath $file.FullName -Destination $evaluatorSnapshot
    }
}
$evaluatorHashes | ConvertTo-Json | Set-Content -Encoding utf8 (Join-Path $results "$RunName.evaluator-code-hashes.json")
if ($DirectContacts) {
    $shimDirectory = Join-Path $evaluation 'direct_contacts_bin'
    Copy-Item -LiteralPath $shimDirectory -Destination $evaluatorSnapshot -Recurse
    foreach ($file in (Get-ChildItem -LiteralPath $shimDirectory -File)) {
        $evaluatorHashes['direct_contacts_bin/' + $file.Name] = (Get-FileHash -LiteralPath $file.FullName -Algorithm SHA256).Hash.ToLowerInvariant()
    }
    $evaluatorHashes | ConvertTo-Json | Set-Content -Encoding utf8 (Join-Path $results "$RunName.evaluator-code-hashes.json")
}
try {
    Write-RunStatus 'starting_simulator'
    if (-not $ReuseSimulator) {
        # Keep the exact official CLI so its entrypoint supplies headless Xvfb.
        # Only gzserver is intercepted through the private evaluator PATH shim.
        $launchCommand = @('ros2', 'launch', 'go1_simulation', 'scenario.launch.py')
        $observerEnvironment = @()
        if ($DirectContacts) {
            $imageConfiguration = docker image inspect $SimulatorImage | ConvertFrom-Json
            Check-Exit
            $simulatorPathEntry = @($imageConfiguration[0].Config.Env | Where-Object { $_.StartsWith('PATH=') })[0]
            if (-not $simulatorPathEntry) { throw 'Simulator image does not declare PATH; refusing to guess its environment.' }
            $simulatorPath = $simulatorPathEntry.Substring(5)
            $observerEnvironment = @('-e', 'GO1_DIRECT_CONTACTS_DIR=/tmp/direct-contacts', '-e', "GO1_DIRECT_CONTACTS_READY_FILE=/eval/results/$RunName.contacts.jsonl", '-e', "PATH=/eval/direct_contacts_bin:$simulatorPath")
        }
        docker run -d --name $sim --label "io.go1.t5-evaluation=$ownership" --network $network --ip $simIP --shm-size 2g @environment @observerEnvironment -e LIBGL_ALWAYS_SOFTWARE=1 -e "LP_NUM_THREADS=$RendererThreads" -e MESA_GLTHREAD=false -e GALLIUM_DRIVER=llvmpipe -e GO1_GAZEBO_LOCKSTEP=true --mount "type=bind,source=$evaluation,target=/eval" $SimulatorImage @launchCommand scenario:=course width:=1.0 gui:=false cameras:=true lockstep:=true auto_goal:=false
        Check-Exit
    }
    Write-RunStatus 'starting_participant'
    docker run -d --name $participant --label "io.go1.t5-evaluation=$ownership" --network $network --ip $participantIP @environment $ParticipantImage T5
    Check-Exit
    $participantImageID = docker inspect --format '{{.Image}}' $participant
    $simulatorImageID = docker inspect --format '{{.Image}}' $sim
    if (-not $DirectContacts) {
        docker exec -d $sim bash -c 'echo $$ > "$1"; exec > "$3" 2>&1; source /opt/ros/humble/setup.bash; python3 /eval/wait_ready.py && exec /eval/contact_monitor "$2" course_w10 "$4"' contact-monitor "/eval/results/$RunName.contact.pid" "/eval/results/$RunName.contacts.jsonl" "/eval/results/$RunName.contact-monitor.log" "/eval/results/$RunName.contacts.raw.jsonl"
        Check-Exit
        $startedContact = $true
    }
    $postureArg = if ($DiagnosticPosture) { 'true' } else { 'false' }
    $holdArg = if ($DiagnosticHoldUntilEnd) { 'true' } else { 'false' }
    $preflightOptions = @()
    if ($ExpectedBodyHeight -gt 0.0) { $preflightOptions += @('--expected-body-height', $ExpectedBodyHeight.ToString($invariant)) }
    if ($NavigationReadyTopic) { $preflightOptions += @('--navigation-ready-topic', $NavigationReadyTopic) }
    docker run -d --name $judge --label "io.go1.t5-evaluation=$ownership" --network $network --ip $judgeIP @environment --mount "type=bind,source=$evaluation,target=/eval" --entrypoint /bin/bash $ParticipantImage -c 'source /opt/ros/humble/setup.bash; run_name="$1"; posture="$2"; hold="$3"; shift 3; python3 /eval/telemetry_monitor.py --output "/eval/results/$run_name.telemetry.jsonl" > "/eval/results/$run_name.telemetry.log" 2>&1 & telemetry_pid=$!; posture_pid=""; if [ "$posture" = true ]; then posture_args=(); if [ "$hold" = true ]; then posture_args+=(--hold-until-end); fi; python3 /eval/posture_trial.py "${posture_args[@]}" > "/eval/results/$run_name.external-interventions.jsonl" 2> "/eval/results/$run_name.posture.log" & posture_pid=$!; fi; python3 /eval/judge.py "$@"; judge_status=$?; kill -TERM "$telemetry_pid" ${posture_pid:+$posture_pid} 2>/dev/null; wait; exit "$judge_status"' judge $RunName $postureArg $holdArg --goal-x $GoalX.ToString($invariant) --goal-y $GoalY.ToString($invariant) --goal-yaw $GoalYaw.ToString($invariant) --limit-sim $LimitSim.ToString($invariant) --report "/eval/results/$RunName.json" @preflightOptions
    Check-Exit
    Write-RunStatus 'evaluating' @{simulator=$sim; participant=$participant; judge=$judge; participant_image_id=$participantImageID; simulator_image_id=$simulatorImageID}
    $dockerFailures = 0
    do {
        $judgeStateText = docker inspect --format '{{json .State}}' $judge 2>$null
        if ($LASTEXITCODE -ne 0) {
            $dockerFailures++
            Write-RunStatus 'docker_unavailable' @{consecutive_docker_failures=$dockerFailures}
            if ($dockerFailures -ge 12) { throw 'Docker was unavailable for one minute during evaluation.' }
        } else {
            $dockerFailures = 0
            $judgeState = $judgeStateText | ConvertFrom-Json
            $checkpointPath = Join-Path $results "$RunName.checkpoint.json"
            $checkpoint = if (Test-Path -LiteralPath $checkpointPath) { Get-Content -Raw -LiteralPath $checkpointPath | ConvertFrom-Json } else { $null }
            $statusDetails = @{judge_running=$judgeState.Running; checkpoint=$checkpoint}
            if ($DirectContacts) {
                $observerText = docker exec $sim tail -n 1 /tmp/direct-contacts/status.jsonl 2>$null
                if ($LASTEXITCODE -eq 0 -and $observerText) {
                    try {
                        $observerStatus = $observerText | ConvertFrom-Json
                        $statusDetails.direct_observer = $observerStatus
                        $statusDetails.last_observed_sim_s = if ($null -ne $observerStatus.time_s) { $observerStatus.time_s } else { $observerStatus.last_time_s }
                    } catch { $statusDetails.observer_status_parse_error = $_.Exception.Message }
                } else {
                    $simRunning = docker inspect --format '{{.State.Running}}' $sim 2>$null
                    if ($LASTEXITCODE -eq 0 -and $simRunning -eq 'false') { throw 'Simulator exited during evaluation; see saved simulator logs.' }
                }
            }
            Write-RunStatus 'evaluating' $statusDetails
            if (-not $judgeState.Running) { break }
        }
        Start-Sleep -Seconds 5
    } while ($true)
    $judgeExitCode = $judgeState.ExitCode
    if ([int]$judgeExitCode -ne 0) { throw "Independent judge exited with code $judgeExitCode; see saved container logs." }
}
finally {
    Write-RunStatus 'collecting_evidence'
    if ($DirectContacts) {
        docker exec $sim touch /tmp/direct-contacts/STOP 2>$null
        if ($LASTEXITCODE -eq 0) {
            $observerDeadline = [DateTime]::UtcNow.AddSeconds(20)
            do {
                $observerLast = docker exec $sim tail -n 1 /tmp/direct-contacts/status.jsonl 2>$null
                if ($observerLast -match '"type"\s*:\s*"summary"') { break }
                Start-Sleep -Milliseconds 250
            } while ([DateTime]::UtcNow -lt $observerDeadline)
            docker cp "${sim}:/tmp/direct-contacts/raw.jsonl" (Join-Path $results "$RunName.contacts.raw.jsonl")
            docker cp "${sim}:/tmp/direct-contacts/status.jsonl" $contactLog
            docker cp "${sim}:/tmp/direct-contacts/all-points.csv" (Join-Path $results "$RunName.contacts.all-points.csv")
        }
    }
    if ($startedContact -and (Test-Path -LiteralPath $contactPID)) {
        $collectorPID = [int](Get-Content -Raw -LiteralPath $contactPID).Trim()
        docker exec $sim kill -INT $collectorPID 2>$null
        $collectorDeadline = [DateTime]::UtcNow.AddSeconds(15)
        do {
            Start-Sleep -Milliseconds 100
            $lastContactLine = if (Test-Path -LiteralPath $contactLog) { Get-Content -LiteralPath $contactLog -Tail 1 } else { '' }
            if ($lastContactLine -match '"type"\s*:\s*"summary"') { break }
        } while ([DateTime]::UtcNow -lt $collectorDeadline)
    }
    foreach ($name in @($participant, $judge, $sim)) {
        $label = docker inspect --format '{{index .Config.Labels "io.go1.t5-evaluation"}}' $name 2>$null
        if ($LASTEXITCODE -eq 0 -and $label -eq $ownership) {
            docker logs $name *> (Join-Path $results "$name.log")
            docker inspect $name | Set-Content -Encoding utf8 (Join-Path $results "$name.inspect.json")
            docker rm -f $name | Out-Null
        }
    }
}
if ((Test-Path -LiteralPath (Join-Path $results "$RunName.json")) -and (Test-Path -LiteralPath $contactLog)) {
    $report = Get-Content -Raw -LiteralPath (Join-Path $results "$RunName.json") | ConvertFrom-Json
    $contactRows = Get-Content -LiteralPath $contactLog | ForEach-Object { $_ | ConvertFrom-Json }
    $summary = $contactRows | Where-Object type -eq 'summary' | Select-Object -Last 1
    $collisions = @($contactRows | Where-Object { $_.type -eq 'collision' -and $_.time_s -ge $report.started_sim_s -and $_.start_s -le $report.finished_sim_s })
    $orderingComplete = $null -ne $summary -and $summary.late_physics_frames -eq 0
    $coverage = $orderingComplete -and $summary.robot_contacts -gt 0 -and $summary.allowed_contacts -gt 0 -and $summary.first_time_s -le $report.started_sim_s -and $summary.last_time_s -ge $report.finished_sim_s -and $summary.max_message_gap_s -lt .02
    $fullPhysicsCoverage = $coverage -and $summary.max_message_gap_s -le .0015
    $strongForceProof = $coverage -and $summary.max_forbidden_force_n -lt 5.0
    $collisionFreeProof = $strongForceProof -or ($fullPhysicsCoverage -and $collisions.Count -eq 0)
    $scores = [ordered]@{
        goal = if ($report.physically_reached) { 15 } else { 0 }
        markers_50 = if ($report.marker_fraction -ge .5) { 5 } else { 0 }
        markers_80 = if ($report.marker_fraction -ge .8) { 7 } else { 0 }
        collision_free_goal = if ($report.physically_reached -and $collisionFreeProof -and $collisions.Count -eq 0) { 8 } else { 0 }
    }
    $report | Add-Member -Force NoteProperty contact_result_pending $false
    $report | Add-Member -Force NoteProperty contact_monitor_coverage $coverage
    $report | Add-Member -Force NoteProperty contact_monitor_timestamp_order_complete $orderingComplete
    $report | Add-Member -Force NoteProperty contact_monitor_full_physics_coverage $fullPhysicsCoverage
    $report | Add-Member -Force NoteProperty collision_free_threshold_proof $strongForceProof
    $report | Add-Member -Force NoteProperty collision_free_proof $collisionFreeProof
    $proofMethod = if ($strongForceProof) { 'All observed forbidden pair forces below 5 N, with full mission coverage and maximum sample gap below 20 ms' } elseif ($fullPhysicsCoverage -and $collisions.Count -eq 0) { 'Physics contact sampling gap at most 1.5 ms and no forbidden pair reached 5 N continuously for 20 ms' } else { 'Absence of unacceptable collisions is not proven' }
    $report | Add-Member -Force NoteProperty collision_free_proof_method $proofMethod
    $report | Add-Member -Force NoteProperty contact_summary $summary
    $report | Add-Member -Force NoteProperty unacceptable_collisions $collisions
    $report | Add-Member -Force NoteProperty participant_image_id $participantImageID
    $report | Add-Member -Force NoteProperty simulator_image_id $simulatorImageID
    $interventionPath = Join-Path $results "$RunName.external-interventions.jsonl"
    $hasExternalInterventions = Test-Path -LiteralPath $interventionPath
    $report | Add-Member -Force NoteProperty self_contained_image_test (-not $hasExternalInterventions)
    $fullCourse = ($GoalX -eq 22.7 -and $GoalY -eq 0.0 -and $GoalYaw -eq 0.0)
    $scoreEligible = $fullCourse -and (-not $hasExternalInterventions) -and (-not $ReuseSimulator)
    $report | Add-Member -Force NoteProperty score_eligible $scoreEligible
    $report | Add-Member -Force NoteProperty score_components $(if ($scoreEligible) { $scores } else { $null })
    $report | Add-Member -Force NoteProperty local_score $(if ($scoreEligible) { (($scores.Values | Measure-Object -Sum).Sum) } else { $null })
    if (-not $fullCourse) { $report | Add-Member -Force NoteProperty validation_scope 'Short diagnostic goal; no full-course score is assigned' }
    if ($hasExternalInterventions) {
        $interventions = @(Get-Content -LiteralPath $interventionPath | ForEach-Object { $_ | ConvertFrom-Json })
        $report | Add-Member -Force NoteProperty external_interventions $interventions
        $report | Add-Member -Force NoteProperty validation_scope 'Diagnostic run with external interventions; a fresh self-contained image test is required'
    }
    $report | ConvertTo-Json -Depth 10 | Set-Content -Encoding utf8 (Join-Path $results "$RunName.json")
    python (Join-Path $evaluation 'finalize_report.py') --report $reportPath
    if ($LASTEXITCODE -ne 0) { throw 'Independent raw contact review failed; see runner log.' }
}
Write-RunStatus 'completed' @{report=$reportPath}
