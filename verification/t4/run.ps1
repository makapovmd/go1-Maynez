param(
    [string] $ParticipantImage = 'go1-t4:local',
    [string] $SimulatorImage = 'registry.cookcloud.ru/go1-hackathon-remote-stage/go1-sim:v1.0',
    [double] $Side = 1.0,
    [int] $Sides = 4,
    [double] $TurnAngle = 1.5707963267948966,
    [string] $RunName = 'square',
    [string] $NetworkName = 't4-evaluation-isolated'
)

$ErrorActionPreference = 'Stop'
$token = 't4-eval-' + $RunName
$ownership = [guid]::NewGuid().ToString('N')
$sim = $token + '-sim'
$part = $token + '-participant'
$network = $NetworkName
$evaluation = (Resolve-Path -LiteralPath $PSScriptRoot).Path
New-Item -ItemType Directory -Force -Path (Join-Path $evaluation 'results') | Out-Null
$invariant = [System.Globalization.CultureInfo]::InvariantCulture

function Check-DockerExit {
    if ($LASTEXITCODE -ne 0) { throw "Docker operation failed with exit code $LASTEXITCODE" }
}

docker network inspect $network *> $null
if ($LASTEXITCODE -ne 0) { docker network create --internal $network; Check-DockerExit }
$networkState = docker network inspect $network | ConvertFrom-Json
$gateway = $networkState[0].IPAM.Config[0].Gateway
$simAddress = $gateway -replace '\.\d+$', '.2'
$participantAddress = $gateway -replace '\.\d+$', '.3'
$dds = '<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="eth0"/></Interfaces><AllowMulticast>false</AllowMulticast></General><Discovery><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>120</MaxAutoParticipantIndex><Peers><Peer address="' + $simAddress + '"/><Peer address="' + $participantAddress + '"/></Peers></Discovery></Domain></CycloneDDS>'
$environment = @('-e', 'ROS_DOMAIN_ID=184', '-e', 'RMW_IMPLEMENTATION=rmw_cyclonedds_cpp', '-e', "CYCLONEDDS_URI=$dds", '-e', 'ROS_LOCALHOST_ONLY=0')

try {
    docker run -d --name $sim --label "io.go1.t4-evaluation=$ownership" --network $network --ip $simAddress --shm-size 1g @environment -e LIBGL_ALWAYS_SOFTWARE=1 -e GO1_GAZEBO_LOCKSTEP=true --mount "type=bind,source=$evaluation,target=/eval" $SimulatorImage ros2 launch go1_simulation scenario.launch.py scenario:=highlevel gui:=false cameras:=false lockstep:=true
    Check-DockerExit
    docker run -d --name $part --label "io.go1.t4-evaluation=$ownership" --network $network --ip $participantAddress @environment $ParticipantImage T4
    Check-DockerExit
    docker exec $sim bash -c 'source /etc/go1_sim_env.sh; exec python3 /eval/judge.py "$@"' t4-judge --side $Side.ToString($invariant) --sides $Sides --turn-angle $TurnAngle.ToString($invariant) --report "/eval/results/$RunName.json"
    Check-DockerExit
}
finally {
    foreach ($name in @($sim, $part)) {
        $label = docker inspect --format '{{index .Config.Labels "io.go1.t4-evaluation"}}' $name 2>$null
        if ($LASTEXITCODE -eq 0 -and $label -eq $ownership) {
            docker logs $name *> (Join-Path $evaluation "results/$name.log")
            docker rm -f $name | Out-Null
        }
    }
}
