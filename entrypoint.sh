#!/bin/bash
set -e

case "$*" in
    ping)
        cat /opt/go1/t5/ping.json
        ;;
    T2)
        source /opt/ros/humble/setup.bash
        source /opt/unitree/local_setup.sh
        export PYTHONPATH="/opt/go1/python${PYTHONPATH:+:$PYTHONPATH}"
        exec python3 /opt/go1/safety_node.py --ros-args -p use_sim_time:=true
        ;;
    T3)
        source /opt/ros/humble/setup.bash
        source /opt/unitree/local_setup.sh
        export PYTHONPATH="/opt/go1:/opt/go1/python${PYTHONPATH:+:$PYTHONPATH}"
        exec python3 /opt/go1/t3/walking_node.py --ros-args -p use_sim_time:=true
        ;;
    T4)
        source /opt/ros/humble/setup.bash
        exec python3 /opt/go1/t4/odometry_node.py --ros-args -p use_sim_time:=true
        ;;
    T5)
        source /opt/ros/humble/setup.bash
        exec python3 /opt/go1/t5/run_t5.py
        ;;
    *)
        printf '%s\n' 'Usage: /entrypoint.sh ping|T2|T3|T4|T5' >&2
        exit 2
        ;;
esac
