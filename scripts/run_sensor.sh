#!/bin/bash

source /opt/ros/jazzy/setup.bash
workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$workspace/install/setup.bash"

exec ros2 run mobility_sensor "$@"
