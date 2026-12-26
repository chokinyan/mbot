#!/usr/bin/env bash
# Compile tout le projet.
#   ./build.sh       compile
#   ./build.sh run   compile puis lance le robot (Ctrl+C pour arrêter)

# Pas de "set -u" : les setup.bash de ROS utilisent des variables non définies
set -eo pipefail

if [[ -n "${1:-}" && "$1" != "run" ]]; then
    echo "Usage : $0 [run]" >&2
    exit 1
fi

# Toujours travailler depuis la racine du projet, peu importe d'où on lance le script
cd "$(dirname "$(readlink -f "$0")")"

source /opt/ros/jazzy/setup.bash

colcon build --symlink-install \
    --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON -DCMAKE_BUILD_TYPE=RelWithDebInfo

if [[ "${1:-}" == "run" ]]; then
    source install/setup.bash
    # Réglages du robot : modifier ce fichier puis relancer
    exec ros2 run robot robot --ros-args --params-file src/robot/config/robot.yaml
fi
