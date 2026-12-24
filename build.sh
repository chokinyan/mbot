#!/usr/bin/env bash
# Compile tout le projet.
#   ./build.sh       compile
#   ./build.sh run   compile puis lance le robot (Ctrl+C pour arrêter)
#   ./build.sh carte lance la cartographie, dans un 2e terminal (doc/CARTOGRAPHIE.md)
#                    ./build.sh carte roues:=false   sans encodeurs

# Pas de "set -u" : les setup.bash de ROS utilisent des variables non définies
set -eo pipefail

if [[ -n "${1:-}" && "$1" != "run" && "$1" != "carte" ]]; then
    echo "Usage : $0 [run|carte]" >&2
    exit 1
fi

# Toujours travailler depuis la racine du projet, peu importe d'où on lance le script
cd "$(dirname "$(readlink -f "$0")")"

source /opt/ros/jazzy/setup.bash

# La cartographie s'ajoute au robot qui tourne : ne pas recompiler sous ses pieds
if [[ "${1:-}" == "carte" ]]; then
    if [[ ! -d install/robot_mapping ]]; then
        echo "Compiler d'abord : ./build.sh" >&2
        exit 1
    fi
    source install/setup.bash
    if ! ros2 pkg prefix slam_toolbox >/dev/null 2>&1; then
        echo "slam_toolbox n'est pas installé : voir doc/CARTOGRAPHIE.md, section 2" >&2
        exit 1
    fi
    exec ros2 launch robot_mapping cartographie.launch.py "${@:2}"
fi

colcon build --symlink-install \
    --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON -DCMAKE_BUILD_TYPE=RelWithDebInfo

if [[ "${1:-}" == "run" ]]; then
    source install/setup.bash
    exec ros2 run robot robot --ros-args --params-file install/robot/share/robot/config/robot.yaml
fi
