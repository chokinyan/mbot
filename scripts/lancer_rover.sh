#!/usr/bin/env bash
# Lance le rover déjà compilé. Utilisé par ./build.sh run et par le service rover.
set -eo pipefail # pas de "-u" : les setup.bash de ROS utilisent des variables non définies
cd "$(dirname "$(readlink -f "$0")")/.."
source /opt/ros/jazzy/setup.bash
source install/setup.bash
# exec : les signaux et le code de sortie sont ceux du programme lui-même
exec install/robot/lib/robot/robot --ros-args \
    --params-file install/robot/share/robot/config/robot.yaml
