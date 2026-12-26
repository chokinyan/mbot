#!/usr/bin/env bash
# Compile tout le projet.
#   ./build.sh       compile
#   ./build.sh run   compile puis lance le robot (Ctrl+C pour arrêter)
#   ./build.sh carte lance la cartographie, dans un 2e terminal (doc/CARTOGRAPHIE.md)
#                    ./build.sh carte roues:=false   sans encodeurs
#   ./build.sh test  compile puis lance tous les tests (aucun matériel nécessaire)
#   ./build.sh doc   génère la documentation du code dans build/doxygen/html

# Pas de "set -u" : les setup.bash de ROS utilisent des variables non définies
set -eo pipefail

if [[ -n "${1:-}" && "$1" != "run" && "$1" != "carte" && "$1" != "doc" && "$1" != "test" ]]; then
    echo "Usage : $0 [run|carte|test|doc]" >&2
    exit 1
fi

# Toujours travailler depuis la racine du projet, peu importe d'où on lance le script
cd "$(dirname "$(readlink -f "$0")")"

# La documentation n'a pas besoin de ROS
if [[ "${1:-}" == "doc" ]]; then
    if ! command -v doxygen >/dev/null || ! command -v dot >/dev/null; then
        echo "Il manque des outils : sudo apt install doxygen graphviz" >&2
        exit 1
    fi
    mkdir -p build/doxygen
    doxygen doc/doxygen/Doxyfile
    echo "Documentation : $PWD/build/doxygen/html/index.html"
    exit 0
fi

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

# Autant de fichiers à la fois que de cœurs, mais 1,5 Go de mémoire chacun : au-delà, le Pi se bloque.
# Sans ça, colcon n'en compile souvent qu'un seul. Autre valeur : MAKEFLAGS=-j1 ./build.sh
JOBS=$(awk '/MemTotal/ {print int($2 / 1572864)}' /proc/meminfo)
((JOBS > $(nproc))) && JOBS=$(nproc)
((JOBS < 1)) && JOBS=1
export MAKEFLAGS="${MAKEFLAGS:--j$JOBS}"

# -g1 : assez pour savoir à quelle ligne un plantage a eu lieu, bien plus rapide que -g
colcon build --symlink-install --executor sequential \
    --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON -DCMAKE_BUILD_TYPE=RelWithDebInfo \
    "-DCMAKE_CXX_FLAGS_RELWITHDEBINFO=-O2 -g1 -DNDEBUG"

if [[ "${1:-}" == "test" ]]; then
    colcon test
    colcon test-result --verbose # échoue si un test a échoué
    exit 0
fi

if [[ "${1:-}" == "run" ]]; then
    exec ./scripts/lancer_rover.sh
fi
