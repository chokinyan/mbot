#!/usr/bin/env bash
# Enregistre la carte en cours dans cartes/<nom> (la cartographie doit tourner).
#   ./scripts/sauver_carte.sh salon
#   cartes/salon.png + .yaml          l'image, et son échelle
#   cartes/salon.posegraph + .data    pour recharger la carte dans slam_toolbox
set -eo pipefail # pas de "-u" : voir build.sh

NAME="${1:-carte_$(date +%Y-%m-%d_%Hh%M)}"
if [[ ! "$NAME" =~ ^[A-Za-z0-9_-]+$ ]]; then
    echo "Nom de carte : lettres, chiffres, - et _ seulement" >&2
    exit 1
fi
cd "$(dirname "$(readlink -f "$0")")/.."
source /opt/ros/jazzy/setup.bash
if [[ -e "cartes/$NAME.yaml" ]]; then
    echo "cartes/$NAME existe déjà, choisis un autre nom" >&2
    exit 1
fi
mkdir -p cartes

# La carte n'est publiée que toutes les 3 s : les 2 s d'attente par défaut échouent parfois
if ! ros2 run nav2_map_server map_saver_cli -f "$PWD/cartes/$NAME" --fmt png \
    --ros-args -p save_map_timeout:=10.0; then
    echo "Aucune carte reçue : la cartographie tourne-t-elle (./build.sh carte) ?" >&2
    exit 1
fi
timeout 30 ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
    "{filename: '$PWD/cartes/$NAME'}" >/dev/null
[[ -f "cartes/$NAME.posegraph" ]] || { echo "cartes/$NAME.posegraph non créé" >&2; exit 1; }
echo "Carte enregistrée : cartes/$NAME.png"
