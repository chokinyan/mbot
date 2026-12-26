#!/usr/bin/env bash
# Lance le rover au démarrage du Raspberry Pi, et le relance s'il plante.
#   sudo ./scripts/service_pi.sh             installe (compiler d'abord : ./build.sh)
#   sudo ./scripts/service_pi.sh --retirer   enlève
#   journalctl -u rover -f                   suivre les messages
#   sudo systemctl stop rover                arrêter, par exemple avant ./build.sh run
# ROS_DOMAIN_ID : 42 par défaut. Autre valeur : sudo ROS_DOMAIN_ID=7 ./scripts/service_pi.sh
set -euo pipefail

UNIT="${UNIT:-/etc/systemd/system/rover.service}"
ROOT="$(cd "$(dirname "$(readlink -f "$0")")/.." && pwd)"

if [[ "${1:-}" == "--retirer" ]]; then
    systemctl disable --now rover || true
    rm -f "$UNIT"
    systemctl daemon-reload
    echo "Service retiré."
    exit 0
fi
if [[ ! -x "$ROOT/install/robot/lib/robot/robot" ]]; then
    echo "Compiler d'abord, sans sudo : ./build.sh" >&2
    exit 1
fi
USER_NAME="${SUDO_USER:?lancer avec sudo depuis ton compte, pas en root}"

cat >"$UNIT" <<FIN
[Unit]
Description=Rover (ROS 2)
After=network.target
# Au plus 5 relances par minute, puis abandon
StartLimitIntervalSec=60
StartLimitBurst=5

[Service]
User=$USER_NAME
Environment=ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42}
ExecStart="$ROOT/scripts/lancer_rover.sh"
KillSignal=SIGINT
TimeoutStopSec=10
Restart=on-failure
RestartSec=2
# Code 2 : réglage faux dans robot.yaml. Relancer n'y changerait rien
RestartPreventExitStatus=2

[Install]
WantedBy=multi-user.target
FIN

if [[ "$UNIT" == /etc/systemd/system/rover.service ]]; then
    systemctl daemon-reload
    systemctl enable --now rover
    echo "Rover lancé, et relancé à chaque démarrage. Messages : journalctl -u rover -f"
fi
