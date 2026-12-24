#!/usr/bin/env bash
# Prépare le Raspberry Pi 4 (Ubuntu 24.04) pour le rover : I2C, port série, GPIO, droits.
#   sudo ./scripts/setup_pi.sh     puis redémarrer
# Peut être relancé sans risque. Originaux gardés en *.avant-rover.
set -euo pipefail

BOOT="${BOOT:-/boot/firmware}"
ETC="${ETC:-/etc}"
CONFIG="$BOOT/config.txt"
CMDLINE="$BOOT/cmdline.txt"

if [[ $EUID -ne 0 && "$BOOT" == /boot/firmware ]]; then
    echo "À lancer avec sudo." >&2
    exit 1
fi
if [[ ! -f "$CONFIG" || ! -f "$CMDLINE" ]]; then
    echo "$CONFIG introuvable : ce script est fait pour le Raspberry Pi." >&2
    exit 1
fi

for file in "$CONFIG" "$CMDLINE"; do
    [[ -f "$file.avant-rover" ]] || cp "$file" "$file.avant-rover"
done

# SPI0 occupe GPIO9 et GPIO10, qui servent à l'ultrason UL2 : il doit rester désactivé
sed -i -E \
    -e '/^# --- rover ---$/,/^# --- fin rover ---$/d' \
    -e 's/^[[:space:]]*(dtparam=spi=on.*|dtparam=i2c_arm.*|enable_uart=.*)$/#\1/' "$CONFIG"
cat >>"$CONFIG" <<'FIN'
# --- rover ---
[all]
dtparam=i2c_arm=on,i2c_arm_baudrate=400000
enable_uart=1
dtoverlay=disable-bt
# --- fin rover ---
FIN

# Pas de console sur le port série : il est réservé à l'Arduino Mega
sed -i -E 's/(^| )console=(serial0|ttyAMA0|ttyS0)(,[^ ]*)?/ /g; s/  +/ /g; s/^ //' "$CMDLINE"

mkdir -p "$ETC/modules-load.d" "$ETC/udev/rules.d"
echo i2c-dev >"$ETC/modules-load.d/rover.conf"
cat >"$ETC/udev/rules.d/99-rover.rules" <<'FIN'
SUBSYSTEM=="i2c-dev", GROUP="dialout", MODE="0660"
SUBSYSTEM=="gpio", KERNEL=="gpiochip*", GROUP="dialout", MODE="0660"
FIN

if [[ "$BOOT" == /boot/firmware ]]; then
    USER_NAME="${SUDO_USER:?lancer avec sudo depuis ton compte, pas en root}"
    usermod -aG dialout "$USER_NAME" # port série, lidar, I2C et GPIO
    apt-get install -y i2c-tools || echo "i2c-tools non installé (facultatif)" >&2
fi
echo "Terminé. Redémarre le Pi : sudo reboot"
