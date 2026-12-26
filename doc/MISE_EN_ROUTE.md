# Mise en route du rover (Raspberry Pi)

## 1. Préparer le Pi (une seule fois)

```bash
sudo ./scripts/setup_pi.sh     # I2C, port série, GPIO, droits ; coupe le Bluetooth et le SPI
sudo reboot
./build.sh run         # compile et lance tout
```

Un capteur absent n'arrête rien : le programme l'écrit et réessaie.
Tous les réglages (broches, ports, adresse de l'IMU) sont dans `src/robot/config/robot.yaml`.
Un réglage impossible arrête le programme au démarrage, avec une explication. Un nom mal écrit est signalé en
rouge et ignoré.

**Lancer le rover tout seul au démarrage du Pi** (facultatif, à faire une fois que tout marche) :

```bash
sudo ./scripts/service_pi.sh             # installe ; relancé aussi après un plantage
journalctl -u rover -f                   # voir les messages
sudo systemctl stop rover                # arrêter, toujours avant un ./build.sh run
sudo ./scripts/service_pi.sh --retirer   # enlever
```

## 2. Nœuds et topics

```
imu ──/imu──┐
lidar ─/lidar┼─► sensor ──/sensor──► main ──/motor_cmd──► motor ──/speed────► speed ───┐
ul ───/ul───┘                       ▲   ▲                 │ ▲  └──/angular──► angular ─┼─► Mega
                         /debug_cmd ┘   └─────/motor──────┘ └───/encoder──── encoder ◄─┘
```

| Topic | Type | Contenu |
|---|---|---|
| `/debug_cmd` | `DriveCmd` | **tes ordres** : `v` (m/s), `omega` (rad/s, + = gauche) |
| `/debug` | `String` | tout le trafic en texte |
| `/main` | `RoverState` | qui répond (imu, lidar, ul, mega), porté ou renversé, ordre en cours |
| `/sensor` | `Sensors` | résumé des capteurs |
| `/motor` | `Motors` | état des 6 roues |
| `/speed`, `/angular` | `MotorState` | consigne d'une roue (m/s, degrés) |
| `/encoder` | `Encoder` | mesure d'une roue |
| `/imu`, `/lidar`, `/ul` | `Imu`, `Lidar`, `UltraSon` | mesures brutes |
| `/imu_motion`, `/imu_event` | `ImuMotion`, `ImuEvent` | mouvement et détections, voir [FONCTIONS_IMU.md](FONCTIONS_IMU.md) |

ID des moteurs : 1 avant droite, 2 milieu droite, 3 arrière droite, 4 avant gauche, 5 milieu gauche,
6 arrière gauche.
Les roues du milieu (2 et 5) n'ont pas de servo : elles avancent et reculent seulement.

```bash
ros2 topic echo /main                    # état général
ros2 topic echo /debug                   # tout
ros2 topic pub -r 10 /debug_cmd robot_interfaces/msg/DriveCmd "{v: 0.1, omega: 0.0}"
```

L'ordre doit être répété : 0,5 s sans ordre et le rover s'arrête. Il ne sait pas tourner sur place
(braquage de 30° au plus, rayon de virage de 0,52 m au moins).

**Porté ou renversé, le rover ignore les ordres** jusqu'à 2 s d'immobilité (`stop_if_lifted` dans `robot.yaml`).

**Devant un obstacle, le rover ralentit puis s'arrête** à 25 cm de ses roues (`stop_distance`), en avant comme en
arrière. `/main` donne `blocked` et `free_m`, la distance libre.

- Seuls comptent les obstacles sur sa trajectoire, virage compris : il peut longer un mur.
- Une fois arrêté, il peut repartir dans l'autre sens.
- Le lidar, en haut, ne voit pas ce qui est bas : UL1 (avant gauche), UL2 (avant droite) et UL3 (arrière) s'en chargent.
- **Sans aucun capteur du côté où il roule, il n'avance pas.** Pour essayer les moteurs seuls, mettre
  `stop_at_obstacle: false` dans `robot.yaml`. Même réglage pour lui faire franchir une petite marche.

**Le lidar est trouvé tout seul**, quel que soit son nom (`ttyUSB0`, `ttyUSB1`...), grâce à l'identifiant de sa puce USB.
S'il n'est pas trouvé alors que `lsusb` le montre, écrire son port dans `robot.yaml` (`/lidar`, `port`).

## 3. Ce que l'Arduino Mega doit faire

Le format des trames est dans `src/robot/include/robot/driver/mega_protocol.h`, à inclure tel quel dans
le programme du Mega (`Serial2`, 115200 bauds).

- Lire `MegaCmd` (20 fois par seconde), renvoyer `MegaState` 20 à 50 fois par seconde.
- **Couper les 6 moteurs après 500 ms sans trame valide, ou si `MEGA_CMD_ENABLE` est à 0.**
- Régler la vitesse de chaque roue et inverser le signe des moteurs montés en miroir.
- Convertir l'angle de la roue en angle du servo (biellette, coins miroir : ID 1 et 6).

## 4. À vérifier sur le vrai rover

- Pont diviseur sur les 3 Echo et sur GPIO15 (3,3 V maximum) **avant** de brancher.
- `servo_ids` : quelle roue chaque servo S1 à S4 braque (le tableau de brochage ne le dit pas).
- Arrêt devant un obstacle, roues en l'air : une main devant UL1, puis UL2, puis UL3, et regarder `/main` et `/ul`.
- Sol dégagé devant lui, `/ul` ne doit rien voir. Sinon les ultrasons entendent le sol, et le rover s'arrêtera pour rien.
- Premiers essais roues en l'air.
