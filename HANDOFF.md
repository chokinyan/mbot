# HANDOFF — Rover ROS 2 (passation à un agent développeur)

État relevé le **2026-12-24**. Destinataire : agent Claude Code reprenant le dépôt local `/home/choki/new_bot`.

> Ce fichier contient le câblage et des liens vers les documents de l'équipe. Le dépôt a un remote GitHub
> (`https://github.com/chokinyan/mbot.git`) : **ne pas le committer ni le pousser sans accord de l'utilisateur.**

Légende : ✅ vérifié (exécuté ou lu dans le code) · 📄 lu dans un document, non testé · ⚠ à vérifier / contradiction.

---

## 0. Règles de travail (à respecter avant tout)

1. **Langue : français**, simple, tutoiement. L'utilisateur écrit vite, avec des fautes : interpréter l'intention.
2. **L'utilisateur code lui-même le driver IMU BNO08x.** Sa demande : « j'aimerais coder tout ça moi-même » ; un code
   complet livré auparavant a été supprimé par lui. **Ne pas écrire ni modifier** `bno08.hpp` / `bno08.cpp` (ni
   l'intégration IMU) sans demande explicite. Rôle attendu : expliquer, relire, signaler les bugs, documenter.
3. **Travail en cours non commité** (§2) : ne rien écraser, annuler, reformater ou déplacer sans demander.
4. **Pas de commit ni de push sans demande.** Ne pas committer `.claude/` (worktree d'une autre session).
5. Ne pas arrêter de processus que l'on n'a pas lancé. Pas de données personnelles (e-mails) dans les fichiers ou requêtes externes.
6. Dire clairement ce qui est testé sur **capteur simulé** ou pas testé du tout : **rien n'a jamais tourné sur le vrai matériel**.
7. Style : `.clang-format` (LLVM, indent 4, 100 colonnes, `SortIncludes`), commentaires en français, C++17.
8. Le Drive « rover » est un dossier d'équipe (d'autres personnes en sont propriétaires) : lecture seule.

---

## 1. Le projet

Rover 6 roues type **rocker-bogie** (6 roues motrices, 4 coins directeurs), logiciel en **ROS 2 Jazzy, C++ (rclcpp)**.

Répartition matérielle prévue 📄 :

| Carte | Gère |
|---|---|
| **Raspberry Pi 4 (4 Go)**, Ubuntu + ROS 2 Jazzy | IMU GY-BNO08X (I2C), LIDAR YDLIDAR X4 (USB), 3 ultrasons HC-SR04 ⚠ (§8.4) |
| **Arduino Mega 2560** | 6 moteurs GA25-370 à encodeur (6 × BTS7960), 4 servos DS3225MG |
| Liaison | UART Pi ↔ Mega |

**Il n'existe aujourd'hui ni code Arduino, ni protocole série, ni node de liaison Pi ↔ Mega.**

---

## 2. État exact du dépôt

### 2.1 Git ✅
- Branche `main`, HEAD `beecba0` « Add YDLIDAR X4 usage guide and related documentation » (2026-12-18).
  Précédents : `eb66af3`, `4efba1d`, `c53c0f4`, `d2bfe0f`, `f573af7`, `9b0dca8` (« init mbot ros »).
- Worktree verrouillé `.claude/worktrees/bridge-cse_01YVLdziNevHLdQ7r4KViX4y` (branche `worktree-bridge-cse_01YVLdziNevHLdQ7r4KViX4y`,
  à `beecba0`), créé par une autre session. Ne pas y toucher.

### 2.2 Non commité ✅
| Changement | Fichiers |
|---|---|
| Modifiés (**code de l'utilisateur, en cours**) | `src/robot/CMakeLists.txt` (ajout de `src/sensor/bno08.cpp`), `src/robot/include/robot/sensor/bno08.hpp`, `src/robot/src/sensor/bno08.cpp` |
| Déplacés par l'utilisateur vers `doc/` (git voit « supprimés » + non suivis) | 6 `.md` (racine → `doc/`), 6 `.pdf` (`pdf/` → `doc/pdf/`) |
| Non suivis | `doc/`, `.claude/`, `HANDOFF.md` |

### 2.3 Compilation et exécution ✅ (copie du code courant, hors du dépôt, machine de dev x86_64, Ubuntu 24.04)
- `colcon build` : **réussit** (2 packages). 15 avertissements « unused » : 14 dans `bno08.cpp` (stubs), 1 dans `imu.cpp` (`canal`).
- Lancement : 7 nodes (`/main /imu /lidar /ultrason /encoder /speed /angular`) ; `/imu` à **50,002 Hz** (valeurs nulles) ;
  une publication sur `/motor_cmd` est reçue par `encoder`, `speed`, `angular`.
- `~/.bashrc` de la machine de dev exporte **`ROS_DOMAIN_ID=42`** (le Pi devra utiliser le même pour voir les topics).
- Si `ros2 topic list` paraît vide juste après le lancement : `ros2 topic list --no-daemon --spin-time 3`.

### 2.4 Commandes
```bash
cd /home/choki/new_bot && ./build.sh        # compile
cd /home/choki/new_bot && ./build.sh run    # compile puis lance (Ctrl+C pour arrêter)
ros2 topic echo /main                       # tout le trafic relayé
ros2 topic pub --once /motor_cmd std_msgs/msg/String "{data: avance}"
```
`build.sh` : `set -eo pipefail` (**pas** de `-u`, les `setup.bash` de ROS utilisent des variables non définies), source
`/opt/ros/jazzy/setup.bash`, puis `colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON -DCMAKE_BUILD_TYPE=RelWithDebInfo`.
`compile_commands.json` (racine) est un lien vers `build/robot/compile_commands.json` (clangd). Tâche VS Code équivalente dans
`.vscode/tasks.json` ; `cmake.sourceDirectory` = `src/robot`.

---

## 3. Arborescence

```
new_bot/
├── build.sh  .clang-format  .clangd  .gitignore (build/ install/ log/ compile_commands.json .cache/)  .vscode/
├── HANDOFF.md
├── doc/            DOC.md, CREER_UN_TYPE.md, ENVOYER_DONNEES.md, IMU_BNO08X.md, LIDAR_YDLIDAR_X4.md,
│                   "Doc ROS 2 C++ (rclcpp) — Jazzy.md", pdf/ (mêmes noms)
└── src/
    ├── robot/
    │   ├── CMakeLists.txt        bibliothèque robot_nodes (tous les nodes) + exécutable robot (main.cpp seul)
    │   ├── package.xml           deps : rclcpp, std_msgs, robot_interfaces
    │   ├── include/robot/node.hpp
    │   ├── include/robot/motor/{angular,encoder,speed}.hpp
    │   ├── include/robot/sensor/{bno08,imu,lidar,ultrason}.hpp
    │   └── src/{main.cpp, motor/{angular,encoder,speed}.cpp, sensor/{bno08,imu,lidar,ultrason}.cpp}
    └── robot_interfaces/         messages personnalisés
        └── msg/motor/{MotorState,Encoder}.msg   msg/sensor/{Imu,UltraSon}.msg
```
- Ajouter un `.cpp` → le déclarer dans `add_library(robot_nodes ...)`.
- Ajouter un `.msg` → le lister dans `rosidl_generate_interfaces` (`src/robot_interfaces/CMakeLists.txt`). Voir `doc/CREER_UN_TYPE.md`.
- Compilation : `-Wall -Wextra -Wpedantic`.

---

## 4. Architecture logicielle

**Un seul processus** (`ros2 run robot robot`), tous les nodes dans un **`SingleThreadedExecutor`**.
Conséquence directe : **toute I/O dans un callback doit être courte / non bloquante** (I2C, série), sinon tous les nodes s'arrêtent.

### 4.1 Nodes ✅
| Node | Classe | Publie | S'abonne | Contenu actuel |
|---|---|---|---|---|
| `main` | `rclcpp::Node` dans `main.cpp` | `motor`, `sensor`, `main` | relais (ci-dessous) | recopie |
| `imu` | `robot::sensor::ImuNode` | `imu` (`Imu`) 20 ms, SensorDataQoS, `frame_id="imu_link"` | — | valeurs non remplies |
| `lidar` | `robot::sensor::LidarNode` | `lidar` (`std_msgs/String`) 20 ms | — | chaîne vide |
| `ultrason` | `robot::sensor::UltrasonNode` | `ultrason` (`std_msgs/String`) 20 ms | — | chaîne vide |
| `speed` | `robot::motor::SpeedNode` | `speed` (`MotorState`) 20 ms | `motor_cmd` | `speed=0.5`, `ok=true` factices |
| `angular` | `robot::motor::AngularNode` | `angular` (`std_msgs/String`) 20 ms | `motor_cmd` | `"from angular"` |
| `encoder` | `robot::motor::EncoderNode` | rien (publisher en commentaire) | `motor_cmd` | log `reçu : …` |

### 4.2 Topics et relais (`main.cpp`) ✅
| Topic de sortie | Recopie |
|---|---|
| `/motor` | `speed`, `angular`, `encoder`, `motor_cmd` |
| `/sensor` | `imu`, `lidar`, `ultrason` |
| `/main` | tout ce qui précède + `hello` (aucun publisher dans le projet) |

- Chaque ligne relayée = `"<topic>: " + to_text(msg)`, en `std_msgs/String`, publisher profondeur 100 ; abonnements en `SensorDataQoS()`.
- `to_text()` est surchargé pour `std_msgs::msg::String`, `robot_interfaces::msg::MotorState`, `robot_interfaces::msg::Imu`.
- `relay_one<MsgT>()` (template) + `relay()` qui choisit le type **selon le nom du topic** (`if input == robot::SPEED_TOPIC … else if IMU_TOPIC … else String`).
  **Tout nouveau type de message exige une surcharge `to_text` et une branche `else if`**, sinon le relais s'abonne en `String` et ne reçoit rien.
- Commandes : `motor_cmd` (`std_msgs/String`, profondeur 10). **Aucun format de commande n'est défini.**

### 4.3 Noms partagés (`node.hpp`, namespace `robot`)
```cpp
inline constexpr int ULTRASON_NUMBERS = 3;                                   // pas encore utilisé
inline constexpr const char *MOTOR_CMD_TOPIC = "motor_cmd";
inline constexpr const char *SPEED_TOPIC = "speed";
inline constexpr std::array<const char *, 3> MOTOR_TOPICS{SPEED_TOPIC, "angular", "encoder"};
inline constexpr const char *IMU_TOPIC = "imu";
inline constexpr std::array<const char *, 3> SENSOR_TOPICS{IMU_TOPIC, "lidar", "ultrason"};
inline constexpr std::array<const char *, 4> ROTATABLE_MOTOR{"FL", "FR", "BL", "BR"};  // pas encore utilisé
inline constexpr std::array<const char *, 2> STABLE_MOTOR{"ML", "MR"};                 // pas encore utilisé
```
`"angular"`, `"encoder"`, `"lidar"`, `"ultrason"` sont encore écrits en dur dans leurs `.cpp`.

---

## 5. Modèles de données

### 5.1 Messages `robot_interfaces` ✅
| Type | Champs | Utilisé par |
|---|---|---|
| `msg/MotorState` | `std_msgs/Header header`, `int8 id_moteur`, `float32 speed`, `float32 angle`, `bool ok` | `SpeedNode`, relais |
| `msg/Imu` | `header`, `float64 roll`, `float64 pitch`, `float64 yaw`, `uint8 calibration` | `ImuNode`, relais |
| `msg/Encoder` | `header`, `int8 id_moteur`, `uint32 encoder`, `bool ok` | personne |
| `msg/UltraSon` | `header`, `uint32 distance` | personne |

- **Unités non fixées dans les `.msg`** (vitesse, angle, distance, roll/pitch/yaw). Le guide IMU propose **degrés** pour
  les angles et `calibration` = précision 0–3 : proposition, pas une décision confirmée par l'utilisateur.
  Rappel : la convention ROS (REP-103) est en radians.
- `id_moteur` : aucune correspondance numéro ↔ roue définie.
- `uint32 encoder` ne permet pas un compteur signé (marche arrière) : point à soulever.
- `Lidar.msg` **n'existe pas** ; le guide LIDAR propose `header`, `float32 angle_increment_deg`, `float32 scan_frequency_hz`,
  `float32[] ranges_m` (0 = pas de mesure).

### 5.2 Structures du driver IMU (code de l'utilisateur, `namespace bno`)
- `Packet{uint8_t channel, seq; std::vector<uint8_t> payload}`
- `Orientation{double qi,qj,qk,qw; double roll_deg,pitch_deg,yaw_deg; uint8_t accurary; double accurary_rad; int64_t offset_us; steady_clock::time_point received; bool valid}`
- `ProductId{uint8_t reset_cause, sw_major, sw_minor; uint32_t part_number, build; uint16_t patch}`
- `Stats{uint32_t packets, lost_packets, lost_reports, bad_reports, unknown_reports, bus_errors, resets}`
- `class Bno08x` — public : `begin(const char *dev, int address, uint32_t interval_us = 20000, uint8_t report = ID_ROTATION_VECTOR)`,
  `end()`, `isOpen()`, `poll()`, `take(Orientation&)`, `stale(double max_age_s)`, `queryProductId(ProductId&)`, `stats()`,
  `error()`, `sendPackages(channel, payload, n)`, `int readPacket(Packet&)`, `softReset()`, `enableReport(id, interval_us)`,
  `template pump(timeout_ms, done)` (déclaré, non défini), `drain(quiet_ms)`.
  Privé : `fail`, `handle`, `parseReports`, `onQuarternion(r, has_accuracy, reference_delta)` ; membres `fd_`, `report_`,
  `interval_us_`, `seq_out_[8]`, `seq_in_[8]`, `seq_in_ok_[8]`, `last_report_seq_`, `report_seq_ok_`, `running_`,
  `reset_complete_`, `needs_enable_`, `fresh_`, `got_product_`, `product`, `o_`, `stats_`, `error_`, `buf_`.
- Les orthographes `accurary`, `sendPackages`, `onQuarternion` sont celles de l'utilisateur : ne pas renommer d'office.

---

## 6. IMU GY-BNO08X

Référence complète : **`doc/IMU_BNO08X.md`** (§5 SHTP, §6 démarrage, §7 Set Feature, §8 rapports, §9 angles, §10 code de
référence `bno08x.hpp` + `ImuNode`, §11 calibration, §13 dépannage, §14 plan en 10 étapes).

### 6.1 État du code utilisateur ✅ (lu et, pour les angles, exécuté)
Écrit : `sendPackages()` (refuse n > 124), l'essentiel de `begin()` (open + `ioctl I2C_SLAVE`), `readPacket()`, `toEuler()`,
`isOpen()`, `stats()`, `error()`. **Tout le reste est en stub.** `ImuNode` n'utilise pas encore `Bno08x`.

| # | Problème | Détail |
|---|---|---|
| 1 | `toEuler` faux | Entrées (30,0,0)° → obtenu r=0, p=−30, y=30 ; (0,10,0) → 0,0,0 ; (0,0,45) → r=45 ; (30,10,45) → r=45, p=−14.31, y=36.16. Formules correctes en §6.3 (la ligne actuellement affectée à `roll` est la bonne formule de **yaw**) |
| 2 | `readPacket` retourne `-1` en cas de succès | dernier `return -1;` → doit signaler un succès (1 dans le guide ; 0 = rien à lire, −1 = erreur) |
| 3 | `reportLength` retourne toujours 0 | table en §6.2 |
| 4 | `inline` sur `reportLength`/`toEuler` dans le `.hpp`, définitions dans le `.cpp` | retirer `inline` (sinon inutilisables hors de `bno08.cpp`) |
| 5 | `ProductId::reset_cause` non initialisé | `uint8_t reset_cause, sw_major = 0, …` |
| 6 | `begin()` : pas de message d'erreur, `fd_` laissé ouvert si `ioctl` échoue ; `end()` vide | fuite de descripteur |
| 7 | `ID_TIMESTAMP_REBASE` (0xFA) commenté | nécessaire au parsing (§6.2) |
| 8 | ⚠ `ID_TURN_DETECT` et `ID_CIRCLE_DETECT` valent tous deux `0x22` | à vérifier dans le manuel SH-2 (non vérifié) |
| 9 | ⚠ Commentaires « peut aussi être F9 / FC / F1 » | d'après la connaissance du SH-2, non revérifié ici : ce sont les paires requête/réponse F9/F8, FE/FC (FD = Set Feature), F2/F1 |

`imu.cpp::initI2C()` (privé, jamais appelé) : `uint8_t len = ((byte[0] | byte[1]) << 8) & 0x7FFF;` vaut **toujours 0**
(correct : `uint16_t len = (byte[0] | (byte[1] << 8)) & 0x7FFF;`), pas de `close(file)` sur ce chemin, bus `/dev/i2c-0`
(sur le Pi : `/dev/i2c-1`). Destiné à être remplacé par `Bno08x`.

### 6.2 Protocole 📄
- I2C : adresse `0x4A` (ou `0x4B` selon la broche d'adresse), PS0 = PS1 = GND pour le mode I2C ⚠ (selon la carte), 3,3 V.
  Pi : `dtparam=i2c_arm=on`, `dtparam=i2c_arm_baudrate=400000` dans `/boot/firmware/config.txt`, groupe `i2c`, `i2cdetect -y 1`
  (avant de lancer le node, pas pendant).
- **SHTP** : en-tête 4 octets = longueur LE (masque `0x7FFF`, bit 15 = continuation, en-tête compris), canal, séquence
  (compteur par canal et par sens). Lecture : lire 4 octets, puis relire `longueur` octets (l'en-tête revient au début).
  Longueur 0 = rien ; > 1024 = erreur. Envoi en un seul `write`.
- Canaux : 0 commande, 1 exécutable, 2 contrôle, 3 rapports, 4 wake, 5 gyroRV.
- Démarrage : reset `05 00 01 00 01` (canal 1) → attendre contenu `01` sur canal 1 (« reset terminé ») ; message
  d'initialisation non demandé sur canal 2 (fiche p.43) ; vider ; ID produit `06 00 02 <seq> F9 00` → réponse `F8`
  16 octets (cause reset [1], majeur [2], mineur [3], part number [4..7], build [8..11], patch [12..13]).
- Set Feature (rotation vector, 20 000 µs) : `15 00 02 <seq> FD 05 00 00 00 20 4E 00 00 00 00 00 00 00 00 00 00`.
- **Après un reset inattendu, il faut réactiver les rapports** (`needs_enable_`).
- Canal 3 : `0xFB` base timestamp (5 octets, int32, unité 100 µs), `0xFA` rebase (5 octets), puis rapports avec mini
  en-tête `id, seq, status, delay` ; précision = `status & 0x03` ; délai = `((status & 0xFC) << 6) + delay` (×100 µs).
  `référence = −base` (0xFB), `référence += valeur` (0xFA), heure = réception + (référence + délai) × 100 µs.
- Longueurs totales : `0x01,0x02,0x03,0x04,0x06` = 10 · `0x05,0x09` = 14 · `0x07` = 16 · `0x08` = 12 · `0xFA,0xFB` = 5.
  ID inconnu → abandonner le reste du paquet.
- Rotation vector `0x05` : int16 LE à partir de l'octet 4 : **i, j, k, réel** (= x, y, z, w), Q14 (÷16384) ; précision
  Q12 en rad aux octets 12–13. Norme ≈ 1 sinon parsing faux.
- `0x05` = cap absolu mais sensible aux aimants des moteurs ; `0x08` (game) = cap relatif, insensible au magnétisme.
  Le choix n'est pas arrêté ; le code utilisateur part sur `0x05` par défaut.

### 6.3 Formules validées (w = réel)
```
roll  = atan2( 2(wx + yz), 1 − 2(x² + y²) )
pitch = asin ( clamp( 2(wy − xz), −1, 1 ) )
yaw   = atan2( 2(wz + xy), 1 − 2(y² + z²) )
```
Sources concordantes : Wikipedia (ZYX), bibliothèques SparkFun et Adafruit, fiche BNO080/085 v1.17 (ordre yaw-pitch-roll
p.21 ; positif = anti-horaire p.40 fig. 4-1 ; repère monde **X est, Y nord, Z haut** p.41-42, quaternion identité quand
aligné). Orientation de montage réglable : enregistrement FRS `0x2D3E` (p.41).
⚠ Le repère du rover (§9) est **X avant, Y gauche, Z haut** : le montage de l'IMU et le zéro du yaw sont à définir.

### 6.4 Non vérifié
PS0/PS1, adresses, temps de démarrage, fréquence I2C max : pas contrôlés dans la fiche (l'utilisateur a répondu
« pas besoin »). Le driver de référence du guide n'a tourné que sur **capteur simulé** (angles 30/10/45 retrouvés,
`/imu` à 50 Hz, scénarios rafale, perte, norme fausse, reset, silence).

---

## 7. LIDAR YDLIDAR X4 (rien d'implémenté) 📄
Référence : **`doc/LIDAR_YDLIDAR_X4.md`** (§4 port, §5 moteur, §6 commandes, §7 paquets, §8-9 assemblage, §10 intégration, §12 plan).
- USB via carte adaptateur, sur un **USB-A** du Pi (l'USB-C du Pi 4 = alimentation). Câble de données.
- **128000 bauds** : pas de constante `termios` → `termios2` + `BOTHER` (`<asm/termbits.h>` à la place de `<termios.h>`), 8N1,
  mode brut, `O_NONBLOCK`, `VMIN=VTIME=0`. Liaison chargée à ~85–90 % : lire souvent et tout vider.
- Commandes : `A5 60` scan, `A5 65` stop, `A5 80` reset, `A5 90` infos, `A5 92` santé.
- Paquet : `AA 55`, CT (bit 0 = début de tour), LSN, FSA (2), LSA (2), CS (2), puis LSN × 2 octets ; distance = S/4 mm ; portée 0,12–10 m.
- udev : `10c4:ea60` → `/dev/ydlidar`. Moteur : ⚠ peut nécessiter DTR (voir guide §5).
- Intégration : timer 5–10 ms pour lire, publication à chaque tour complet, `SensorDataQoS`, constante de topic dans `node.hpp`,
  surcharge `to_text` + branche dans `relay()`.
- Pilote officiel pour comparer : https://github.com/YDLIDAR/ydlidar_ros2_driver
- ⚠ Des documents mécaniques mentionnent un **LD19** (liste des pièces, visserie) alors que le code, « rover pins » et
  l'utilisateur disent **X4** : vérifier le support du mât.

---

## 8. Matériel et câblage 📄 (feuille Drive « rover pins », modifiée le 2026-12-23)

### 8.1 ⚠ Sécurité : à faire vérifier par l'équipe AVANT toute mise sous tension
1. La feuille met les fils **« moteur rouge » sur le 5 V de la Mega** et **« moteur blanc » sur GND** : **dangereux**.
   Les fils de puissance moteur vont sur **M+/M− du BTS7960**.
2. **Couleurs contradictoires.** Fiche moteur : 1 rouge Motor+, 2 noir Motor−, 3 vert GND encodeur, 4 bleu VCC encodeur,
   5 jaune signal A, 6 blanc signal B. « rover pins » : blanc = moteur, noir = GND encodeur, vert = signal 2.
   **Contrôler sur le moteur réel.**
3. GPIO du Pi en **3,3 V** : diviseur de tension sur Mega D16 → Pi RXD et sur chaque **Echo** des HC-SR04 (5 V).
4. Masse commune Pi / Mega / drivers (la feuille relie la masse driver à la batterie ; vérifier la liaison Pi ↔ Mega).

### 8.2 Arduino Mega
| Broches | Fonction |
|---|---|
| D2, D3, D18, D19, D20, D21 | encodeurs E1…E6 voie 1 (jaune, broches à interruption) |
| D23, D25, D27, D29, D31, D33 | encodeurs E1…E6 voie 2 (vert, entrées simples) |
| D4–D9 | « Driver moteur 1…6 PWM » |
| D34/D35, D36/D37, D38/D39, D40/D41, D42/D43, D44/D45 | drivers D1…D6 : RPWM / LPWM |
| D10–D13 | servos S1…S4 (signal PWM) |
| D16 (TX2) | → Pi GPIO15 / broche 10, **via diviseur** |
| D17 (RX2) | ← Pi GPIO14 / broche 8 |
| 5V / GND | encodeurs (bleu / noir), VCC logique des drivers |

- ⚠ **D34–D43 ne sont pas PWM** (PWM Mega : D2–D13, D44–D46). La vitesse n'est réglable que si D4–D9 vont sur
  **R_EN/L_EN** du BTS7960 (RPWM/LPWM servant au sens), sinon il faut recâbler. **Décision à faire prendre.**
- ⚠ La bibliothèque `Servo` utilise un timer matériel : vérifier son effet sur les PWM (surtout D44–D46).
- BTS7960 : entrées RPWM, LPWM, R_EN, L_EN (actives à l'état haut), R_IS/L_IS, VCC 5 V, GND ; puissance B+/B− 6–27 V, sorties M+/M− ; PWM ≤ 25 kHz.
- ⚠ Encodeurs : nombre d'impulsions par tour et rapport de réduction **inconnus** (nécessaires pour la vitesse).

### 8.3 Raspberry Pi 4
| GPIO / broche | Fonction |
|---|---|
| 2 / 3 (SDA1), 3 / 5 (SCL1) | IMU ; VCC sur 3V3 (broche 1 ou 17), GND |
| 14 / 8 (TXD) | → Mega D17 |
| 15 / 10 (RXD) | ← Mega D16 (diviseur) |
| 17 / 11 Trig, 27 / 13 Echo | ultrason 1 |
| 10 / 19 Trig, 9 / 21 Echo | ultrason 2 |
| 5 / 29 Trig, 6 / 31 Echo | ultrason 3 |
| 5V (broches 2, 4) | les 3 ultrasons |
| USB (« USB-C temporaire » sur la feuille) | LIDAR |

Pour l'UART sur le Pi : activer le port série et désactiver la console série (`/dev/serial0`).

### 8.4 ⚠ Contradiction ultrason arrière
« rover pins » : 3 ultrasons sur le **Pi**. `00_README_Rover_V3.md` : arrière sur la **Mega (Trig 48 / Echo 49)**, alimenté
par le convertisseur 5 V n°3, « à valider ». À trancher avant de coder `UltrasonNode` ou le firmware.

### 8.5 Alimentation
Entrée convertisseurs 18 V (batterie Makita + adaptateur), tension batterie vide 15 V. Pi : LM2596S 5,1 V. Mega : LM2577S 7,5 V sur Vin.
Servos : 4 × XL4015E1 18→5 V (dissipateur obligatoire ; DS3225MG 25 kg, 1,3 A nominal, 3 A crête). LIDAR + ultrasons :
LM2596S 5 V. Ventilateur : LM2577S 12 V. Moteurs : 12 V « à définir » (convertisseur 12 A, limite PWM à tester) ;
moteur 0,5 A nominal, 2 A crête, × 6. ⚠ La feuille de puissance a des `#VALUE!` (totaux et fusible non calculés ;
fiche fusible : 15 A, 24 V, 2,5 mm²). ⚠ D'autres documents citent XL6009 et BEC : liste d'alimentation à confirmer.

---

## 9. Mécanique utile au logiciel 📄 (V3 = version finale prévue)
- Repère rover : **X avant, Y gauche, Z haut**, origine au sol sous les pivots des balanciers.
- Roues Ø 100 × 30 ; plan des roues Y = ±228 (voie 456) ; X = +200, 0, −200 (empattement 400) ; largeur hors tout 500,
  longueur ≈ 600, hauteur ≈ 340 (haut du LIDAR). Caisse 320 × 178 × 110, plancher Z = 130. Masse 7,1 kg.
- Pivots de direction X = ±200, Y = ±170, Z = 50 : l'écart de 58 mm avec le plan de roue (déduit des cotes, à confirmer)
  compte dans la cinématique.
- Débattements : balanciers ±20°, bogies ±25°, **direction des coins ±30°**. Basculement : 61° latéral, 58°/57° avant/arrière.
- **Coins en miroir : avant droit et arrière gauche** (`FR`, `BL`) : le servo tourne en sens inverse, à gérer dans le code.
- Depuis le 18/12 : palonnier 15 mm, biellette 57 mm → **angle servo ≠ angle roue** (ex. +30° roue = +49° servo coin normal,
  +28° coin miroir). La table « Angle du servo en V3 » est dans le **document 01** (« Docs projet V2 »), **non trouvé** :
  le demander à l'utilisateur avant de coder la direction, convention de signe comprise.
- Facteur 0,91 sur la consigne des roues centrales : **uniquement** avec les roues RC du prototype.

---

## 10. Décisions validées (et appliquées)
1. Chaque node de commande (moteurs) s'abonne à `motor_cmd` ; les capteurs ne font que publier.
2. Relais d'observation dans `main.cpp` : `/motor`, `/sensor`, `/main` (ancien nom `/all`), avec préfixe de provenance.
3. Noms partagés en `inline constexpr` dans `robot/node.hpp`.
4. Messages personnalisés dans un **package séparé `robot_interfaces`**, rangés en `msg/motor/` et `msg/sensor/`.
5. `speed` publie `MotorState` ; `imu` publie `Imu`. Le reste est encore en `std_msgs/String` (transitoire).
6. Nom unique par node.
7. `build.sh` comme point d'entrée unique (compiler / lancer).
8. IMU : I2C sans bibliothèque externe, protocole SHTP écrit à la main, formules ZYX (§6.3).
9. Documentation en Markdown **et PDF** dans `doc/`.

## 11. Pistes rejetées (et pourquoi)
| Piste | Pourquoi |
|---|---|
| Tout en `std_msgs/String` | demande initiale, remplacée peu à peu : l'utilisateur a voulu ses propres types de données |
| `static` pour les constantes dans un `.hpp` | chaque `.cpp` en aurait sa copie → `inline constexpr` |
| Relayer les sorties moteurs vers `motor_cmd` | les moteurs recevraient leurs propres messages |
| `class test : public std_msgs::msg::String` | cassait la compilation ; retirée à la demande de l'utilisateur |
| Plusieurs nodes nommés `sensor` / `motor` | noms en double, remplacés par des noms uniques |
| Formules de `euler.c` (Ceva) | ordre ZXY et signe du yaw inversé ; contredisent Wikipedia et la fiche (§6.3). Ne pas les réintroduire |
| Fournir un driver IMU complet dans `src/` | l'utilisateur veut le coder lui-même (le code de référence reste dans le guide) |

---

## 12. Prochaines étapes, dans l'ordre

**0. Prise en main.** Lire ce fichier, `git status`, **relire `bno08.cpp`/`.hpp`** (ils évoluent), `./build.sh`. Proposer à
l'utilisateur de committer son travail en cours avant toute modification.

**1. Sécurité matérielle** (équipe, avant mise sous tension) : les 4 points de §8.1.
*Fini quand :* « rover pins » est corrigée et les couleurs contrôlées sur un moteur.

**2. Driver IMU (par l'utilisateur, l'agent relit).**
   1. `toEuler` (§6.3) — *critère :* (30,10,45)° retrouvé.
   2. `reportLength`, retour de `readPacket`, retrait des `inline`, `reset_cause`.
   3. `begin` (erreurs, fermeture), `end`.
   4. `softReset` + `drain` + `pump` → *critère :* paquet canal 1 `01`.
   5. `queryProductId` → *critère :* réponse `F8`.
   6. `enableReport` → *critère :* paquets canal 3.
   7. `handle`, `parseReports`, `onQuarternion` → *critère :* norme ≈ 1.
   8. `poll`, `take`, `stale`, réactivation après reset.
   9. Brancher dans `ImuNode` (supprimer `initI2C`, paramètres `i2c_device` = `/dev/i2c-1`, `i2c_address`), fixer les unités.
   *Fini quand :* `ros2 topic echo /imu` suit les mouvements du vrai capteur, et survit à un débranchement.

**3. Définir le protocole série Pi ↔ Mega** (avec l'utilisateur, rien n'est décidé) : débit, trames, somme de contrôle ;
commandes (vitesse par roue, angle des 4 coins, arrêt) ; retours (compteurs signés, état) ; **arrêt automatique des moteurs
sans commande reçue** (recommandation) ; format de `motor_cmd` (un type dédié remplacerait la `String`).

**4. Trancher** : câblage PWM des BTS7960 (§8.2), placement des ultrasons (§8.4), numérotation `id_moteur` ↔ `FL/FR/ML/MR/BL/BR`, unités des messages.

**5. Firmware Arduino** (n'existe pas ; choisir son emplacement dans le dépôt) : un moteur roues en l'air → encodeurs → 6 moteurs → 4 servos → UART → arrêt de sécurité.

**6. Node de liaison côté Pi** : `speed` / `encoder` / `angular` deviennent réels (`MotorState`, `Encoder`).

**7. Direction** : obtenir le document 01, table angle roue → servo, coins en miroir, puis cinématique.

**8. LIDAR X4** (guide §12, 12 étapes) : indépendant des étapes 3–7, faisable dès que le capteur est disponible.

**9. Ultrasons** : `UltrasonNode` publie `UltraSon` (surcharge `to_text` + branche `relay`).

**10. Nettoyage** (à proposer, pas à faire d'office) :
   - liens `](src/...)` cassés dans `doc/*.md` depuis le déplacement (→ `../src/...`) ;
   - `doc/DOC.md` périmé : montre un champ `encoder` dans `MotorState` et dit que `Encoder.msg`/`UltraSon.msg` ne sont pas compilés ;
   - les PDF sont générés par un script hors dépôt : ils ne se mettent pas à jour seuls ;
   - `package.xml` : mainteneur `choki@example.com` factice ;
   - topics écrits en dur → constantes.

---

## 13. Sources
- **Guides du projet** : `doc/`.
- **Dossier Drive « rover »** : https://drive.google.com/drive/folders/12htZaugHfnyVBIXnk7rcjV7NgktelNAS
  — feuille « rover pins » (`1dsO7aziMz_8aj-GrgNbgvPgd8N0Pv3MaBaMmIEPi3sQ`), `00_README_Rover_V3.md`
  (`1IWZ6KKQC4aUTYKj3FY2D2q62K3fz9VHk`), `09_V3_roues_rapprochees.md` (`1wmqEbx6e2I_zz1H2raoIeCx_grA2MUDl`),
  « Feuille de calcul Puissance.xlsx » (`1hu_mSmj6UCWp8wZHh37YtNPUJfaIw0q3`), fiche moteur (`1SGYw-rmRV1S6W7fN11XEJt0sv7SwvXpM`),
  fiche BTS7960, fiches Pi / Mega / HC-SR04 / X4 / IMU / convertisseurs, fichiers 3MF.
  Manquants : documents 01 à 08 de « Docs projet V2 » (01 = direction, 07 = journal des décisions).
- **Discussion partagée** donnée par l'utilisateur (non lisible par récupération web) :
  https://claude.ai/share/54a14c7f-76a4-42b9-b638-9fb86901c79a — lui demander les passages utiles.
- **Fiche BNO080/085** : https://www.ceva-ip.com/wp-content/uploads/BNO080_085-Datasheet.pdf
- **Mémoire de l'agent** : `~/.claude/projects/-home-choki-new-bot/memory/`.

Non lu : images, fichiers 3D, la plupart des fiches techniques PDF, « Composant rover.xlsx ».
