# mbot : le rover, côté Raspberry Pi

ROS 2 Jazzy, C++. Le programme de l'Arduino Mega n'est pas dans ce dépôt.

```bash
./build.sh          # compiler
./build.sh run      # compiler et lancer le rover
./build.sh carte    # cartographier, dans un 2e terminal
./build.sh test     # compiler et lancer les tests, sans matériel
./build.sh doc      # documentation du code, à ouvrir dans un navigateur
```

| Dossier | Contenu |
|---|---|
| `src/robot/` | les nœuds et les drivers ; réglages dans `config/robot.yaml` |
| `src/robot_common/` | lecture vérifiée des réglages, pour tous les paquets |
| `src/robot_interfaces/` | nos types de messages |
| `src/robot_mapping/` | la cartographie |
| `scripts/` | préparation du Pi, démarrage automatique, sauvegarde d'une carte, mise en forme |
| `.github/` | vérification automatique à chaque push |
| `doc/` | toute la documentation (versions PDF des guides dans `doc/pdf/`) |

## Documentation

**Le code** : `./build.sh doc`, puis ouvrir `build/doxygen/html/index.html`. Sans écran sur la machine :
`python3 -m http.server -d build/doxygen/html 8000`, puis `http://<adresse de la machine>:8000`.

**À jour, pour utiliser le rover**
- [Mise en route](doc/MISE_EN_ROUTE.md) : préparer le Pi, topics, conduite, échanges avec le Mega
- [Fonctions de l'IMU](doc/FONCTIONS_IMU.md) : porté, renversé, secoué, tapé... et calibration
- [Cartographie](doc/CARTOGRAPHIE.md) : faire une carte, comment ça marche, réglages
- [Modifier le projet](doc/CONTRIBUER.md) : règles, tests, ajouter un capteur ou un réglage

**Guides pour comprendre** (écrits avant le code actuel : certains extraits, comme le relais de `main.cpp`,
ont changé depuis)
- [Le projet de zéro](doc/DOC.md)
- [Créer un type de message](doc/CREER_UN_TYPE.md)
- [Envoyer des données](doc/ENVOYER_DONNEES.md)
- [IMU BNO08x](doc/IMU_BNO08X.md)
- [Lidar YDLIDAR X4](doc/LIDAR_YDLIDAR_X4.md)
- [ROS 2 en C++](<doc/Doc ROS 2 C++ (rclcpp) — Jazzy.md>)

## Licence

MIT, voir [LICENSE](LICENSE).
