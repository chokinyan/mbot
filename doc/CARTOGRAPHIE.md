# Cartographie

Le rover dessine une carte 2D vue de dessus, avec les murs et les obstacles, pendant qu'on le conduit.

## 1. Le principe

Pour poser un mur sur la carte, il faut savoir où est le rover. Pour savoir où est le rover, il faut
une carte. Faire les deux à la fois s'appelle le **SLAM**. Deux informations se complètent :

- **L'odométrie** : les roues donnent la distance, l'IMU donne le cap. C'est fluide, mais les roues
  glissent et l'erreur grandit avec le temps.
- **Le lidar** : chaque tour est comparé à la carte déjà faite, ce qui corrige l'odométrie. Quand le
  rover repasse à un endroit connu, toute la carte est recalée (« fermeture de boucle »).

On utilise **slam_toolbox**, l'outil de cartographie le plus courant de ROS 2. L'écrire nous-mêmes
serait un projet à part entière.

```
robot (nos types)              robot_mapping                      slam_toolbox
/lidar ───────────────┐
/imu   ───────────────┼─► mapping_bridge ──/scan───────────────► compare et corrige ──► /map
/motor (encodeurs) ───┘                  ──odom → base_link────►
```

slam_toolbox n'accepte que les types standards de ROS. `mapping_bridge` fait la traduction, et ces types
restent dans le package `robot_mapping` : le reste du projet garde les nôtres.

Seules les **roues du milieu** (ID 2 et 5) comptent pour l'odométrie, car elles ne braquent pas.
Si l'IMU se tait, le cap est calculé avec l'écart entre ces deux roues.

## 2. Installation (une seule fois, sur le Pi)

```bash
sudo apt update
sudo apt install --no-install-recommends ros-jazzy-slam-toolbox ros-jazzy-nav2-map-server ros-jazzy-foxglove-bridge
./build.sh
```

## 3. Faire une carte

Terminal 1, le rover :
```bash
./build.sh run
```

Terminal 2, la cartographie :
```bash
./build.sh carte                  # le Mega marche et renvoie les encodeurs
./build.sh carte roues:=false     # sans le Mega : pousser le rover à la main
```

`roues:=false` permet d'essayer **dès maintenant**, avec seulement le lidar et l'IMU. C'est moins précis,
et chaque tour s'ajoute même à l'arrêt : à garder pour des essais de quelques minutes.

Terminal 3, conduire puis enregistrer :
```bash
ros2 topic pub -r 10 /debug_cmd robot_interfaces/msg/DriveCmd "{v: 0.15, omega: 0.0}"
./scripts/sauver_carte.sh salon   # crée cartes/salon.png, pendant que la cartographie tourne
```

Pour une bonne carte :
- rouler lentement (0,15 m/s) et tourner doucement ;
- finir en repassant par le point de départ, pour la fermeture de boucle ;
- éviter les gens qui marchent autour du rover.

## 4. Voir la carte en direct

Depuis un Mac ou un PC, avec l'application **Foxglove**. Sur le Pi :
```bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch foxglove_bridge foxglove_bridge_launch.xml
```
Dans Foxglove : *Open connection*, puis `ws://ADRESSE_DU_PI:8765`. Ajouter un panneau **3D**, choisir le
repère `map`, afficher `/map` et `/scan`. Cette connexion n'a pas de mot de passe : la réserver au réseau
local.

Sur l'image : blanc = libre, noir = obstacle, gris = pas encore vu. Une case fait 5 cm.

## 5. Réglages

Dans `src/robot_mapping/config/cartographie.yaml` :

| Paramètre | Rôle |
|---|---|
| `max_tilt_deg` | au-delà, le tour est ignoré (rover penché) |
| `resolution` | taille d'une case ; plus petit = plus fin mais plus lourd |

Dans `src/robot/config/robot.yaml`, section `/lidar` : `x`, `y` et `z`, la position du lidar par rapport au centre du
rover, **à vérifier** ; `angle_offset_deg` si le lidar n'est pas tourné vers l'avant. Section `/imu` :
`magnetometer: false`, car près des moteurs le magnétomètre peut faire sauter le cap.

## 6. Limites

- **Carte à une seule hauteur**, celle du lidar (environ 35 cm). Ce qui est plus bas ou plus haut, comme
  une marche ou un plateau de table, n'y est pas. Les ultrasons ne sont pas sur la carte.
- Portée du X4 : 10 m. Les vitres, les miroirs et le noir brillant sont mal vus.
- Terrain plat : sur une pente, les tours pris de travers sont ignorés.
- Un long couloir vide se ressemble partout : la carte peut s'y raccourcir.
- Le rover ne se conduit pas seul. L'exploration automatique serait l'étape suivante, avec Nav2.

## 7. En cas de problème

| Symptôme | À vérifier |
|---|---|
| Pas de `/map` | `ros2 topic hz /lidar`, puis `/scan`, puis `ros2 run tf2_ros tf2_echo odom base_link` |
| « Rover porté : carte en pause » | normal quand on le soulève ; sinon voir [FONCTIONS_IMU.md](FONCTIONS_IMU.md) |
| « Pas d'encodeurs » | le Mega ne répond pas : relancer avec `roues:=false` |
| « Rover penché » alors qu'il est à plat | l'IMU n'est pas montée à plat : `ros2 topic echo /imu` |
| Murs en double quand il tourne | `x` et `angle_offset_deg` du lidar, ou rotation trop rapide |
| Carte en miroir | sens du lidar : un objet à gauche doit apparaître vers l'indice 90 de `/lidar` |
| Les murs s'étirent | la vitesse renvoyée par le Mega est fausse : comparer 2 m réels à `/odom` |

## 8. Ce qui a été essayé

En **simulation** seulement : pièce de 8 × 6 m avec des meubles, bruit sur le lidar et l'IMU, 6 % d'erreur
sur les roues, environ 50 s de trajet, vrai slam_toolbox.

| | Avec encodeurs | Sans (`roues:=false`) |
|---|---|---|
| Écart des murs dessinés (médiane) | 3,9 cm | 3,6 cm |
| Murs retrouvés | 90 % | 90 % |
| Erreur de position, au pire | 5 cm | 25 cm |
| Erreur au pire sans la correction du lidar | 31 cm | sans objet |

Les murs non retrouvés sont surtout les faces de meubles que le rover n'a jamais vues.

![Cartes obtenues : avec encodeurs à gauche, sans à droite](images/carte_simulation.png)

Essai de la chaîne entière sur le serveur de développement : le vrai programme, avec un Mega, un lidar et
une IMU simulés, conduit par `/debug_cmd`. Murs à 2,6 cm (médiane), position à 6 cm au pire, carte
enregistrée et visible par Foxglove.

**À faire sur le vrai rover** : mesurer la position du lidar, vérifier le sens du lidar et la vitesse du Mega,
et surveiller la charge du Pi (`top`).
