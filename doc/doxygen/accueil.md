# Le code du rover {#mainpage}

Le programme du Raspberry Pi : il lit les capteurs, reçoit les ordres et commande les roues à travers
l'Arduino Mega. Cette documentation est générée depuis les commentaires du code par `./build.sh doc`.

## Par où commencer

Dans cet ordre, du plus simple au plus technique :

1. main.cpp : tous les nœuds sont créés ici.
2. node.hpp : les noms des topics.
3. robot::RoverNode : le nœud qui décide. Lis surtout sa fonction `update()`.
4. robot::motor::MotorNode, puis kinematics.hpp : d'un ordre à la vitesse de chaque roue.
5. robot::driver::Worker, puis robot::sensor::ImuNode : un capteur, son thread, sa reconnexion. Le lidar est
   construit pareil.
6. robot::driver::Bno08x : le dialogue avec la puce, octet par octet. Le plus long, à garder pour la fin.

Sur chaque page, clique sur un nom pour aller à sa définition. Sous chaque fonction, un schéma montre qui
l'appelle et ce qu'elle appelle.

## Qui parle à qui

Chaque boîte est un nœud, chaque flèche un topic. Les boîtes sont cliquables.

@dot
digraph rover {
    rankdir=LR; bgcolor=transparent;
    node [shape=box, style="rounded,filled", fillcolor="#dbe9f6", fontname=Helvetica, fontsize=11];
    edge [fontname=Helvetica, fontsize=9, color="#6b7a89", fontcolor="#6b7a89"];
    toi  [label="tes ordres", fillcolor="#f4e3c1"];
    mega [label="Arduino Mega", fillcolor="#f4e3c1"];
    imu [URL="@ref robot::sensor::ImuNode"]; lidar [URL="@ref robot::sensor::LidarNode"];
    ul [URL="@ref robot::sensor::UltrasonNode"]; sensor [URL="@ref robot::sensor::SensorNode"];
    main [URL="@ref robot::RoverNode", fillcolor="#bfe3c6"]; motor [URL="@ref robot::motor::MotorNode"];
    speed [URL="@ref robot::motor::SpeedNode"]; angular [URL="@ref robot::motor::AngularNode"];
    encoder [URL="@ref robot::motor::EncoderNode"];
    imu -> sensor [label="imu, imu_motion"]; lidar -> sensor [label="lidar"]; ul -> sensor [label="ul"];
    sensor -> main [label="sensor"]; toi -> main [label="debug_cmd"];
    main -> motor [label="motor_cmd"]; motor -> main [label="motor", constraint=false];
    motor -> speed [label="speed"]; motor -> angular [label="angular"];
    motor -> encoder [label="encoder", dir=back];
    speed -> mega; angular -> mega; encoder -> mega [dir=back];
}
@enddot

À part : robot::DebugNode recopie tout en texte, et `mapping_bridge` alimente la cartographie.

## Les couches

| Couche | Où | Rôle |
|---|---|---|
| Messages | robot_interfaces::msg | ce que les nœuds s'envoient |
| Nœuds | robot, robot::sensor, robot::motor | topics et paramètres ROS, aucune lecture directe du matériel |
| Outils communs | robot_common, robot::Latest, timing.hpp | réglages vérifiés, âge des valeurs, délais |
| Drivers | robot::driver | le matériel, sans ROS : utilisables et testables seuls |
| Calculs | robot::LiftDetector, robot::ObstacleGuard, kinematics.hpp, robot_mapping::Odometry | ni ROS ni matériel |

## Les threads

Tous les nœuds partagent **un seul** thread, celui de l'exécuteur : leurs fonctions passent l'une après l'autre.
Une fonction qui attend bloquerait tout le rover. Donc chaque matériel lent a son propre thread :

| Thread | Classe | Pourquoi |
|---|---|---|
| IMU | robot::sensor::ImuNode | l'I2C peut attendre |
| Lidar | robot::sensor::LidarNode | le flux série doit être vidé en continu |
| Ultrasons | robot::sensor::UltrasonNode | il faut attendre l'écho |
| Mega | robot::driver::MegaLink | envoi régulier, même si le reste est occupé |

Tous passent par robot::driver::Worker, qui ouvre l'appareil, appelle `step()` en boucle et rouvre après une
panne. Une erreur dans un de ces threads compte comme une panne de l'appareil : le rover continue sans lui.

## Ce qui arrête le rover

| Que se passe-t-il | Qui réagit | Après |
|---|---|---|
| plus d'ordre sur `debug_cmd` | robot::RoverNode | 0,5 s |
| rover renversé | robot::LiftDetector | 0,3 s |
| obstacle sur la trajectoire | robot::ObstacleGuard | ralentit, puis arrêt à 25 cm |
| plus aucun capteur du côté où il roule | robot::RoverNode | 1 s |
| `main` ne parle plus à `motor` | robot::motor::MotorNode | 0,5 s |
| consigne de vitesse d'une roue non répétée | robot::driver::MegaLink | 0,3 s |
| le Pi ne parle plus au Mega | le programme du Mega (#MEGA_TIMEOUT_MS) | 0,5 s |

## Conventions

- Repère : x vers l'avant, y vers la gauche. Angles positifs vers la **gauche**.
- L'unité est dans le nom quand il y a un doute : `_deg`, `_mm`, `_m`, `_us`.
- Un nom qui finit par `_` est une variable membre d'une classe.
- Les délais entre nœuds sont tous dans timing.hpp. Un changement incohérent ne compile pas.
- `begin()` ouvre, `poll()` lit, `take()` donne une mesure une seule fois, `end()` ferme.
