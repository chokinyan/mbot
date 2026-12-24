# Envoyer des données avec ROS 2 — et ce que ça donne

Ce guide explique, avec **ton code** et des **sorties réelles**, comment une donnée part d'un node, où elle passe,
et ce que tu vois à l'arrivée.

> Toutes les sorties de ce guide ont été capturées en lançant la version actuelle du projet sur ta machine de
> développement (isolée du réseau). Les nombres qui dépendent de l'heure (les `sec` et `nanosec`) seront différents
> chez toi à chaque lancement. Les valeurs des capteurs sont pour l'instant **factices** : aucun vrai capteur n'est lu.

## 1. Le principe

Dans ROS 2, un node **publie** des messages sur un **topic** (un canal avec un nom et un type).
Tous les nodes qui **écoutent** ce topic reçoivent chaque message. Celui qui publie ne sait pas qui l'écoute.

Pour ton projet, voilà le chemin complet des données :

```
 capteurs / moteurs (nodes)               relais (node « main »)              ce que tu observes
 ──────────────────────────               ──────────────────────              ──────────────────
 imu       ─▶ /imu      [Imu]         ┐
 lidar     ─▶ /lidar    [String]      ├─▶ copié en texte ─▶ /sensor
 ultrason  ─▶ /ultrason [String]      ┘                 └─▶ /main

 speed     ─▶ /speed    [MotorState]  ┐
 angular   ─▶ /angular  [String]      ├─▶ copié en texte ─▶ /motor
 encoder   ─▶ /encoder  [String]      │                └─▶ /main
 (toi)     ─▶ /motor_cmd [String]     ┘   ▲
                                          └── les 3 nodes moteurs écoutent aussi /motor_cmd
```

- Les flèches vers `/imu`, `/speed`... sont **les vraies données**, avec leurs vrais types.
- `/sensor`, `/motor` et `/main` sont des **topics d'observation** : le node `main` y recopie tout sous forme
  de texte pour que tu voies tout en un seul endroit. Ils ne servent à rien d'autre.
- `/motor_cmd` est le topic où **tu envoies des ordres** aux moteurs.

## 2. Envoyer une donnée depuis le code (5 étapes)

Exemple réel : le node `speed`, qui publie l'état d'un moteur.

### Étape 1 — Choisir le type du message

Le type décrit les champs. Le tien est dans `src/robot_interfaces/msg/motor/MotorState.msg` :

```
std_msgs/Header header
int8 id_moteur
float32 speed
float32 angle
bool ok
```

Pour l'utiliser en C++, tu inclus le fichier généré (nom en minuscules avec des `_`) :

```cpp
#include <robot_interfaces/msg/motor_state.hpp>
```

### Étape 2 — Déclarer le « publisher » dans la classe

Dans [speed.hpp](../src/robot/include/robot/motor/speed.hpp) :

```cpp
rclcpp::Publisher<robot_interfaces::msg::MotorState>::SharedPtr pub_;   // l'objet qui envoie
rclcpp::TimerBase::SharedPtr timer_;                                    // le minuteur qui déclenche l'envoi
```

### Étape 3 — Le créer dans le constructeur

Dans [speed.cpp](../src/robot/src/motor/speed.cpp) :

```cpp
pub_ = create_publisher<robot_interfaces::msg::MotorState>(robot::SPEED_TOPIC, rclcpp::SensorDataQoS());
timer_ = create_wall_timer(20ms, [this]() { publish(); });
```

- `robot::SPEED_TOPIC` : le **nom du topic** (`"speed"`), défini une seule fois dans [node.hpp](../src/robot/include/robot/node.hpp).
- `rclcpp::SensorDataQoS()` : la « politique de livraison » (section 8).
- `create_wall_timer(20ms, ...)` : appelle `publish()` toutes les 20 ms, soit **50 fois par seconde**.

### Étape 4 — Remplir et envoyer le message

```cpp
void SpeedNode::publish() {
    robot_interfaces::msg::MotorState msg;   // un message vide
    msg.header.stamp = now();                // l'heure de la mesure
    msg.speed = 0.5f;                        // les valeurs (ici factices)
    msg.ok = true;
    pub_->publish(msg);                      // envoi
}
```

Tout champ que tu ne remplis pas reste à sa valeur par défaut : `0` pour un nombre, `false` pour un booléen,
chaîne vide pour un texte. C'est pour ça que, plus bas, tu verras `id_moteur: 0` et `angle: 0.0`.

### Étape 5 — Compiler, lancer, regarder

```bash
./build.sh run
```

Puis, dans un **second terminal** (à la racine du projet) :

```bash
source install/setup.bash
ros2 topic echo /speed
```

## 3. Ce que ça donne (sorties réelles)

### Les topics qui existent

```bash
ros2 topic list -t
```

```
/angular [std_msgs/msg/String]
/encoder [std_msgs/msg/String]
/hello [std_msgs/msg/String]
/imu [robot_interfaces/msg/Imu]
/lidar [std_msgs/msg/String]
/main [std_msgs/msg/String]
/motor [std_msgs/msg/String]
/motor_cmd [std_msgs/msg/String]
/parameter_events [rcl_interfaces/msg/ParameterEvent]
/rosout [rcl_interfaces/msg/Log]
/sensor [std_msgs/msg/String]
/speed [robot_interfaces/msg/MotorState]
/ultrason [std_msgs/msg/String]
```

Tu y vois **le type** de chaque topic entre crochets. `/parameter_events` et `/rosout` sont ajoutés par ROS lui-même.
`/hello` existe parce que le relais l'écoute, même si plus personne n'y publie.
`/encoder` apparaît parce que le relais s'y abonne, mais son node ne publie plus rien (la publication est en commentaire).

### Un vrai message : `/speed`

```bash
ros2 topic echo /speed
```

```
header:
  stamp:
    sec: 1797611461
    nanosec: 648569027
  frame_id: ''
id_moteur: 0
speed: 0.5
angle: 0.0
ok: true
---
```

- `stamp` : l'heure d'envoi, en **secondes + nanosecondes depuis le 1er janvier 1970**. Elle vient de `now()`.
- `frame_id` : le nom du « repère » du capteur. Vide ici, car `speed` ne le renseigne pas.
- `id_moteur: 0` et `angle: 0.0` : jamais remplis dans le code, donc valeurs par défaut.
- `speed: 0.5` et `ok: true` : ce que `publish()` a écrit.
- `---` sépare deux messages.

### Un message de l'IMU : `/imu`

```
header:
  stamp:
    sec: 1797611463
    nanosec: 30699543
  frame_id: imu_link
roll: 0.0
pitch: 0.0
yaw: 0.0
calibration: 0
---
```

Ici `frame_id: imu_link` est rempli (le code l'écrit), et les angles sont à 0 car la vraie mesure n'est pas encore codée.

### Un seul champ : `--field`

Pour ne voir qu'une valeur :

```bash
ros2 topic echo /speed --field speed
```

```
0.5
---
0.5
---
```

Cela marche aussi sur un champ imbriqué : `ros2 topic echo /imu --field header.frame_id --once` affiche `imu_link`.
`--once` s'arrête après le premier message.

### Les topics d'observation : le texte recopié

`/sensor` reçoit une ligne par message des capteurs :

```
data: 'ultrason: '
---
data: 'imu: roll=0.000000 pitch=0.000000 yaw=0.000000 calibration=0'
---
data: 'lidar: '
---
```

`/motor` fait pareil pour les moteurs :

```
data: 'speed: speed=0.500000 angle=0.000000 ok=true'
---
data: 'angular: from angular'
---
```

`/main` mélange tout : capteurs et moteurs. Chaque ligne commence par **le nom du topic d'origine**, suivi du contenu.
Ce texte est fabriqué par les fonctions `to_text` de [main.cpp](../src/robot/src/main.cpp) : c'est là que tu décides
comment un type est affiché. `lidar:` et `ultrason:` sont vides parce que ces nodes publient pour l'instant un texte vide.

### La fréquence : `ros2 topic hz`

```bash
ros2 topic hz /imu
```

```
average rate: 50.002
	min: 0.020s max: 0.021s std dev: 0.00010s window: 51
```

50 messages par seconde, un toutes les 20 ms : c'est le `20ms` du timer.

### La taille : `ros2 topic bw`

```
2.82 KB/s from 50 messages
	Message size mean: 0.06 KB min: 0.06 KB max: 0.06 KB
```

Un message `Imu` fait environ 60 octets : 50 messages par seconde ne représentent que ~3 Ko/s.

### Qui publie, qui écoute : `ros2 topic info`

```
$ ros2 topic info /imu
Type: robot_interfaces/msg/Imu
Publisher count: 1
Subscription count: 2

$ ros2 topic info /motor_cmd
Type: std_msgs/msg/String
Publisher count: 0
Subscription count: 5
```

- `/imu` : 1 publisher (le node `imu`) et 2 abonnés (les deux relais de `main` : `sensor` et `main`).
- `/motor_cmd` : 0 publisher tant que tu n'envoies rien, et 5 abonnés (`speed`, `angular`, `encoder` et les deux relais `motor` et `main`).

Pour le détail, `ros2 topic info -v /speed` affiche chaque publisher et abonné avec sa politique de livraison.

### La définition d'un type : `ros2 interface show`

```bash
ros2 interface show robot_interfaces/msg/Imu
```

```
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
float64 roll
float64 pitch
float64 yaw
uint8 calibration
```

C'est ton `.msg` avec le `Header` déplié. Pratique pour vérifier que ROS connaît bien ta dernière version.

## 4. Envoyer des données à la main depuis le terminal

Pas besoin d'écrire du code pour tester : `ros2 topic pub` envoie un message.

### Un ordre aux moteurs

```bash
ros2 topic pub --once /motor_cmd std_msgs/msg/String "{data: 'avance'}"
```

Dans le terminal où tourne le robot, les trois nodes moteurs réagissent (ils ont chacun un `on_message`) :

```
[INFO] [encoder]: reçu : avance
[INFO] [speed]: reçu : avance
[INFO] [angular]: reçu : avance
```

Et sur `/motor`, le relais montre l'ordre : `data: 'motor_cmd: avance'`.

Pour **répéter** l'envoi, remplace `--once` par `-r` suivi d'une fréquence en Hz :

```bash
ros2 topic pub -r 2 /motor_cmd std_msgs/msg/String "{data: 'tourne'}"
```

`Ctrl+C` arrête. Sur `/motor` tu vois alors `data: 'motor_cmd: tourne'` deux fois par seconde.

### Se faire passer pour un capteur (injecter une fausse mesure)

Très utile pour tester la chaîne **sans le capteur**. On envoie un message `Imu` à la main :

```bash
ros2 topic pub --once /imu robot_interfaces/msg/Imu "{roll: 12.5, pitch: -3.0, yaw: 90.0, calibration: 3}"
```

Le relais le reçoit et `/sensor` affiche :

```
data: 'imu: roll=12.500000 pitch=-3.000000 yaw=90.000000 calibration=3'
```

C'est exactement ce que tu verras quand ton vrai driver publiera ces valeurs. Les champs d'un message se donnent entre
accolades, au format `nom: valeur`. Pour un champ imbriqué (le `header`), tu peux l'omettre : il reste à zéro.

> Si tu injectes sur un topic que le node publie déjà (comme `/imu`), ton message se mélange aux siens : tu verras un
> message « 12.5 » parmi les messages à zéro. C'est normal.

## 5. Recevoir une donnée (l'abonnement)

Le côté inverse, dans [speed.cpp](../src/robot/src/motor/speed.cpp) :

```cpp
sub_ = create_subscription<std_msgs::msg::String>(
    robot::MOTOR_CMD_TOPIC, 10, std::bind(&SpeedNode::on_message, this, std::placeholders::_1));

void SpeedNode::on_message(const std_msgs::msg::String &msg) {
    RCLCPP_INFO(get_logger(), "reçu : %s", msg.data.c_str());
}
```

- Tu donnes le topic, une profondeur de file (`10`) et la fonction à appeler à chaque message.
- `on_message` reçoit le message déjà décodé : tu lis `msg.data`, `msg.speed`, etc.
- Dans ton projet, c'est **le moment de réagir** à un ordre (changer la vitesse d'un moteur par exemple).

## 6. Envoyer de vraies mesures

### L'IMU

Le publisher, le topic, le type et le relais fonctionnent déjà. Il ne manque que **la mesure** : dans
`ImuNode::publish()`, à la place du commentaire « à remplir avec la vraie mesure », tu écris les valeurs lues dans le message :

```cpp
msg.roll  = roll_deg;       // les angles calculés par ton driver
msg.pitch = pitch_deg;
msg.yaw   = yaw_deg;
msg.calibration = accuracy; // 0 à 3
```

Dès que tu fais ça, `/imu`, `/sensor` et `/main` affichent les vraies valeurs, sans rien changer d'autre.
La lecture du capteur est expliquée dans [IMU_BNO08X.md](IMU_BNO08X.md).

### Le lidar

Le lidar publie un simple texte vide : un tour de lidar contient des centaines de mesures, il faut donc d'abord
**créer un type** (voir [CREER_UN_TYPE.md](CREER_UN_TYPE.md)), puis ajouter sa fonction `to_text` dans `main.cpp`.
Le détail est dans [LIDAR_YDLIDAR_X4.md](LIDAR_YDLIDAR_X4.md).

Autre différence : un message par **tour complet**, pas un message toutes les 20 ms.

## 7. Quand le message change : ce qu'il faut refaire

Après avoir modifié un `.msg` (ajout ou retrait d'un champ) :

1. recompile avec `./build.sh` ;
2. **relance** le robot (un programme déjà lancé garde l'ancien type) ;
3. adapte le code qui utilise les champs : le remplissage dans `publish()` et la fonction `to_text` de `main.cpp`.
   Si tu retires un champ que `to_text` lit, **la compilation échoue** : c'est le message d'erreur à chercher.

## 8. La politique de livraison (QoS) et la fréquence

Chaque publisher et chaque abonné choisissent une « politique de livraison » (QoS).

| Réglage dans ton code | Ce que ça veut dire | Pour quoi |
|---|---|---|
| `rclcpp::SensorDataQoS()` | « Meilleur effort » : si un message se perd, tant pis, on ne le renvoie pas. File courte. | Les capteurs (la donnée suivante arrive dans 20 ms, inutile de redemander l'ancienne) |
| `10` (un nombre) | « Fiable » avec une file de 10 messages : ROS retente la livraison. | Les ordres (un ordre perdu est un problème) |

Règle de compatibilité à retenir :
- un publisher **fiable** peut parler à un abonné « meilleur effort » ;
- un publisher « meilleur effort » **ne peut pas** parler à un abonné « fiable » : **aucune donnée n'arrive**. ROS affiche seulement un avertissement `incompatible QoS` dans les logs, facile à manquer.

C'est pourquoi le relais de `main` s'abonne avec `SensorDataQoS()` : il peut écouter les deux sortes de publishers.
Dans la version de ROS 2 que tu utilises (Jazzy), `ros2 topic echo` s'adapte tout seul au publisher : tu n'as pas besoin d'option.

**La fréquence** vient du timer : `20ms` donne 50 Hz, `100ms` donne 10 Hz. Ne publie pas plus vite que ton capteur ne
mesure : tu enverrais la même valeur plusieurs fois.

## 9. Quand ça n'affiche rien ou que c'est bizarre

| Symptôme | Cause probable |
|---|---|
| `ros2: command not found` ou type inconnu | Tu as oublié `source install/setup.bash` dans **ce** terminal |
| `ros2 topic list` ne montre pas tes topics | `ROS_DOMAIN_ID` différent entre les terminaux (ton `~/.bashrc` met `42`) |
| Le topic existe mais `echo` n'affiche rien | Aucun publisher (`ros2 topic info` donne `Publisher count: 0`), ou QoS incompatibles (section 8) |
| `ros2 topic pub` dit que le type est inconnu | Projet pas compilé, ou terminal pas « sourcé » |
| `/sensor` affiche `lidar: ` vide | Normal : le lidar publie un texte vide pour l'instant |
| Un champ reste à `0` | Tu ne l'as pas rempli dans `publish()` |
| Ton ordre `motor_cmd` ne fait rien | Le robot n'est pas lancé, ou autre `ROS_DOMAIN_ID`, ou le nom du topic est faux (une faute de frappe crée un **nouveau** topic sans erreur) |
| Changement de `.msg` sans effet | Tu n'as pas recompilé, ou pas relancé le robot |
| L'horodatage affiche `sec: 0` | Le message vient de `ros2 topic pub` (header non rempli), pas du node |

## 10. Aide-mémoire

| Je veux | Commande |
|---|---|
| Lancer le robot | `./build.sh run` |
| Charger le projet (chaque nouveau terminal) | `source install/setup.bash` |
| Lister les nodes | `ros2 node list` |
| Lister les topics et leur type | `ros2 topic list -t` |
| Voir les messages d'un topic | `ros2 topic echo /speed` |
| Voir un seul champ | `ros2 topic echo /speed --field speed` |
| N'en voir qu'un | `ros2 topic echo /speed --once` |
| Tout voir d'un coup | `ros2 topic echo /main` |
| Mesurer la fréquence | `ros2 topic hz /imu` |
| Mesurer le débit | `ros2 topic bw /imu` |
| Qui publie / écoute | `ros2 topic info -v /speed` |
| Voir les champs d'un type | `ros2 interface show robot_interfaces/msg/Imu` |
| Envoyer un message une fois | `ros2 topic pub --once /motor_cmd std_msgs/msg/String "{data: 'avance'}"` |
| Envoyer en boucle (2 fois par seconde) | `ros2 topic pub -r 2 /motor_cmd std_msgs/msg/String "{data: 'avance'}"` |

Pour aller plus loin : [DOC.md](DOC.md) (tout comprendre de zéro), [CREER_UN_TYPE.md](CREER_UN_TYPE.md) (ses propres messages).
