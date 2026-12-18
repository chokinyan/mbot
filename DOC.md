# Comprendre le projet de zéro

Ce projet est le logiciel d'un rover, écrit en C++ avec **ROS 2 Jazzy**.
Lis les parties dans l'ordre : chacune s'appuie sur la précédente.

1. [ROS 2 en cinq mots](#1-ros-2-en-cinq-mots)
2. [Ce que fait le projet](#2-ce-que-fait-le-projet)
3. [Compiler, lancer, observer](#3-compiler-lancer-observer)
4. [Les dossiers](#4-les-dossiers)
5. [Anatomie d'un node](#5-anatomie-dun-node)
6. [Les noms partagés : node.hpp](#6-les-noms-partagés--nodehpp)
7. [Le main](#7-le-main)
8. [Les messages](#8-les-messages)
9. [La compilation](#9-la-compilation)
10. [Ajouter un node](#10-ajouter-un-node)
11. [Quand ça ne marche pas](#11-quand-ça-ne-marche-pas)

## 1. ROS 2 en cinq mots

ROS 2 sert à découper un robot en petits programmes indépendants qui s'envoient des messages.

| Mot | Sens | Image |
|---|---|---|
| **Node** | Un morceau du robot qui fait une seule chose | Une personne |
| **Topic** | Un canal qui porte un nom, par exemple `speed` | Un salon de discussion |
| **Message** | La donnée envoyée, avec un type précis | Ce qu'on écrit dans le salon |
| **Publisher** | Ce qui permet à un node d'envoyer sur un topic | Un micro |
| **Subscription** | Ce qui permet à un node de recevoir un topic | Une oreille |

Celui qui publie ne sait pas qui écoute. Il peut y avoir zéro, un ou dix auditeurs.
C'est ce qui permet d'ajouter un node sans modifier les autres.

```
  node "speed"  ── publie ──▶  topic "speed"  ──▶  tous ceux qui sont abonnés
```

## 2. Ce que fait le projet

Un seul programme, `robot`, contient sept nodes.

| Node | Publie sur | Type | Écoute |
|---|---|---|---|
| `imu` | `imu` | `Imu` (vide) | rien |
| `lidar` | `lidar` | `String` (vide) | rien |
| `ultrason` | `ultrason` | `String` (vide) | rien |
| `speed` | `speed` | `MotorState` | `motor_cmd` |
| `angular` | `angular` | `String` (`from angular`) | `motor_cmd` |
| `encoder` | rien (code en commentaire) | | `motor_cmd` |
| `main` | `motor`, `sensor`, `main` | `String` | les topics à regrouper |

Ceux qui publient le font toutes les 20 ms, soit 50 fois par seconde.

```
  toi ──▶ motor_cmd ──▶ speed, angular, encoder      (les commandes)

  speed, angular, encoder, motor_cmd ──▶ main ──▶ motor
  imu, lidar, ultrason               ──▶ main ──▶ sensor
  tout ce qui précède                ──▶ main ──▶ main
```

Les trois topics `motor`, `sensor` et `main` ne servent qu'à **observer**.

Les valeurs envoyées sont pour l'instant **factices** : aucun vrai capteur ni moteur n'est lu.

## 3. Compiler, lancer, observer

Depuis la racine du projet :

```bash
./build.sh
```

```bash
./build.sh run
```

`run` compile puis lance le robot. **Ctrl+C** l'arrête.

Ouvre un **deuxième terminal** à la racine du projet pour observer. Chaque nouveau terminal doit
d'abord « charger » le projet, sinon ROS ne connaît pas ses types :

```bash
source install/setup.bash
```

| Je veux | Commande |
|---|---|
| La liste des nodes | `ros2 node list` |
| La liste des topics et leur type | `ros2 topic list -t` |
| Voir les messages | `ros2 topic echo /motor` |
| Savoir qui publie et qui écoute | `ros2 topic info -v /speed` |
| Mesurer la fréquence | `ros2 topic hz /speed` |
| Voir les champs d'un type | `ros2 interface show robot_interfaces/msg/MotorState` |

Envoyer une commande aux moteurs :

```bash
ros2 topic pub --once /motor_cmd std_msgs/msg/String "{data: 'avance'}"
```

Dans le terminal du robot, `speed`, `angular` et `encoder` affichent alors `reçu : avance`.

## 4. Les dossiers

```
new_bot/                        le « workspace » ROS
├── build.sh                    compile et lance
├── src/                        TON code
│   ├── robot/                  package du programme
│   │   ├── CMakeLists.txt      comment compiler
│   │   ├── package.xml         nom et dépendances du package
│   │   ├── include/robot/      les .hpp : ce que contient chaque classe
│   │   │   ├── node.hpp        les noms partagés
│   │   │   ├── motor/
│   │   │   └── sensor/
│   │   └── src/                les .cpp : ce que fait chaque fonction
│   │       ├── main.cpp
│   │       ├── motor/
│   │       └── sensor/
│   └── robot_interfaces/       package de tes types de messages
│       └── msg/
├── build/  install/  log/      générés par la compilation, ne pas modifier
```

Un **package** est l'unité de base de ROS : un dossier avec un `package.xml`.

## 5. Anatomie d'un node

Un node est une classe C++ en deux fichiers. Prenons `angular`.

### Le `.hpp` : la liste de ce qu'il y a dedans

```cpp
class AngularNode : public rclcpp::Node {            // c'est un node ROS
  public:
    explicit AngularNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

  private:
    void publish();                                  // envoyer
    void on_message(const std_msgs::msg::String &msg); // recevoir

    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_;    // le micro
    rclcpp::TimerBase::SharedPtr timer_;                         // le réveil
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_; // l'oreille
};
```

- `rclcpp` est la bibliothèque C++ de ROS 2.
- `: public rclcpp::Node` veut dire « ma classe est un node ».
- `<std_msgs::msg::String>` indique le type de message.
- `SharedPtr` est un pointeur qui libère tout seul la mémoire.
- Le `_` à la fin d'un nom indique une variable membre de la classe.

Ces trois variables doivent rester dans la classe. Si elles disparaissent, le publisher,
le timer ou l'abonnement s'arrêtent.

### Le `.cpp` : ce que ça fait

```cpp
AngularNode::AngularNode(const rclcpp::NodeOptions &options) : Node("angular", options) {
    pub_ = create_publisher<std_msgs::msg::String>("angular", rclcpp::SensorDataQoS());
    timer_ = create_wall_timer(20ms, [this]() { publish(); });
    sub_ = create_subscription<std_msgs::msg::String>(
        robot::MOTOR_CMD_TOPIC, 10,
        std::bind(&AngularNode::on_message, this, std::placeholders::_1));
}
```

Ce bloc est le **constructeur**, exécuté une fois à la création du node :

1. `Node("angular", ...)` donne son nom au node. Il doit être unique.
2. `create_publisher` prépare l'envoi sur le topic `angular`.
3. `create_wall_timer` appelle `publish()` toutes les 20 ms.
   `[this]() { publish(); }` est une **lambda**, une petite fonction écrite sur place.
4. `create_subscription` appelle `on_message` à chaque message reçu sur `motor_cmd`.
   `std::bind(...)` veut dire « appelle cette fonction, sur cet objet, avec le message reçu ».

Une fonction appelée par ROS comme ça est un **callback**. Tu ne l'appelles jamais toi-même.

```cpp
void AngularNode::publish() {
    std_msgs::msg::String msg;   // créer un message vide
    msg.data = "from angular";   // le remplir
    pub_->publish(msg);          // l'envoyer
}

void AngularNode::on_message(const std_msgs::msg::String &msg) {
    RCLCPP_INFO(get_logger(), "reçu : %s", msg.data.c_str());   // l'afficher
}
```

**C'est dans ces deux fonctions que tu écriras ton vrai code** : lire un capteur dans `publish()`,
piloter un moteur dans `on_message()`. Garde-les courtes : tant qu'un callback tourne,
les autres attendent.

Les capteurs ont la même structure, sans l'abonnement.

### Le QoS : la qualité de livraison

Le deuxième argument (`SensorDataQoS()` ou `10`) règle comment les messages sont livrés.

| Réglage | Comportement | Utilisé pour |
|---|---|---|
| `SensorDataQoS()` | Peut perdre un message, garde les 5 derniers | Les mesures répétées |
| `10` | Fiable, garde jusqu'à 10 messages en attente | Les commandes |

Piège : un abonné réglé sur `10` (fiable) **ne reçoit rien** d'un publisher `SensorDataQoS()`.
L'inverse fonctionne.

## 6. Les noms partagés : node.hpp

```cpp
inline constexpr const char *MOTOR_CMD_TOPIC = "motor_cmd";
inline constexpr std::array<const char *, 3> SENSOR_TOPICS{"imu", "lidar", "ultrason"};
```

Un nom de topic mal tapé ne provoque **aucune erreur** : les messages n'arrivent simplement pas.
En écrivant le nom une seule fois ici, une faute de frappe sur la constante est refusée
à la compilation.

- `constexpr` : valeur fixée à la compilation.
- `inline` : une seule copie, même si plusieurs fichiers incluent le `.hpp`.
- `std::array<const char *, 3>` : un tableau de 3 textes. Change le `3` si tu ajoutes un élément.
- `namespace robot` : un « nom de famille », d'où l'écriture `robot::MOTOR_CMD_TOPIC`.

`ROTATABLE_MOTOR`, `STABLE_MOTOR` et `ULTRASON_NUMBERS` sont déclarés mais pas encore utilisés.

## 7. Le main

`main.cpp` est le point de départ du programme. Il fait quatre choses.

```cpp
init(argc, argv);                          // 1. démarrer ROS
// 2. créer les relais et les nodes
executors::SingleThreadedExecutor executor;
for (const auto &n : nodes) {
    executor.add_node(n);                  // 3. confier les nodes à l'exécuteur
}
executor.spin();                           // 4. tourner jusqu'au Ctrl+C
```

L'**exécuteur** est le chef d'orchestre : il attend les timers et les messages, puis appelle les
callbacks un par un. Sans `spin()`, rien ne se passe.

### Le relais

ROS ne regroupe pas les topics tout seul. La fonction `relay` s'abonne à une liste de topics et
recopie chaque message sur un seul, précédé de sa provenance :

```
speed: speed=0.500000 angle=0.000000 ok=true
angular: from angular
```

Comme les topics n'ont pas tous le même type, il y a :

- `to_text(...)` : une version par type, qui transforme le message en texte ;
- `relay_one<MsgT>` : un **template**, c'est-à-dire un modèle de fonction dont le type `MsgT`
  est choisi à l'appel ;
- dans `relay`, un `if` qui choisit le bon type selon le nom du topic.

## 8. Les messages

Un message a un **type**, et l'émetteur et le récepteur doivent utiliser le même.

- `std_msgs/msg/String` : fourni par ROS, un seul champ `data` (du texte).
- `robot_interfaces/msg/MotorState` : le tien, défini dans
  `src/robot_interfaces/msg/motor/MotorState.msg` :

```
std_msgs/Header header
int8 id_moteur
float32 speed
float32 angle
uint32 encoder
bool ok
```

`id_moteur` et `encoder` ne sont pas encore remplis par `speed` : ils valent 0.

À la compilation, ROS transforme ce fichier en code C++ (`robot_interfaces/msg/motor_state.hpp`).

Un fichier `.msg` n'est pris en compte que s'il est **listé** dans
`src/robot_interfaces/CMakeLists.txt`. Aujourd'hui, `Encoder.msg` et `UltraSon.msg` ne le sont pas.

Pour créer un type pas à pas : [CREER_UN_TYPE.md](CREER_UN_TYPE.md).

## 9. La compilation

`build.sh` charge ROS puis lance `colcon build`, l'outil qui compile tous les packages
dans le bon ordre : `robot_interfaces` d'abord, car `robot` en dépend.

| Fichier | À modifier quand |
|---|---|
| `src/robot/CMakeLists.txt` | tu ajoutes un `.cpp` ou une bibliothèque |
| `src/robot/package.xml` | tu ajoutes une dépendance ROS |
| `src/robot_interfaces/CMakeLists.txt` | tu ajoutes un `.msg` |

Dans `robot`, tous les nodes forment une bibliothèque (`robot_nodes`), et `main.cpp` devient le
programme `robot` qui l'utilise.

## 10. Ajouter un node

Exemple : un capteur `gps`.

**1.** `src/robot/include/robot/sensor/gps.hpp`

```cpp
#pragma once

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

namespace robot::sensor {

class GpsNode : public rclcpp::Node {
  public:
    explicit GpsNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

  private:
    void publish();

    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

} // namespace robot::sensor
```

**2.** `src/robot/src/sensor/gps.cpp`

```cpp
#include "robot/sensor/gps.hpp"

using namespace std::chrono_literals;

namespace robot::sensor {

GpsNode::GpsNode(const rclcpp::NodeOptions &options) : Node("gps", options) {
    pub_ = create_publisher<std_msgs::msg::String>("gps", rclcpp::SensorDataQoS());
    timer_ = create_wall_timer(1s, [this]() { publish(); });
}

void GpsNode::publish() {
    std_msgs::msg::String msg;
    msg.data = "position inconnue";
    pub_->publish(msg);
}

} // namespace robot::sensor
```

**3.** Dans `src/robot/CMakeLists.txt`, ajoute `src/sensor/gps.cpp` dans `add_library`.

**4.** Dans `node.hpp`, ajoute-le à la liste des capteurs (la taille passe de 3 à 4) :

```cpp
inline constexpr std::array<const char *, 4> SENSOR_TOPICS{"imu", "lidar", "ultrason", "gps"};
```

**5.** Dans `main.cpp`, ajoute l'include, puis le node dans la liste `nodes` :

```cpp
#include "robot/sensor/gps.hpp"
```

```cpp
std::make_shared<robot::sensor::GpsNode>(),
```

**6.** Lance `./build.sh run`, puis regarde `ros2 topic echo /gps` ou `/sensor`.

## 11. Quand ça ne marche pas

| Symptôme | Cause probable | Solution |
|---|---|---|
| `The message type ... is invalid` | Terminal pas chargé | `source install/setup.bash` |
| `ros2 topic list` ne montre rien du robot | `ROS_DOMAIN_ID` différent entre les terminaux | `echo $ROS_DOMAIN_ID` dans les deux |
| Chaque node apparaît en double | Un ancien robot tourne encore | Ctrl+C dans son terminal |
| Un topic n'arrive pas dans `motor` ou `main` | Absent de la liste, ou mauvais type dans `relay` | Voir parties 6 et 7 |
| Rien n'est reçu, sans erreur | Faute dans le nom, ou QoS incompatible | `ros2 topic info -v /nom` |
| Mes changements ne sont pas pris en compte | Compilation en échec | Lire la première `error` affichée par `./build.sh` |
| `A message was lost` pendant un `echo` | Trop de messages à afficher | Regarder un topic plus précis |

Le `ROS_DOMAIN_ID` est un numéro de réseau : deux programmes ne se voient que s'ils ont le même.
Ton `~/.bashrc` le règle sur `42`.

## Pour aller plus loin

- [Doc ROS 2 C++ (rclcpp) — Jazzy](<Doc ROS 2 C++ (rclcpp) — Jazzy.md>) : la référence détaillée.
- [CREER_UN_TYPE.md](CREER_UN_TYPE.md) : créer ses messages.
- [ENVOYER_DONNEES.md](ENVOYER_DONNEES.md) : envoyer des données depuis le code ou le terminal, et ce que ça donne (sorties réelles).
- [IMU_BNO08X.md](IMU_BNO08X.md) : câblage, protocole et plan d'étapes pour coder le driver de l'IMU.
- [LIDAR_YDLIDAR_X4.md](LIDAR_YDLIDAR_X4.md) : branchement USB, port série, protocole et plan d'étapes pour le lidar YDLIDAR X4.
