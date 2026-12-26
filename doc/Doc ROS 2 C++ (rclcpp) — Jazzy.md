# Doc ROS 2 C++ (rclcpp) — Jazzy

Dec 1, 2026 · @chokinyan

## Intro et liens officiels

`rclcpp` est la bibliothèque C++ de ROS 2 : une couche au-dessus de `rcl` (C) qui gère l'init, la mémoire et les callbacks à ta place. Cette doc cible **ROS 2 Jazzy** (Ubuntu 24.04) ; chaque section donne la signature, les paramètres, le retour et un exemple court.

Tout se trouve dans un seul header : `#include <rclcpp/rclcpp.hpp>`. Les objets ROS se manipulent presque toujours par `std::shared_ptr` (alias `::SharedPtr` sur chaque classe).

| Ressource | Ce qu'on y trouve |
| --- | --- |
| [API rclcpp (Jazzy)](https://docs.ros.org/en/jazzy/p/rclcpp/) | Référence Doxygen complète : toutes les classes et fonctions |
| [Classe rclcpp::Node](https://docs.ros.org/en/jazzy/p/rclcpp/generated/classrclcpp_1_1Node.html) | Toutes les méthodes du nœud (create\_\*, paramètres, temps) |
| [Tutos officiels](https://docs.ros.org/en/jazzy/Tutorials.html) | Parcours débutant → avancé |
| [Tuto publisher/subscriber C++](https://docs.ros.org/en/jazzy/Tutorials/Beginner-Client-Libraries/Writing-A-Simple-Cpp-Publisher-And-Subscriber.html) | Premier package C++ pas à pas |
| [Tuto service/client C++](https://docs.ros.org/en/jazzy/Tutorials/Beginner-Client-Libraries/Writing-A-Simple-Cpp-Service-And-Client.html) | Services avec `AddTwoInts` |
| [Tuto paramètres C++](https://docs.ros.org/en/jazzy/Tutorials/Beginner-Client-Libraries/Using-Parameters-In-A-Class-CPP.html) | Paramètres dans une classe nœud |
| [Concept QoS](https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-Quality-of-Service-Settings.html) | Politiques QoS et compatibilité |
| [Concept Executors](https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-Executors.html) | Executors et callback groups |
| [Concept Logging](https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-Logging.html) | Macros de log, niveaux, config |
| [ament\_cmake](https://docs.ros.org/en/jazzy/How-To-Guides/Ament-CMake-Documentation.html) | Écrire le CMakeLists d'un package |
| [Code source rclcpp](https://github.com/ros2/rclcpp/tree/jazzy) | Le vrai code, quand la doc ne suffit pas |
| [common\_interfaces](https://github.com/ros2/common_interfaces/tree/jazzy) | Définitions `.msg` de std\_msgs, geometry\_msgs, sensor\_msgs… |
| [Robotics Stack Exchange](https://robotics.stackexchange.com/) | Questions/réponses de la communauté |

Convention de cette doc : `T` = type de message (ex. `std_msgs::msg::String`), les paramètres entre crochets `[ ]` ont une valeur par défaut.

## Installer l'environnement

ROS 2 Jazzy s'installe par paquets apt uniquement sur **Ubuntu 24.04 (Noble)**. C'est vrai sur le Raspberry (Ubuntu Server 24.04 arm64, pas Raspberry Pi OS) comme sur la VM Proxmox (x86\_64). Les mêmes commandes marchent sur les deux. ([guide officiel](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html))

```bash
# 1. Locale UTF-8
sudo apt update && sudo apt install -y locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8

# 2. Dépôt ROS
sudo apt install -y software-properties-common curl
sudo add-apt-repository -y universe
export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F\" '{print $4}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb

# 3. ROS + outils
sudo apt update && sudo apt upgrade -y
sudo apt install -y ros-jazzy-ros-base ros-dev-tools build-essential clangd gdb gdbserver git tmux

# 4. rosdep
sudo rosdep init && rosdep update

# 5. Environnement
echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
echo "export ROS_DOMAIN_ID=42" >> ~/.bashrc
sudo usermod -aG dialout $USER     # accès aux ports série (Arduino)
```

Déconnecte-toi puis reconnecte-toi après l'étape 5 pour que le groupe `dialout` et le `.bashrc` soient pris en compte.

**Quel paquet ROS installer ?**

| Paquet | Contenu | Pour qui |
| --- | --- | --- |
| `ros-jazzy-ros-base` | Bibliothèques, messages, CLI, launch, rosbag, TF. Pas d'interface graphique. | Pi et serveur sans écran |
| `ros-jazzy-desktop` | ros-base + RViz, rqt, démos | Une machine avec écran pour visualiser |
| `ros-jazzy-<nom>` | Un paquet précis, ex. `ros-jazzy-slam-toolbox`, `ros-jazzy-nav2-bringup` | À la demande |

Règle de nommage apt : le nom ROS `slam_toolbox` devient `ros-jazzy-slam-toolbox` (underscores → tirets).

**Pi ou VM Proxmox : ce qui change**

| Point | Raspberry Pi | VM Proxmox |
| --- | --- | --- |
| Architecture | arm64 | x86\_64 |
| Compilation | Lente, RAM limitée : voir colcon en détail | Rapide si CPU type `host` et 4 Go de RAM ou plus |
| Matériel (Arduino, capteurs) | Branché directement | Via passthrough USB, sinon données simulées |
| Rôle | Exécuter sur le robot | Développer, compiler, tester la logique |

Les binaires compilés ne sont **pas** échangeables entre les deux : chaque machine recompile le code source.

## Workspace et cycle de travail

Un **workspace** est un dossier qui contient des **packages** dans `src/`. On lance `colcon` depuis la racine du workspace, jamais depuis un package : sinon `build/`, `install/` et `log/` se créent au mauvais endroit. ([tuto workspace](https://docs.ros.org/en/jazzy/Tutorials/Beginner-Client-Libraries/Creating-A-Workspace/Creating-A-Workspace.html))

```
~/new_bot/                      ← workspace : ouvert dans VS Code, colcon lancé ici
├── .clangd  .gitignore  .vscode/
├── compile_commands.json       ← lien vers build/robot/ (pour clangd)
├── src/                        ← TON code (seul dossier versionné avec git)
│   ├── robot/                  ← package des nœuds
│   └── robot_interfaces/       ← package des messages perso (plus tard)
├── build/                      ← fichiers intermédiaires (CMake, .o)
├── install/                    ← résultat : exécutables, libs, launch, setup.bash
└── log/                        ← logs de colcon
```

`build/`, `install/` et `log/` sont générés : on peut les supprimer à tout moment (`rm -rf build install log`) pour repartir de zéro.

**Underlay et overlay : à quoi sert `source`**

Un terminal ne connaît ROS que si on lui charge un environnement avec `source`. Ces environnements s'empilent :

1. **Underlay** : `/opt/ros/jazzy/setup.bash`, le ROS installé par apt. Chargé automatiquement par le `.bashrc`.
2. **Overlay** : `~/new_bot/install/setup.bash`, tes packages à toi, par-dessus l'underlay. Sans lui, `ros2 run robot ...` répond « Package 'robot' not found ».

`install/setup.bash` charge aussi l'underlay avec lequel il a été compilé. `install/local_setup.bash` ne charge que le workspace. Si un package existe dans les deux, la version de l'overlay gagne : c'est comme ça qu'on peut modifier un package ROS officiel en le clonant dans `src/`.

Il faut re-sourcer l'overlay quand tu ajoutes un **nouveau** package ou un nouvel exécutable. Pour une simple modification de code, rebuild suffit.

**La boucle de travail, avec 3 terminaux**

| Terminal | Commande | Quand |
| --- | --- | --- |
| 1 — build | `cd ~/new_bot && colcon build --symlink-install` | Après chaque modification |
| 2 — nœud | `source ~/new_bot/install/setup.bash && ros2 run robot spammer` | Ctrl+C, puis relancer après chaque build |
| 3 — observation | `source ~/new_bot/install/setup.bash && ros2 topic echo /hello` | Reste ouvert |

Astuce : dans chaque terminal, la flèche du haut puis Entrée relance la dernière commande. Pour ne plus taper le `source` de l'overlay, ajoute `source ~/new_bot/install/setup.bash` au `.bashrc` **après** la ligne de `/opt/ros/jazzy` (il faut que `install/` existe déjà).

**Créer un nouveau package**

```bash
cd ~/new_bot/src
ros2 pkg create --build-type ament_cmake --license MIT robot_drivers --dependencies rclcpp std_msgs sensor_msgs
```

`ros2 pkg create` génère `package.xml`, `CMakeLists.txt`, `include/<pkg>/` et `src/`. Ajoute `--node-name mon_noeud` pour qu'il crée aussi un `.cpp` de départ. Avant de compiler, mets un vrai email dans `package.xml` : un email sans domaine (`x@localhost`) fait échouer le build.

## Cycle de vie du programme

Tout programme rclcpp suit le même squelette : `init` → créer les nœuds → `spin` → `shutdown`. Ce sont des fonctions libres du namespace `rclcpp`.

```cpp
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<MonNoeud>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
```

| Fonction | Paramètres | Retour | Rôle |
| --- | --- | --- | --- |
| `rclcpp::init(argc, argv, [init_options], [signal_handler_options])` | `int argc`, `char const * const * argv`, `InitOptions`, `SignalHandlerOptions` (défaut : `All`) | `void` | Démarre ROS, lit `--ros-args`, installe le handler Ctrl+C. À appeler une seule fois, avant tout. |
| `rclcpp::ok([context])` | `Context::SharedPtr` (défaut : contexte global) | `bool` | `true` tant que ROS tourne ; `false` après Ctrl+C ou `shutdown()`. Condition de boucle. |
| `rclcpp::spin(node)` | `Node::SharedPtr` | `void` | Boucle bloquante : exécute callbacks, timers, services jusqu'à Ctrl+C. |
| `rclcpp::spin_some(node, [max_duration])` | `Node::SharedPtr`, `std::chrono::nanoseconds` | `void` | Traite le travail **déjà disponible** puis rend la main. Pour ta propre boucle. |
| `rclcpp::spin_until_future_complete(node, future, [timeout])` | nœud, `std::future` / `shared_future`, `std::chrono::duration` (défaut : infini) | `rclcpp::FutureReturnCode` (`SUCCESS`, `INTERRUPTED`, `TIMEOUT`) | Spin jusqu'à ce que le future soit prêt. Sert surtout aux clients de service. |
| `rclcpp::shutdown([context], [reason])` | `Context::SharedPtr`, `std::string` | `bool` | Arrête ROS proprement. `true` si l'arrêt a réussi. |

**Boucle maison avec fréquence fixe** — utile quand tu veux contrôler toi-même le rythme (lecture d'un capteur, par exemple) :

```cpp
rclcpp::Rate rate(10);          // 10 Hz
while (rclcpp::ok()) {
  // ... ton travail ...
  rclcpp::spin_some(node);      // traite les messages reçus
  rate.sleep();                 // dort le temps restant pour tenir 10 Hz
}
```

`rclcpp::Rate(double hz)` ; `rate.sleep()` → `bool` (`false` si la période a déjà été dépassée). Préfère un timer (section Timers) dès que possible : c'est plus idiomatique.

## La classe Node

En C++, on écrit un nœud en **héritant de `rclcpp::Node`** : les publishers, subscriptions et timers deviennent des membres de la classe, ce qui les garde en vie. ([doc de la classe](https://docs.ros.org/en/jazzy/p/rclcpp/generated/classrclcpp_1_1Node.html))

```cpp
#include <rclcpp/rclcpp.hpp>

class MonNoeud : public rclcpp::Node
{
public:
  MonNoeud() : Node("mon_noeud")          // nom du nœud
  {
    RCLCPP_INFO(get_logger(), "Démarré : %s", get_name());
  }
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MonNoeud>());
  rclcpp::shutdown();
}
```

**Constructeurs**

| Signature | Paramètres |
| --- | --- |
| `Node(const std::string & node_name, const NodeOptions & options = NodeOptions())` | `node_name` : nom unique du nœud (lettres, chiffres, `_`) ; `options` : options avancées |
| `Node(const std::string & node_name, const std::string & namespace_, const NodeOptions & options = NodeOptions())` | `namespace_` : préfixe, ex. `"rover"` → `/rover/mon_noeud` |

Sans classe : `auto node = rclcpp::Node::make_shared("mon_noeud");` → `rclcpp::Node::SharedPtr`.

**Méthodes utiles (hors create\_\*, vues dans les sections suivantes)**

| Méthode | Retour | Rôle |
| --- | --- | --- |
| `get_name()` | `const char *` | Nom du nœud |
| `get_namespace()` | `const char *` | Namespace (`"/"` par défaut) |
| `get_fully_qualified_name()` | `const char *` | Namespace + nom, ex. `/rover/mon_noeud` |
| `get_logger()` | `rclcpp::Logger` | Logger à passer aux macros `RCLCPP_*` |
| `get_clock()` | `rclcpp::Clock::SharedPtr` | Horloge du nœud (respecte `use_sim_time`) |
| `now()` | `rclcpp::Time` | Heure actuelle ; `.seconds()` → `double`, `.nanoseconds()` → `int64_t` |
| `get_topic_names_and_types()` | `std::map<std::string, std::vector<std::string>>` | Topics visibles sur le réseau |
| `count_publishers(topic)` / `count_subscribers(topic)` | `size_t` | Combien de nœuds publient / écoutent ce topic |

Pour dater un message : `msg.header.stamp = now();` (le `rclcpp::Time` se convertit tout seul en `builtin_interfaces::msg::Time`).

Pour `NodeOptions`, les deux réglages courants : `.use_intra_process_comms(true)` (zéro copie entre nœuds du même process) et `.automatically_declare_parameters_from_overrides(true)`.

## Publisher

Un publisher envoie des messages d'un type `T` sur un topic. On le crée une fois (dans le constructeur) et on appelle `publish()` autant qu'on veut.

**Création**

```cpp
template<typename MessageT>
std::shared_ptr<rclcpp::Publisher<MessageT>>
create_publisher(const std::string & topic_name,
                 const rclcpp::QoS & qos,
                 const rclcpp::PublisherOptions & options = PublisherOptions());
```

| Paramètre | Type | Rôle |
| --- | --- | --- |
| `MessageT` (template) | type de message | Ex. `std_msgs::msg::String`, `geometry_msgs::msg::Twist` |
| `topic_name` | `std::string` | Nom du topic. Sans `/` initial il est relatif au namespace du nœud |
| `qos` | `rclcpp::QoS` | Qualité de service. Un entier (ex. `10`) est converti en `KeepLast(10)` |
| `options` | `PublisherOptions` | Avancé : callback group, events QoS |

**Retour** : `rclcpp::Publisher<MessageT>::SharedPtr`.

**Méthodes du publisher**

| Méthode | Retour | Rôle |
| --- | --- | --- |
| `publish(const MessageT & msg)` | `void` | Envoie une copie du message |
| `publish(std::unique_ptr<MessageT> msg)` | `void` | Envoie en transférant la propriété (zéro copie en intra-process) |
| `get_subscription_count()` | `size_t` | Nombre d'abonnés connectés |
| `get_topic_name()` | `const char *` | Nom complet du topic |
| `get_actual_qos()` | `rclcpp::QoS` | QoS réellement appliquée |

**Exemple complet**

```cpp
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

using namespace std::chrono_literals;

class Talker : public rclcpp::Node
{
public:
  Talker() : Node("talker")
  {
    pub_ = create_publisher<std_msgs::msg::String>("hello", 10);
    timer_ = create_wall_timer(500ms, [this]() {
      std_msgs::msg::String msg;
      msg.data = "hello world " + std::to_string(count_++);
      pub_->publish(msg);
    });
  }

private:
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  int count_ = 0;
};
```

Piège : si `pub_` n'est pas un membre (variable locale du constructeur), il est détruit à la fin du constructeur et le topic disparaît.

## Subscription

Une subscription écoute un topic et appelle ta fonction (callback) à chaque message reçu. Les callbacks ne tournent que pendant `spin`.

**Création**

```cpp
template<typename MessageT, typename CallbackT>
std::shared_ptr<rclcpp::Subscription<MessageT>>
create_subscription(const std::string & topic_name,
                    const rclcpp::QoS & qos,
                    CallbackT && callback,
                    const rclcpp::SubscriptionOptions & options = SubscriptionOptions());
```

| Paramètre | Type | Rôle |
| --- | --- | --- |
| `MessageT` (template) | type de message | Doit être le même que celui du publisher |
| `topic_name` | `std::string` | Topic à écouter |
| `qos` | `rclcpp::QoS` | Doit être **compatible** avec celle du publisher (section QoS) |
| `callback` | lambda, fonction, `std::bind` | Appelé à chaque message |
| `options` | `SubscriptionOptions` | Avancé : `.callback_group`, filtres de contenu |

**Retour** : `rclcpp::Subscription<MessageT>::SharedPtr` — à stocker en membre, sinon la subscription est détruite.

**Signatures de callback acceptées** (la plus simple en premier)

| Signature | Quand l'utiliser |
| --- | --- |
| `void(const MessageT & msg)` | Cas standard, lecture seule |
| `void(MessageT::ConstSharedPtr msg)` | Tu veux garder le message après le callback, sans copie |
| `void(std::unique_ptr<MessageT> msg)` | Tu veux modifier ou déplacer le message |
| `void(const MessageT & msg, const rclcpp::MessageInfo & info)` | Besoin des métadonnées (timestamps de réception, émetteur) |

**Exemple complet**

```cpp
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

class Listener : public rclcpp::Node
{
public:
  Listener() : Node("listener")
  {
    sub_ = create_subscription<std_msgs::msg::String>(
      "hello", 10,
      [this](const std_msgs::msg::String & msg) {
        RCLCPP_INFO(get_logger(), "Reçu : '%s'", msg.data.c_str());
      });
  }

private:
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_;
};
```

Variante avec une méthode au lieu d'une lambda :

```cpp
sub_ = create_subscription<std_msgs::msg::String>(
  "hello", 10, std::bind(&Listener::on_msg, this, std::placeholders::_1));

void on_msg(const std_msgs::msg::String & msg) { /* ... */ }
```

Un callback doit être **court** : avec l'executor par défaut, tant qu'il tourne, aucun autre callback du nœud ne s'exécute.

## Timers

Un timer appelle un callback à intervalle régulier, pendant `spin`. C'est la façon normale de publier à fréquence fixe.

```cpp
template<typename DurationRepT, typename DurationT, typename CallbackT>
rclcpp::WallTimer<CallbackT>::SharedPtr
create_wall_timer(std::chrono::duration<DurationRepT, DurationT> period,
                  CallbackT callback,
                  rclcpp::CallbackGroup::SharedPtr group = nullptr);
```

| Paramètre | Type | Rôle |
| --- | --- | --- |
| `period` | `std::chrono::duration` | Intervalle, ex. `500ms`, `1s` (avec `using namespace std::chrono_literals;`) |
| `callback` | `void()` (lambda ou bind) | Fonction appelée à chaque tick |
| `group` | `CallbackGroup::SharedPtr` | Optionnel, voir Executors |

**Retour** : un timer partagé, à stocker comme `rclcpp::TimerBase::SharedPtr timer_;`.

**Wall timer ou timer ROS ?**

| Fonction | Horloge | Quand |
| --- | --- | --- |
| `create_wall_timer(...)` | Temps réel du système | Cas général sur le robot |
| `rclcpp::create_timer(node, node->get_clock(), period, callback)` | Horloge du nœud (suit `use_sim_time`) | Simulation Gazebo, rejeu de rosbag |

**Méthodes du timer**

| Méthode | Retour | Rôle |
| --- | --- | --- |
| `cancel()` | `void` | Arrête le timer |
| `reset()` | `void` | Le relance (et remet le décompte à zéro) |
| `is_canceled()` | `bool` | Est-il arrêté ? |
| `time_until_trigger()` | `std::chrono::nanoseconds` | Temps avant le prochain tick |

```cpp
using namespace std::chrono_literals;
timer_ = create_wall_timer(100ms, [this]() {
  // exécuté à 10 Hz
});
```

## Paramètres

Les paramètres sont des réglages du nœud modifiables sans recompiler : en ligne de commande, dans un launch file ou à chaud. Un paramètre doit être **déclaré** avant d'être lu. ([tuto](https://docs.ros.org/en/jazzy/Tutorials/Beginner-Client-Libraries/Using-Parameters-In-A-Class-CPP.html))

| Méthode | Paramètres | Retour | Rôle |
| --- | --- | --- | --- |
| `declare_parameter<T>(name, default_value, [descriptor], [ignore_override])` | `std::string`, `T`, `ParameterDescriptor`, `bool` | `T` (la valeur effective) | Déclare et renvoie la valeur : celle passée au lancement, sinon le défaut |
| `get_parameter(name)` | `std::string` | `rclcpp::Parameter` | Lit un paramètre déclaré ; lève `ParameterNotDeclaredException` sinon |
| `get_parameter(name, value)` | `std::string`, `T &` (sortie) | `bool` | Remplit `value` ; `false` si absent, sans exception |
| `set_parameter(param)` | `rclcpp::Parameter` | `SetParametersResult` (`.successful`, `.reason`) | Change une valeur depuis le code |
| `has_parameter(name)` | `std::string` | `bool` | Le paramètre est-il déclaré ? |
| `add_on_set_parameters_callback(cb)` | fonction | `OnSetParametersCallbackHandle::SharedPtr` | Valide/refuse un changement à chaud (handle à garder en membre) |

Types supportés : `bool`, `int64_t`, `double`, `std::string`, `std::vector<uint8_t>` et les tableaux de `bool`, `int64_t`, `double`, `std::string`. Sur un `rclcpp::Parameter` : `.as_bool()`, `.as_int()`, `.as_double()`, `.as_string()`, `.as_double_array()`, ou `.get_value<T>()`.

**Exemple**

```cpp
class Moteur : public rclcpp::Node
{
public:
  Moteur() : Node("moteur")
  {
    port_ = declare_parameter<std::string>("port", "/dev/ttyACM0");
    vmax_ = declare_parameter<double>("vmax", 0.5);

    cb_handle_ = add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & params) {
        rcl_interfaces::msg::SetParametersResult res;
        res.successful = true;
        for (const auto & p : params) {
          if (p.get_name() == "vmax") {
            if (p.as_double() < 0.0) { res.successful = false; res.reason = "vmax < 0"; }
            else { vmax_ = p.as_double(); }
          }
        }
        return res;
      });
  }

private:
  std::string port_;
  double vmax_;
  OnSetParametersCallbackHandle::SharedPtr cb_handle_;
};
```

**Côté ligne de commande**

```bash
ros2 run robot moteur --ros-args -p port:=/dev/ttyUSB0 -p vmax:=0.8
ros2 param list /moteur
ros2 param get /moteur vmax
ros2 param set /moteur vmax 0.3
ros2 run robot moteur --ros-args --params-file config.yaml
```

Format du YAML : `moteur:` → `ros__parameters:` → `vmax: 0.8` (deux underscores dans `ros__parameters`).

## QoS (qualité de service)

La QoS règle comment les messages sont livrés. Si celle du publisher et celle de la subscription sont **incompatibles, aucun message ne passe et rien ne plante** : c'est le bug silencieux n°1 avec les capteurs. ([concept QoS](https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-Quality-of-Service-Settings.html))

**Construire une QoS**

```cpp
rclcpp::QoS qos(10);                          // KeepLast(10), reliable, volatile
rclcpp::QoS qos2 = rclcpp::QoS(rclcpp::KeepLast(5)).best_effort();
rclcpp::QoS qos3 = rclcpp::QoS(1).reliable().transient_local();
```

| Méthode (chaînable, retourne `QoS &`) | Effet |
| --- | --- |
| `.keep_last(size_t depth)` / `.keep_all()` | Historique : garder les N derniers / tous |
| `.reliable()` | Renvoi jusqu'à réception (TCP-like) |
| `.best_effort()` | Pas de renvoi, on accepte les pertes (UDP-like) |
| `.durability_volatile()` | Les nouveaux abonnés ne reçoivent que les messages futurs |
| `.transient_local()` | Le publisher garde les derniers messages pour les abonnés qui arrivent après |
| `.deadline(rclcpp::Duration)` | Période max attendue entre deux messages |
| `.lifespan(rclcpp::Duration)` | Âge max d'un message avant qu'il soit jeté |

**Profils prédéfinis**

| Profil | Réglage | Usage |
| --- | --- | --- |
| `rclcpp::QoS(10)` | reliable, volatile, keep last 10 | Défaut, commandes, messages normaux |
| `rclcpp::SensorDataQoS()` | best effort, volatile, keep last 5 | Capteurs (lidar, caméra, IMU) |
| `rclcpp::ServicesQoS()` | reliable, volatile | Services |
| `rclcpp::ParametersQoS()` | reliable, keep last 1000 | Paramètres |
| `rclcpp::QoS(1).transient_local()` | « latched » | Cartes, `robot_description`, config publiée une fois |

**Compatibilité publisher → subscription**

| Publisher | Subscription | Résultat |
| --- | --- | --- |
| reliable | reliable | OK |
| reliable | best effort | OK |
| best effort | best effort | OK |
| best effort | reliable | **Incompatible, rien ne passe** |
| transient local | volatile | OK |
| volatile | transient local | **Incompatible, rien ne passe** |

Règle pratique : pour écouter un capteur, abonne-toi toujours avec `rclcpp::SensorDataQoS()`, qui accepte les deux. Pour diagnostiquer : `ros2 topic info -v /scan` affiche la QoS de chaque publisher et subscriber.

## Logging

On logge avec des **macros** qui prennent un `rclcpp::Logger` puis un format style `printf`. Les messages vont dans le terminal, dans `/rosout` et dans `~/.ros/log/`. ([concept Logging](https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-Logging.html))

```cpp
RCLCPP_INFO(get_logger(), "Vitesse : %.2f m/s", v);
RCLCPP_WARN(get_logger(), "Batterie faible : %d %%", pct);
RCLCPP_ERROR(get_logger(), "Port %s introuvable", port_.c_str());
```

**Niveaux** (du plus bas au plus haut) : `RCLCPP_DEBUG`, `RCLCPP_INFO`, `RCLCPP_WARN`, `RCLCPP_ERROR`, `RCLCPP_FATAL`. Le niveau par défaut est INFO : les DEBUG sont masqués.

**Variantes** (ajouter le suffixe au nom, ex. `RCLCPP_WARN_THROTTLE`)

| Suffixe | Arguments en plus | Effet |
| --- | --- | --- |
| `_STREAM` | aucun ; le message s'écrit avec `<<` | `RCLCPP_INFO_STREAM(get_logger(), "x=" << x)` |
| `_ONCE` | aucun | N'affiche qu'une seule fois |
| `_THROTTLE` | `clock` (`rclcpp::Clock &`), `duration` en ms | Au plus une fois par période |
| `_SKIPFIRST` | aucun | Ignore le premier appel |
| `_EXPRESSION` | `bool` | N'affiche que si la condition est vraie |

```cpp
// au plus une fois par seconde, même si appelé à 100 Hz
RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "Obstacle à %.2f m", d);
```

Hors d'un nœud (dans `main`, une fonction libre) : `rclcpp::get_logger("nom")` → `rclcpp::Logger`.

**Changer le niveau au lancement**

```bash
ros2 run robot moteur --ros-args --log-level debug              # tout le process
ros2 run robot moteur --ros-args --log-level moteur:=debug       # un seul logger
```

## Services et clients

Un service, c'est une question/réponse : le client envoie une `Request`, le serveur répond une `Response`. À utiliser pour des actions ponctuelles (calibrer, réinitialiser), pas pour un flux continu. ([tuto](https://docs.ros.org/en/jazzy/Tutorials/Beginner-Client-Libraries/Writing-A-Simple-Cpp-Service-And-Client.html))

Les exemples utilisent `example_interfaces/srv/AddTwoInts` : la requête contient `int64 a, b`, la réponse `int64 sum`.

**Côté serveur**

```cpp
template<typename ServiceT, typename CallbackT>
rclcpp::Service<ServiceT>::SharedPtr
create_service(const std::string & service_name,
               CallbackT && callback,
               const rclcpp::QoS & qos = rclcpp::ServicesQoS(),
               rclcpp::CallbackGroup::SharedPtr group = nullptr);
```

| Paramètre | Rôle |
| --- | --- |
| `ServiceT` (template) | Type du service, ex. `example_interfaces::srv::AddTwoInts` |
| `service_name` | Nom du service |
| `callback` | `void(const std::shared_ptr<ServiceT::Request> req, std::shared_ptr<ServiceT::Response> res)` : on remplit `res` |
| `qos`, `group` | Optionnels |

```cpp
srv_ = create_service<example_interfaces::srv::AddTwoInts>(
  "add",
  [](const std::shared_ptr<example_interfaces::srv::AddTwoInts::Request> req,
     std::shared_ptr<example_interfaces::srv::AddTwoInts::Response> res) {
    res->sum = req->a + req->b;
  });
```

**Côté client**

| Méthode | Paramètres | Retour | Rôle |
| --- | --- | --- | --- |
| `create_client<ServiceT>(name, [qos], [group])` | `std::string`, `QoS`, `CallbackGroup::SharedPtr` | `rclcpp::Client<ServiceT>::SharedPtr` | Crée le client |
| `client->wait_for_service(timeout)` | `std::chrono::duration` | `bool` | Attend que le serveur existe ; `false` au timeout |
| `client->service_is_ready()` | — | `bool` | Le serveur est-il là, sans attendre ? |
| `client->async_send_request(request)` | `std::shared_ptr<ServiceT::Request>` | `FutureAndRequestId` (`.future`, `.request_id`) | Envoie sans bloquer |
| `client->async_send_request(request, callback)` | requête, `void(SharedFuture)` | `SharedFutureAndRequestId` | Envoie et appelle `callback` à la réponse |

**Client dans `main`** (on peut bloquer) :

```cpp
auto node = rclcpp::Node::make_shared("add_client");
auto client = node->create_client<example_interfaces::srv::AddTwoInts>("add");

while (!client->wait_for_service(std::chrono::seconds(1))) {
  if (!rclcpp::ok()) return 1;
  RCLCPP_INFO(node->get_logger(), "Service pas encore là...");
}

auto req = std::make_shared<example_interfaces::srv::AddTwoInts::Request>();
req->a = 2; req->b = 3;

auto result = client->async_send_request(req);
if (rclcpp::spin_until_future_complete(node, result) == rclcpp::FutureReturnCode::SUCCESS) {
  RCLCPP_INFO(node->get_logger(), "Somme : %ld", result.get()->sum);
}
```

**Piège** : ne jamais appeler `spin_until_future_complete` *dans* un callback (timer, subscription). Le nœud est déjà en train de spinner, ça bloque pour toujours. Dans un callback, utilise la version `async_send_request(req, callback)`.

En ligne de commande : `ros2 service list`, `ros2 service call /add example_interfaces/srv/AddTwoInts "{a: 2, b: 3}"`.

## Executors et callback groups

L'executor est la boucle qui décide quel callback lancer. `rclcpp::spin(node)` crée en interne un `SingleThreadedExecutor` : **un seul callback à la fois**. On le manipule soi-même pour faire tourner plusieurs nœuds dans un process ou exécuter des callbacks en parallèle. ([concept Executors](https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-Executors.html))

| Classe | Constructeur | Comportement |
| --- | --- | --- |
| `rclcpp::executors::SingleThreadedExecutor` | `()` | Un thread, callbacks un par un |
| `rclcpp::executors::MultiThreadedExecutor` | `(options = ExecutorOptions(), number_of_threads = 0, ...)` ; `0` = nombre de cœurs | Plusieurs threads, callbacks en parallèle selon les groups |
| `rclcpp::experimental::executors::EventsExecutor` | `()` | Expérimental : réagit aux événements, moins de CPU |

**Méthodes communes**

| Méthode | Retour | Rôle |
| --- | --- | --- |
| `add_node(node)` | `void` | Ajoute un nœud à gérer |
| `remove_node(node)` | `void` | Le retire |
| `spin()` | `void` | Boucle bloquante |
| `spin_some([max_duration])` | `void` | Traite le travail disponible puis rend la main |
| `cancel()` | `void` | Fait sortir `spin()` (depuis un autre thread) |

```cpp
rclcpp::executors::MultiThreadedExecutor exec;
exec.add_node(std::make_shared<Lidar>());
exec.add_node(std::make_shared<Moteur>());
exec.spin();
```

**Callback groups** — même avec un `MultiThreadedExecutor`, les callbacks d'un même group ne se chevauchent pas selon son type :

| Type | Effet |
| --- | --- |
| `rclcpp::CallbackGroupType::MutuallyExclusive` | Un seul callback du group à la fois (défaut du nœud) |
| `rclcpp::CallbackGroupType::Reentrant` | Les callbacks du group peuvent tourner en parallèle, même plusieurs fois le même |

`create_callback_group(type)` → `rclcpp::CallbackGroup::SharedPtr`. On le passe à un timer (3ᵉ argument de `create_wall_timer`), à un service ou à un client, ou à une subscription via ses options :

```cpp
group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
rclcpp::SubscriptionOptions opts;
opts.callback_group = group_;
sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
  "scan", rclcpp::SensorDataQoS(), cb, opts);
```

Cas typique : un callback lent (calcul lourd, appel de service) dans son propre group, pour qu'il ne bloque pas la lecture des capteurs. En multi-thread, protège les données partagées entre groups avec un `std::mutex`.

## Package, build et messages courants

Un package C++ se crée avec `ros2 pkg create`, se décrit dans `CMakeLists.txt` + `package.xml`, et se compile avec `colcon` depuis la racine du workspace. ([ament\_cmake](https://docs.ros.org/en/jazzy/How-To-Guides/Ament-CMake-Documentation.html))

```bash
cd ~/ros2_ws/src
ros2 pkg create --build-type ament_cmake robot --dependencies rclcpp std_msgs
```

**CMakeLists.txt minimal**

```cmake
cmake_minimum_required(VERSION 3.8)
project(robot CXX)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(talker src/talker.cpp)
target_link_libraries(talker rclcpp::rclcpp ${std_msgs_TARGETS})

install(TARGETS talker DESTINATION lib/${PROJECT_NAME})

ament_package()
```

Chaque nouvel exécutable = un `add_executable` + `target_link_libraries` + son nom dans `install(TARGETS ...)`. Chaque dépendance = un `find_package` ici **et** un `<depend>nom</depend>` dans `package.xml`.

**Build et lancement**

```bash
cd ~/ros2_ws
rosdep install --from-paths src -y --ignore-src
colcon build --packages-select robot --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
source install/setup.bash
ros2 run robot talker
```

**Commandes CLI pour déboguer**

| Commande | Rôle |
| --- | --- |
| `ros2 node list` / `ros2 node info /talker` | Nœuds actifs et leurs topics |
| `ros2 topic list -t` | Topics avec leur type |
| `ros2 topic echo /hello` | Affiche les messages |
| `ros2 topic hz /hello` | Fréquence de publication |
| `ros2 topic info -v /hello` | Publishers, subscribers et leurs QoS |
| `ros2 topic pub /hello std_msgs/msg/String "{data: 'hi'}"` | Publie à la main |
| `ros2 interface show sensor_msgs/msg/Imu` | Champs d'un type de message |

**Types de messages courants** ([définitions](https://github.com/ros2/common_interfaces/tree/jazzy))

Règle de nommage : le type `CamelCase` s'inclut en `snake_case`, ex. `sensor_msgs::msg::LaserScan` → `#include <sensor_msgs/msg/laser_scan.hpp>`. Chaque package utilisé doit être dans `find_package` et `package.xml`.

| Type C++ | Header | Champs principaux | Usage |
| --- | --- | --- | --- |
| `std_msgs::msg::String` | `std_msgs/msg/string.hpp` | `data` | Texte, tests |
| `std_msgs::msg::Float64` / `Int32` / `Bool` | `std_msgs/msg/float64.hpp`… | `data` | Une valeur simple |
| `geometry_msgs::msg::Twist` | `geometry_msgs/msg/twist.hpp` | `linear.x`, `angular.z` | Commande de vitesse (`/cmd_vel`) |
| `sensor_msgs::msg::LaserScan` | `sensor_msgs/msg/laser_scan.hpp` | `ranges`, `angle_min`, `angle_increment` | Lidar 2D (`/scan`) |
| `sensor_msgs::msg::Imu` | `sensor_msgs/msg/imu.hpp` | `orientation`, `angular_velocity`, `linear_acceleration` | Centrale inertielle |
| `sensor_msgs::msg::Range` | `sensor_msgs/msg/range.hpp` | `range`, `min_range`, `max_range` | Ultrason, IR |
| `nav_msgs::msg::Odometry` | `nav_msgs/msg/odometry.hpp` | `pose.pose`, `twist.twist` | Odométrie (`/odom`) |
| `geometry_msgs::msg::TransformStamped` | `geometry_msgs/msg/transform_stamped.hpp` | `header`, `child_frame_id`, `transform` | TF |

Les messages capteurs ont un `header` : remplis toujours `header.stamp = now();` et `header.frame_id`, sinon TF et slam\_toolbox ne peuvent pas les exploiter.

## Découper son code en plusieurs fichiers

Le principe : **les headers déclarent, les `.cpp` implémentent, et chaque `main()` tient en 5 lignes**. Tout le code réel va dans une bibliothèque interne au package, que chaque exécutable réutilise. Le code qui ne dépend pas de ROS (calculs, protocole série) est séparé du code ROS : il devient testable sans lancer ROS.

**Arborescence d'un package bien découpé**

```
src/robot/
├── CMakeLists.txt
├── package.xml
├── include/robot/              ← headers publics (.hpp), toujours dans un sous-dossier au nom du package
│   ├── conversions.hpp         ← fonctions pures, sans ROS
│   ├── serial_link.hpp         ← classe de communication Arduino, sans ROS
│   └── motor_node.hpp          ← déclaration de la classe nœud
├── src/
│   ├── conversions.cpp
│   ├── serial_link.cpp
│   ├── motor_node.cpp          ← implémentation du nœud
│   ├── motor_main.cpp          ← main() du nœud moteur
│   └── spammer_main.cpp        ← main() d'un autre nœud
├── launch/                     ← launch files (section Launch files)
├── config/                     ← fichiers YAML de paramètres
└── test/                       ← tests unitaires (section Tester)
```

Pourquoi `include/robot/` et pas `include/` directement : on écrit `#include "robot/motor_node.hpp"`. Le préfixe évite les collisions de noms avec les headers d'autres packages (deux packages peuvent avoir un `utils.hpp`).

**1. Un header de fonctions pures — `include/robot/conversions.hpp`**

```cpp
#pragma once                     // empêche une double inclusion

#include <utility>

namespace robot                  // tout ton code dans un namespace
{

// Convertit une vitesse (v en m/s, w en rad/s) en PWM gauche/droite dans [-255, 255]
std::pair<int, int> twist_to_pwm(double v, double w,
                                 double half_track = 0.1, double vmax = 0.5);

}  // namespace robot
```

**2. Le header du nœud — `include/robot/motor_node.hpp`**

```cpp
#pragma once

#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>

#include "robot/serial_link.hpp"

namespace robot
{

class MotorNode : public rclcpp::Node
{
public:
  explicit MotorNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void on_cmd_vel(const geometry_msgs::msg::Twist & msg);

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_;
  std::unique_ptr<SerialLink> serial_;
};

}  // namespace robot
```

Le constructeur prend un `NodeOptions` : ça ne coûte rien et ça permet plus tard d'en faire un component (section suivante).

**3. L'implémentation — `src/motor_node.cpp`**

```cpp
#include "robot/motor_node.hpp"
#include "robot/conversions.hpp"

namespace robot
{

MotorNode::MotorNode(const rclcpp::NodeOptions & options)
: Node("motor", options)
{
  const auto port = declare_parameter<std::string>("port", "/dev/ttyACM0");
  serial_ = std::make_unique<SerialLink>(port, 115200);

  sub_ = create_subscription<geometry_msgs::msg::Twist>(
    "cmd_vel", 10,
    [this](const geometry_msgs::msg::Twist & msg) { on_cmd_vel(msg); });
}

void MotorNode::on_cmd_vel(const geometry_msgs::msg::Twist & msg)
{
  const auto [left, right] = twist_to_pwm(msg.linear.x, msg.angular.z);
  serial_->send_line("M," + std::to_string(left) + "," + std::to_string(right));
}

}  // namespace robot
```

**4. Le `main` — `src/motor_main.cpp`**

```cpp
#include "robot/motor_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<robot::MotorNode>());
  rclcpp::shutdown();
  return 0;
}
```

**5. Le `CMakeLists.txt` complet**

```cmake
cmake_minimum_required(VERSION 3.8)
project(robot CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

# --- Bibliothèque interne : tout le code sauf les main() ---
add_library(robot_core
  src/conversions.cpp
  src/serial_link.cpp
  src/motor_node.cpp
)
target_include_directories(robot_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(robot_core PUBLIC
  rclcpp::rclcpp
  ${std_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
)

# --- Exécutables : un main() chacun, liés à la bibliothèque ---
add_executable(motor src/motor_main.cpp)
target_link_libraries(motor robot_core)

add_executable(spammer src/spammer_main.cpp)
target_link_libraries(spammer robot_core)

# --- Installation ---
install(TARGETS robot_core motor spammer
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

ament_package()
```

Ce que fait chaque bloc :

| Ligne | Explication |
| --- | --- |
| `add_library(robot_core ...)` | Compile les `.cpp` partagés **une seule fois** dans une bibliothèque. Sans ça, chaque exécutable recompilerait les mêmes fichiers. |
| `target_include_directories(... PUBLIC ...)` | Dit où sont les headers. `PUBLIC` : ce chemin est aussi donné à tout ce qui se lie à `robot_core`, donc les exécutables trouvent `robot/xxx.hpp` sans rien ajouter. |
| `$<BUILD_INTERFACE:...>` / `$<INSTALL_INTERFACE:...>` | Chemin pendant la compilation (dans `src/`) / chemin une fois installé (dans `install/`). |
| `target_link_libraries(robot_core PUBLIC rclcpp::rclcpp ...)` | Les dépendances ROS de la bibliothèque, transmises aux exécutables grâce à `PUBLIC`. |
| `target_link_libraries(motor robot_core)` | L'exécutable récupère le code, les headers et les dépendances ROS d'un coup. |
| `RUNTIME DESTINATION lib/${PROJECT_NAME}` | Dossier où `ros2 run robot motor` va chercher l'exécutable. Ne pas mettre `bin/`. |
| `install(DIRECTORY launch config ...)` | Copie les launch files et YAML dans `install/robot/share/robot/`. **Supprime les dossiers qui n'existent pas encore** de cette ligne, sinon le build échoue. |

`PUBLIC` ou `PRIVATE` ? `PRIVATE` = utilisé seulement à l'intérieur (dans les `.cpp`). `PUBLIC` = apparaît aussi dans tes headers, donc nécessaire à ceux qui les incluent. Un header de `robot_core` inclut `rclcpp.hpp`, donc `rclcpp` est `PUBLIC`.

**Check-list quand tu ajoutes quelque chose**

| Tu ajoutes | À faire |
| --- | --- |
| Un fichier `.cpp` de code partagé | L'ajouter dans `add_library(robot_core ...)` |
| Un header | Le mettre dans `include/robot/`, rien d'autre (CMake ne liste pas les headers) |
| Un nouveau nœud | Un `xxx_main.cpp` + `add_executable` + `target_link_libraries(xxx robot_core)` + son nom dans `install(TARGETS ...)` |
| Une dépendance (ex. `sensor_msgs`) | `find_package(sensor_msgs REQUIRED)` + `${sensor_msgs_TARGETS}` dans `target_link_libraries` + `<depend>sensor_msgs</depend>` dans `package.xml` |
| Une dépendance système (ex. une lib apt) | `find_package(...)` + `target_link_libraries` + `<depend>` avec sa clé rosdep, puis `rosdep install --from-paths src -y --ignore-src` |

**Bonnes pratiques pour les headers**

- `#pragma once` en première ligne de chaque `.hpp`.
- Jamais de `using namespace ...;` dans un header : il s'appliquerait à tous les fichiers qui l'incluent.
- Un header n'inclut que ce dont il a besoin pour ses **déclarations**. Les includes nécessaires seulement à l'implémentation vont dans le `.cpp`.
- Une classe = un `.hpp` + un `.cpp` du même nom.
- Tout dans `namespace robot { ... }`, pour éviter les conflits de noms avec les autres bibliothèques.

**Partager la bibliothèque avec un autre package** (plus tard, si `robot_drivers` veut utiliser `robot_core`) : ajouter `EXPORT export_robot` dans `install(TARGETS ...)`, puis `ament_export_targets(export_robot HAS_LIBRARY_TARGET)` et `ament_export_dependencies(rclcpp std_msgs geometry_msgs)` avant `ament_package()`. L'autre package fait alors `find_package(robot REQUIRED)` et `target_link_libraries(... robot::robot_core)`. ([guide ament\_cmake](https://docs.ros.org/en/jazzy/How-To-Guides/Ament-CMake-Documentation.html))

## Plusieurs nœuds dans un process : components

Par défaut, chaque nœud = un exécutable = un process. Ça suffit pour commencer. Les **components** permettent de charger plusieurs nœuds dans un seul process. Les messages passent alors sans copie ni sérialisation (intra-process), ce qui compte pour les gros messages (images, nuages de points) et sur un Pi. ([concept Composition](https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-Composition.html))

À garder pour plus tard : commence avec un exécutable par nœud et passe aux components si les performances l'exigent.

**Trois choses changent par rapport à un nœud normal**

1. Le constructeur prend `const rclcpp::NodeOptions & options` (déjà le cas dans la section précédente).
2. Une macro à la fin du `.cpp` enregistre la classe :

```cpp
// à la fin de src/motor_node.cpp, hors du namespace
#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(robot::MotorNode)
```

3. Le CMake compile le nœud en bibliothèque partagée et génère l'exécutable tout seul :

```cmake
find_package(rclcpp_components REQUIRED)

add_library(motor_component SHARED src/motor_node.cpp)
target_link_libraries(motor_component PUBLIC robot_core rclcpp_components::component)

rclcpp_components_register_node(motor_component
  PLUGIN "robot::MotorNode"
  EXECUTABLE motor
)

install(TARGETS motor_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
```

Et `<depend>rclcpp_components</depend>` dans `package.xml`. `motor_main.cpp` n'est plus nécessaire : `EXECUTABLE motor` génère un exécutable équivalent, et `ros2 run robot motor` marche toujours.

Attention : avec cette méthode, `motor_node.cpp` ne doit plus faire partie de `robot_core` (sinon il est compilé deux fois). `robot_core` garde le code sans ROS.

Autre piège : `robot_core` est une bibliothèque statique, et la lier dans une bibliothèque partagée donne l'erreur `relocation ... recompile with -fPIC`. Ajoute `set_target_properties(robot_core PROPERTIES POSITION_INDEPENDENT_CODE ON)` juste après son `add_library`.

**Charger plusieurs components dans un process**

```bash
ros2 run rclcpp_components component_container          # terminal 1 : le conteneur vide
ros2 component load /ComponentManager robot robot::MotorNode   # terminal 2
ros2 component list
```

En pratique, on le fait dans un launch file avec `ComposableNodeContainer` (section suivante).

## Launch files et fichiers de config

Un **launch file** démarre plusieurs nœuds d'une seule commande, avec leurs paramètres, leurs noms et leurs remappings de topics. Il remplace les terminaux ouverts à la main dès que tu as plus de deux nœuds. On les écrit en Python (le plus courant), en XML ou en YAML. ([tuto launch](https://docs.ros.org/en/jazzy/Tutorials/Intermediate/Launch/Creating-Launch-Files.html))

**Le fichier de paramètres — `config/robot.yaml`**

```yaml
motor:                    # nom du nœud (celui passé à Node("motor"))
  ros__parameters:        # deux underscores, obligatoire
    port: /dev/ttyACM0
    vmax: 0.5

spammer:
  ros__parameters:
    rate_hz: 10.0
```

`/**:` à la place d'un nom de nœud applique les paramètres à tous les nœuds.

**Le launch file — `launch/robot.launch.py`**

```python
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(get_package_share_directory('robot'), 'config', 'robot.yaml')

    return LaunchDescription([
        # argument modifiable en ligne de commande : port:=/dev/ttyUSB0
        DeclareLaunchArgument('port', default_value='/dev/ttyACM0'),

        Node(
            package='robot',
            executable='motor',
            name='motor',
            parameters=[config, {'port': LaunchConfiguration('port')}],
            output='screen',
        ),
        Node(
            package='robot',
            executable='spammer',
            parameters=[config],
            remappings=[('hello', 'chatter')],   # le topic "hello" devient "chatter"
            output='screen',
        ),
    ])
```

| Champ de `Node(...)` | Rôle |
| --- | --- |
| `package`, `executable` | Comme dans `ros2 run <package> <executable>` |
| `name` | Renomme le nœud (doit correspondre à la clé dans le YAML) |
| `namespace` | Préfixe tous ses topics, ex. `'rover1'` → `/rover1/cmd_vel` |
| `parameters` | Liste de fichiers YAML et/ou de dictionnaires ; le dernier gagne |
| `remappings` | Liste de `(ancien, nouveau)` pour renommer des topics sans toucher au code |
| `output='screen'` | Affiche les logs du nœud dans le terminal |
| `respawn=True` | Relance le nœud s'il plante |
| `arguments` | Arguments en ligne de commande, ex. `['--ros-args', '--log-level', 'debug']` |

**Installer et lancer**

Dans le `CMakeLists.txt` : `install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})`. Dans `package.xml` : `<exec_depend>ros2launch</exec_depend>`. Puis :

```bash
colcon build --symlink-install
source install/setup.bash
ros2 launch robot robot.launch.py
ros2 launch robot robot.launch.py port:=/dev/ttyUSB0      # avec un argument
ros2 launch robot robot.launch.py --show-args             # liste les arguments
```

Avec `--symlink-install`, les modifications du `.launch.py` et du `.yaml` sont prises en compte sans rebuild : `install/` contient des liens vers `src/`. Sans cette option, il faut rebuilder après chaque modification.

**Lancer des components dans un seul process**

```python
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode

container = ComposableNodeContainer(
    name='robot_container',
    namespace='',
    package='rclcpp_components',
    executable='component_container',
    composable_node_descriptions=[
        ComposableNode(package='robot', plugin='robot::MotorNode', name='motor',
                       extra_arguments=[{'use_intra_process_comms': True}]),
    ],
    output='screen',
)
```

**Inclure un autre launch file** (par exemple celui du driver lidar) : `IncludeLaunchDescription(PythonLaunchDescriptionSource(chemin))`, avec `from launch.actions import IncludeLaunchDescription` et `from launch.launch_description_sources import PythonLaunchDescriptionSource`.

## Messages et services personnalisés

Quand aucun type standard ne convient (une commande moteur avec tes propres champs, un état de batterie…), tu définis le tien dans un fichier `.msg`. ROS génère alors automatiquement les classes C++ et Python. Les définitions vont dans un **package séparé**, par convention `<projet>_interfaces` : les autres packages en dépendent sans dépendre de ton code. ([tuto interfaces](https://docs.ros.org/en/jazzy/Tutorials/Beginner-Client-Libraries/Custom-ROS2-Interfaces.html))

Avant d'en créer un, vérifie qu'un type standard ne fait pas déjà l'affaire (`ros2 interface list`) : les outils (RViz, Nav2, rosbag) comprennent les types standards, pas les tiens.

**1. Créer le package**

```bash
cd ~/new_bot/src
ros2 pkg create --build-type ament_cmake --license MIT robot_interfaces
mkdir -p robot_interfaces/msg robot_interfaces/srv
rm -rf robot_interfaces/include robot_interfaces/src
```

**2. Écrire les définitions**

`msg/MotorCmd.msg` :

```
std_msgs/Header header
int16 left_pwm        # -255 à 255
int16 right_pwm
bool enabled true     # valeur par défaut
```

`srv/SetSpeedLimit.srv` (requête, `---`, réponse) :

```
float64 vmax
---
bool success
string message
```

Les noms de fichiers sont en `CamelCase`, les champs en `snake_case`.

| Types disponibles | Exemples |
| --- | --- |
| Entiers | `int8` … `int64`, `uint8` … `uint64` |
| Flottants, booléen, texte | `float32`, `float64`, `bool`, `string` |
| Tableaux | `float64[]` (taille variable), `float64[3]` (fixe), `int32[<=10]` (borné) |
| Autres messages | `geometry_msgs/Twist`, `std_msgs/Header` |
| Constantes | `uint8 MODE_AUTO=1` (majuscules) |

**3. `CMakeLists.txt` du package d'interfaces**

```cmake
cmake_minimum_required(VERSION 3.8)
project(robot_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/MotorCmd.msg"
  "srv/SetSpeedLimit.srv"
  DEPENDENCIES std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
```

**4. `package.xml`** — ces trois lignes sont obligatoires, en plus de `<depend>std_msgs</depend>` :

```xml
<buildtool_depend>rosidl_default_generators</buildtool_depend>
<exec_depend>rosidl_default_runtime</exec_depend>
<member_of_group>rosidl_interface_packages</member_of_group>
```

**5. Compiler et vérifier**

```bash
cd ~/new_bot
colcon build --packages-select robot_interfaces
source install/setup.bash
ros2 interface show robot_interfaces/msg/MotorCmd
```

**6. Utiliser le message dans `robot`**

| Où | Quoi |
| --- | --- |
| `package.xml` de `robot` | `<depend>robot_interfaces</depend>` |
| `CMakeLists.txt` de `robot` | `find_package(robot_interfaces REQUIRED)` + `${robot_interfaces_TARGETS}` dans `target_link_libraries` |
| Code C++ | `#include <robot_interfaces/msg/motor_cmd.hpp>` et le type `robot_interfaces::msg::MotorCmd` |
| Service | `#include <robot_interfaces/srv/set_speed_limit.hpp>`, type `robot_interfaces::srv::SetSpeedLimit` |

Colcon compile `robot_interfaces` avant `robot` tout seul, grâce au `<depend>`. Après avoir créé le nouveau package, re-source `install/setup.bash` dans tous tes terminaux.

Si tu modifies un `.msg`, le format change : rebuild **tous** les packages qui l'utilisent, et sur **toutes** les machines (serveur et Pi). Deux machines avec des versions différentes d'un message ne se comprennent pas.

## colcon en détail

`colcon` trouve tous les packages dans `src/`, les trie selon leurs dépendances (`<depend>` des `package.xml`), puis lance CMake et make sur chacun. La commande de base suffit dans 90 % des cas ; les options ci-dessous servent à aller plus vite ou à dépanner. ([tuto colcon](https://docs.ros.org/en/jazzy/Tutorials/Beginner-Client-Libraries/Colcon-Tutorial.html), [doc colcon](https://colcon.readthedocs.io/))

**La commande de tous les jours**

```bash
cd ~/new_bot
colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON -DCMAKE_BUILD_TYPE=RelWithDebInfo
```

**Options utiles**

| Option | Effet |
| --- | --- |
| `--symlink-install` | `install/` contient des liens vers `src/` pour les fichiers non compilés (launch, YAML, Python) : pas besoin de rebuild quand tu les modifies |
| `--packages-select robot` | Compile **seulement** ce package (plus rapide quand tu en as plusieurs) |
| `--packages-up-to robot` | Compile ce package et tout ce dont il dépend |
| `--packages-skip robot_interfaces` | Saute un package |
| `--cmake-args -DCMAKE_BUILD_TYPE=Debug` | Type de build (tableau ci-dessous) |
| `--cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON` | Génère `compile_commands.json` pour clangd |
| `--cmake-clean-cache` | Vide le cache CMake : à utiliser après un gros changement de `CMakeLists.txt` qui ne semble pas pris en compte |
| `--event-handlers console_direct+` | Affiche toute la sortie du compilateur en direct (utile quand une erreur est tronquée) |
| `--parallel-workers 1` | Un seul package compilé à la fois (pour le Pi) |
| `--continue-on-error` | Continue avec les autres packages si l'un échoue |

**Types de build**

| Type | Optimisation | Symboles de debug | Usage |
| --- | --- | --- | --- |
| `Debug` | Aucune | Oui | Déboguer pas à pas avec gdb |
| `RelWithDebInfo` | Oui (`-O2`) | Oui | **Par défaut pendant le dev** : rapide et débogable |
| `Release` | Oui (`-O3`) | Non | Version finale sur le robot |

Quand tu changes de type de build, ajoute `--cmake-clean-cache` une fois, ou supprime `build/`.

**Nettoyer**

```bash
rm -rf build/robot install/robot          # un seul package
rm -rf build install log                  # tout le workspace
```

Nettoie quand : un fichier supprimé existe encore dans `install/`, tu as renommé un package ou un exécutable, tu as changé de type de build, ou une erreur incompréhensible apparaît après une modification du `CMakeLists.txt`.

**Compiler sur le Raspberry Pi**

Le compilateur C++ peut prendre plus de 1 Go de RAM par fichier avec rclcpp. Le Pi lance plusieurs compilations en parallèle, manque de mémoire, et le système tue le compilateur : le build s'arrête avec `c++: fatal error: Killed signal terminated program cc1plus`.

```bash
# Limiter le parallélisme
MAKEFLAGS="-j2" colcon build --parallel-workers 1 --symlink-install

# Ajouter 2 Go de swap (une seule fois)
sudo fallocate -l 2G /swapfile && sudo chmod 600 /swapfile
sudo mkswap /swapfile && sudo swapon /swapfile
echo '/swapfile none swap sw 0 0' | sudo tee -a /etc/fstab
```

Autre stratégie : compiler et tester sur la VM, et ne rebuilder sur le Pi qu'avec `--packages-select` pour le package modifié.

**Lister et inspecter**

```bash
colcon list                 # packages trouvés dans src/
colcon graph                # ordre de compilation et dépendances
ros2 pkg executables robot  # exécutables installés d'un package
```

## Tester

Il y a trois niveaux de test : **à la main** avec la CLI `ros2` (le plus rapide pendant le dev), **en rejouant des données enregistrées** avec rosbag (pour tester sans le robot), et **automatiquement** avec des tests unitaires gtest (pour ne pas casser ce qui marchait).

### 1. À la main avec la CLI

**Observer**

| Commande | Rôle |
| --- | --- |
| `ros2 node list` | Nœuds actifs |
| `ros2 node info /motor` | Topics, services et paramètres d'un nœud |
| `ros2 topic list -t` | Topics et leurs types |
| `ros2 topic echo /cmd_vel` | Affiche les messages |
| `ros2 topic echo /scan --field ranges --once` | Un seul champ d'un seul message |
| `ros2 topic hz /scan` | Fréquence réelle |
| `ros2 topic bw /scan` | Débit en octets/s |
| `ros2 topic info -v /scan` | Publishers, subscribers, QoS de chacun |
| `ros2 param dump /motor` | Tous les paramètres d'un nœud, au format YAML |

**Simuler des entrées** (tester un nœud sans le reste du robot)

```bash
# Un message, une fois
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}, angular: {z: 0.0}}"

# En continu à 10 Hz (Ctrl+C pour arrêter)
ros2 topic pub --rate 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}"

# Appeler un service
ros2 service call /set_speed_limit robot_interfaces/srv/SetSpeedLimit "{vmax: 0.3}"

# Changer un paramètre à chaud
ros2 param set /motor vmax 0.3
```

Les champs non précisés valent 0. Pour savoir quoi écrire : `ros2 interface proto geometry_msgs/msg/Twist` affiche un modèle prêt à copier.

### 2. Enregistrer et rejouer avec rosbag

Un **bag** enregistre des topics dans un fichier. Tu enregistres une fois sur le Pi avec les vrais capteurs, puis tu rejoues ce fichier sur la VM autant de fois que tu veux pour tester ton code de traitement. ([tuto rosbag](https://docs.ros.org/en/jazzy/Tutorials/Beginner-CLI-Tools/Recording-And-Playing-Back-Data/Recording-And-Playing-Back-Data.html))

```bash
ros2 bag record /scan /imu/data_raw /odom -o test_couloir   # sur le Pi, Ctrl+C pour arrêter
ros2 bag info test_couloir                                  # durée, topics, nombre de messages
ros2 bag play test_couloir                                  # sur la VM, après copie du dossier
ros2 bag play test_couloir --loop --rate 0.5                # en boucle, au ralenti
```

`ros2 bag record -a` enregistre tous les topics. Évite-le avec une caméra : les fichiers grossissent très vite. Pour copier un bag vers la VM : `scp -r mbot@Lampe:~/test_couloir .`

### 3. Tests unitaires avec gtest

C'est là que le découpage du code paie : `twist_to_pwm` ne dépend pas de ROS, donc se teste en une ligne, sans lancer de nœud. ([tuto tests C++](https://docs.ros.org/en/jazzy/Tutorials/Intermediate/Testing/Cpp.html))

**`test/test_conversions.cpp`**

```cpp
#include <gtest/gtest.h>
#include "robot/conversions.hpp"

TEST(Conversions, ArretDonneZero)
{
  const auto [l, r] = robot::twist_to_pwm(0.0, 0.0);
  EXPECT_EQ(l, 0);
  EXPECT_EQ(r, 0);
}

TEST(Conversions, VitesseMaxBornee)
{
  const auto [l, r] = robot::twist_to_pwm(10.0, 0.0);   // bien au-dessus de vmax
  EXPECT_LE(l, 255);
  EXPECT_LE(r, 255);
}

TEST(Conversions, RotationSurPlace)
{
  const auto [l, r] = robot::twist_to_pwm(0.0, 1.0);
  EXPECT_EQ(l, -r);    // roues en sens opposés
}
```

**`CMakeLists.txt`**, avant `ament_package()` :

```cmake
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_conversions test/test_conversions.cpp)
  target_link_libraries(test_conversions robot_core)
endif()
```

**`package.xml`** : `<test_depend>ament_cmake_gtest</test_depend>`. Si le paquet manque : `sudo apt install ros-jazzy-ament-cmake-gtest`, ou `rosdep install --from-paths src -y --ignore-src`.

**Lancer les tests**

```bash
colcon build --packages-select robot
colcon test --packages-select robot
colcon test-result --verbose          # détail des tests qui ont échoué
```

Pas besoin d'écrire de `main()` : `ament_add_gtest` fournit celui de gtest.

| Macro gtest | Vérifie | Si échec |
| --- | --- | --- |
| `EXPECT_EQ(a, b)` / `EXPECT_NE` | a == b / a != b | Continue le test |
| `EXPECT_LT`, `EXPECT_LE`, `EXPECT_GT`, `EXPECT_GE` | <, ≤, >, ≥ | Continue |
| `EXPECT_NEAR(a, b, tol)` | \|a − b\| ≤ tol (pour les flottants) | Continue |
| `EXPECT_TRUE(c)` / `EXPECT_FALSE(c)` | Booléen | Continue |
| `EXPECT_THROW(code, Type)` | `code` lève une exception `Type` | Continue |
| `ASSERT_...` (mêmes suffixes) | Pareil | **Arrête** le test immédiatement |

**Tester un nœud ROS** : c'est possible (créer le nœud dans le test, publier, faire `spin_some`, vérifier ce qui a été reçu), mais plus lourd. Il faut `rclcpp::init` et `rclcpp::shutdown` autour des tests. Règle pratique : mets le maximum de logique dans des fonctions et classes sans ROS, testées par gtest, et garde des nœuds minces qui ne font que relier ROS à ce code.

## Déboguer

Un nœud qui plante affiche souvent juste `[ros2run]: Segmentation fault` ou `process has died`. Pour savoir **où**, il faut un débogueur (gdb) et un build avec symboles (`Debug` ou `RelWithDebInfo`). ([backtraces dans ROS 2](https://docs.ros.org/en/jazzy/How-To-Guides/Getting-Backtraces-in-ROS-2.html))

### 1. gdb en ligne de commande

```bash
colcon build --packages-select robot --cmake-args -DCMAKE_BUILD_TYPE=Debug
source install/setup.bash
ros2 run --prefix 'gdb -ex run --args' robot motor
```

`--prefix` lance l'exécutable à travers gdb. Quand ça plante, gdb s'arrête sur la ligne fautive :

| Commande gdb | Effet |
| --- | --- |
| `bt` | Pile d'appels : quelle fonction a appelé quoi jusqu'au crash. **La première chose à taper.** |
| `frame 3` | Se place au niveau 3 de la pile |
| `print variable` (`p`) | Affiche une variable |
| `info locals` | Toutes les variables locales |
| `break fichier.cpp:42` (`b`) | Point d'arrêt à la ligne 42 |
| `continue` (`c`) / `next` (`n`) / `step` (`s`) | Reprendre / ligne suivante / entrer dans la fonction |
| `quit` (`q`) | Quitter |

Dans un launch file : `Node(..., prefix=['gdb -ex run --args'], output='screen')`. Ou, pour garder la console libre : `prefix=['xterm -e gdb -ex run --args']` sur une machine avec écran.

### 2. Le débogueur graphique de VS Code

VS Code ne charge pas l'environnement ROS tout seul. La méthode la plus fiable : lancer le nœud avec **gdbserver** dans un terminal, puis y connecter VS Code. Il faut l'extension **C/C++** (`ms-vscode.cpptools`) installée côté SSH.

```bash
# terminal : le nœud attend le débogueur sur le port 3000
ros2 run --prefix 'gdbserver localhost:3000' robot motor
```

`.vscode/launch.json` :

```json
{
  "version": "0.2.0",
  "configurations": [
    {
      "name": "ROS: attach gdbserver",
      "type": "cppdbg",
      "request": "launch",
      "program": "${workspaceFolder}/install/robot/lib/robot/motor",
      "miDebuggerServerAddress": "localhost:3000",
      "cwd": "${workspaceFolder}",
      "MIMode": "gdb",
      "miDebuggerPath": "/usr/bin/gdb"
    }
  ]
}
```

Puis F5 : VS Code se connecte, tu poses des points d'arrêt en cliquant à gauche des numéros de ligne, et tu inspectes les variables dans le panneau de gauche. Change `program` pour déboguer un autre exécutable.

### 3. Sanitizers : trouver les bugs mémoire

AddressSanitizer détecte les accès hors tableau, les use-after-free et les fuites, avec le fichier et la ligne exacts. Le programme est 2 fois plus lent : à activer seulement pour chercher un bug.

```bash
colcon build --packages-select robot --cmake-clean-cache \
  --cmake-args -DCMAKE_BUILD_TYPE=Debug \
  -DCMAKE_CXX_FLAGS="-fsanitize=address,undefined -fno-omit-frame-pointer"
```

Rebuild ensuite sans ces flags (avec `--cmake-clean-cache`) pour revenir à la normale.

### 4. Logs

| Où | Contenu |
| --- | --- |
| Terminal du nœud | Sortie des `RCLCPP_*` (avec `output='screen'` dans un launch) |
| `~/.ros/log/` | Un fichier par exécution, même quand le terminal est fermé |
| Topic `/rosout` | Les logs de tous les nœuds : `ros2 topic echo /rosout` |
| `~/new_bot/log/latest_build/` | Sortie complète du dernier `colcon build` |

Passer un nœud en mode verbeux : `ros2 run robot motor --ros-args --log-level debug`.

**Méthode quand « rien ne se passe »** (pas de crash mais pas de résultat) :

1. Le nœud tourne ? `ros2 node list`
2. Il publie ou s'abonne sur le bon topic ? `ros2 node info /motor` (attention au `/` et au namespace)
3. Des messages arrivent ? `ros2 topic hz /cmd_vel`
4. Les QoS sont compatibles ? `ros2 topic info -v /cmd_vel`
5. Les paramètres sont les bons ? `ros2 param dump /motor`
6. Le callback est appelé ? Ajoute un `RCLCPP_INFO` au début du callback.

## Environnement VS Code

VS Code tourne sur le Mac, mais avec **Remote-SSH** tout le reste (fichiers, compilation, extensions de langage) tourne sur la machine distante : Pi ou VM. Les extensions doivent donc être installées **côté SSH**, pas seulement en local. ([Remote-SSH](https://code.visualstudio.com/docs/remote/ssh))

**Connexion**

`~/.ssh/config` sur le Mac :

```
Host ros-dev
    HostName 192.168.1.60      # IP de la VM
    User choki

Host mbot
    HostName 192.168.1.50      # IP du Pi
    User mbot
```

Puis Ctrl+Shift+P → « Remote-SSH: Connect to Host », et **File → Open Folder → la racine du workspace** (`~/new_bot`), jamais un package.

**Extensions (côté SSH)**

| Extension | Rôle |
| --- | --- |
| clangd (LLVM) | Autocomplétion, erreurs en direct, aller à la définition |
| C/C++ (Microsoft, `ms-vscode.cpptools`) | Uniquement pour le débogueur ; son IntelliSense est désactivé |
| CMake Tools (optionnel) | Coloration et aide sur les `CMakeLists.txt` |
| Robot Developer Extensions for ROS 2 (optionnel) | Commandes ROS dans la palette, aperçu URDF |

Pour qu'elles s'installent automatiquement sur chaque nouvelle machine, dans les réglages **User** du Mac :

```json
"remote.SSH.defaultExtensions": [
  "llvm-vs-code-extensions.vscode-clangd",
  "ms-vscode.cpptools"
]
```

**Fichiers de config du workspace**

`.vscode/settings.json` :

```json
{
  "clangd.path": "/usr/bin/clangd",
  "clangd.arguments": ["--query-driver=/usr/bin/g++,/usr/bin/c++", "--header-insertion=never"],
  "C_Cpp.intelliSenseEngine": "disabled"
}
```

`.clangd` :

```yaml
CompileFlags:
  Remove: [-fno-canonical-system-headers]
Index:
  Background: Build
InlayHints:
  Enabled: true
```

`compile_commands.json` : un lien à la racine vers celui de colcon, à créer une fois après le premier build :

```bash
ln -sf build/robot/compile_commands.json compile_commands.json
```

Avec plusieurs packages, fusionne-les après chaque build qui ajoute des fichiers : `jq -s 'add' build/*/compile_commands.json > compile_commands.json`.

`.vscode/tasks.json` (Ctrl+Shift+B = build) :

```json
{
  "version": "2.0.0",
  "tasks": [
    {
      "label": "colcon build",
      "type": "shell",
      "command": "source /opt/ros/jazzy/setup.bash && colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON -DCMAKE_BUILD_TYPE=RelWithDebInfo",
      "options": { "cwd": "${workspaceFolder}" },
      "group": { "kind": "build", "isDefault": true },
      "problemMatcher": "$gcc"
    }
  ]
}
```

**Si l'autocomplétion ne marche pas** (ce qu'on a vécu sur le Pi)

1. L'extension clangd est-elle installée **côté SSH** ? Sa fiche ne doit pas afficher « Install in SSH: … ».
2. Le binaire existe ? `which clangd` sur la machine distante, sinon `sudo apt install clangd`.
3. L'extension démarre ? Output → la liste doit contenir **clangd**. Sinon : Output → « Extension Host (Remote) » pour l'erreur.
4. `compile_commands.json` existe à la racine ? Sinon rebuild avec `-DCMAKE_EXPORT_COMPILE_COMMANDS=ON` et refais le lien.
5. Test direct sans VS Code : `clangd --check=src/robot/src/main.cpp`.
6. En dernier recours : Ctrl+Shift+P → « Remote-SSH: Kill VS Code Server on Host », puis reconnecte-toi (les extensions côté SSH sont à réinstaller).

**Raccourcis utiles** (Mac)

| Raccourci | Effet |
| --- | --- |
| Cmd+Shift+B | Build |
| Cmd+clic / F12 | Aller à la définition (y compris dans les headers ROS) |
| Shift+F12 | Trouver toutes les références |
| F2 | Renommer un symbole partout |
| Alt+O (clangd) | Basculer entre `.hpp` et `.cpp` |
| Ctrl+\` | Ouvrir / fermer le terminal |
| Cmd+\\ dans le terminal | Couper le terminal en deux |

## Travailler entre le serveur et le Pi

Le principe : **un seul code source, synchronisé par git, compilé séparément sur chaque machine**. Tu développes sur la VM (rapide), et tu testes sur le Pi (vrai matériel). Seul `src/` (et les fichiers de config à la racine) est versionné ; `build/`, `install/` et `log/` ne le sont jamais, car ils dépendent du processeur.

**`.gitignore` à la racine du workspace**

```
build/
install/
log/
compile_commands.json
.cache/
```

**Mise en place (une fois)**

```bash
# Sur chaque machine : identité git + clé SSH pour GitHub
git config --global user.name "Choki"
git config --global user.email "toi@exemple.com"
ssh-keygen -t ed25519 -C "$(hostname)"
cat ~/.ssh/id_ed25519.pub        # à coller dans GitHub → Settings → SSH keys

# Sur la VM : publier le workspace
cd ~/new_bot
git add . && git commit -m "init"
git remote add origin git@github.com:<toi>/new_bot.git
git push -u origin main

# Sur le Pi : récupérer
git clone git@github.com:<toi>/new_bot.git ~/new_bot
cd ~/new_bot && colcon build --symlink-install
```

**Le cycle quotidien**

| Étape | Machine | Commande |
| --- | --- | --- |
| 1. Coder, compiler, tester la logique | VM | `colcon build`, `colcon test`, `ros2 bag play` |
| 2. Envoyer | VM | `git add . && git commit -m "..." && git push` |
| 3. Récupérer | Pi | `cd ~/new_bot && git pull` |
| 4. Compiler | Pi | `colcon build --symlink-install --packages-select robot` |
| 5. Tester sur le robot | Pi | `ros2 launch robot robot.launch.py` |

Pour un petit correctif fait directement sur le Pi : commit et push depuis le Pi, puis `git pull` sur la VM. Évite de modifier le même fichier sur les deux machines en même temps.

**Faire communiquer les deux machines par ROS**

ROS 2 utilise DDS, qui découvre les autres nœuds par **multicast** sur le réseau local. Pour que la VM voie les topics du Pi (et inversement) :

| Condition | Comment |
| --- | --- |
| Même réseau local | VM sur un bridge Proxmox (`vmbr0`) avec une IP de la box, pas de NAT |
| Même domaine ROS | `export ROS_DOMAIN_ID=42` dans le `.bashrc` des **deux** machines (0 à 101) |
| Pas de blocage UDP | Firewall Proxmox désactivé sur l'interface de la VM, ou UDP 7400–7700 ouvert |
| Mêmes versions de messages | Les deux machines compilées depuis le même commit |

Test : `ros2 run robot spammer` sur le Pi, puis `ros2 topic echo /hello` sur la VM.

Si le multicast ne passe pas (Wi-Fi qui le filtre, sous-réseaux différents), déclare l'autre machine à la main dans chaque `.bashrc` :

```bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
export ROS_STATIC_PEERS="192.168.1.50"     # IP de l'autre machine
```

Cette config permet un mode de travail très pratique : les drivers (moteurs, lidar) tournent sur le Pi, et tes nœuds de traitement tournent sur la VM, qui reçoit les vraies données en direct. Tu modifies et relances sans recompiler sur le Pi.

Pour isoler les machines (deux développeurs, ou ne pas envoyer de commandes au vrai robot par erreur), donne-leur des `ROS_DOMAIN_ID` différents.

## Erreurs fréquentes

Les erreurs classées par moment où elles apparaissent. Plusieurs viennent directement de ce qu'on a rencontré en montant le projet.

**Au build**

| Message | Cause | Solution |
| --- | --- | --- |
| `Invalid email "x@localhost"` | Email du mainteneur sans domaine dans `package.xml` | Mettre un email avec un point : `toi@exemple.com` |
| `Could not find a package configuration file provided by "X"` | Paquet absent ou ROS non sourcé | `rosdep install --from-paths src -y --ignore-src` ou `sudo apt install ros-jazzy-x` ; vérifier `source /opt/ros/jazzy/setup.bash` |
| `fatal error: robot/xxx.hpp: No such file or directory` | Header mal placé ou `target_include_directories` absent | Header dans `include/robot/` ; vérifier le bloc `target_include_directories` |
| `fatal error: geometry_msgs/msg/twist.hpp: No such file` | Dépendance non liée | `find_package(geometry_msgs REQUIRED)` + `${geometry_msgs_TARGETS}` dans `target_link_libraries` |
| `undefined reference to robot::xxx(...)` | Le `.cpp` qui définit la fonction n'est pas compilé, ou la cible n'est pas liée | Ajouter le `.cpp` à `add_library` ; vérifier `target_link_libraries(exe robot_core)` ; vérifier que la signature est identique entre `.hpp` et `.cpp` |
| `Cannot specify link libraries for target "x" which is not built by this project` | Nom de cible différent entre `add_executable` et `target_link_libraries` | Utiliser le même nom partout (le nom de la cible, pas celui du fichier) |
| `install(DIRECTORY) given directory "launch" which does not exist` | Dossier listé dans `install` mais pas créé | Créer le dossier ou le retirer de la ligne |
| `Killed signal terminated program cc1plus` | Plus de RAM (souvent sur le Pi) | `MAKEFLAGS="-j1" colcon build --parallel-workers 1` + swap |
| `relocation ... recompile with -fPIC` | Bibliothèque statique liée dans une partagée (components) | `set_target_properties(robot_core PROPERTIES POSITION_INDEPENDENT_CODE ON)` |
| `ignoring return value of rcl_publish` (warning) | Code `rcl` en C : la valeur de retour doit être vérifiée | Comparer à `RCL_RET_OK`, ou passer à `rclcpp` |
| `AMENT_TRACE_SETUP_FILES: unbound variable` | `source` de ROS dans un script avec `set -u` | `set +u` avant le `source`, `set -u` après |

**Au lancement**

| Message | Cause | Solution |
| --- | --- | --- |
| `Package 'robot' not found` | Overlay non sourcé dans ce terminal | `source ~/new_bot/install/setup.bash` |
| `No executable found` | Exécutable absent de `install(TARGETS ...)`, ou installé dans `bin/` | `RUNTIME DESTINATION lib/${PROJECT_NAME}` ; rebuild ; re-source |
| `Permission denied: '/dev/ttyACM0'` | Utilisateur hors du groupe `dialout` | `sudo usermod -aG dialout $USER` puis reconnexion |
| `ParameterNotDeclaredException` | `get_parameter` sur un paramètre jamais déclaré | `declare_parameter` dans le constructeur |
| `Publisher already registered for node name` / deux nœuds du même nom | Même exécutable lancé deux fois | `--ros-args -r __node:=autre_nom` ou `name=` dans le launch |
| `process has died [exit code -11]` | Segmentation fault | gdb (section Déboguer) ; souvent un pointeur nul, par exemple un membre utilisé avant d'être créé |
| Le nœud s'arrête tout de suite | `spin` absent, ou l'objet publisher/timer n'est pas stocké en membre | Garder les `SharedPtr` en membres ; appeler `rclcpp::spin` |

**À l'exécution : « rien ne se passe »**

| Symptôme | Cause probable | Vérification |
| --- | --- | --- |
| Aucun message reçu, aucune erreur | QoS incompatibles (capteur en best effort, abonné en reliable) | `ros2 topic info -v /topic` ; s'abonner avec `rclcpp::SensorDataQoS()` |
| Aucun message reçu | Nom de topic différent (`/hello` vs `hello` dans un namespace) | `ros2 node info /mon_noeud` |
| La VM ne voit pas les topics du Pi | `ROS_DOMAIN_ID` différent, multicast bloqué, VM en NAT | Section Travailler entre le serveur et le Pi |
| Un message perso n'est pas compris d'une machine à l'autre | `.msg` différent selon les machines | Rebuilder les deux depuis le même commit |
| Le callback ne s'exécute jamais | Un autre callback bloque (boucle, `sleep`, `spin_until_future_complete` dans un callback) | Callbacks courts ; callback groups + `MultiThreadedExecutor` |
| Une modification n'est pas prise en compte | Pas rebuild, ou terminal pas relancé | Rebuild puis relancer le nœud ; pour les launch/YAML, `--symlink-install` |
| `Failed to compute odom pose` (slam\_toolbox) | TF manquante ou mauvais timestamp | `ros2 run tf2_ros tf2_echo odom base_link` ; vérifier `header.stamp` et `frame_id` |

**Dans VS Code**

| Symptôme | Cause | Solution |
| --- | --- | --- |
| Aucune autocomplétion, même pour `int` | Extension clangd installée seulement en local | « Install in SSH: … » puis Reload Window |
| `rclcpp/rclcpp.hpp` souligné en rouge | Pas de `compile_commands.json` à la racine | Rebuild avec `-DCMAKE_EXPORT_COMPILE_COMMANDS=ON` + `ln -sf` |
| `'string' file not found` | clangd ne trouve pas les headers de g++ | `--query-driver=/usr/bin/g++` dans `clangd.arguments` |
| Erreurs en double | IntelliSense de Microsoft et clangd actifs ensemble | `"C_Cpp.intelliSenseEngine": "disabled"` |
| Aucune extension ne démarre côté SSH | Serveur VS Code distant abîmé | « Remote-SSH: Kill VS Code Server on Host », reconnecter, réinstaller les extensions |

## Sources

Liens officiels et références utilisés dans cette doc, en plus de ceux de l'intro.

| Sujet | Lien |
| --- | --- |
| Installation Jazzy sur Ubuntu | [docs.ros.org — Ubuntu Install Debs](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) |
| Workspace | [Creating a workspace](https://docs.ros.org/en/jazzy/Tutorials/Beginner-Client-Libraries/Creating-A-Workspace/Creating-A-Workspace.html) |
| colcon | [Tuto colcon](https://docs.ros.org/en/jazzy/Tutorials/Beginner-Client-Libraries/Colcon-Tutorial.html) · [Doc colcon](https://colcon.readthedocs.io/) |
| CMake pour ROS | [ament\_cmake user documentation](https://docs.ros.org/en/jazzy/How-To-Guides/Ament-CMake-Documentation.html) |
| Interfaces perso | [Creating custom msg and srv files](https://docs.ros.org/en/jazzy/Tutorials/Beginner-Client-Libraries/Custom-ROS2-Interfaces.html) |
| Launch | [Creating a launch file](https://docs.ros.org/en/jazzy/Tutorials/Intermediate/Launch/Creating-Launch-Files.html) |
| Components | [About Composition](https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-Composition.html) |
| Tests C++ | [Writing basic tests with C++ and GTest](https://docs.ros.org/en/jazzy/Tutorials/Intermediate/Testing/Cpp.html) |
| rosbag | [Recording and playing back data](https://docs.ros.org/en/jazzy/Tutorials/Beginner-CLI-Tools/Recording-And-Playing-Back-Data/Recording-And-Playing-Back-Data.html) |
| Débogage | [Getting backtraces in ROS 2](https://docs.ros.org/en/jazzy/How-To-Guides/Getting-Backtraces-in-ROS-2.html) |
| clangd | [Configuration clangd](https://clangd.llvm.org/config) |
| VS Code | [Remote Development using SSH](https://code.visualstudio.com/docs/remote/ssh) |
| GoogleTest | [GoogleTest Primer](https://google.github.io/googletest/primer.html) |

Ces liens suivent le format habituel de la doc ROS mais n'ont pas été ouverts un par un : docs.ros.org bloquait la vérification automatique. Si l'un est cassé, cherche son titre sur docs.ros.org en gardant `/jazzy/` dans l'adresse.
