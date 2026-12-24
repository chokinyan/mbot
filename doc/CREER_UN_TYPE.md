# Créer un nouveau type de message

Les types du projet sont dans le package `src/robot_interfaces`. Chaque type est un fichier `.msg` :
ROS génère le code C++ à la compilation.

L'exemple ci-dessous crée `UltrasonState` et le fait publier par le node `ultrason`.

## 1. Écrire le message

Crée `src/robot_interfaces/msg/UltrasonState.msg` :

```
std_msgs/Header header
float32[3] distances
bool obstacle
```

Règles de nommage :

- **Fichier** : commence par une majuscule, sans `_` ni espace (`UltrasonState.msg`).
- **Champs** : minuscules, chiffres et `_` uniquement (`distance_max`, pas `distanceMax`).

## 2. Le déclarer

Dans `src/robot_interfaces/CMakeLists.txt`, ajoute une ligne à la liste :

```cmake
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/motor/MotorState.msg"
  "msg/UltrasonState.msg"
  DEPENDENCIES std_msgs
)
```

## 3. Compiler et vérifier

Depuis la racine du projet :

```bash
./build.sh
```

```bash
source install/setup.bash && ros2 interface show robot_interfaces/msg/UltrasonState
```

## 4. L'utiliser dans un node

Le nom du fichier généré est en minuscules avec des `_` : `UltrasonState` donne `ultrason_state.hpp`.

Dans `src/robot/include/robot/sensor/ultrason.hpp`, ajoute l'include et change le type du publisher :

```cpp
#include <robot_interfaces/msg/ultrason_state.hpp>

rclcpp::Publisher<robot_interfaces::msg::UltrasonState>::SharedPtr pub_;
```

Dans `src/robot/src/sensor/ultrason.cpp` :

```cpp
// dans le constructeur
pub_ = create_publisher<robot_interfaces::msg::UltrasonState>("ultrason", rclcpp::SensorDataQoS());

// la fonction publish()
void UltrasonNode::publish() {
    robot_interfaces::msg::UltrasonState msg;
    msg.header.stamp = now();
    msg.distances = {0.1f, 0.2f, 0.3f};
    msg.obstacle = false;
    pub_->publish(msg);
}
```

## 5. Adapter le relais

Sans cette étape, `ultrason` n'apparaît plus dans `/sensor` ni dans `/main`.

Dans `src/robot/src/main.cpp`, ajoute l'include et une fonction `to_text` à côté des autres :

```cpp
#include <robot_interfaces/msg/ultrason_state.hpp>

std::string to_text(const robot_interfaces::msg::UltrasonState &in) {
    return "d0=" + std::to_string(in.distances[0]) + " d1=" + std::to_string(in.distances[1]) +
           " d2=" + std::to_string(in.distances[2]) + " obstacle=" + (in.obstacle ? "true" : "false");
}
```

Puis ajoute un cas dans la fonction `relay` :

```cpp
if (input == robot::SPEED_TOPIC) {
    subs.push_back(relay_one<robot_interfaces::msg::MotorState>(node, pub, input));
} else if (input == "ultrason") {
    subs.push_back(relay_one<robot_interfaces::msg::UltrasonState>(node, pub, input));
} else {
    subs.push_back(relay_one<msg::String>(node, pub, input));
}
```

## 6. Lancer et regarder

```bash
./build.sh run
```

Dans un autre terminal, à la racine du projet :

```bash
source install/setup.bash && ros2 topic echo /ultrason
```

## Types de champs disponibles

| Dans le `.msg` | En C++ |
|---|---|
| `bool` | `bool` |
| `int8`, `int16`, `int32`, `int64` | `int8_t`, `int16_t`, `int32_t`, `int64_t` |
| `uint8`, `uint16`, `uint32`, `uint64` | `uint8_t`, `uint16_t`, `uint32_t`, `uint64_t` |
| `float32`, `float64` | `float`, `double` |
| `string` | `std::string` |
| `float32[3]` (taille fixe) | `std::array<float, 3>` |
| `float32[]` (taille libre) | `std::vector<float>` |
| `MotorState` (un autre de tes types) | `robot_interfaces::msg::MotorState` |

On peut aussi donner une valeur par défaut (`float32 speed 0.5`) ou déclarer une constante
(`uint8 MODE_STOP=0`).

## Utiliser un type d'un autre package

`std_msgs` est déjà configuré. Pour un autre, par exemple `geometry_msgs/Point position`, ajoute
dans `src/robot_interfaces` :

- `CMakeLists.txt` : `find_package(geometry_msgs REQUIRED)`, et `geometry_msgs` après `DEPENDENCIES`.
- `package.xml` : `<depend>geometry_msgs</depend>`.

Le package `robot` dépend déjà de `robot_interfaces` : rien à changer de ce côté pour un nouveau type.
