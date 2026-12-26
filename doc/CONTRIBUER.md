# Modifier le projet

À lire avant d'ajouter un capteur, un réglage ou un comportement.

## Avant de pousser

```bash
./build.sh test        # compile et lance tous les tests, sans matériel
./scripts/format.sh    # met le code en forme (sudo apt install clang-format)
```

GitHub refait ces vérifications à chaque push (onglet Actions), et refuse en plus tout avertissement du
compilateur et toute fonction sans documentation.

## Les règles qui évitent les pannes

1. **Une fonction de nœud n'attend jamais.** Tous les nœuds partagent un thread : une attente fige le rover.
   Ce qui attend va dans un `driver::Worker`.
2. **Une valeur reçue a une durée de vie.** La garder dans un `Latest<T>` et tester `fresh()` avant de s'en
   servir. Sinon un capteur débranché donnerait toujours sa dernière mesure.
3. **Les délais entre nœuds sont dans `timing.hpp`**, nulle part ailleurs.
4. **Un driver ne connaît pas ROS.** Il se teste ainsi sans rien lancer d'autre.
5. **`mega_protocol.h` est partagé avec le programme du Mega.** Le changer d'un seul côté coupe la liaison.
6. **Un topic a son nom dans `node.hpp`**, pas écrit en toutes lettres dans un nœud.

## Ajouter un réglage

Dans le constructeur du nœud, avant `warnUnknown()`, puis dans `config/robot.yaml` :

```cpp
max_speed_ = robot_common::number(*this, "max_speed", 0.3, 0, 2, "vitesse maximale, m/s");
//                                 nom        défaut  min max  explication
```

`number()` pour un nombre, `integer()` pour un entier, `setting()` pour le reste. Une valeur impossible arrête
le programme au démarrage avec une explication. Un nom mal écrit dans le fichier est signalé en rouge.

## Ajouter un capteur

1. Le message, dans `src/robot_interfaces/msg/sensor/`, avec un champ `ok`. L'ajouter au `CMakeLists.txt`.
2. Le driver, dans `robot/driver/` : `begin()`, `poll()`, `take()`, `end()`, sans ROS.
3. Le nœud, dans `robot/sensor/`. Le plus court à copier est `ultrason.cpp`. Le `Worker` se déclare **en dernier**
   dans la classe : il s'arrête ainsi avant que le reste soit détruit.

   ```cpp
   worker_.start({[this] { return open(); },   // faux si l'appareil est absent : nouvel essai plus tard
                  [this] { return step(); },   // une lecture courte ; faux si l'appareil est perdu
                  [this] { driver_.end(); },
                  ...});                       // les autres champs : voir worker.hpp
   ```
4. Le créer dans `main.cpp`, et l'ajouter à `SensorNode` si la décision en dépend.
5. Un test avec un faux appareil, comme `test/sim_bno08x.hpp` (I2C) ou `test/fake_mega.hpp` (port série).

## Les tests

| Fichier | Vérifie |
|---|---|
| `test_bno08x`, `test_ydlidar_x4`, `test_motor` | chaque driver, et le calcul des roues |
| `test_worker` | reconnexion, erreurs, arrêt |
| `test_lift` | porté, renversé |
| `test_obstacle` | distance libre, ralentissement, arrêt, recherche du port du lidar |
| `test_nodes` | les vrais nœuds ensemble, de l'ordre jusqu'aux octets reçus par le Mega |
| `test_odometry` | position du rover pour la carte |
| `test_params` | lecture des réglages |

Un bug corrigé mérite un test qui échouait avant la correction.

## Limites connues

- **Rien n'a encore été essayé sur le vrai rover** : les tests utilisent des appareils simulés.
- L'arrêt devant un obstacle ne voit ni les trous, ni un obstacle bas sur les côtés : les ultrasons ne regardent que
  devant et derrière, et le lidar est à 35 cm du sol.
- La pause de la carte quand le rover est porté n'a pas de test dans le dépôt.
