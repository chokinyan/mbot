# YDLIDAR X4 (en USB ou USB-C) — guide d'utilisation

Ce guide est une **référence** pour coder toi-même le driver : branchement, port série, protocole, formules,
pièges et plan d'étapes. Il ne contient **pas** de driver tout fait.

> **Statut de vérification (à lire).**
> Les points suivants viennent de la source officielle YDLIDAR (documentation et code du SDK sur GitHub,
> relus pour ce guide) : vitesse 128000 bauds, portée 0,12–10 m, 5000 points/s, 4,8–5,2 V, format des paquets
> de mesure (en-tête, angles, distance, correction d'angle, checksum), codes de commande, règle udev.
> Je **n'ai pas pu lire** la fiche technique ni la page produit (pages introuvables) : tout ce qui touche à la
> **carte adaptateur USB** (puce, ports, alimentation) et au **pilotage du moteur** est donc marqué **⚠ à vérifier**.
> Quand ce guide et la doc officielle se contredisent, la doc officielle a raison.

Sources relues :
- Protocole de communication : https://github.com/YDLIDAR/YDLidar-SDK/blob/master/doc/YDLidar-SDK-Communication-Protocol.md
- Tableau des modèles : https://github.com/YDLIDAR/YDLidar-SDK/blob/master/doc/Dataset.md
- Constantes et code du pilote : https://github.com/YDLIDAR/YDLidar-SDK (`core/common/ydlidar_protocol.h`, `src/YDlidarDriver.cpp`, `startup/initenv.sh`)
- Pilote ROS 2 officiel : https://github.com/YDLIDAR/ydlidar_ros2_driver

---

## 1. Ce que c'est

Le X4 est un lidar 2D **à triangulation** : une tête tourne sur elle-même et mesure, dans toutes les directions,
la distance au premier obstacle. Il parle en **série (UART)** et envoie un flux de paquets de mesures.

| Caractéristique | Valeur | Source |
|---|---|---|
| Vitesse de la liaison | **128000 bauds** (8 bits, pas de parité, 1 stop, ⚠ à vérifier) | SDK `Dataset.md` |
| Portée | **0,12 m à 10 m** | SDK `Dataset.md` |
| Cadence de mesure | **5000 points/s** | SDK `Dataset.md` |
| Vitesse de rotation | **5 à 12 Hz**, réglée par PWM | SDK `Dataset.md` |
| Alimentation | **4,8 à 5,2 V** | SDK `Dataset.md` |
| Intensité (force du signal) | **non**, que la distance | SDK `Dataset.md` |

Résolution angulaire (calculée, pas lue) : points par tour = 5000 / fréquence. À 7 Hz, environ 714 points par tour,
soit environ **0,5°** entre deux points. Plus il tourne vite, moins il y a de points par tour.

Ce n'est **pas** un lidar plug-and-play ROS : il n'envoie pas de messages ROS. C'est ton node qui doit lire
l'octet brut du port série, retrouver les paquets, et en tirer des distances et des angles.

## 2. Branchement : USB ou USB-C

Le X4 seul a un connecteur à broches (alimentation 5 V, TX, RX, masse, commande du moteur). On l'utilise
presque toujours avec sa **carte adaptateur USB**, qui convertit l'USB en série. Côté logiciel, ça donne un **port série** :
`/dev/ttyUSB0` ou `/dev/ttyACM0`.

Que ta carte ait un connecteur micro-USB ou USB-C ne change **rien au code** : seul le câble change.

Pièges liés au connecteur :
- **Sur un Raspberry Pi 4 ou 5, le port USB-C est l'entrée d'alimentation du Pi, pas un port de données.**
  Branche le lidar sur un port **USB-A** du Pi, avec un câble USB-A vers USB-C (ou micro-USB) **qui transmet les données**.
  Certains câbles « charge seulement » n'ont pas les fils de données : si rien n'apparaît dans `lsusb`, change de câble.
- **Alimentation** : le lidar fait tourner un moteur, et le démarrage consomme plus que le régime établi.
  Une alimentation faible se voit à des **coupures**, des redémarrages du lidar ou des paquets corrompus.
  Si ça arrive, passe par un **hub USB alimenté**. **⚠ à vérifier** : les courants exacts dans la fiche technique du X4.
- Selon la version de la carte adaptateur, il peut y avoir **plusieurs ports** (un pour les données, un pour
  l'alimentation en plus). Regarde la sérigraphie de **ta** carte. **⚠ à vérifier.**
- Ne le branche pas en 5 V sur des broches 3,3 V d'un microcontrôleur sans vérifier les niveaux logiques.

## 3. Préparer le Pi

Ta VM de développement n'a pas le lidar : les tests réels se font sur le Pi (ou en passant le port USB à la VM).

Branche le lidar, puis :

```bash
lsusb                              # le lidar doit apparaître (note l'ID, de la forme xxxx:yyyy)
ls /dev/ttyUSB* /dev/ttyACM*       # le port créé
sudo dmesg | tail -20              # ce que le noyau a vu au branchement
```

Les noms de ports :
- `/dev/ttyUSB0` : le cas d'une puce USB-série classique (par exemple **CP210x**, ID `10c4:ea60`).
- `/dev/ttyACM0` : une autre puce (par exemple l'ID `0483:5740` que le SDK mentionne).

Le numéro peut **changer** d'un branchement à l'autre (surtout avec d'autres périphériques USB). Pour avoir un nom fixe,
le SDK officiel crée un lien `/dev/ydlidar` avec une règle udev. Voici la règle du SDK pour l'ID `10c4:ea60`
(remplace les identifiants par ceux que `lsusb` t'affiche si ta carte est différente) :

```
KERNEL=="ttyUSB*", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", MODE:="0666", GROUP:="dialout", SYMLINK+="ydlidar"
```

À placer dans un fichier `/etc/udev/rules.d/ydlidar.rules`, puis :

```bash
sudo udevadm control --reload-rules && sudo udevadm trigger
```

**Droits d'accès** : ton utilisateur doit être dans le groupe `dialout` (c'est déjà le cas sur ta VM).
Sur le Pi : `sudo usermod -aG dialout $USER`, puis déconnexion / reconnexion.

**Si le port disparaît tout de suite après le branchement** (visible dans `dmesg`), c'est un problème connu sur
Ubuntu : le service `brltty` (affichage braille) s'accapare certaines puces USB-série. Si tu n'en as pas besoin :
`sudo apt remove brltty`. **⚠ à vérifier** que c'est bien ton cas avec `dmesg`.

## 4. Ouvrir le port série en C++ (le piège des 128000 bauds)

Tu ouvres le port avec `open("/dev/ttyUSB0", O_RDWR | O_NOCTTY | O_NONBLOCK)`, puis tu règles la liaison.

**Piège principal : 128000 n'est pas une vitesse standard de `termios`.**
Les constantes `B115200` et `B230400` existent, pas `B128000`. Il faut demander une vitesse arbitraire avec `termios2`
et le drapeau `BOTHER`. Attention : on inclut `<asm/termbits.h>` **à la place** de `<termios.h>` (les deux ensemble entrent en conflit).

Réglage de départ (compilé et vérifié, mais non testé avec un vrai lidar) :

```cpp
#include <asm/termbits.h>
#include <fcntl.h>
#include <sys/ioctl.h>

struct termios2 tio;
ioctl(fd, TCGETS2, &tio);
tio.c_cflag &= ~(CBAUD | PARENB | CSTOPB | CSIZE | CRTSCTS);
tio.c_cflag |= BOTHER | CS8 | CLOCAL | CREAD;   // 8 bits, pas de parité, 1 stop, pas de contrôle de flux
tio.c_iflag = 0; tio.c_oflag = 0; tio.c_lflag = 0;   // mode « brut » : aucun traitement des octets
tio.c_cc[VMIN] = 0; tio.c_cc[VTIME] = 0;             // lecture non bloquante
tio.c_ispeed = 128000; tio.c_ospeed = 128000;
ioctl(fd, TCSETS2, &tio);
```

Pourquoi chaque ligne compte :
- `c_lflag = 0` et `c_iflag = 0` : sans ça, le noyau peut modifier tes octets (retours chariot, écho...) et ton flux binaire est corrompu.
- `VMIN = 0, VTIME = 0` + `O_NONBLOCK` : un `read` rend la main tout de suite, même sans donnée. Indispensable, car
  ton node tourne dans un executor **mono-thread** partagé avec tous les autres nodes.
- Mauvaise vitesse = **octets aléatoires** (pas d'erreur, juste n'importe quoi). Si tu ne retrouves jamais `AA 55`, vérifie d'abord ça.

**Budget de débit** (calcul, à garder en tête) : 128000 bauds ≈ 12 800 octets/s (10 bits par octet avec start et stop).
Le lidar envoie environ 5000 points/s × 2 octets = 10 000 octets/s, plus les en-têtes de paquets : on est **à ~85–90 % de la liaison**.
Conséquence : ton code doit **lire en continu** et **tout vider** à chaque passage, sinon le tampon du noyau déborde
et tu perds des octets (donc des paquets entiers).

## 5. Le moteur

Le X4 ne mesure que si la tête tourne. **⚠ à vérifier** : je n'ai pas pu lire comment le moteur est commandé
sur le X4 avec sa carte adaptateur. Ce que j'ai pu établir :

- Le tableau du SDK indique la vitesse « 5 à 12 Hz **(PWM)** » : la vitesse se règle par un signal PWM.
- Le pilote du SDK a un mode où le moteur est lancé et arrêté par la ligne **DTR** du port série : il active DTR
  puis attend **500 ms**. Ce mode est un paramètre du pilote (`support_motor_dtr`), faux par défaut dans le pilote ROS 2.
  Je ne sais pas si ta carte l'utilise.

Test pratique, dans cet ordre :
1. Branche le lidar sans rien lancer. **Si la tête tourne seule, tu n'as rien à faire pour le moteur.**
2. Sinon, active la ligne DTR (`ioctl(fd, TIOCMBIS, &flag)` avec `flag = TIOCM_DTR`), attends 500 ms, et regarde si elle tourne.
3. Sinon, regarde la doc de ta carte adaptateur (broche de commande moteur).

La fréquence réelle de rotation est lisible dans les données (section 7, paquet « zéro »).

## 6. Les commandes

Une commande = **2 octets** : `A5` puis le code. Pas de contenu supplémentaire.

| Commande | Octets | Effet |
|---|---|---|
| Lancer le scan | `A5 60` | Le lidar commence à envoyer les mesures |
| Arrêter le scan | `A5 65` | Arrêt propre |
| Arrêt forcé | `A5 00` | Arrêt immédiat (le SDK l'envoie, puis `A5 65` après une petite pause) |
| Reset logiciel | `A5 80` | Redémarre le lidar |
| Infos du lidar | `A5 90` | Modèle, version, numéro de série |
| État de santé | `A5 92` | Statut et code d'erreur |

(Le SDK définit `LIDAR_CMD_SCAN 0x60`, `LIDAR_CMD_STOP 0x65`, `LIDAR_CMD_FORCE_STOP 0x00`,
`LIDAR_CMD_RESET 0x80`, `LIDAR_CMD_GET_DEVICE_INFO 0x90`, `LIDAR_CMD_GET_DEVICE_HEALTH 0x92`.
Certaines anciennes documentations donnent d'autres codes : **fie-toi au SDK**.)

### La réponse à une commande

Elle commence par un **en-tête de 7 octets** :

```
 A5 5A | taille (4 octets, little-endian, les 2 bits de poids fort = mode) | type
```

| Type (dernier octet de l'en-tête) | Signification |
|---|---|
| `0x04` | Réponse d'infos (« device info ») |
| `0x06` | Réponse de santé (« health ») |
| `0x81` | Réponse de **mesures** : le flux de paquets de la section 7 suit |

Pour la commande de scan, l'en-tête attendu est de la forme `A5 5A 05 00 00 40 81` (**⚠ à vérifier** la
taille et le mode exacts : retiens surtout `A5 5A` au début et `81` à la fin). Les mesures arrivent **juste après**.

Pour l'info (`A5 90`), l'en-tête finit par `04` et le contenu fait **20 octets** : modèle (1), version du firmware (2),
version matérielle (1), numéro de série (16). **⚠ à vérifier** la taille exacte. C'est le **meilleur premier test** :
si tu reçois une réponse cohérente, ta liaison série (vitesse, câble, port) fonctionne.

## 7. Le flux de mesures

Après `A5 60`, le lidar envoie en boucle des **paquets de mesures** :

```
 octets :   0    1     2     3       4   5       6   7       8   9      10 ...
          +----+----+-----+-----+-----------+-----------+-----------+-------------------+
          | AA | 55 | CT  | LSN |  FSA      |  LSA      |  CS       | échantillons ...  |
          +----+----+-----+-----+-----------+-----------+-----------+-------------------+
```

| Champ | Taille | Rôle |
|---|---|---|
| Début de paquet (PH) | 2 | La valeur `0x55AA`, soit **`AA 55`** sur le fil |
| CT | 1 | Type de paquet. **Bit 0 = 1 : paquet « zéro »** (début d'un nouveau tour) |
| LSN | 1 | **Nombre d'échantillons** dans ce paquet |
| FSA | 2 | Angle du **premier** échantillon (codé) |
| LSA | 2 | Angle du **dernier** échantillon (codé) |
| CS | 2 | Somme de contrôle |
| Échantillons | 2 × LSN | Une distance codée par échantillon |

Entiers codés sur plusieurs octets : **little-endian** (octet de poids faible d'abord).
L'en-tête fait **10 octets**, puis `2 × LSN` octets d'échantillons.

### Distance

Chaque échantillon est un entier 16 bits `S` :

```
distance (en mm) = S / 4
```

Une distance **0 = mesure invalide** (rien vu, trop près, trop loin, surface qui ne renvoie rien). Ne la publie pas comme « 0 m ».

> Attention : le code du SDK garde parfois la valeur brute sans diviser par 4. Choisis ton unité **une fois**
> (millimètres ou mètres) et convertis-la clairement ; vérifie avec un obstacle placé à une distance connue (par exemple 1 m).

### Angles

```
angle_FSA = (FSA >> 1) / 64        (en degrés)
angle_LSA = (LSA >> 1) / 64        (en degrés)
diff      = angle_LSA - angle_FSA
si diff < 0 : diff += 360          (le paquet franchit le passage 360° -> 0°)

angle de l'échantillon i (i = 0 .. LSN-1) = angle_FSA + i * diff / (LSN - 1)
```

- Le décalage `>> 1` retire le bit de poids faible, qui sert de marqueur (valeur 1) et pas d'angle.
- **Attention à la division par `LSN - 1`** : dans le paquet « zéro », `LSN` vaut 1, donc division par zéro. Traite ce cas à part (un seul échantillon, à l'angle FSA).

### Correction d'angle

Pour un échantillon dont la distance est **non nulle**, ajoute une correction (la tête est décalée par rapport au centre de rotation) :

```
correction (degrés) = atan( 21.8 * (155.3 - distance) / (155.3 * distance) )   avec la distance en mm
angle final = angle + correction
```

Puis ramène l'angle dans `[0, 360[` (ajoute ou retire 360 si nécessaire). `atan` renvoie des radians : convertis en degrés.
Pour une distance de 0, **pas de correction** (l'échantillon est de toute façon invalide).

### Le paquet « zéro » et la fréquence

- Un paquet « zéro » a `CT & 0x01 = 1` et `LSN = 1`.
- Il marque le **début d'un tour** : c'est ton signal pour dire « le tour précédent est complet, je le publie ».
- Dans ce paquet, la **fréquence de rotation** se lit dans `CT` : `fréquence (Hz) = (CT >> 1) / 10`.
  Utile pour vérifier ta vitesse de rotation et en déduire le nombre de points par tour.
- Le contenu exact de l'échantillon d'un paquet zéro (valide ou non) n'est pas détaillé dans ce que j'ai lu.
  **⚠ à vérifier** : ne t'appuie pas dessus avant d'avoir regardé tes données.

### La somme de contrôle (CS)

C'est un **XOR de mots de 16 bits** de tout le paquet **sauf CS lui-même** :

```
CS = 0x55AA  XOR  (LSN << 8 | CT)  XOR  FSA  XOR  LSA  XOR  chaque échantillon (16 bits)
```

Si le résultat diffère du `CS` reçu, **jette le paquet** (sans quoi une seule erreur de transmission te donne un point faux ou un angle absurde).
Avec une liaison chargée à ~90 %, cette vérification est **obligatoire**, pas un luxe.

## 8. Retrouver les paquets dans le flux d'octets

Le lidar envoie un flux continu : tu ne sais pas où commence un paquet quand tu lis. La méthode :

1. **Cherche `AA 55`** dans les octets reçus (tu peux tomber au milieu d'un paquet au début : ignore ce que tu ne comprends pas).
2. Lis les 8 octets suivants du en-tête (CT, LSN, FSA, LSA, CS). Prends `LSN`, calcule la taille : `10 + 2 × LSN` octets.
3. Attends d'avoir **tous** les octets du paquet (un `read` peut en rendre seulement une partie : garde un tampon qui s'accumule d'un tick à l'autre).
4. **Vérifie le checksum.**
   - Correct : traite le paquet et avance de sa taille.
   - Faux : avance **d'un seul octet** (pas de la taille du paquet) et recommence la recherche de `AA 55`. Le faux `AA 55` peut venir de données.
5. Garde un **garde-fou** : si `LSN` est absurde (0, ou bien plus grand que ce qu'un paquet peut contenir), ce n'est pas un vrai en-tête.

Garde le tampon d'octets **en membre de la classe** : un paquet est souvent coupé entre deux lectures.

## 9. Du flux à un tour complet

Un tour = tous les échantillons entre deux paquets « zéro ».

- À chaque échantillon valide (distance > 0), calcule `(angle corrigé, distance)` et range-le dans le tour en cours.
- Quand un paquet « zéro » arrive, **le tour en cours est terminé** : publie-le, puis recommence un tour vide.
- Ne publie **pas** sur un timer fixe (comme les 20 ms de ton node actuel) : tu publierais des tours à moitié remplis.
  Le bon rythme est **un message par tour** (≈ 7 par seconde).
- Si tu veux un format simple pour les consommateurs, tu peux ranger les distances par **tranche de 1°** (360 cases,
  `0` = pas de mesure). À ~0,5° entre points, plusieurs points tombent dans la même case : garde le plus proche, ou la moyenne.
- **Sens des angles** : l'angle est mesuré par rapport à l'avant du lidar ; vérifie dans quel sens il augmente
  (horaire ou antihoraire) en mettant la main d'un côté, puis de l'autre. **⚠ à vérifier.** Le pilote officiel a des options
  d'inversion (`reversion`, `inverted`) pour cela.

## 10. Intégration dans ton projet ROS 2

Ton node actuel ([lidar.cpp](../src/robot/src/sensor/lidar.cpp)) publie un `std_msgs/String` vide sur `"lidar"` toutes les 20 ms.
Pour le vrai lidar :

1. **Un type de message dédié** (voir [CREER_UN_TYPE.md](CREER_UN_TYPE.md)). Proposition, dans `src/robot_interfaces/msg/sensor/Lidar.msg` :

   ```
   std_msgs/Header header
   float32 angle_increment_deg   # écart entre cases
   float32 scan_frequency_hz
   float32[] ranges_m            # une valeur par case, 0 = pas de mesure
   ```

   N'oublie pas de le lister dans `rosidl_generate_interfaces` de [src/robot_interfaces/CMakeLists.txt](../src/robot_interfaces/CMakeLists.txt)
   et de changer le publisher dans `lidar.hpp` / `lidar.cpp`.
2. **Le relais** dans [main.cpp](../src/robot/src/main.cpp) : ajoute une surcharge `to_text` pour ce type
   (par exemple « nombre de points valides, distance minimale ») et une branche `else if` pour le topic du lidar,
   comme tu l'as pour `imu` et `speed`. Sans ça, `/sensor` ne saura pas afficher ce type.
3. **Ajoute un nom de topic** dans [node.hpp](../src/robot/include/robot/node.hpp) (comme `IMU_TOPIC`) plutôt que d'écrire `"lidar"` à la main.
4. **Membres à ajouter** : le descripteur du port (`int fd_ = -1;` à fermer dans le destructeur), le tampon d'octets, le tour en cours.
5. **Le timer** reste utile, mais pour **lire** le port (par exemple toutes les 5 à 10 ms, en vidant tout ce qui est disponible),
   pas pour publier. La publication se fait **quand un tour est complet**.
6. **QoS** : `SensorDataQoS()` (best effort) côté publisher et côté abonné.
7. **Robustesse** : si le lidar est débranché ou si `read` échoue, log limité (`RCLCPP_WARN_THROTTLE`), ferme le port et retente de temps en temps.
   Le node ne doit pas faire tomber les autres.
8. Si tu ajoutes un fichier `.cpp`, déclare-le dans `add_library(robot_nodes ...)` de [CMakeLists.txt](../src/robot/CMakeLists.txt).

Une fois le lidar en marche, tu peux vérifier tes mesures avec un bon repère : un mur à une distance mesurée au mètre.

### Envoyer un tour de lidar et voir ce que ça donne

Avec le `Lidar.msg` proposé ci-dessus (type ajouté dans `robot_interfaces`), voici ce que `ros2 interface show` affiche :

```
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
float32 angle_increment_deg   # écart entre cases
float32 scan_frequency_hz
float32[] ranges_m            # une valeur par case, 0 = pas de mesure
```

Et voici ce que `ros2 topic echo` montre pour un tour de **5 cases** envoyé à la main (sortie réelle ; un vrai tour aura 360 cases) :

```
header:
  stamp:
    sec: 0
    nanosec: 0
  frame_id: ''
angle_increment_deg: 1.0
scan_frequency_hz: 7.0
ranges_m:
- 0.0
- 1.25
- 1.2400000095367432
- 0.0
- 3.5
---
```

À retenir :
- Chaque élément de `ranges_m` est un **`float32`** : `1.24` s'affiche `1.2400000095367432`. C'est normal (précision des nombres à virgule), pas un bug.
- `0.0` = **pas de mesure** dans cette case (distance 0 invalide, section 7).
- Un tour de 360 cases fait environ 1,5 Ko : à ~7 tours par seconde, ça ne représente que ~10 Ko/s.
- Dans ton node, le `header.stamp` doit être rempli avec `now()` au moment où le tour est terminé. Ici il est à 0 parce que le message est envoyé à la main.
- Pour la ligne affichée sur `/sensor` et `/main`, écris une fonction `to_text` pour ce type dans `main.cpp` (par exemple « 360 cases, 212 mesures, plus proche : 0.43 m »).
- Le détail de l'envoi et des commandes de test est dans [ENVOYER_DONNEES.md](ENVOYER_DONNEES.md).

## 11. Tester et déboguer

| Outil | Pour quoi |
|---|---|
| `lsusb`, `ls /dev/ttyUSB*`, `dmesg` | Le lidar est-il vu par le système ? |
| Affichage hexadécimal des octets reçus | Retrouver `AA 55` à l'œil. Ton meilleur outil |
| `ros2 topic hz /lidar` | La cadence de publication (≈ la fréquence de rotation) |
| `ros2 topic echo /lidar` | Les valeurs publiées |
| `ros2 topic echo /sensor` | Le relais reçoit-il le lidar ? |

Lecture rapide du flux brut avant de coder quoi que ce soit (la vitesse doit déjà être réglée) :

```bash
stty -F /dev/ttyUSB0 raw
cat /dev/ttyUSB0 | xxd | head -20
```

`stty` n'accepte pas facilement 128000 sur tous les systèmes : si les octets sont du bruit, c'est normal à ce stade
(la vitesse n'est pas bonne). Ne perds pas de temps ici : teste directement avec ton propre code (section 4).

| Symptôme | Cause probable |
|---|---|
| Pas de `/dev/ttyUSB*` | Câble « charge seulement », mauvais port (USB-C d'alimentation du Pi), ou `brltty` |
| `Permission denied` | Pas dans le groupe `dialout` (section 3) |
| Octets aléatoires, jamais de `AA 55` | Mauvaise vitesse (section 4), ou liaison non en mode brut |
| La tête ne tourne pas | Moteur : section 5 |
| Beaucoup de paquets rejetés (checksum) | Alimentation faible, câble mauvais, tampon qui déborde (lis plus souvent) |
| Le lidar s'arrête / redémarre tout seul | Alimentation insuffisante : hub alimenté |
| Tout est décalé de quelques degrés | Correction d'angle oubliée, ou lidar monté de travers |
| Distances fausses d'un facteur 4 | Tu as oublié la division par 4 (ou tu l'as faite deux fois) |
| Murs courbés ou tour incomplet | Interpolation FSA/LSA fausse (passage de 360° à 0°) |
| Une seule fois, `LSN = 1` fait planter ton code | Division par zéro dans `LSN - 1` (paquet « zéro ») |

## 12. Plan d'étapes (avec un critère de réussite)

1. **Branchement** : `lsusb` voit le lidar, le port existe. *Critère : `/dev/ttyUSB0` (ou `ttyACM0`) est là, la tête tourne.*
2. **Ouvrir le port** à 128000 bauds en mode brut, non bloquant. *Critère : `open` et les `ioctl` réussissent.*
3. **Voir des octets** : lis et affiche en hexadécimal. *Critère : tu vois revenir `AA 55` régulièrement.*
4. **Infos du lidar** : envoie `A5 90`, lis la réponse. *Critère : un en-tête `A5 5A ...` et un contenu cohérent.*
5. **Lancer le scan** : envoie `A5 60`. *Critère : l'en-tête de réponse finit par `81`, puis les paquets arrivent.*
6. **Retrouver un paquet** : cherche `AA 55`, lis LSN, tout le paquet. *Critère : la taille `10 + 2×LSN` est cohérente.*
7. **Vérifier le checksum**. *Critère : presque tous les paquets sont valides.*
8. **Décoder** : distance, angles, correction. *Critère : un obstacle à 1 m donne ≈ 1000 mm.*
9. **Assembler un tour** avec le paquet « zéro ». *Critère : un tour par ≈ 143 ms (à 7 Hz).*
10. **Publier** le tour. *Critère : `ros2 topic hz /lidar` ≈ la fréquence de rotation, `/sensor` affiche le lidar.*
11. **Robustesse** : débranche puis rebranche pendant que le node tourne. *Critère : pas de plantage, reprise automatique.*
12. **À la fermeture** : envoie `A5 65` (arrêt) et ferme le port proprement.

## 13. Pour aller plus loin

- Le SDK officiel contient un pilote complet en C++ : `src/YDlidarDriver.cpp` (lecture des paquets, moteur, arrêt)
  est une excellente référence à **lire**, même si tu codes le tien : https://github.com/YDLIDAR/YDLidar-SDK
- Pilote ROS 2 officiel (si un jour tu veux comparer tes résultats) : https://github.com/YDLIDAR/ydlidar_ros2_driver
  Pour un X4, ses réglages par défaut ne conviennent pas : mets `baudrate: 128000`, une fréquence entre 5 et 12 Hz,
  et une portée maximale d'au plus 10 m.
- La fiche technique et le manuel du X4 sont sur le site de YDLIDAR (section téléchargements). Je n'ai pas pu les lire : c'est
  là que tu confirmeras les points marqués **⚠ à vérifier** (carte adaptateur, moteur, courants).
