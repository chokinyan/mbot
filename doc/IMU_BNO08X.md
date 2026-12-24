# BNO08x (carte GY-BNO08X) — guide d'utilisation en I2C

Ce guide est une **référence** pour coder toi-même le driver : câblage, protocole, formats d'octets,
formules, pièges et plan d'étapes. La section 10 donne en plus un code de référence complet : tu peux coder
le tien et t'en servir pour comparer.

> **Statut de vérification (à lire).**
> Le protocole (en-têtes, canaux, commandes, formats des rapports) a été **relu dans le code
> source officiel de Ceva** (bibliothèque C « SH-2 », dépôt `ceva-dsp/sh2`, licence Apache 2.0).
> Le code de la section 10 compile sans avertissement et a été testé, mais **contre un capteur simulé**, pas contre
> un vrai BNO08x. Les formules d'angles, les axes et le repère « monde » ont été vérifiés dans la **fiche technique** BNO08X
> (v1.17, section 9 de ce guide). Ce que je n'ai **pas** vérifié (pas de capteur, pages non relues) est marqué
> **⚠ à vérifier** : brochage et modes PS0/PS1, contenu du paquet d'annonce, valeurs des
> paramètres de certaines commandes. Le conseil I2C 400 kHz sur Raspberry Pi vient du guide Adafruit.
> Liens des documents officiels en section 15.

---

## 1. Ce que c'est

Le BNO080 / BNO085 / BNO086 (Ceva, ex-Hillcrest) est un capteur « tout-en-un » : accéléromètre, gyroscope
et magnétomètre, plus un petit processeur qui fait la **fusion** et te donne directement une orientation
(quaternion). Les trois puces parlent le même protocole.

Point important : **ce n'est pas un capteur à registres** (comme un MPU6050).
Tu n'écris pas « je veux le registre 0x3B ». Tu échanges des **paquets** (protocole SHTP), dans lesquels
tu envoies des commandes (SH-2) et reçois des rapports de mesure.

Conséquence directe : écrire un octet `0x00` « pour choisir un registre » puis lire n'a aucun sens ici.

## 2. Câblage (Raspberry Pi, mode I2C)

| Carte GY-BNO08X | Raspberry Pi | Remarque |
|---|---|---|
| VIN / 3V3 | 3,3 V (pin 1) | Alimente en **3,3 V** |
| GND | GND (pin 6) | |
| SDA / SDI | GPIO 2 / SDA1 (pin 3) | |
| SCL / SCK | GPIO 3 / SCL1 (pin 5) | |
| PS0 et PS1 | **GND** | Choisit le mode I2C (voir ci-dessous) |
| ADR / DI / SA0 (nom variable) | GND ou 3,3 V | Choisit l'adresse |
| INT / H_INTN (optionnel) | un GPIO | Passe à 0 quand un paquet est prêt |
| RST / RSTN (optionnel) | un GPIO | Remise à zéro matérielle, très utile en débogage |

- **Choix du mode (PS1, PS0)** : 0/0 = I2C. Les autres combinaisons donnent UART ou SPI. Si PS0/PS1 sont
  laissés en l'air ou mal réglés, le capteur ne répondra pas en I2C. Sur beaucoup de cartes ce sont des
  pastilles à souder ou des broches : regarde la sérigraphie de **ta** carte. **⚠ à vérifier** sur le schéma de ta carte.
- **Adresse** : `0x4A` par défaut, `0x4B` quand la broche d'adresse est à 3,3 V. Le scan (section 3) te dit laquelle.
- **Alimentation** : 3,3 V uniquement. Ne branche jamais SDA/SCL à du 5 V sur le Pi.
- **Pull-ups** : le Pi en a déjà sur SDA/SCL, la plupart des cartes aussi. Évite d'en ajouter d'autres.
- **INT** : en I2C tu peux t'en passer (tu lis en boucle), mais c'est le bon signal pour savoir « un paquet attend ».

## 3. Préparer le Pi (Ubuntu 24.04)

Ta VM de développement **n'a pas** de vrai bus I2C branché sur le capteur : les tests se font sur le Pi.

```bash
sudo apt install i2c-tools
sudo usermod -aG i2c $USER     # puis déconnecte-toi / reconnecte-toi
```

Dans `/boot/firmware/config.txt` (redémarrage nécessaire après modification) :

```
dtparam=i2c_arm=on
dtparam=i2c_arm_baudrate=400000
```

- La ligne `i2c_arm_baudrate=400000` vient du guide Adafruit du BNO085 : « le BNO085 semble fonctionner
  mieux sur Raspberry Pi avec une horloge I2C de 400 kHz ». Elle est surtout utile si tu as des lectures
  incomplètes ou des erreurs aléatoires.
- Vérifie que le périphérique existe : `ls /dev/i2c-*` doit montrer `/dev/i2c-1`.
- Scan du bus :

```bash
i2cdetect -y 1
```

Tu dois voir `4a` (ou `4b`) dans le tableau. Si tu ne vois rien : câblage, mode PS0/PS1, alimentation, ou capteur
resté bloqué (fais un RST matériel). **Tant que `i2cdetect` ne voit pas le capteur, ton code ne pourra rien faire.**

> Attention : `i2cdetect` envoie des lectures « à l'aveugle » qui peuvent perturber un capteur en pleine
> conversation. Utilise-le **avant** de lancer ton node, pas pendant.

## 4. Parler I2C depuis C++ (sans bibliothèque)

Ce que ton `initI2C()` fait déjà est la bonne base : `open("/dev/i2c-1", O_RDWR)` puis
`ioctl(fd, I2C_SLAVE, adresse)`. Ensuite, `read(fd, buf, n)` et `write(fd, buf, n)` suffisent.

Règles utiles :
- **Garde le descripteur dans un membre** de la classe (`int fd_ = -1;`) et ferme-le dans le destructeur.
  Une variable locale est perdue à la fin de la fonction.
- Un `write` ou `read` renvoie `-1` avec `errno = EREMOTEIO` (121) quand le capteur **n'acquitte pas** :
  absent, débranché, ou en train de redémarrer. Affiche `strerror(errno)` dans tes logs.
- Un `read` qui renvoie moins d'octets que demandé est une lecture ratée : ne parse pas ce buffer.
- Le capteur étire l'horloge (« clock stretching ») : il peut te faire attendre. C'est normal, ne mets pas de timeout trop court.

## 5. Le protocole SHTP (la couche « paquets »)

Tout échange, dans les deux sens, est un **paquet** :

```
 octet 0     octet 1     octet 2    octet 3     octets 4...
+-----------+-----------+----------+-----------+------------------+
| longueur  | longueur  |  canal   | n° de     |  contenu         |
| (LSB)     | (MSB)     |          | séquence  |  (« cargo »)     |
+-----------+-----------+----------+-----------+------------------+
```

- **Longueur** = les 15 bits bas de `octet0 | (octet1 << 8)`, **en comptant les 4 octets d'en-tête**.
  Un paquet de 5 octets (4 + 1 octet de contenu) a donc la longueur 5.
- Le **bit 15** de la longueur (`0x8000`) est le bit de **continuation** : il indique que ce paquet prolonge
  le précédent. Masque-le avec `& 0x7FFF` avant de t'en servir.
- **Numéro de séquence** : un compteur **par canal**, propre à chaque sens. Quand tu envoies, incrémente
  le compteur du canal sur lequel tu écris (il repart à 0 après 255). Ce que tu reçois a ses propres numéros.
- Tous les entiers sont en **little-endian** (octet de poids faible en premier).

### Les canaux

| Canal | Rôle | Tu l'utilises pour |
|---|---|---|
| 0 | Commande SHTP | Lire l'« annonce » (advertisement) au démarrage |
| 1 | Exécutable | Reset logiciel, et recevoir « reset terminé » |
| 2 | Contrôle du hub SH-2 | Configurer les capteurs, demander l'ID produit, calibrer |
| 3 | Rapports de capteurs | **Recevoir les mesures** |
| 4 | Rapports « wake » | Capteurs qui réveillent l'hôte (inutile pour toi) |
| 5 | Rotation vector du gyro | Cas avancé (inutile pour toi) |

### Lire un paquet en I2C

Il n'y a pas de registre à viser : un `read` te donne le prochain paquet disponible.

1. Lis **4 octets** : l'en-tête. Calcule `longueur = (b0 | b1 << 8) & 0x7FFF`.
2. Si `longueur` vaut **0** : il n'y a **rien à lire** pour l'instant. Ce n'est pas une erreur. Une longueur
   absurde (supérieure à 1024) est au contraire une **erreur** : ne lis pas.
3. Sinon, relis **`longueur` octets en une seule lecture**. Le capteur **renvoie l'en-tête au début**
   de ce second `read` : ne l'oublie pas quand tu décales ton parsing.
4. Le contenu est dans `buf[4 .. longueur-1]`, le canal dans `buf[2]`.

Alloue un tampon d'au moins **1024 octets** : c'est la taille maximale d'un paquet reçu dans la bibliothèque officielle
(en envoi, elle se limite à 128 octets par paquet).
Si ton premier `read` de 4 octets ne laisse pas la main au second proprement, ou que tu ne lis pas le paquet en entier,
tu perdras la synchronisation : en cas de doute, fais un reset (section 6).

### Envoyer un paquet

Un seul `write` : en-tête (4 octets) + contenu.

Exemple, reset logiciel (canal 1, contenu `0x01`), longueur 5 :

```
05 00 01 00 01
│  │  │  │  └─ contenu : 0x01 = commande « reset »
│  │  │  └──── numéro de séquence (0 pour le premier envoi sur ce canal)
│  │  └─────── canal 1
└──┴────────── longueur = 5
```

## 6. Séquence de démarrage

À chaque lancement du node, pars d'un état connu :

1. Ouvre le bus et choisis l'adresse (section 4).
2. **Envoie le reset logiciel** (canal 1, `01`). Pourquoi : si ton node a planté ou a été relancé, le capteur
   continue d'envoyer les anciens rapports et attend peut-être un état différent. Un reset te remet à zéro.
   (Alternative : impulsion sur la broche RST.)
3. **Laisse-lui du temps** : la bibliothèque officielle attend jusqu'à **200 ms** le message « reset terminé ».
   Prévois plutôt 1 s de marge, puis **lis des paquets en boucle** avec un timeout global.
   Tu vas recevoir, dans le désordre selon la version :
   - le paquet d'**annonce** sur le canal 0 (long, il décrit les canaux) ;
   - un message d'initialisation non demandé sur le canal 2 (fiche technique, page 43) : tu peux l'ignorer ;
   - un message sur le canal 1 dont le contenu commence par `0x01` : **« reset terminé »**.
4. Vide tout ce qui reste jusqu'à ce que la lecture te dise « rien à lire ».
5. (Optionnel mais très pratique pour tester la liaison) Envoie la **demande d'ID produit**, canal 2 :
   contenu `F9 00` → paquet `06 00 02 <seq> F9 00`. Tu reçois un paquet canal 2 dont le contenu commence
   par **`F8`** (réponse d'ID produit : cause du reset, numéros de version logiciel, etc.).
   **Si tu reçois cette réponse, ton aller-retour I2C fonctionne : c'est le meilleur premier objectif.**
   La réponse fait **16 octets** (relu dans le code officiel) :

   | Octet | Contenu |
   |---|---|
   | 0 | `0xF8` |
   | 1 | cause du dernier reset |
   | 2 | version logicielle, partie majeure |
   | 3 | version logicielle, partie mineure |
   | 4–7 | numéro de référence du logiciel (32 bits) |
   | 8–11 | numéro de build (32 bits) |
   | 12–13 | version logicielle, correctif (16 bits) |
   | 14–15 | réservés |
6. **Active** le ou les rapports voulus (section 7).
7. Boucle de lecture : à chaque tour du timer, lis tous les paquets disponibles (section 8).

Si une étape échoue : log clair, et **réessaie plus tard** (par exemple à chaque tick du timer). Le node ne doit
**pas** planter parce que le capteur est débranché : ton robot a d'autres nodes à faire vivre.

## 7. Activer un rapport (commande « Set Feature », `0xFD`)

Par défaut, aucun rapport n'est envoyé. Il faut demander chaque mesure, avec sa cadence.
Commande envoyée sur le **canal 2**, contenu de **17 octets** :

| Octets | Taille | Champ | Valeur |
|---|---|---|---|
| 0 | 1 | ID de la commande | `0xFD` |
| 1 | 1 | ID du rapport demandé | par ex. `0x05` (rotation vector) |
| 2 | 1 | Flags | `0x00` pour commencer |
| 3–4 | 2 | Seuil de changement (change sensitivity) | `0x0000` |
| 5–8 | 4 | **Intervalle entre rapports, en microsecondes** | 10 000 = 100 Hz |
| 9–12 | 4 | Intervalle de batch | `0` |
| 13–16 | 4 | Configuration spécifique au capteur | `0` |

Paquet complet (en-tête 4 + 17 = 21 octets, soit `0x15`) pour le rotation vector à 100 Hz
(10 000 µs = `0x2710`, donc `10 27 00 00` en little-endian) :

```
15 00 02 <seq>  FD 05 00  00 00  10 27 00 00  00 00 00 00  00 00 00 00
```

Les **flags** (octet 2) sont des bits : bit 0 = seuil de changement relatif, bit 1 = seuil de changement activé,
bit 2 = réveil de l'hôte, bit 3 = toujours actif, bit 4 = « sniff ». Pour commencer, laisse `0`.

Le capteur peut répondre par un **Get Feature Response** (`0xFC`) sur le canal 2, même disposition de 17 octets.
La bibliothèque officielle **n'attend pas** cette réponse : le plus sûr pour vérifier que la demande a marché,
c'est de voir **arriver les rapports** sur le canal 3.
Pour désactiver un rapport, renvoie la même commande avec un intervalle de 0.

> Choisis un intervalle **supérieur ou égal** à la période de ton timer ROS (20 ms = 50 Hz), sinon tu recevras
> plus de rapports que tu n'en publies. À 100 Hz avec un timer à 20 ms, plusieurs rapports s'accumulent : lis-les
> tous et garde le **dernier** (section 8).

## 8. Lire les rapports de mesure (canal 3)

Un paquet du canal 3 contient **un ou plusieurs rapports collés les uns aux autres**. Il commence souvent par :

- **`0xFB` — Base Timestamp** (5 octets : l'ID, puis un entier 32 bits en unités de 100 µs). Tu peux l'ignorer
  au début : saute ces 5 octets.
- parfois **`0xFA` — Timestamp Rebase** (5 octets aussi).

Ensuite viennent les rapports. Chacun commence par un **mini en-tête de 4 octets** :

| Octet | Contenu |
|---|---|
| 0 | **ID du rapport** (ex. `0x05`) |
| 1 | Numéro de séquence du rapport |
| 2 | **Status** : bits 1–0 = **précision** (0 = inutilisable, 1 = faible, 2 = moyenne, 3 = haute) ; bits 7–2 = poids fort du délai |
| 3 | Délai (octet de poids faible) |

Puis les données : des entiers **signés 16 bits little-endian**.
Pour obtenir la vraie valeur : **`valeur = entier / 2^Q`** (c'est une virgule fixe, « format Q »).

| ID | Rapport | Longueur totale | Champs (après l'en-tête de 4) | Q | Unité |
|---|---|---|---|---|---|
| `0x01` | Accéléromètre | 10 | x, y, z | **8** | m/s² |
| `0x02` | Gyroscope calibré | 10 | x, y, z | **9** | rad/s |
| `0x03` | Champ magnétique calibré | 10 | x, y, z | **4** | µT |
| `0x04` | Accélération linéaire (sans gravité) | 10 | x, y, z | 8 | m/s² |
| `0x05` | **Rotation vector** (avec magnétomètre) | **14** | **i, j, k, réel**, précision | **14** (précision : 12) | quaternion ; précision en rad |
| `0x06` | Gravité | 10 | x, y, z | 8 | m/s² |
| `0x08` | **Game rotation vector** (sans magnétomètre) | **12** | **i, j, k, réel** | **14** | quaternion |

Longueurs et Q-points : **relus dans le code officiel** (`sh2_SensorValue.c` et la table des longueurs de `sh2.c`).
Le rotation vector (`0x09`, géomagnétique) fait aussi 14 octets, le gyroscope non calibré (`0x07`) 16.
Quand un paquet contient un rapport dont tu ne connais pas la longueur, la bibliothèque officielle **abandonne le reste du paquet**.

**Délai et heure de la mesure.** Dans l'en-tête de chaque rapport, le délai fait 14 bits :
`délai = ((octet2 & 0xFC) << 6) + octet3`, en unités de **100 µs**. Le rapport `0xFB` (base timestamp, 5 octets : l'ID
puis un entier 32 bits signé) donne la référence ; `0xFA` (rebase) l'ajuste. La bibliothèque officielle calcule :

```
référence  = -base            (à la réception d'un 0xFB)
référence += valeur           (à la réception d'un 0xFA)
heure de la mesure = heure de réception + (référence + délai) × 100 µs
```

Le décalage est donc **négatif** : la mesure est plus ancienne que le moment où tu la lis.

Pour le quaternion, l'ordre dans le rapport est **i, j, k, réel**, c'est-à-dire **x, y, z, w**.
Un quaternion valide est de norme 1 : une norme très éloignée de 1 signale un parsing faux.

### Boucle de parsing d'un paquet canal 3

Principe (pas de code complet) :

```
position = 4                       # après l'en-tête SHTP
tant que position < longueur :
    id = buf[position]
    si id == 0xFB ou id == 0xFA :  position += 5 ; continuer
    si id == 0x05 : lire 4 entiers 16 bits à position+4... ; position += 14
    si id == 0x01 : ...            ; position += 10
    sinon : id inconnu -> tu ne connais pas sa longueur -> abandonne le reste du paquet
```

Si tu ne connais pas la longueur d'un rapport, **abandonne le paquet** plutôt que de deviner : un décalage d'un
seul octet rend tout le reste faux.

### Quel rapport choisir pour le robot ?

- **Rotation vector (`0x05`)** : cap **absolu** (par rapport au nord magnétique). Mais les aimants des moteurs et les
  masses métalliques du châssis perturbent le magnétomètre : le cap peut dériver ou sauter près des moteurs.
- **Game rotation vector (`0x08`)** : pas de magnétomètre, donc insensible aux perturbations magnétiques, mais le
  cap (yaw) est **relatif** à la position de départ et dérive lentement.
- Pour commencer, prends l'**un des deux** (le `0x08` est le plus simple à stabiliser sur un robot), puis ajoute
  accéléromètre et gyroscope si tu en as besoin.

## 9. Du quaternion aux angles (roll, pitch, yaw)

Avec `w = réel`, `x = i`, `y = j`, `z = k` (valeurs déjà divisées par 2^14), utilise les formules classiques
**Z-Y-X**, celles de [Wikipedia](https://en.wikipedia.org/wiki/Conversion_between_quaternions_and_Euler_angles) :

```
roll  = atan2( 2(w·x + y·z) ,  1 - 2(x² + y²) )
pitch = asin ( clamp( 2(w·y - x·z) , -1 , 1 ) )
yaw   = atan2( 2(w·z + x·y) ,  1 - 2(y² + z²) )
```

- Les bibliothèques [SparkFun](https://github.com/sparkfun/SparkFun_BNO08x_Arduino_Library) et
  [Adafruit](https://github.com/adafruit/Adafruit_BNO08x) pour le BNO08x utilisent ces mêmes formules.
- `roll` tourne autour de **X**, `pitch` autour de **Y**, `yaw` autour de **Z**, dans le sens de la main droite.
  C'est la convention de ROS (REP 103 : X vers l'avant, Y vers la gauche, Z vers le haut).
- Résultat en **radians** : multiplie par `180 / π` pour des degrés.
- Pense au `clamp` dans le `asin` : une valeur de 1,0000001 due aux arrondis donnerait `NaN`. Wikipedia donne aussi une
  forme avec `atan2` et deux racines carrées pour le pitch : même résultat, un peu plus précise près de ±90°.
- Autour de pitch = ±90°, roll et yaw deviennent ambigus (« blocage de cardan »). Si ton robot ne se retourne pas, ce n'est pas un problème.
- Le yaw saute de +180° à -180° : ne calcule pas une différence d'angles sans ramener le résultat dans [-180°, 180°].

**Ce que dit le fabricant** ([fiche technique](https://www.ceva-ip.com/wp-content/uploads/BNO080_085-Datasheet.pdf)
BNO08X v1.17) :

- **Ordre des rotations** (page 21) : yaw autour de Z (±180°), puis pitch autour de Y (±90°), puis roll autour de X
  (±180°). C'est exactement l'ordre Z-Y-X des formules ci-dessus. La page décrit le mode UART-RVC, où le capteur calcule
  lui-même ces trois angles.
- **Sens** (page 40, figure 4-1) : un angle est positif dans le sens inverse des aiguilles d'une montre. Sur la puce posée
  à plat, point gravé en haut à gauche : X vers la droite, Y vers le fond (loin de toi), Z vers le haut.
- **Repère « monde »** (pages 41 et 42) : **X vers l'est, Y vers le nord, Z vers le haut**. Capteur aligné ainsi, le
  quaternion vaut `w = 1, x = y = z = 0`, donc yaw = 0 quand l'axe X pointe vers l'est. C'est aussi la convention de ROS.
  Avec le *game rotation vector* (sans magnétomètre), le yaw n'a pas de référence au nord.

**Attention au code `euler.c`** de la bibliothèque Ceva : ses formules sont différentes (ordre Z-X-Y, yaw de signe
opposé). Une rotation de +30° de la carte donne :

| Rotation de +30° autour de | Formules ci-dessus | `euler.c` |
|---|---|---|
| X | **roll** = 30 | **pitch** = 30 |
| Y | **pitch** = 30 | **roll** = 30 |
| Z | **yaw** = 30 | **yaw** = -30 |

Pour un robot ROS, prends les formules Z-Y-X et ne mélange jamais des lignes des deux jeux.

- **Montage** : mets l'axe X du capteur vers l'avant du robot, Y vers la gauche et Z vers le haut. Sinon, corrige
  l'orientation dans ton code (rotation du quaternion ou échange d'axes), ou dans le capteur (enregistrement
  « system orientation » `0x2D3E`, table des cas en page 41).
- Test physique, indispensable : carte à plat et immobile, roll et pitch sont proches de 0. Penche-la autour de son
  axe X : c'est `roll` qui bouge. Autour de Y : `pitch`. Tourne-la à plat dans le sens inverse des aiguilles d'une montre
  (vue de dessus) : `yaw` doit augmenter.

## 10. Le code de communication, pas à pas

Cette section montre **toute la communication** avec le capteur : ce que tu envoies, ce que tu reçois, et le code qui
le fait. Le code est écrit en C++17, sans ROS, avec uniquement Linux (`/dev/i2c-N`) et la bibliothèque standard.
Il compile sans avertissement (`-Wall -Wextra -Wpedantic`).

**Ce qui a été testé, et ce qui ne l'a pas été** (détail en 10.6) : le code a été testé contre un **capteur simulé**
qui suit le protocole de ce guide, puis dans le node ROS. Il n'a **jamais** parlé à un vrai BNO08x. Tu peux t'en servir
comme modèle, le recopier, ou le comparer à ton propre code.

### 10.1 Les échanges : ce que tu envoies, ce que tu reçois

Les octets ci-dessous sont ceux **échangés avec le capteur simulé** (rotation vector à 50 Hz). Sur un vrai capteur, les
octets de l'annonce (canal 0) seront différents ; le reste suit le même format.

| # | Tu envoies | Tu reçois | Pourquoi |
|---|---|---|---|
| 1 | **Reset** (canal 1) : `05 00 01 00 01` | canal 0 : l'annonce (longue, ignorée) ; canal 1 : `05 00 01 00 01`, soit « reset terminé » | Repartir d'un état connu |
| 2 | **Set Feature** (canal 2) : `15 00 02 00 FD 05 00 00 00 20 4E 00 00 00 00 00 00 00 00 00 00` | éventuellement un `FC ...` identique (canal 2) ; puis des paquets canal 3 toutes les 20 ms | Demander le rotation vector (`05`) toutes les 20 000 µs (`20 4E 00 00`) |
| 3 | (option) **ID produit** (canal 2) : `06 00 02 01 F9 00` | `14 00 02 01 F8 ...` (16 octets de contenu) | Vérifier que la liaison marche |
| 4 | rien | **une mesure** (canal 3) : `17 00 03 <seq> FB 78 00 00 00 05 <seq> 03 14 2F 0D 4B 0B 3C 16 73 39 CD 00` | Recevoir l'orientation |
| 5 | si un **reset inattendu** arrive (canal 1, contenu `01`) : renvoyer le #2 | | Le capteur a perdu sa configuration |

Décodage de la mesure du #4 (23 octets : 4 d'en-tête + 5 de base timestamp + 14 de rapport) :

| Octets | Valeur | Sens |
|---|---|---|
| `17 00` | 0x0017 = 23 | longueur du paquet, en-tête compris |
| `03` | canal 3 | rapports de mesure |
| `<seq>` | | numéro de séquence du paquet (+1 à chaque paquet) |
| `FB 78 00 00 00` | 0x00000078 = 120 | base timestamp : 120 × 100 µs = 12 ms |
| `05` | rotation vector | type du rapport |
| `<seq>` | | numéro de séquence du rapport (+1 à chaque rapport) |
| `03` | `03 & 0x03 = 3` | précision : **3** (haute) ; bits 7–2 : poids fort du délai (0) |
| `14` | 0x14 = 20 | délai : 20 × 100 µs = 2 ms |
| `2F 0D` | 0x0D2F = 3375 | i = 3375 / 16384 = **0,2060** |
| `4B 0B` | 0x0B4B = 2891 | j = **0,1765** |
| `3C 16` | 0x163C = 5692 | k = **0,3474** |
| `73 39` | 0x3973 = 14707 | réel = **0,8976** |
| `CD 00` | 0x00CD = 205 | précision estimée = 205 / 4096 = **0,050 rad** |

Contrôle : `0,2060² + 0,1765² + 0,3474² + 0,8976² ≈ 1,000`. La norme vaut bien 1, donc le décodage est cohérent.
Décalage de la mesure : `(-120 + 20) × 100 µs = -10 ms` (elle date de 10 ms avant sa réception).

### 10.2 La trace complète (capteur simulé)

Voici les premiers échanges réels du programme de test. `|` sépare l'en-tête de 4 octets du contenu.

```
HOTE -> CAPTEUR canal 1 seq 0   : 05 00 01 00 | 01 
CAPTEUR -> HOTE canal 0 seq 0   : 13 00 00 00 | 00 01 04 00 00 00 80 06 53 49 4D 31 2E 30 00 
CAPTEUR -> HOTE canal 1 seq 0   : 05 00 01 00 | 01 
HOTE -> CAPTEUR canal 2 seq 0   : 15 00 02 00 | FD 05 00 00 00 20 4E 00 00 00 00 00 00 00 00 00 00 
CAPTEUR -> HOTE canal 2 seq 0   : 15 00 02 00 | FC 05 00 00 00 20 4E 00 00 00 00 00 00 00 00 00 00 
CAPTEUR -> HOTE canal 3 seq 0   : 17 00 03 00 | FB 78 00 00 00 05 00 03 14 2F 0D 4B 0B 3C 16 73 39 CD 00 
HOTE -> CAPTEUR canal 2 seq 1   : 06 00 02 01 | F9 00 
CAPTEUR -> HOTE canal 2 seq 1   : 14 00 02 01 | F8 01 03 02 11 22 33 00 44 55 00 00 07 00 00 00 
CAPTEUR -> HOTE canal 3 seq 1   : 17 00 03 01 | FB 78 00 00 00 05 01 03 14 2F 0D 4B 0B 3C 16 73 39 CD 00 
CAPTEUR -> HOTE canal 3 seq 2   : 17 00 03 02 | FB 78 00 00 00 05 02 03 14 2F 0D 4B 0B 3C 16 73 39 CD 00
```

À lire ligne par ligne :
1. L'hôte envoie le reset sur le canal 1.
2. Le capteur répond par son annonce (canal 0, contenu fictif ici), puis par « reset terminé » (canal 1, contenu `01`).
3. L'hôte envoie Set Feature : rotation vector (`05`), 20 000 µs (`20 4E 00 00`).
4. Le capteur confirme (`FC`, même contenu) et les mesures du canal 3 commencent, avec des numéros de séquence 0, 1, 2...
5. L'hôte demande l'ID produit (`F9 00`), reçoit `F8` et 15 autres octets, sans interrompre les mesures.

Le numéro de séquence de l'hôte est **par canal** : le premier paquet du canal 2 porte `0`, le suivant `1`.

### 10.3 Le code : `bno08x.hpp`

Les cinq morceaux ci-dessous se **collent dans l'ordre** dans un seul fichier, `bno08x.hpp`.

#### Morceau 1 — Constantes et petits outils

Les noms des canaux et des rapports, la lecture des entiers little-endian, la table des longueurs de rapports,
et la conversion quaternion → angles (formules de la section 9).

```cpp
#pragma once

#include <chrono>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <sys/ioctl.h>
#include <unistd.h>

namespace bno {

// ---- Canaux SHTP ---------------------------------------------------------------------
constexpr uint8_t CH_EXEC = 1;     // exécutable : reset
constexpr uint8_t CH_CONTROL = 2;  // contrôle du hub SH-2 : configuration, ID produit
constexpr uint8_t CH_INPUT = 3;    // rapports de mesure

// ---- Canal 1 -------------------------------------------------------------------------
constexpr uint8_t EXEC_CMD_RESET = 0x01;
constexpr uint8_t EXEC_RESP_RESET_COMPLETE = 0x01;

// ---- Canal 2 -------------------------------------------------------------------------
constexpr uint8_t ID_PRODUCT_REQ = 0xF9;
constexpr uint8_t ID_PRODUCT_RESP = 0xF8;
constexpr uint8_t ID_SET_FEATURE = 0xFD;

// ---- Canal 3 -------------------------------------------------------------------------
constexpr uint8_t ID_BASE_TIMESTAMP = 0xFB;
constexpr uint8_t ID_TIMESTAMP_REBASE = 0xFA;
constexpr uint8_t ID_ROTATION_VECTOR = 0x05;       // avec magnétomètre (cap absolu)
constexpr uint8_t ID_GAME_ROTATION_VECTOR = 0x08;  // sans magnétomètre

constexpr size_t MAX_TRANSFER = 1024;  // taille max d'un paquet reçu (valeur de la lib officielle)

// ---- Petits outils -------------------------------------------------------------------
inline uint16_t u16(const uint8_t *p) { return static_cast<uint16_t>(p[0] | (p[1] << 8)); }
inline int16_t s16(const uint8_t *p) { return static_cast<int16_t>(u16(p)); }
inline uint32_t u32(const uint8_t *p) {
    return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
}
inline void put32(uint8_t *p, uint32_t v) {
    p[0] = v & 0xFF; p[1] = (v >> 8) & 0xFF; p[2] = (v >> 16) & 0xFF; p[3] = (v >> 24) & 0xFF;
}

// Longueur de chaque rapport (table de la bibliothèque officielle). 0 = inconnu.
inline size_t reportLength(uint8_t id) {
    switch (id) {
    case ID_BASE_TIMESTAMP:
    case ID_TIMESTAMP_REBASE: return 5;
    case 0x01: case 0x02: case 0x03: case 0x04: case 0x06: return 10;  // x, y, z
    case 0x05: case 0x09: return 14;                                     // quaternion + précision
    case 0x08: return 12;                                                // quaternion
    case 0x07: return 16;
    default: return 0;
    }
}

// Quaternion -> angles, ordre Z-Y-X (formules de Wikipedia, convention ROS). Résultat en radians.
// r = partie réelle (w) ; i, j, k = x, y, z. roll tourne autour de X, pitch autour de Y, yaw autour de Z.
inline void toEuler(double r, double i, double j, double k, double &roll, double &pitch, double &yaw) {
    roll = std::atan2(2 * (r * i + j * k), 1 - 2 * (i * i + j * j));
    double a = 2 * (r * j - i * k);
    if (a > 1) a = 1;
    if (a < -1) a = -1;
    pitch = std::asin(a);
    yaw = std::atan2(2 * (r * k + i * j), 1 - 2 * (j * j + k * k));
}
```

#### Morceau 2 — Les données

`Packet` (un paquet reçu), `Orientation` (ce que ton node utilise), `ProductId` et `Stats` (des compteurs
pour comprendre ce qui se passe : paquets perdus, rapports refusés...).

```cpp
// ---- Données --------------------------------------------------------------------------
struct Packet {
    uint8_t channel = 0;
    uint8_t seq = 0;
    std::vector<uint8_t> payload;  // sans l'en-tête de 4 octets
};

struct Orientation {
    double qi = 0, qj = 0, qk = 0, qr = 1;               // quaternion normalisé
    double roll_deg = 0, pitch_deg = 0, yaw_deg = 0;
    uint8_t accuracy = 0;                                // 0 (inutilisable) à 3 (haute)
    double accuracy_rad = 0;                             // seulement pour le rotation vector
    int64_t offset_us = 0;                               // heure de la mesure = heure de réception + offset_us
    std::chrono::steady_clock::time_point received{};    // quand on l'a reçue
    bool valid = false;
};

struct ProductId {
    uint8_t reset_cause = 0, sw_major = 0, sw_minor = 0;
    uint32_t part_number = 0, build = 0;
    uint16_t patch = 0;
};

struct Stats {
    uint32_t packets = 0, lost_packets = 0, lost_reports = 0, bad_reports = 0;
    uint32_t unknown_reports = 0, bus_errors = 0, resets = 0;
};
```

#### Morceau 3 — Ce que ton node appelle

C'est **toute l'interface** : `begin()` (tout le démarrage), `poll()` (à chaque tick), `take()` (récupérer la mesure),
`stale()` (détecter un capteur muet), `end()` et `queryProductId()`.

```cpp
// ---- Le driver ------------------------------------------------------------------------
class Bno08x {
  public:
    ~Bno08x() { end(); }

    // Ouvre le bus, remet le capteur à zéro, active le rapport demandé et attend la première mesure.
    bool begin(const char *dev, int address, uint32_t interval_us = 20000,
               uint8_t report = ID_ROTATION_VECTOR) {
        end();
        report_ = report;
        interval_us_ = interval_us;
        fd_ = ::open(dev, O_RDWR);
        if (fd_ < 0) return fail(std::string("ouverture de ") + dev + " : " + std::strerror(errno));
        if (::ioctl(fd_, I2C_SLAVE, address) < 0)
            return fail(std::string("choix de l'adresse : ") + std::strerror(errno));
        if (!softReset()) return fail("pas de « reset terminé » reçu (capteur absent ou mal câblé ?)");
        drain(50);
        if (!enableReport(report_, interval_us_)) return fail("envoi de Set Feature impossible");
        if (!pump(1000, [&] { return o_.valid; })) return fail("aucune mesure reçue après Set Feature");
        running_ = true;
        return true;
    }

    void end() {
        if (fd_ >= 0) ::close(fd_);
        fd_ = -1;
        running_ = false;
        o_.valid = false;
    }

    bool isOpen() const { return fd_ >= 0; }

    // À appeler souvent (par exemple à chaque tick du timer) : lit TOUT ce qui est disponible.
    // Renvoie false en cas d'erreur de bus (le node décide alors de refaire begin()).
    bool poll() {
        for (int n = 0; n < 32; ++n) {  // garde-fou : on ne reste jamais bloqué ici
            Packet p;
            const int r = readPacket(p);
            if (r < 0) { ++stats_.bus_errors; return false; }
            if (r == 0) break;
            handle(p);
        }
        if (needs_enable_) {  // le capteur a redémarré tout seul : il faut tout reconfigurer
            needs_enable_ = false;
            if (!enableReport(report_, interval_us_)) { ++stats_.bus_errors; return false; }
        }
        return true;
    }

    // Donne la dernière mesure, une seule fois par nouvelle mesure.
    bool take(Orientation &out) {
        if (!fresh_) return false;
        fresh_ = false;
        out = o_;
        return true;
    }

    // Vrai si on n'a plus de mesure récente (capteur muet, débranché...).
    bool stale(double max_age_s) const {
        if (!o_.valid) return true;
        const std::chrono::duration<double> age = std::chrono::steady_clock::now() - o_.received;
        return age.count() > max_age_s;
    }

    bool queryProductId(ProductId &out) {
        const uint8_t req[2] = {ID_PRODUCT_REQ, 0};
        got_product_ = false;
        if (!sendPacket(CH_CONTROL, req, sizeof req)) return false;
        if (!pump(500, [&] { return got_product_; })) return false;
        out = product_;
        return true;
    }

    const Stats &stats() const { return stats_; }
    const std::string &error() const { return error_; }
```

#### Morceau 4 — Les échanges bas niveau

Les fonctions qui parlent vraiment au capteur :

- `sendPacket` fabrique l'en-tête (longueur, canal, numéro de séquence **du canal**) et envoie tout en **un seul** `write` ;
- `readPacket` fait la lecture en deux temps de la section 5 (4 octets, puis le paquet entier) et renvoie `1`, `0` ou `-1` ;
- `softReset`, `enableReport` envoient les commandes des sections 6 et 7 ;
- `pump` et `drain` lisent en boucle, avec un **temps limite**, pour ne jamais rester bloqué.

```cpp
    // ---- Bas niveau (public pour pouvoir les montrer un par un) -------------------------

    // Envoie un paquet SHTP : en-tête de 4 octets + contenu.
    bool sendPacket(uint8_t channel, const uint8_t *payload, size_t n) {
        if (n > 124) return false;  // la lib officielle envoie au plus 128 octets par transfert
        uint8_t buf[128];
        const uint16_t len = static_cast<uint16_t>(n + 4);
        buf[0] = len & 0xFF;
        buf[1] = (len >> 8) & 0x7F;
        buf[2] = channel;
        buf[3] = seq_out_[channel & 7]++;
        std::memcpy(buf + 4, payload, n);
        return ::write(fd_, buf, len) == static_cast<ssize_t>(len);
    }

    // Lit un paquet. Renvoie 1 = paquet lu, 0 = rien à lire, -1 = erreur.
    int readPacket(Packet &p) {
        uint8_t hdr[4];
        if (::read(fd_, hdr, 4) != 4) return -1;                    // 1) l'en-tête seul
        const uint16_t len = static_cast<uint16_t>(u16(hdr) & 0x7FFF);  // bit 15 = continuation
        if (len == 0) return 0;                                      // rien à lire
        if (len < 4 || len > MAX_TRANSFER) return -1;                // incohérent
        buf_.resize(len);
        if (::read(fd_, buf_.data(), len) != static_cast<ssize_t>(len)) return -1;  // 2) le paquet entier
        p.channel = buf_[2];
        p.seq = buf_[3];
        p.payload.assign(buf_.begin() + 4, buf_.end());
        return 1;
    }

    // Reset logiciel, puis attend le message « reset terminé » (canal 1, contenu 0x01).
    bool softReset() {
        reset_complete_ = false;
        const uint8_t cmd = EXEC_CMD_RESET;
        if (!sendPacket(CH_EXEC, &cmd, 1)) return false;
        return pump(1000, [&] { return reset_complete_; });
    }

    // Demande l'envoi d'un rapport à une cadence donnée (commande Set Feature, 17 octets).
    bool enableReport(uint8_t id, uint32_t interval_us) {
        uint8_t p[17] = {0};
        p[0] = ID_SET_FEATURE;
        p[1] = id;
        // p[2] = flags (0), p[3..4] = seuil de changement (0)
        put32(&p[5], interval_us);  // p[9..12] = batch (0), p[13..16] = spécifique (0)
        return sendPacket(CH_CONTROL, p, sizeof p);
    }

    // Lit et traite les paquets jusqu'à ce que `done()` soit vrai ou que le temps soit écoulé.
    template <typename Done> bool pump(int timeout_ms, Done done) {
        const auto t0 = std::chrono::steady_clock::now();
        while (!done()) {
            if (std::chrono::steady_clock::now() - t0 > std::chrono::milliseconds(timeout_ms)) return false;
            Packet p;
            const int r = readPacket(p);
            if (r < 0) return false;
            if (r == 0) { std::this_thread::sleep_for(std::chrono::milliseconds(3)); continue; }
            handle(p);
        }
        return true;
    }

    // Vide ce que le capteur a à dire, jusqu'à `quiet_ms` de silence.
    void drain(int quiet_ms) {
        auto last = std::chrono::steady_clock::now();
        while (std::chrono::steady_clock::now() - last < std::chrono::milliseconds(quiet_ms)) {
            Packet p;
            const int r = readPacket(p);
            if (r < 0) return;
            if (r == 1) { handle(p); last = std::chrono::steady_clock::now(); }
            else std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
    }
```

#### Morceau 5 — Le traitement des paquets reçus

`handle` aiguille chaque paquet selon son canal. `parseReports` découpe un paquet du canal 3 en rapports grâce à la table des
longueurs. `onQuaternion` décode un quaternion, **le contrôle** et calcule les angles. À la fin, les variables de la classe.

```cpp
  private:
    bool fail(const std::string &msg) {
        error_ = msg;
        end();
        return false;
    }

    // Aiguillage d'un paquet reçu, selon son canal.
    void handle(const Packet &p) {
        ++stats_.packets;
        if ((p.channel == CH_CONTROL || p.channel == CH_INPUT) && p.channel < 8) {
            if (seq_in_ok_[p.channel] && p.seq != static_cast<uint8_t>(seq_in_[p.channel] + 1)) ++stats_.lost_packets;
            seq_in_[p.channel] = p.seq;
            seq_in_ok_[p.channel] = true;
        }
        if (p.payload.empty()) return;
        switch (p.channel) {
        case CH_EXEC:
            if (p.payload.size() == 1 && p.payload[0] == EXEC_RESP_RESET_COMPLETE) {
                reset_complete_ = true;
                std::memset(seq_in_ok_, 0, sizeof seq_in_ok_);  // le capteur repart de zéro
                report_seq_ok_ = false;
                if (running_) {  // reset inattendu : le capteur a perdu sa configuration
                    ++stats_.resets;
                    needs_enable_ = true;
                    o_.valid = false;
                }
            }
            break;
        case CH_CONTROL:
            if (p.payload[0] == ID_PRODUCT_RESP && p.payload.size() >= 16) {
                const uint8_t *d = p.payload.data();
                product_.reset_cause = d[1];
                product_.sw_major = d[2];
                product_.sw_minor = d[3];
                product_.part_number = u32(d + 4);
                product_.build = u32(d + 8);
                product_.patch = u16(d + 12);
                got_product_ = true;
            }
            break;
        case CH_INPUT: parseReports(p.payload); break;
        default: break;  // canal 0 (annonce)... : on ignore
        }
    }

    // Un paquet du canal 3 contient un ou plusieurs rapports collés les uns aux autres.
    void parseReports(const std::vector<uint8_t> &d) {
        int64_t reference_delta = 0;  // en unités de 100 µs
        size_t pos = 0;
        while (pos < d.size()) {
            const uint8_t id = d[pos];
            const size_t len = reportLength(id);
            if (len == 0 || pos + len > d.size()) {  // longueur inconnue : impossible de continuer sans se décaler
                ++stats_.unknown_reports;
                return;
            }
            const uint8_t *r = &d[pos];
            if (id == ID_BASE_TIMESTAMP) reference_delta = -static_cast<int32_t>(u32(r + 1));
            else if (id == ID_TIMESTAMP_REBASE) reference_delta += static_cast<int32_t>(u32(r + 1));
            else if (id == ID_ROTATION_VECTOR || id == ID_GAME_ROTATION_VECTOR)
                onQuaternion(r, id == ID_ROTATION_VECTOR, reference_delta);
            pos += len;
        }
    }

    void onQuaternion(const uint8_t *r, bool has_accuracy, int64_t reference_delta) {
        // en-tête commun : [0] id, [1] n° de séquence, [2] statut (bits 1-0 = précision) + poids fort du délai, [3] délai
        const uint8_t seq = r[1];
        if (report_seq_ok_ && seq != static_cast<uint8_t>(last_report_seq_ + 1))
            stats_.lost_reports += static_cast<uint8_t>(seq - last_report_seq_ - 1);
        last_report_seq_ = seq;
        report_seq_ok_ = true;

        const double i = s16(r + 4) / 16384.0, j = s16(r + 6) / 16384.0;  // virgule fixe Q14
        const double k = s16(r + 8) / 16384.0, re = s16(r + 10) / 16384.0;
        const double norm = std::sqrt(i * i + j * j + k * k + re * re);
        if (std::fabs(norm - 1.0) > 0.02) {  // un quaternion valide a une norme de 1
            ++stats_.bad_reports;
            return;
        }
        o_.qi = i / norm; o_.qj = j / norm; o_.qk = k / norm; o_.qr = re / norm;
        double roll, pitch, yaw;
        toEuler(o_.qr, o_.qi, o_.qj, o_.qk, roll, pitch, yaw);
        constexpr double RAD2DEG = 180.0 / 3.14159265358979323846;
        o_.roll_deg = roll * RAD2DEG;
        o_.pitch_deg = pitch * RAD2DEG;
        o_.yaw_deg = yaw * RAD2DEG;
        o_.accuracy = r[2] & 0x03;
        o_.accuracy_rad = has_accuracy ? s16(r + 12) / 4096.0 : 0.0;  // virgule fixe Q12, en radians
        const int64_t delay = ((r[2] & 0xFC) << 6) + r[3];            // 14 bits, en unités de 100 µs
        o_.offset_us = (reference_delta + delay) * 100;
        o_.received = std::chrono::steady_clock::now();
        o_.valid = true;
        fresh_ = true;
    }

    int fd_ = -1;
    uint8_t report_ = ID_ROTATION_VECTOR;
    uint32_t interval_us_ = 20000;
    uint8_t seq_out_[8] = {0};
    uint8_t seq_in_[8] = {0};
    bool seq_in_ok_[8] = {false};
    uint8_t last_report_seq_ = 0;
    bool report_seq_ok_ = false;
    bool running_ = false, reset_complete_ = false, needs_enable_ = false, fresh_ = false;
    bool got_product_ = false;
    ProductId product_;
    Orientation o_;
    Stats stats_;
    std::string error_;
    std::vector<uint8_t> buf_;
};

}  // namespace bno
```

### 10.4 L'utiliser dans le node ROS

Le node n'a plus que quatre choses à faire : se connecter, lire (`poll`), prendre la mesure (`take`), la publier.
Fichier `imu.hpp` :

```cpp
#pragma once

#include "robot/sensor/bno08x.hpp"

#include <rclcpp/rclcpp.hpp>
#include <robot_interfaces/msg/imu.hpp>

namespace robot::sensor {

class ImuNode : public rclcpp::Node {
  public:
    explicit ImuNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

  private:
    void publish();
    void connect();

    bno::Bno08x sensor_;
    int wait_ticks_ = 0;  // attente avant de retenter une connexion

    rclcpp::Publisher<robot_interfaces::msg::Imu>::SharedPtr pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

} // namespace robot::sensor
```

Fichier `imu.cpp` :

```cpp
#include "robot/sensor/imu.hpp"
#include "robot/node.hpp"

using namespace std::chrono_literals;

namespace robot::sensor {

ImuNode::ImuNode(const rclcpp::NodeOptions &options) : Node("imu", options) {
    declare_parameter("i2c_device", "/dev/i2c-1");  // sur le Pi
    declare_parameter("i2c_address", 0x4A);         // ou 0x4B

    pub_ = create_publisher<robot_interfaces::msg::Imu>(robot::IMU_TOPIC, rclcpp::SensorDataQoS());
    connect();
    timer_ = create_wall_timer(10ms, [this]() { publish(); });  // plus rapide que le capteur (20 ms)
}

void ImuNode::connect() {
    const auto device = get_parameter("i2c_device").as_string();
    const int address = static_cast<int>(get_parameter("i2c_address").as_int());
    if (sensor_.begin(device.c_str(), address, 20000)) {
        RCLCPP_INFO(get_logger(), "IMU prête (%s, 0x%02X)", device.c_str(), address);
    } else {
        RCLCPP_WARN(get_logger(), "IMU absente : %s (nouvel essai dans 2 s)", sensor_.error().c_str());
    }
}

void ImuNode::publish() {
    if (!sensor_.isOpen()) {            // pas connectée : on retente de temps en temps
        if (++wait_ticks_ >= 200) {     // 200 ticks x 10 ms = 2 s
            wait_ticks_ = 0;
            connect();
        }
        return;
    }
    if (!sensor_.poll()) {              // erreur de bus : on referme, la connexion sera retentée
        RCLCPP_ERROR(get_logger(), "erreur de bus I2C, reconnexion");
        sensor_.end();
        return;
    }
    bno::Orientation o;
    if (!sensor_.take(o)) {             // pas de nouvelle mesure à ce tick
        if (sensor_.stale(0.5)) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "pas de mesure récente (capteur muet, ou reset en cours)");
        }
        return;
    }
    robot_interfaces::msg::Imu msg;
    msg.header.stamp = now() + rclcpp::Duration::from_nanoseconds(o.offset_us * 1000);
    msg.header.frame_id = "imu_link";
    msg.roll = o.roll_deg;
    msg.pitch = o.pitch_deg;
    msg.yaw = o.yaw_deg;
    msg.calibration = o.accuracy;
    pub_->publish(msg);
}

} // namespace robot::sensor
```

Points à noter :
- **Le timer est plus rapide que le capteur** (10 ms contre 20 ms) et on ne publie que si `take()` donne une **nouvelle**
  mesure : le topic sort à la cadence exacte du capteur, sans doublon ni trou.
- `header.stamp` = « maintenant » + le décalage lu dans le capteur : l'horodatage est celui de la **mesure**, pas de sa lecture.
- Les paramètres `i2c_device` et `i2c_address` se changent sans recompiler :
  `./install/robot/lib/robot/robot --ros-args -p i2c_device:=/dev/i2c-1 -p i2c_address:=75` (75 = `0x4B`).
- **`begin()` peut bloquer jusqu'à ~1 s** si le bus existe mais que le capteur ne répond pas (pendant ce temps, les autres
  nodes attendent, car l'executor est mono-thread). Si le bus n'existe pas ou que le capteur ne répond pas du tout, l'échec est immédiat.
  Si ça te gêne, lance `connect()` dans un thread à part.
- Pour le **game rotation vector** (sans magnétomètre), appelle `begin(device, address, 20000, bno::ID_GAME_ROTATION_VECTOR)`.
- Ton `Imu.msg` contient `roll`, `pitch`, `yaw` et `calibration` : ici, les angles sont publiés en **degrés** et `calibration`
  reçoit la précision de 0 à 3.

Ce que ça donne (avec le capteur simulé, posé à roll 30°, pitch 10°, yaw 45° ; sorties réelles) :

```bash
ros2 topic echo /imu
```

```
header:
  stamp:
    sec: 1798063437
    nanosec: 764191321
  frame_id: imu_link
roll: 30.00023269473469
pitch: 10.000042958808287
yaw: 45.00138063977868
calibration: 3
---
```

```bash
ros2 topic hz /imu
```

```
average rate: 50.004
	min: 0.020s max: 0.020s std dev: 0.00005s window: 51
```

Sur `/sensor` et `/main`, le relais affiche :

```
data: 'imu: roll=30.000233 pitch=10.000043 yaw=45.001381 calibration=3'
```

Dans les situations de panne, le node continue et les autres nodes aussi (par exemple `/speed` reste à 50 Hz) :

```
[WARN] [imu]: IMU absente : ouverture de /dev/i2c-1 : No such file or directory (nouvel essai dans 2 s)
[WARN] [imu]: pas de mesure récente (capteur muet, ou reset en cours)
```

### 10.5 Avoir des données propres : la liste de contrôle

| Protection | Pourquoi | Où dans le code |
|---|---|---|
| Reset au démarrage | Repartir d'un état connu, même si le node a planté avant | `softReset()` dans `begin()` |
| Vider les paquets du démarrage | Ne pas prendre l'annonce ou de vieux rapports pour des mesures | `drain()` |
| **Reconfigurer après un reset inattendu** | Le capteur perd sa configuration. Le code officiel de Ceva ne le refait **pas** pour toi | `needs_enable_` dans `handle()` et `poll()` |
| Suivre les numéros de séquence | Compter les paquets et rapports perdus | `stats().lost_packets`, `lost_reports` |
| Longueur de rapport inconnue : abandonner le paquet | Un seul octet de décalage rend tout faux | `parseReports()` |
| Vérifier la norme du quaternion | Refuser un décodage faux ou une trame corrompue | `onQuaternion()` : écart > 0,02 |
| Garder la précision (0 à 3) | Savoir quand la mesure est fiable | `Orientation::accuracy` → `msg.calibration` |
| Tout lire, garder la dernière mesure | Pas de retard qui s'accumule | `poll()` puis `take()` |
| Publier seulement les **nouvelles** mesures | Pas de doublons, cadence exacte | `take()` |
| Détecter un capteur muet | Ne jamais publier une vieille valeur comme si elle était fraîche | `stale()` |
| Horodater la **mesure** | Le stamp est celui de la mesure, pas de la lecture | `offset_us` |
| Boucle de lecture bornée (32 paquets) | L'executor mono-thread ne doit pas rester bloqué | `poll()` |
| Taille limitée à 1024 octets | Ne jamais déborder du tampon | `readPacket()` |
| Erreur de bus : fermer et retenter | Le node survit à un débranchement | `publish()` du node |
| Angles en degrés, yaw dans [-180°, 180°] | Une seule convention partout | `onQuaternion()` |

### 10.6 Ce qui a été vérifié, et ce qui ne l'est pas

**Vérifié dans le code source officiel Ceva** (bibliothèque `sh2`) : format de l'en-tête (longueur sur 15 bits, bit de
continuation, canal, numéro de séquence par canal), numéros de canaux 1 à 5, commandes du canal 1 (reset `01`, réponse
« reset terminé » `01`), tous les identifiants du canal 2 (`F9`, `F8`, `FD`, `FC`, `FB`, `FA`, `F2`, `F1`), le format de
Set Feature (17 octets), les longueurs et Q-points des rapports, le calcul du délai, les tailles
maximales (1024 octets reçus, 128 envoyés), et le fait qu'il faut **reconfigurer les capteurs après un reset**.

**Vérifié par le calcul** : les formules d'angles Z-Y-X de la section 9 (rotations pures autour de X, Y, Z et
100 000 orientations au hasard).

**Testé** : compilation sans avertissement ; 7 scénarios contre le capteur simulé (fonctionnement normal, rafales de
paquets, rapports perdus, quaternion à la norme fausse, reset spontané, capteur muet, capteur absent), tous réussis ;
puis dans le node ROS (publication à 50 Hz, reprise après un reset, node qui survit sans capteur).

**Non testé sur un vrai BNO08x** :
- le **simulateur a été écrit avec la même compréhension du protocole que le code** : il prouve que le code est cohérent
  avec ce guide, pas que le vrai capteur se comporte exactement ainsi ;
- le contenu réel du paquet d'annonce (canal 0) et le moment où il arrive ;
- si le capteur envoie toujours le `FC` après un Set Feature ;
- les temps de démarrage réels, le comportement de l'horloge I2C sur Raspberry Pi (voir le conseil 400 kHz, section 3) ;
- la valeur réelle d'une lecture à vide (le code officiel ne traite que la longueur 0) ;
- les axes et les signes des angles sur **ta** carte montée (test physique de la section 9).

Les premiers essais réels sont les étapes 1 à 6 du plan (section 14) : si ton premier `begin()` échoue, la trace de la
section 10.2 sert de modèle pour comparer avec ce que **ton** capteur renvoie.

## 11. Calibration

- Le champ **précision** (bits 1–0 du status) indique la confiance du capteur : 0 à 3. Mets-le dans ton champ
  `calibration` de `Imu.msg` (`status & 0x03`).
- La précision monte quand tu bouges la carte : tourne-la lentement sur ses axes, dessine des « 8 » dans l'air
  pour le magnétomètre, pose-la immobile quelques secondes pour le gyroscope.
- Le capteur peut **enregistrer** sa calibration pour la garder au prochain démarrage. Les commandes passent par le
  canal 2, avec une **requête de commande** de 12 octets (relu dans le code officiel) :

  | Octet | Contenu |
  |---|---|
  | 0 | `0xF2` |
  | 1 | numéro de séquence de la commande (à toi de le choisir et de l'incrémenter) |
  | 2 | **numéro de la commande** |
  | 3–11 | 9 octets de paramètres (zéros si aucun) |

  La réponse est un rapport `0xF1` de 16 octets : `[0xF1, séquence, commande, séquence de la commande, séquence de la
  réponse, puis 11 octets de résultat]`. **Le premier octet de résultat (octet 5) doit valoir 0** : sinon, erreur.

  | Commande | Numéro | Paramètres |
  |---|---|---|
  | Enregistrer la calibration maintenant (« DCD ») | `0x06` | aucun |
  | Enregistrement automatique de la calibration | `0x09` | octet 0 : `0` pour activer, `1` pour désactiver |
  | Tare (définir l'orientation actuelle comme zéro) | `0x03` | octet 0 : `0` = tare maintenant ; octets 1 et 2 : axes et base (**⚠ à vérifier** les valeurs dans le SH-2 Reference Manual) |
  | Initialisation | `0x04` | octet 0 : `1` |

  Exemple, paquet complet pour **enregistrer la calibration** (longueur 16 = `0x10`) :

  ```
  10 00 02 <seq>   F2 <seqcmd> 06   00 00 00 00 00 00 00 00 00
  ```

  Ne t'en occupe qu'une fois la lecture de base stable.

## 12. Intégration dans ton projet ROS 2

Le code complet du driver et du node est en **10.3 et 10.4** ; cette section résume les choix à faire.

Ce que tu as déjà :
- le node [imu.cpp](../src/robot/src/sensor/imu.cpp) / [imu.hpp](../src/robot/include/robot/sensor/imu.hpp) qui publie sur `/imu` à 20 ms ;
- `robot::IMU_TOPIC` dans [node.hpp](../src/robot/include/robot/node.hpp) ;
- le relais dans [main.cpp](../src/robot/src/main.cpp), qui transforme un `Imu` en texte pour `/sensor` et `/main`.

Ce qu'il reste à décider / écrire :

1. **Le type du message.** Vérifie que [Imu.msg](../src/robot_interfaces/msg/sensor/Imu.msg) contient les champs que `to_text`
   de `main.cpp` utilise (`roll`, `pitch`, `yaw`, `calibration`). Si tu en retires, adapte `to_text`, sinon
   le projet ne compile plus. Ajoute les champs dont tu as besoin (par exemple un quaternion `qx qy qz qw`)
   et recompile avec `./build.sh`.
2. **Un découpage clair dans la classe.** Par exemple, des petites fonctions privées, chacune testable à part :
   - ouvrir le bus ;
   - envoyer un paquet (canal + contenu) en gérant le numéro de séquence ;
   - lire un paquet (renvoie « rien », « erreur » ou « un paquet ») ;
   - réagir à un paquet reçu (selon le canal) ;
   - activer un rapport ;
   - convertir quaternion → angles.
3. **Les membres à ajouter dans `imu.hpp`** : le descripteur `fd_`, un compteur de séquence **par canal**
   (un tableau de 6 octets), les dernières valeurs lues, et un booléen « capteur prêt ».
4. **`publish()`** (appelée toutes les 20 ms) : lis **tous** les paquets disponibles jusqu'à « rien à lire »,
   garde le dernier quaternion, puis publie **un seul** message avec `header.stamp = now()`.
   Ne bloque pas dans cette fonction : ton executor est mono-thread, et tous tes autres nodes tournent avec.
5. **Capteur absent ou en erreur.** Ne plante pas, ne spamme pas : utilise `RCLCPP_WARN_THROTTLE` ou
   `RCLCPP_ERROR_THROTTLE` (par exemple une fois par seconde), et retente l'initialisation de temps en temps.
6. **Si tu ajoutes un fichier `.cpp`**, déclare-le dans `add_library(robot_nodes ...)` de [CMakeLists.txt](../src/robot/CMakeLists.txt).
7. **QoS** : tu publies déjà en `SensorDataQoS()` (best effort). Garde-le côté abonné aussi, sinon un
   abonné « fiable » ne recevra rien.

### Envoyer la mesure et voir ce que ça donne

Quand ton driver a calculé les angles, la seule chose à faire est de les écrire dans le message, dans `publish()` :

```cpp
msg.roll  = roll_deg;
msg.pitch = pitch_deg;
msg.yaw   = yaw_deg;
msg.calibration = accuracy;   // status & 0x03
pub_->publish(msg);
```

Le reste de la chaîne (topic `/imu`, relais, `/sensor`, `/main`) fonctionne déjà. Voici ce que tu verras avec
les valeurs `12.5 / -3.0 / 90.0 / 3`. Ces sorties sont **réelles**, obtenues en envoyant ce message à la main (le capteur n'est pas encore lu) :

```bash
ros2 topic echo /sensor
```

```
data: 'imu: roll=12.500000 pitch=-3.000000 yaw=90.000000 calibration=3'
```

et, sur le topic `/imu` lui-même (avec ses vrais champs) :

```bash
ros2 topic echo /imu
```

```
header:
  stamp:
    sec: 1797611463
    nanosec: 30699543
  frame_id: imu_link
roll: 12.5
pitch: -3.0
yaw: 90.0
calibration: 3
---
```

- La cadence attendue est de **50 messages par seconde** (`ros2 topic hz /imu` affiche `average rate: 50.0`), car le timer est à 20 ms.
- **Tu peux tester toute la chaîne sans capteur** en envoyant un message à la main :
  `ros2 topic pub --once /imu robot_interfaces/msg/Imu "{roll: 12.5, pitch: -3.0, yaw: 90.0, calibration: 3}"`
- Le détail de l'envoi et de toutes ces commandes est dans [ENVOYER_DONNEES.md](ENVOYER_DONNEES.md).

## 13. Tester et déboguer

| Outil | Pour quoi faire |
|---|---|
| `i2cdetect -y 1` | Le capteur est-il vu sur le bus ? (avant de lancer le node) |
| Affichage hexadécimal de ce que tu lis | Comparer à ce guide, octet par octet. C'est ton meilleur outil |
| `ros2 topic echo /imu` | Voir les messages publiés |
| `ros2 topic hz /imu` | Vérifier la cadence (≈ 50 Hz attendus) |
| `ros2 topic echo /sensor` | Vérifier que le relais reçoit bien l'IMU |

Pour tes tests locaux sur la VM, isole-toi des autres robots du réseau :
`ROS_DOMAIN_ID=87 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` (ton `~/.bashrc` met `ROS_DOMAIN_ID=42`).

| Symptôme | Cause probable |
|---|---|
| `Failed to open the I2C bus` | Mauvais numéro de bus (`/dev/i2c-1` sur Pi), I2C pas activé, ou utilisateur hors du groupe `i2c` |
| `ioctl I2C_SLAVE` échoue | Adresse déjà prise par un pilote noyau, ou mauvais descripteur |
| `i2cdetect` ne voit rien | Câblage, PS0/PS1 mal réglés, 3,3 V absent, capteur planté (reset matériel) |
| `read` ou `write` renvoie -1 (`EREMOTEIO`) | Le capteur n'acquitte pas : absent, ou en train de redémarrer |
| Longueur toujours 0 | Rien n'est activé : tu n'as pas envoyé Set Feature, ou le reset n'est pas fini |
| Données absurdes, tout décalé | Tu as oublié que le 2ᵉ `read` répète l'en-tête, ou tu as mal sauté un `0xFB` |
| Quaternion de norme ≠ 1 | Mauvais Q-point, ou lecture d'un champ au mauvais octet |
| Yaw qui dérive vite | Normal avec le game rotation vector, ou perturbation magnétique avec le rotation vector |
| Le node a besoin d'un reset à chaque lancement | Tu ne fais pas de reset au démarrage (section 6) |
| Lectures qui échouent par moments sur le Pi | Essaie `i2c_arm_baudrate=400000` (section 3) |

## 14. Plan d'étapes (avec un critère de réussite à chaque étape)

1. **Bus** : le node ouvre `/dev/i2c-1` et sélectionne l'adresse sans erreur. *Critère : aucun warning au démarrage.*
2. **Lire un en-tête** : lis 4 octets et affiche-les en hexadécimal. *Critère : tu vois des valeurs cohérentes (longueur plausible, canal 0 à 5).*
3. **Reset + vidage** : envoie le reset, lis jusqu'à « rien ». *Critère : tu as vu un paquet canal 1 qui commence par `01`.*
4. **ID produit** : envoie `F9 00`, reçois `F8 ...`. *Critère : la réponse arrive. La liaison est bonne.*
5. **Set Feature** : active le rotation vector (ou game rotation vector). *Critère : la longueur n'est plus 0 en continu, des paquets canal 3 arrivent.*
6. **Parser un rapport** : extrais le quaternion et affiche sa norme. *Critère : norme ≈ 1.*
7. **Angles** : calcule roll/pitch/yaw. *Critère : à plat → ≈ 0 ; penchée de 90° → ≈ 90°.*
8. **Publier** : remplis le message et publie. *Critère : `ros2 topic echo /imu` montre les vraies valeurs, `/sensor` aussi.*
9. **Robustesse** : débranche le capteur pendant que le node tourne, puis rebranche. *Critère : pas de plantage, pas de spam, reprise automatique.*
10. **Calibration** : lis le champ précision, enregistre la calibration si besoin.

## 15. Documentation officielle

- Fiche technique BNO080/085 : https://www.ceva-ip.com/wp-content/uploads/BNO080_085-Datasheet.pdf
  (brochage, modes PS0/PS1, adresses I2C, caractéristiques électriques, temps de démarrage)
- SHTP Reference Manual : https://www.ceva-ip.com/wp-content/uploads/SH-2-SHTP-Reference-Manual.pdf
  (format des paquets, canaux, annonce, lecture I2C)
- SH-2 Reference Manual : https://www.ceva-ip.com/wp-content/uploads/SH-2-Reference-Manual.pdf
  (commandes, Set Feature, tous les rapports, formats Q, calibration, repères)
- Bibliothèque C officielle Ceva (à lire comme référence, pas forcément à utiliser) : https://github.com/ceva-dsp/sh2
  (les fichiers `shtp.c` et la couche I2C montrent exactement comment lire et écrire un paquet)
- Guide Adafruit du BNO085 (câblage, conseil 400 kHz sur Raspberry Pi) :
  https://learn.adafruit.com/adafruit-9-dof-orientation-imu-fusion-breakout-bno085/python-circuitpython

Quand le guide et la doc officielle se contredisent, **la doc officielle a raison** : dis-le-moi et je corrige.
