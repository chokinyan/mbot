# Fonctions de l'IMU (BNO08x)

En plus de l'orientation, la puce détecte des mouvements toute seule. Tout est activé par
`./build.sh run`, réglages dans `src/robot/config/robot.yaml`.

> Testé avec un capteur simulé seulement. Les seuils sont à régler sur le vrai rover (section 5).

## 1. Voir ce qui se passe

```bash
ros2 topic echo /imu_event     # une ligne à chaque détection, « text » en clair
ros2 topic echo /imu_motion    # rotation, accélération, inclinaison, « moving »
ros2 topic echo /main          # lifted (porté), tipped (renversé)
```

Au démarrage, le programme demande à la puce ce qui est vraiment actif. Il écrit « Toutes les fonctions
demandées à l'IMU sont actives », ou la liste de celles qui manquent.

## 2. Porté, renversé

Calculés par le rover (`src/robot/src/lift.cpp`), pas par la puce : son détecteur « pickup » est pensé pour un
téléphone et ne réagit, pour une prise en main, qu'au-delà de 45° d'inclinaison. Un rover soulevé à plat
ne le déclencherait pas.

| État | Condition | Fin |
|---|---|---|
| `tipped` | penché de plus de `tipped_deg` (45°) pendant 0,3 s | repassé sous 40° |
| `lifted` | `tipped`, ou bien il bouge pendant 0,5 s alors que les moteurs sont arrêtés depuis 1,5 s | immobile et droit pendant 2 s |

Quand `lifted` est vrai :
- **les ordres sont ignorés et les moteurs arrêtés**. Pour désactiver : `stop_if_lifted: false` ;
- **la cartographie se met en pause**, sauf avec `roues:=false` où l'on pousse le rover à la main.
  Repose-le au même endroit, sinon la suite de la carte sera décalée.

**Limites**
- Soulevé **à plat pendant qu'il roule**, il n'est pas détecté : l'IMU ne distingue pas ça d'un sol bosselé.
- Pousser le rover à l'arrêt compte aussi comme « porté ».
- Si l'IMU ne répond plus, rien n'est détecté et le rover reste pilotable.

## 3. Détecteurs de la puce

Paramètre `detectors` de `/imu`. Ils informent seulement : aucun n'agit sur les moteurs.

| Nom | Signale | Sur un rover |
|---|---|---|
| `stability` | posé, stable, en mouvement (`/imu_motion`, champ `stability`) | utile ; peut mettre quelques secondes à redevenir stable |
| `stability_change` | commence à bouger, devenu stable | utile |
| `tap` | tape ou double tape, avec l'axe | utile à l'arrêt ; les bosses en déclenchent sans doute en roulant |
| `shake` | secoué, avec l'axe | utile |
| `flip` | retourné, face vers le bas | utile |
| `pickup` | incliné de plus de 45°, ou arrêté après un mouvement | le 2e cas peut arriver à chaque freinage |
| `tilt` | l'inclinaison a changé | utile |
| `significant_motion` | déplacement important | pensé pour un piéton ; réactivé après chaque détection |
| `steps`, `activity`, `sleep`, `pocket`, `circle` | pas, activité, sommeil, poche, cercle | **désactivés** : prévus pour un téléphone ou un bracelet. Ajoute leur nom à la liste pour les essayer |

Non repris : le rythme cardiaque, la pression, la température et la lumière (il faut un capteur de plus), et la
gravité (déjà dans `tilt_deg`, `roll` et `pitch`).

## 4. Commandes

```bash
ros2 service call /imu/save_calibration std_srvs/srv/Trigger   # garder la calibration dans la puce
ros2 service call /imu/zero_yaw std_srvs/srv/Trigger           # le cap actuel devient 0
```

- `save_calibration` : à faire quand `calibration` vaut 3 dans `/imu`.
- `zero_yaw` : la puce ne confirme pas cette commande, vérifie `yaw` dans `/imu`. L'effet se perd quand elle
  redémarre. Possible pendant une cartographie : à chaque saut du cap, `yaw_reference` change dans `/imu` et la
  carte ignore ce saut.

## 5. À vérifier sur le vrai rover

1. Au démarrage : aucune fonction « non confirmée ».
2. À plat : `tilt_deg` proche de 0. S'il dépasse 45°, l'IMU n'est pas montée à plat et le rover refusera de rouler.
3. Moteurs arrêtés, sans y toucher : `moving` reste à `false`. Sinon, augmente `moving_gyro` ou `moving_accel`.
4. Soulève-le : `lifted` passe à `true` en une demi-seconde environ, puis à `false` 2 s après l'avoir reposé.
5. Fais-le rouler puis freiner : `lifted` doit rester à `false`.
