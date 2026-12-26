# Résumé des capteurs. xxx_ok = false : capteur silencieux, ignorer ses valeurs.
std_msgs/Header header
bool imu_ok                 # reçue depuis moins de 1 s
float64 roll                # degrés, penché sur le côté
float64 pitch               # degrés, + = nez en bas
float64 yaw                 # degrés, cap, + = vers la gauche
float32 tilt_deg            # angle avec la verticale, 0 = à plat, 180 = sur le dos
bool moving                 # bouge, d'après le gyroscope et l'accéléromètre
bool lidar_ok               # reçu depuis moins de 1 s
float32 lidar_nearest_m     # obstacle le plus proche, 0 = aucun
float32 lidar_nearest_deg   # sa direction, 0 = devant, sens antihoraire
bool[3] ul_ok               # par capteur, reçu depuis moins de 1 s
uint32[3] ul_mm             # UL1 avant gauche, UL2 avant droite, UL3 arrière ; 0 = pas de mesure
Lidar lidar                 # dernier tour complet, vide si aucun
