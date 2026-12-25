# Résumé des capteurs. xxx_ok = false : capteur silencieux, ignorer ses valeurs.
std_msgs/Header header
bool imu_ok
float64 roll                # degrés
float64 pitch
float64 yaw
float32 tilt_deg            # angle avec la verticale, 0 = à plat, 180 = sur le dos
bool moving                 # bouge, d'après le gyroscope et l'accéléromètre
bool lidar_ok
float32 lidar_nearest_m     # obstacle le plus proche, 0 = aucun
float32 lidar_nearest_deg   # sa direction, 0 = devant, sens antihoraire
bool[3] ul_ok
uint32[3] ul_mm             # UL1 à UL3, 0 = pas de mesure
