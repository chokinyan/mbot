# Mouvement mesuré par l'IMU
std_msgs/Header header
float32[3] gyro             # rad/s, axes x y z de l'IMU
float32[3] accel            # m/s², sans la gravité
float32 tilt_deg            # angle avec la verticale, 0 = à plat, 180 = sur le dos
bool moving                 # gyro ou accel au-dessus des seuils de robot.yaml

uint8 STABILITY_UNKNOWN=0
uint8 STABILITY_ON_TABLE=1  # posé, presque aucune vibration
uint8 STABILITY_STATIONARY=2
uint8 STABILITY_STABLE=3
uint8 STABILITY_MOTION=4
uint8 stability             # calculé par la puce

# Remplis seulement si « steps » et « activity » sont activés dans robot.yaml
uint16 steps
uint8 activity              # 0 inconnu, 1 véhicule, 2 vélo, 3 à pied, 4 immobile, 5 penché, 6 marche, 7 course
