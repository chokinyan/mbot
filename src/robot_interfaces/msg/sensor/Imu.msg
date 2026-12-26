# Orientation du rover, convention ROS
std_msgs/Header header
float64 roll                # degrés, penché sur le côté
float64 pitch               # degrés, + = nez en bas
float64 yaw                 # degrés, cap, + = vers la gauche
uint8 calibration           # précision, de 0 (inutilisable) à 3 (haute)
uint8 yaw_reference         # change quand l'origine du cap change : ne pas comparer deux yaw de part et d'autre
