# Consigne d'une roue : /speed utilise speed, /angular utilise angle
std_msgs/Header header
int8 id_moteur     # 1 à 6, voir robot/motor/kinematics.hpp
float32 speed      # m/s au sol, + = avancer
float32 angle      # degrés, angle de la ROUE (pas du servo), + = gauche
bool ok            # false : consigne à ignorer
