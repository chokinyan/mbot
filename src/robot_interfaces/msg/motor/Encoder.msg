# Mesure d'une roue
std_msgs/Header header
int8 id_moteur     # 1 à 6, voir robot/motor/kinematics.hpp
int32 encoder      # compteur signé, + = avancer
float32 speed      # vitesse mesurée, m/s au sol
bool ok            # false : le Mega ne répond pas
