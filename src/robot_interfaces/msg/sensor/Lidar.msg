# Un tour complet du lidar
std_msgs/Header header
float32 angle_increment_deg   # écart entre deux cases
float32 scan_frequency_hz     # vitesse de rotation
float32 x                     # position du lidar depuis le centre du rover, au sol : vers l'avant, m
float32 y                     # vers la gauche, m
float32 z                     # hauteur, m
float32[] ranges_m            # case i = angle i * increment, sens antihoraire, 0 = devant ; 0.0 = pas de mesure
