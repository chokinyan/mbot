# État général publié par main
std_msgs/Header header
bool imu_ok                 # l'IMU envoie des mesures
bool lidar_ok               # le lidar aussi
bool ul_ok                  # les 3 ultrasons répondent
bool mega_ok                # le Mega répond, donc les 6 roues
bool lifted                 # porté ou déplacé à la main (déduit, voir doc/FONCTIONS_IMU.md)
bool tipped                 # trop penché ou renversé
bool blocked                # arrêté par un obstacle, ou capteurs muets de ce côté
float32 free_m              # distance libre sur la trajectoire, m ; -1 = rien de proche ou à l'arrêt
float32 v                   # ordre en cours, m/s
float32 omega               # ordre en cours, rad/s
