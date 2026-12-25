# État général publié par main
std_msgs/Header header
bool imu_ok
bool lidar_ok
bool ul_ok
bool mega_ok
bool lifted                 # porté ou déplacé à la main (déduit, voir doc/FONCTIONS_IMU.md)
bool tipped                 # trop penché ou renversé
float32 v                   # ordre en cours, m/s
float32 omega               # ordre en cours, rad/s
