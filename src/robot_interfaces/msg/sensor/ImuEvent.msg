# Un détecteur de l'IMU vient de se déclencher
std_msgs/Header header
uint8 TAP=16
uint8 SIGNIFICANT_MOTION=18
uint8 SHAKE=25
uint8 FLIP=26
uint8 PICKUP=27
uint8 STABILITY_CHANGE=28
uint8 SLEEP=31
uint8 TILT=32
uint8 POCKET=33
uint8 CIRCLE=34
uint8 type                  # quel détecteur : une des constantes ci-dessus
uint16 value                # détail (axes, sens), voir doc/FONCTIONS_IMU.md
string text                 # la même chose en clair
