# État des 6 roues, case i = moteur d'ID i + 1
std_msgs/Header header
bool ok            # les 6 roues répondent
float32[6] speed   # m/s mesurés
float32[6] angle   # degrés demandés (les servos n'ont pas de retour)
int32[6] encoder   # compteurs signés, + = avancer
