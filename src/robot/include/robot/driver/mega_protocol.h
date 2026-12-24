#pragma once

// Trames échangées avec l'Arduino Mega (UART, 115200 bauds, 8N1).
// Ce fichier ne dépend de rien : le programme du Mega peut l'inclure tel quel.
//
//   AA 55 | type | longueur | données | somme
//
// Entiers little-endian. somme = (type + longueur + données) modulo 256.
// Somme fausse : avancer d'UN octet et rechercher AA 55.
#include <stdint.h>

#define MEGA_SYNC1 0xAA
#define MEGA_SYNC2 0x55
#define MEGA_CMD 0x01   // Pi -> Mega, 20 Hz
#define MEGA_STATE 0x81 // Mega -> Pi, 20 à 50 Hz

#define MEGA_CMD_ENABLE 0x01   // bit 0 de MegaCmd.flags : moteurs autorisés
#define MEGA_STATE_SAFETY 0x01 // bit 0 de MegaState.flags : arrêt de sécurité actif

// Le Mega DOIT couper les moteurs après ce délai sans MegaCmd valide.
#define MEGA_TIMEOUT_MS 500

#pragma pack(push, 1)
struct MegaCmd {
    int16_t speed_mm_s[6]; // M1..M6, + = avancer (le signe des moteurs en miroir est côté Mega)
    int16_t angle_cdeg[4]; // S1..S4, angle de la ROUE en centièmes de degré, + = gauche
    uint8_t flags;
};
struct MegaState {
    uint32_t t_ms;         // millis()
    int32_t ticks[6];      // M1..M6, + = avancer
    int16_t speed_mm_s[6]; // mesurée
    uint8_t flags;
};
#pragma pack(pop)

static_assert(sizeof(struct MegaCmd) == 21, "taille de MegaCmd");
static_assert(sizeof(struct MegaState) == 41, "taille de MegaState");
