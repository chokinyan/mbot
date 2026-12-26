/**
 * @file mega_protocol.h
 * @brief Trames échangées avec l'Arduino Mega (UART, 115200 bauds, 8N1).
 *
 * Ce fichier ne dépend de rien : le programme du Mega peut l'inclure tel quel.
 *
 * @code
 * AA 55 | type | longueur | données | somme
 * @endcode
 *
 * Entiers little-endian. somme = (type + longueur + données) modulo 256.
 * Somme fausse : avancer d'UN octet et rechercher AA 55.
 */
#pragma once

#include <stdint.h>

#define MEGA_SYNC1 0xAA ///< 1er octet de toute trame.
#define MEGA_SYNC2 0x55 ///< 2e octet de toute trame.
#define MEGA_CMD 0x01   ///< Type : MegaCmd, Pi -> Mega, 20 Hz
#define MEGA_STATE 0x81 ///< Type : MegaState, Mega -> Pi, 20 à 50 Hz

#define MEGA_CMD_ENABLE 0x01   ///< Bit 0 de MegaCmd.flags : moteurs autorisés
#define MEGA_STATE_SAFETY 0x01 ///< Bit 0 de MegaState.flags : arrêt de sécurité actif

/// Le Mega DOIT couper les moteurs après ce délai sans MegaCmd valide.
#define MEGA_TIMEOUT_MS 500

#pragma pack(push, 1)
/// @brief Commande du Pi : ce que chaque moteur et chaque servo doit faire.
struct MegaCmd {
    int16_t speed_mm_s[6]; ///< Vitesses M1..M6, mm/s, + = avancer (le signe des moteurs en miroir est côté Mega)
    int16_t angle_cdeg[4]; ///< S1..S4, angle de la ROUE en centièmes de degré, + = gauche
    uint8_t flags;         ///< #MEGA_CMD_ENABLE ou 0.
};
/// @brief État renvoyé par le Mega : ce que les encodeurs mesurent.
struct MegaState {
    uint32_t t_ms;         ///< Horloge du Mega, millis().
    int32_t ticks[6];      ///< Compteurs des encodeurs M1..M6, + = avancer
    int16_t speed_mm_s[6]; ///< Vitesses mesurées, en mm/s.
    uint8_t flags;         ///< #MEGA_STATE_SAFETY ou 0.
};
#pragma pack(pop)

static_assert(sizeof(struct MegaCmd) == 21, "taille de MegaCmd");
static_assert(sizeof(struct MegaState) == 41, "taille de MegaState");
