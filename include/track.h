#ifndef TRACK_H_
#define TRACK_H_

#include <stdint.h>
#include "include/params.h"
typedef enum { LEFT_TURN, STRAIGHT, RIGHT_TURN } TurnState;

typedef enum
{
    TRACK_LOCALIZED,    // Poloha odpovídá mapě
    TRACK_LOST          // Stav ztraceného autíčka
} TrackStatus;

typedef enum
{
    STRAIGHT_NONE,
    STRAIGHT_SHORT,
    STRAIGHT_LONG
} StraightClass;

typedef struct
{
    uint8_t  type;
    uint16_t len;            // vzorky
    uint32_t yawSum;         // integrál |yaw|

    uint32_t currentSum;     // součet proudu
    uint16_t currentMax;     // maximální proud
} Segment;

typedef struct
{
    uint8_t  type;
    uint8_t  straightClass;  // krátká / dlouhá rovinka

    uint16_t len;            // vzorky
    uint16_t startMm;        // poloha začátku od počátku mapy
    uint16_t lenMm;

    uint32_t yawSum;         // referenční integrál zatáčky
    uint16_t predictedLen;   // predikovaná délka úseku ve vzorcích

    uint16_t currentAvg;     // průměrný proud segmentu
    uint16_t currentMax;     // maximální proud segmentu
} MapSeg;




/* Mapping */

void           Track_reset(void);

uint8_t        Track_update(uint8_t state,
                            int32_t yaw,
                            uint16_t current);

uint8_t        Track_isDone(void);
uint8_t        Track_overflow(void);
uint32_t       Track_lenMm(uint16_t samples);
uint8_t        Track_mapCount(void);
const MapSeg * Track_mapGet(uint8_t i);
uint32_t       Track_lapLenMm(void);
uint8_t        Track_sigReady(void);


/* Localization */

TrackStatus    Track_status(void);

uint8_t        Track_currentType(void);
uint8_t        Track_nextType(void);
uint8_t        Track_currentIndex(void);

StraightClass  Track_currentStraightClass(void);
StraightClass  Track_nextStraightClass(void);

uint16_t       Track_segmentTicks(void);
uint16_t       Track_predictedTicks(void);

uint8_t        Track_turnProgressReached(uint8_t percent);
uint8_t        Track_raceLapCount(void);


#endif