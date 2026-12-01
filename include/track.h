#ifndef TRACK_H_
#define TRACK_H_

#include <stdint.h>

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

#define MAX_SEGMENTS              60
#define SIG_MM                    1700   // délka podpisu trati
#define MIN_SEG_SAMPLES            4     // potvrzení změny segmentu
#define LEN_TOL_PCT               26     // tolerance délky podpisu
#define LEN_TOL_ABS_MM            300    // minimální tolerance podpisu
#define REF_SPEED_MM_S            1000   // rychlost učicího kola
#define WARMUP_SAMPLES            120    // rozjezd před mapováním
#define STRAIGHT_PREDICT_PCT      50     // první odhad času závodní rovinky

#define LONG_STRAIGHT_MIN_MM      750    // hranice dlouhé rovinky

#define LOST_MISMATCH_TICKS       150      // doba neočekávaného stavu
#define TURN_OVERRUN_PCT          250    // max. yawSum zatáčky proti mapě
#define STRAIGHT_OVERRUN_PCT      500    // max. čas rovinky proti predikci

#define RELOC_HISTORY_LEN         4      // počet celých segmentů pro hledání
#define RELOC_TURN_TOL_PCT        40     // tolerance yawSum zatáčky
#define RELOC_STRAIGHT_TOL_PCT    45     // tolerance poměru délek rovinek
#define RELOC_PARTIAL_TYPE_SCORE  15     // penalizace neúplného prvního typu
#define RELOC_OPEN_TYPE_SCORE     30     // penalizace aktuálního otevřeného typu
#define RELOC_SCORE_MAX           50     // max. skóre pro uznání; nižší = lepší
#define RELOC_SCORE_MARGIN        20     // min. rozdíl kandidátů; vyšší = jistější

static uint16_t warmup = 0;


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