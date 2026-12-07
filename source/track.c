#include "include/track.h"
#include "include/logging.h"        // SAMPLE_RATE_HZ


typedef struct
{
    uint8_t  type;
    uint16_t len;
    uint32_t yawSum;
    uint16_t offset;
} RelocSeg;


static Segment seg[MAX_SEGMENTS];   // sem se ukládá jízda
static MapSeg  lapMap[MAX_SEGMENTS];// hotová mapa kola
static uint8_t segCount = 0;        // poslední prvek je otevřený úsek
static uint8_t sigCount = 0;        // počet úseků podpisu

static uint8_t pendingType = 0xFF;
static uint8_t pendingCnt = 0;
static uint32_t pendingYawSum = 0;

static uint32_t pendingCurrentSum = 0;
static uint16_t pendingCurrentMax = 0;

static uint8_t lapDone = 0;
static uint8_t overflow = 0;

static uint8_t mapCnt = 0;
static uint32_t lapMm = 0;


/* Localization */

static TrackStatus trackStatus = TRACK_LOCALIZED;

static uint8_t raceIndex = 0;
static uint16_t raceTicks = 0;
static uint32_t raceYawSum = 0;

static uint8_t racePendingType = 0xFF;
static uint8_t racePendingCnt = 0;
static uint32_t racePendingYawSum = 0;

static uint8_t raceSkipCnt = 0;
static uint32_t raceSkipYawSum = 0;

static uint8_t raceMismatchType = 0xFF;
static uint8_t raceMismatchCnt = 0;
static uint32_t raceMismatchYawSum = 0;

static uint8_t raceLapCount = 0;
static uint8_t skipPredictionOnce = 0;


/* Relocalization */

static RelocSeg relocHistory[RELOC_HISTORY_LEN];

static uint8_t relocHistoryCount = 0;
static uint16_t relocCompletedTotal = 0;

static uint8_t relocStartType = 0xFF;

static uint8_t relocCurrentType = 0xFF;
static uint16_t relocCurrentLen = 0;
static uint32_t relocCurrentYawSum = 0;

static uint8_t relocFirstPartial = 1;

static uint8_t relocPendingType = 0xFF;
static uint8_t relocPendingCnt = 0;
static uint32_t relocPendingYawSum = 0;


/* Helpers */

static uint32_t absYaw(int32_t yaw)
{
    return (yaw < 0)
            ? (uint32_t)(-yaw)
            : (uint32_t)yaw;
}


static uint8_t mapOffset(uint8_t start,
                         uint16_t offset)
{
    uint16_t index;

    if (mapCnt == 0)
        return 0;

    offset %= mapCnt;

    index =
        start + offset;

    if (index >= mapCnt)
        index -= mapCnt;

    return (uint8_t)index;
}


static uint8_t percentExceeded32(uint32_t value,
                                 uint32_t reference,
                                 uint16_t percent)
{
    uint32_t limit;

    if (reference == 0)
        return 0;

    limit =
        (reference / 100UL)
        * percent;

    limit +=
        ((reference % 100UL)
        * percent)
        / 100UL;

    return value > limit;
}


static uint16_t metricScore(uint32_t value,
                            uint32_t reference,
                            uint16_t tolerancePct)
{
    uint32_t diff;
    uint32_t errorPct;

    if (reference == 0
        || tolerancePct == 0)
    {
        return 0xFFFF;
    }

    diff =
        (value > reference)
        ? (value - reference)
        : (reference - value);

    errorPct =
        (diff * 100UL)
        / reference;

    if (errorPct > tolerancePct)
        return 0xFFFF;

    return (uint16_t)errorPct;
}


uint32_t Track_lenMm(uint16_t samples)
{
    return ((uint32_t)samples
            * REF_SPEED_MM_S)
            / SAMPLE_RATE_HZ;
}


static void push(uint8_t type,
                 uint16_t len,
                 uint32_t yawSum,
                 uint32_t currentSum,
                 uint16_t currentMax)
{
    if (segCount < MAX_SEGMENTS)
    {
        seg[segCount].type =
            type;

        seg[segCount].len =
            len;

        seg[segCount].yawSum =
            yawSum;

        seg[segCount].currentSum =
            currentSum;

        seg[segCount].currentMax =
            currentMax;

        segCount++;
    }
    else
    {
        overflow = 1;
    }
}


static uint8_t similar(const Segment *a,
                       const Segment *b)
{
    uint32_t la =
        Track_lenMm(a->len);

    uint32_t lb =
        Track_lenMm(b->len);

    uint32_t diff =
        (la > lb)
        ? (la - lb)
        : (lb - la);

    uint32_t tol =
        (la * LEN_TOL_PCT)
        / 100;

    if (tol < LEN_TOL_ABS_MM)
        tol = LEN_TOL_ABS_MM;

    return (a->type == b->type)
            && (diff <= tol);
}


/* Signature */

static void updateSignature(void)
{
    uint32_t sum = 0;
    uint8_t i;

    if (sigCount)
        return;

    for (i = 1;
         i + 1 < segCount;
         i++)
    {
        sum +=
            Track_lenMm(
                seg[i].len
            );
    }

    if (sum >= SIG_MM)
        sigCount =
            segCount - 2;
}


/* Map */

static void buildMap(uint8_t m)
{
    uint8_t i;
    uint32_t pos = 0;

    mapCnt =
        m - 1;

    for (i = 0;
         i < mapCnt;
         i++)
    {
        uint32_t l =
            Track_lenMm(
                seg[1 + i].len
            );

        lapMap[i].type =
            seg[1 + i].type;

        lapMap[i].len =
            seg[1 + i].len;

        lapMap[i].startMm =
            (uint16_t)pos;

        lapMap[i].lenMm =
            (uint16_t)l;

        lapMap[i].yawSum =
            seg[1 + i].yawSum;

        lapMap[i].predictedLen =
            seg[1 + i].len;


        /* Straight class */

        lapMap[i].straightClass =
            STRAIGHT_NONE;

        if (lapMap[i].type == STRAIGHT)
        {
            if (l >= LONG_STRAIGHT_MIN_MM)
            {
                lapMap[i].straightClass =
                    STRAIGHT_LONG;
            }
            else
            {
                lapMap[i].straightClass =
                    STRAIGHT_SHORT;
            }
        }


        /* Current */

        lapMap[i].currentAvg =
            (uint16_t)(
                seg[1 + i].currentSum
                / seg[1 + i].len
            );

        lapMap[i].currentMax =
            seg[1 + i].currentMax;


        pos += l;
    }

    lapMm =
        pos;
}


/* Localization start */

static void initRaceTracking(void)
{
    uint8_t j;

    for (j = 0;
         j < mapCnt;
         j++)
    {
        if (lapMap[j].type == STRAIGHT)
        {
            lapMap[j].predictedLen =
                (uint16_t)(
                    ((uint32_t)lapMap[j].len
                    * STRAIGHT_PREDICT_PCT)
                    / 100
                );
        }
    }


    if (mapCnt == 0)
        return;


    raceIndex =
        sigCount % mapCnt;

    raceTicks =
        seg[segCount - 1].len;

    raceYawSum =
        seg[segCount - 1].yawSum;


    racePendingType = 0xFF;
    racePendingCnt = 0;
    racePendingYawSum = 0;

    raceMismatchType = 0xFF;
    raceMismatchCnt = 0;
    raceMismatchYawSum = 0;

    raceLapCount = 0;

    skipPredictionOnce = 0;

    trackStatus =
        TRACK_LOCALIZED;
}


static uint8_t checkLap(void)
{
    uint8_t closed =
        segCount - 1;

    uint8_t j;
    uint8_t m;

    if (!sigCount)
        return 0;

    if (closed
        < 2 * sigCount + 1)
    {
        return 0;
    }

    m =
        closed - sigCount;

    for (j = 0;
         j < sigCount;
         j++)
    {
        if (!similar(
                &seg[1 + j],
                &seg[m + j]))
        {
            return 0;
        }
    }

    buildMap(m);

    lapDone = 1;

    initRaceTracking();

    return 1;
}


/* Prediction */

static void updatePrediction(uint8_t index,
                             uint16_t actualTicks)
{
    uint32_t predicted;

    if (actualTicks == 0)
        return;

    if (index >= mapCnt)
        return;

    predicted =
        lapMap[index].predictedLen;

    /* Strop: závodní průjezd nemá být delší než v učícím kole */
    //if (actualTicks > lapMap[index].len)
       // actualTicks = lapMap[index].len;

    lapMap[index].predictedLen =
        (uint16_t)(
            (2UL * predicted
            +2UL* actualTicks
            + 2UL)
            / 4UL
        );

        //debug logovani
        /*
        UART_send_int(index);        UART_send_string(",");
        UART_send_int(actualTicks);  UART_send_string(",");
        UART_send_int(lapMap[index].predictedLen);
        UART_send_string("\r\n");
        */
}


/* Lost detection */

static void clearRaceCandidates(void)
{
    racePendingType = 0xFF;
    racePendingCnt = 0;
    racePendingYawSum = 0;

    raceSkipCnt = 0;
    raceSkipYawSum = 0;

    raceMismatchType = 0xFF;
    raceMismatchCnt = 0;
    raceMismatchYawSum = 0;
}

static void startRelocalization(uint8_t state,
                                uint16_t len,
                                uint32_t yawSum)
{
    trackStatus =
        TRACK_LOST;


    relocHistoryCount = 0;
    relocCompletedTotal = 0;


    relocStartType =
        state;

    relocCurrentType =
        state;

    relocCurrentLen =
        len;

    relocCurrentYawSum =
        yawSum;


    relocFirstPartial = 1;


    relocPendingType = 0xFF;
    relocPendingCnt = 0;
    relocPendingYawSum = 0;


    clearRaceCandidates();
}


static uint8_t currentSegmentOverrun(void)
{
    uint32_t limit;

    if (mapCnt == 0)
        return 0;


    /* Straight */

    if (lapMap[raceIndex].type
        == STRAIGHT)
    {
        if (lapMap[raceIndex].predictedLen
            == 0)
        {
            return 0;
        }

        limit =
            ((uint32_t)
             lapMap[raceIndex].predictedLen
             * STRAIGHT_OVERRUN_PCT)
            / 100UL;

        return raceTicks > limit;
    }


    /* Turn */

    return percentExceeded32(
        raceYawSum,
        lapMap[raceIndex].yawSum,
        TURN_OVERRUN_PCT
    );
}


/* Relocalization */

static void addRelocHistory(uint8_t type,
                            uint16_t len,
                            uint32_t yawSum,
                            uint16_t offset)
{
    uint8_t i;

    if (RELOC_HISTORY_LEN == 0)
        return;


    if (relocHistoryCount
        < RELOC_HISTORY_LEN)
    {
        i =
            relocHistoryCount;

        relocHistoryCount++;
    }
    else
    {
        for (i = 1;
             i < RELOC_HISTORY_LEN;
             i++)
        {
            relocHistory[i - 1] =
                relocHistory[i];
        }

        i =
            RELOC_HISTORY_LEN - 1;
    }


    relocHistory[i].type =
        type;

    relocHistory[i].len =
        len;

    relocHistory[i].yawSum =
        yawSum;

    relocHistory[i].offset =
        offset;
}


static uint16_t scoreCandidate(uint8_t startIndex)
{
    uint8_t i;
    uint8_t mapIndex;
    uint8_t openIndex;

    uint8_t metricCount = 0;
    uint8_t straightCount = 0;

    uint16_t score = 0;

    uint32_t metricSum = 0;

    uint32_t straightObserved = 0;
    uint32_t straightReference = 0;
    uint32_t straightScale = 1000;


    /* Partial segment */

    if (lapMap[startIndex].type
        != relocStartType)
    {
        score +=
            RELOC_PARTIAL_TYPE_SCORE;
    }


    /* Open segment */

    openIndex =
        mapOffset(
            startIndex,
            relocCompletedTotal + 1
        );

    if (lapMap[openIndex].type
        != relocCurrentType)
    {
        score +=
            RELOC_OPEN_TYPE_SCORE;
    }


    /* Complete segments */

    for (i = 0;
         i < relocHistoryCount;
         i++)
    {
        mapIndex =
            mapOffset(
                startIndex,
                relocHistory[i].offset
            );

        if (lapMap[mapIndex].type
            != relocHistory[i].type)
        {
            return 0xFFFF;
        }


        if (relocHistory[i].type
            == STRAIGHT)
        {
            straightObserved +=
                relocHistory[i].len;

            straightReference +=
                lapMap[mapIndex].len;

            straightCount++;
        }
    }


    /* Straight scale */

    if (straightCount >= 2
        && straightReference != 0)
    {
        straightScale =
            (straightObserved
            * 1000UL)
            / straightReference;
    }


    /* Segment score */

    for (i = 0;
         i < relocHistoryCount;
         i++)
    {
        mapIndex =
            mapOffset(
                startIndex,
                relocHistory[i].offset
            );


        if (relocHistory[i].type
            == STRAIGHT)
        {
            uint32_t expected;
            uint16_t metric;

            if (straightCount < 2)
                continue;


            expected =
                ((uint32_t)
                 lapMap[mapIndex].len
                 * straightScale)
                / 1000UL;


            metric =
                metricScore(
                    relocHistory[i].len,
                    expected,
                    RELOC_STRAIGHT_TOL_PCT
                );


            if (metric == 0xFFFF)
                return 0xFFFF;


            metricSum +=
                metric;

            metricCount++;
        }
        else
        {
            uint16_t metric;


            metric =
                metricScore(
                    relocHistory[i].yawSum,
                    lapMap[mapIndex].yawSum,
                    RELOC_TURN_TOL_PCT
                );


            if (metric == 0xFFFF)
                return 0xFFFF;


            metricSum +=
                metric;

            metricCount++;
        }
    }


    if (metricCount)
    {
        score +=
            (uint16_t)(
                metricSum
                / metricCount
            );
    }


    return score;
}


static uint8_t tryRelocalize(void)
{
    uint8_t i;

    uint8_t bestStart =
        0xFF;

    uint16_t score;

    uint16_t bestScore =
        0xFFFF;

    uint16_t secondScore =
        0xFFFF;


    if (mapCnt == 0)
        return 0;


    for (i = 0;
         i < mapCnt;
         i++)
    {
        score =
            scoreCandidate(i);


        if (score < bestScore)
        {
            secondScore =
                bestScore;

            bestScore =
                score;

            bestStart =
                i;
        }
        else if (score < secondScore)
        {
            secondScore =
                score;
        }
    }


    if (bestStart == 0xFF
        || bestScore > RELOC_SCORE_MAX)
    {
        return 0;
    }


    if (secondScore != 0xFFFF)
    {
        if (secondScore <= bestScore)
            return 0;

        if ((secondScore - bestScore)
            < RELOC_SCORE_MARGIN)
        {
            return 0;
        }
    }


    /* Position restored */

    raceIndex =
        mapOffset(
            bestStart,
            relocCompletedTotal + 1
        );


    raceTicks =
        relocCurrentLen;

    raceYawSum =
        relocCurrentYawSum;


    clearRaceCandidates();


    skipPredictionOnce = 1;

    trackStatus =
        TRACK_LOCALIZED;


    return 1;
}


static void updateLostTracking(uint8_t state,
                               uint32_t yawAbs)
{
    /* Current segment */

    if (state == relocCurrentType)
    {
        relocCurrentLen +=
            1 + relocPendingCnt;

        relocCurrentYawSum +=
            yawAbs
            + relocPendingYawSum;


        relocPendingType =
            0xFF;

        relocPendingCnt =
            0;

        relocPendingYawSum =
            0;


        return;
    }


    /* Candidate */

    if (state == relocPendingType)
    {
        relocPendingCnt++;

        relocPendingYawSum +=
            yawAbs;
    }
    else
    {
        relocCurrentLen +=
            relocPendingCnt;

        relocCurrentYawSum +=
            relocPendingYawSum;


        relocPendingType =
            state;

        relocPendingCnt =
            1;

        relocPendingYawSum =
            yawAbs;
    }


    if (relocPendingCnt
        < MIN_SEG_SAMPLES)
    {
        return;
    }


    /* Transition confirmed */

    if (relocFirstPartial)
    {
        relocFirstPartial =
            0;
    }
    else
    {
        relocCompletedTotal++;


        addRelocHistory(
            relocCurrentType,
            relocCurrentLen,
            relocCurrentYawSum,
            relocCompletedTotal
        );
    }


    relocCurrentType =
        relocPendingType;

    relocCurrentLen =
        relocPendingCnt;

    relocCurrentYawSum =
        relocPendingYawSum;


    relocPendingType =
        0xFF;

    relocPendingCnt =
        0;

    relocPendingYawSum =
        0;


    tryRelocalize();
}


/* Localization */

static void updateRaceTracking(uint8_t state,
                               uint32_t yawAbs)
{
    uint8_t currentType;
    uint8_t nextIndex;
    uint8_t nextType;


    if (!lapDone
        || mapCnt == 0)
    {
        return;
    }


    if (trackStatus
        == TRACK_LOST)
    {
        updateLostTracking(
            state,
            yawAbs
        );

        return;
    }


    currentType =
        lapMap[raceIndex].type;


    nextIndex =
        raceIndex + 1;

    if (nextIndex >= mapCnt)
        nextIndex = 0;


    nextType =
        lapMap[nextIndex].type;


    /* Current segment */

    if (state == currentType)
    {
        raceTicks +=
            1
            + racePendingCnt
            + raceMismatchCnt;


        raceYawSum +=
            yawAbs
            + racePendingYawSum
            + raceMismatchYawSum;


        clearRaceCandidates();


        if (currentSegmentOverrun())
        {
            startRelocalization(
                currentType,
                raceTicks,
                raceYawSum
            );
        }


        return;
    }


   /* Expected next segment */

    if (state == nextType)
    {
        raceSkipCnt = 0;
        raceSkipYawSum = 0;

        if (raceMismatchCnt)
        {
            raceTicks += raceMismatchCnt;
            raceYawSum += raceMismatchYawSum;

            raceMismatchType = 0xFF;
            raceMismatchCnt = 0;
            raceMismatchYawSum = 0;
        }

        if (racePendingType == state)
        {
            racePendingCnt++;
            racePendingYawSum += yawAbs;
        }
        else
        {
            raceTicks += racePendingCnt;
            raceYawSum += racePendingYawSum;

            racePendingType = state;
            racePendingCnt = 1;
            racePendingYawSum = yawAbs;
        }

        if (racePendingCnt < MIN_SEG_SAMPLES)
            return;

        /* Transition confirmed */
        if (skipPredictionOnce)
            skipPredictionOnce = 0;
        else
            updatePrediction(raceIndex, raceTicks);

        raceIndex = nextIndex;

        if (raceIndex == 0)
            raceLapCount++;

        raceTicks = racePendingCnt;
        raceYawSum = racePendingYawSum;

        clearRaceCandidates();
        return;
    }


    /* Skip short straight (index + 2) */

    if (mapCnt >= 3
        && nextType == STRAIGHT
        && lapMap[nextIndex].len <= SHORT_STRAIGHT_SKIP_MAX_TICKS)
    {
        uint8_t skipIndex = nextIndex + 1;
        if (skipIndex >= mapCnt)
            skipIndex = 0;

        uint8_t skipType = lapMap[skipIndex].type;

        if (skipType != currentType && state == skipType)
        {
            if (raceMismatchCnt)
            {
                raceTicks += raceMismatchCnt;
                raceYawSum += raceMismatchYawSum;

                raceMismatchType = 0xFF;
                raceMismatchCnt = 0;
                raceMismatchYawSum = 0;
            }

            raceSkipCnt++;
            raceSkipYawSum += yawAbs;

            if (raceSkipCnt < MIN_SEG_SAMPLES)
                return;

            /* Transition confirmed over short straight */
            if (skipPredictionOnce)
                skipPredictionOnce = 0;
            else
                updatePrediction(raceIndex, raceTicks);

            /* Zkontroluj průjezd startem/cílem i při skoku o 2 */
            if (nextIndex == 0 || skipIndex == 0)
                raceLapCount++;

            raceIndex = skipIndex;
            raceTicks = raceSkipCnt;
            raceYawSum = raceSkipYawSum;

            clearRaceCandidates();
            return;
        }
    }

    raceSkipCnt = 0;
    raceSkipYawSum = 0;


    /* Unexpected state */

    if (racePendingCnt)
    {
        raceTicks +=
            racePendingCnt;

        raceYawSum +=
            racePendingYawSum;


        racePendingType =
            0xFF;

        racePendingCnt =
            0;

        racePendingYawSum =
            0;
    }


    if (raceMismatchType == state)
    {
        raceMismatchCnt++;

        raceMismatchYawSum +=
            yawAbs;
    }
    else
    {
        raceTicks +=
            raceMismatchCnt;

        raceYawSum +=
            raceMismatchYawSum;


        raceMismatchType =
            state;

        raceMismatchCnt =
            1;

        raceMismatchYawSum =
            yawAbs;
    }


    if (raceMismatchCnt
        >= LOST_MISMATCH_TICKS)
    {
        startRelocalization(
            state,
            raceMismatchCnt,
            raceMismatchYawSum
        );
    }
}


void Track_reset(void)
{
    segCount = 0;
    sigCount = 0;

    lapDone = 0;
    overflow = 0;

    mapCnt = 0;
    lapMm = 0;


    pendingType = 0xFF;
    pendingCnt = 0;
    pendingYawSum = 0;

    pendingCurrentSum = 0;
    pendingCurrentMax = 0;


    raceIndex = 0;
    raceTicks = 0;
    raceYawSum = 0;


    clearRaceCandidates();


    raceLapCount = 0;
    skipPredictionOnce = 0;


    trackStatus =
        TRACK_LOCALIZED;


    relocHistoryCount = 0;
    relocCompletedTotal = 0;

    relocStartType = 0xFF;

    relocCurrentType = 0xFF;
    relocCurrentLen = 0;
    relocCurrentYawSum = 0;

    relocFirstPartial = 1;

    relocPendingType = 0xFF;
    relocPendingCnt = 0;
    relocPendingYawSum = 0;
}


uint8_t Track_update(uint8_t state,
                     int32_t yaw,
                     uint16_t current)
{
    Segment *cur;

    uint32_t yawAbs =
        absYaw(yaw);


    /* Race localization */

    if (lapDone)
    {
        updateRaceTracking(
            state,
            yawAbs
        );

        return 0;
    }


    /* First segment */

    if (segCount == 0)
    {
        push(
            state,
            1,
            yawAbs,
            current,
            current
        );

        return 0;
    }


    cur =
        &seg[segCount - 1];


    /* Same segment */

    if (state == cur->type)
    {
        cur->len +=
            1 + pendingCnt;


        cur->yawSum +=
            yawAbs
            + pendingYawSum;


        cur->currentSum +=
            current
            + pendingCurrentSum;


        if (current
            > cur->currentMax)
        {
            cur->currentMax =
                current;
        }


        if (pendingCurrentMax
            > cur->currentMax)
        {
            cur->currentMax =
                pendingCurrentMax;
        }


        pendingCnt = 0;
        pendingType = 0xFF;
        pendingYawSum = 0;

        pendingCurrentSum = 0;
        pendingCurrentMax = 0;


        return 0;
    }


    /* Candidate */

    if (state == pendingType)
    {
        pendingCnt++;

        pendingYawSum +=
            yawAbs;

        pendingCurrentSum +=
            current;


        if (current
            > pendingCurrentMax)
        {
            pendingCurrentMax =
                current;
        }
    }
    else
    {
        cur->len +=
            pendingCnt;


        cur->yawSum +=
            pendingYawSum;


        cur->currentSum +=
            pendingCurrentSum;


        if (pendingCurrentMax
            > cur->currentMax)
        {
            cur->currentMax =
                pendingCurrentMax;
        }


        pendingType =
            state;

        pendingCnt =
            1;

        pendingYawSum =
            yawAbs;

        pendingCurrentSum =
            current;

        pendingCurrentMax =
            current;
    }


    if (pendingCnt
        < MIN_SEG_SAMPLES)
    {
        return 0;
    }


    /* New segment */

    push(
        pendingType,
        pendingCnt,
        pendingYawSum,
        pendingCurrentSum,
        pendingCurrentMax
    );


    pendingType = 0xFF;
    pendingCnt = 0;
    pendingYawSum = 0;

    pendingCurrentSum = 0;
    pendingCurrentMax = 0;


    updateSignature();


    return checkLap();
}


uint8_t Track_sigReady(void)
{
    return sigCount != 0;
}


uint8_t Track_isDone(void)
{
    return lapDone;
}


uint8_t Track_overflow(void)
{
    return overflow;
}


uint8_t Track_mapCount(void)
{
    return mapCnt;
}


const MapSeg *Track_mapGet(uint8_t i)
{
    return &lapMap[i];
}


uint32_t Track_lapLenMm(void)
{
    return lapMm;
}


/* Localization */

TrackStatus Track_status(void)
{
    return trackStatus;
}


uint8_t Track_currentType(void)
{
    if (!lapDone
        || mapCnt == 0)
    {
        return 0xFF;
    }

    return lapMap[raceIndex].type;
}


uint8_t Track_nextType(void)
{
    uint8_t nextIndex;

    if (!lapDone
        || mapCnt == 0)
    {
        return 0xFF;
    }


    nextIndex =
        raceIndex + 1;


    if (nextIndex >= mapCnt)
        nextIndex = 0;


    return lapMap[nextIndex].type;
}


uint8_t Track_currentIndex(void)
{
    return raceIndex;
}


StraightClass Track_currentStraightClass(void)
{
    if (!lapDone
        || mapCnt == 0)
    {
        return STRAIGHT_NONE;
    }

    return (StraightClass)
        lapMap[raceIndex].straightClass;
}


StraightClass Track_nextStraightClass(void)
{
    uint8_t nextIndex;

    if (!lapDone
        || mapCnt == 0)
    {
        return STRAIGHT_NONE;
    }


    nextIndex =
        raceIndex + 1;


    if (nextIndex >= mapCnt)
        nextIndex = 0;


    return (StraightClass)
        lapMap[nextIndex].straightClass;
}


uint16_t Track_segmentTicks(void)
{
    return raceTicks;
}


uint16_t Track_predictedTicks(void)
{
    if (!lapDone
        || mapCnt == 0)
    {
        return 0;
    }

    return lapMap[raceIndex].predictedLen;
}


/* Turn progress */

uint8_t Track_turnProgressReached(uint8_t percent)
{
    uint32_t refYaw;
    uint32_t threshold;


    if (!lapDone
        || mapCnt == 0)
    {
        return 0;
    }


    if (lapMap[raceIndex].type
        == STRAIGHT)
    {
        return 0;
    }


    if (percent > 100)
        percent = 100;


    refYaw =
        lapMap[raceIndex].yawSum;


    if (refYaw == 0)
        return 0;


    threshold =
        (refYaw / 100UL)
        * percent;


    threshold +=
        ((refYaw % 100UL)
        * percent)
        / 100UL;


    return raceYawSum
            >= threshold;
}


uint8_t Track_raceLapCount(void)
{
    return raceLapCount;
}