#include "include/track.h"

//mapovani
static Segment seg[MAX_SEGMENTS];   // raw data mapovaci jizdy
static MapSeg  lapMap[MAX_SEGMENTS];// hotová mapa
static uint8_t segCount = 0;        // poslední prvek neni dokoncen
static uint8_t sigCount = 0;        // počet úseků podpisu

static uint8_t pendingType = 0xFF;
static uint8_t pendingCnt = 0;
static uint32_t pendingYawSum = 0;

static uint8_t lapDone = 0;         //mapovaci kolo done = 1
static uint8_t overflow = 0;

static uint8_t mapCnt = 0;
static uint32_t lapMm = 0;          //puvodne jsme chteli merit a pocitat vzdalenost z rychlosti z dat z motoru


//lokalizace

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


//relokalizace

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


//pomocne funkce
/*vraci absolutni hodnotu z yaw*/
static uint32_t absYaw(int32_t yaw)
{
    return (yaw < 0) ? (uint32_t)(-yaw) : (uint32_t)yaw;
}

/* Vrati index seg. mapy, o offset (pocet seg.) za start;
 * po poslednim seg. nasleduje prvni;
 * pri prazdne mape vraci 0. */
static uint8_t mapOffset(uint8_t start, uint16_t offset)
{
    uint16_t index;

    if (mapCnt == 0)
        return 0;

    offset %= mapCnt;

    index = start + offset;

    if (index >= mapCnt)
    index -= mapCnt;

    return (uint8_t)index;
}

/*zjistuje jestli value prekrocilo percent % z  reference*/
static uint8_t percentExceeded32(uint32_t value, uint32_t reference, uint16_t percent)
{
    uint32_t limit;

    if (reference == 0)
        return 0;

    limit = (reference / 100UL) * percent;                  //stovky
    limit += ((reference % 100UL) * percent)/ 100UL;        //zbytek - rozdeleno kvuli preteceni

    return value > limit;
}

/* Odchylka value s reference v procentech.
 * Vraci 0 az tolerancePct (0 = presna shoda, vyssi = horsi).
 * Vraci 0xFFFF, kdyz je odchylka vetsi nez tolerancePct.
 */
static uint16_t metricScore(uint32_t value, uint32_t reference, uint16_t tolerancePct)
{
    uint32_t diff;
    uint32_t score;

    if (reference == 0 || tolerancePct == 0)
    {
        return 0xFFFF;
    }

    diff = (value > reference) ? (value - reference) : (reference - value);

    score = (diff * 100UL) / reference;

    if (score > tolerancePct)
        return 0xFFFF;

    return (uint16_t)score;
}

/*prepocet mapy na mm*/
uint32_t Track_lenMm(uint16_t samples)
{
    return ((uint32_t)samples * REF_SPEED_MM_S)/ SAMPLE_RATE_HZ;
}

/*Push do seg[], pri preteceni nastavi oveflow = 1*/
static void push(uint8_t type, uint16_t len, uint32_t yawSum)
{
    if (segCount < MAX_SEGMENTS)
    {
        seg[segCount].type = type;
        seg[segCount].len = len;
        seg[segCount].yawSum = yawSum;

        segCount++;
    }
    else
    {
        overflow = 1;
    }
}

/*rozhoduje, jestli jsou dva useky "totozne" - stejny typ a delka se lisi max o LEN_TOL_ABS_MM. Vraci 1 pri shode.*/
static uint8_t similar(const Segment *a, const Segment *b)
{
    uint32_t la = Track_lenMm(a->len);
    uint32_t lb = Track_lenMm(b->len);

    uint32_t diff = (la > lb) ? (la - lb) : (lb - la);

    uint32_t tol = (la * LEN_TOL_PCT) / 100;

    if (tol < LEN_TOL_ABS_MM)
        tol = LEN_TOL_ABS_MM;

    return (a->type == b->type) && (diff <= tol);
}


//mapovani
/*updatuje vzor dokud nedosahne delky SIG_MM (dokonci se seg.)*/
static void updateSignature(void)
{
    uint32_t sum = 0;
    uint8_t i;

    if (sigCount)
        return;

    for (i = 1; i + 1 < segCount; i++)
    {
        sum += Track_lenMm(seg[i].len);
    }

    if (sum >= SIG_MM)
        sigCount = segCount - 2;
}



/*stavi mapu*/
static void buildMap(uint8_t m)
{
    uint8_t i;
    uint32_t pos = 0;

    mapCnt = m - 1;

    for (i = 0; i < mapCnt; i++)
    {
        uint32_t l = Track_lenMm(seg[1 + i].len);


        lapMap[i].type = seg[1 + i].type;
        lapMap[i].len = seg[1 + i].len;
        lapMap[i].startMm = (uint16_t)pos;
        lapMap[i].lenMm = (uint16_t)l;
        lapMap[i].yawSum = seg[1 + i].yawSum;
        lapMap[i].predictedLen = seg[1 + i].len;


        
        //typ roviny
        lapMap[i].straightClass = STRAIGHT_NONE;    //default

        if (lapMap[i].type == STRAIGHT)
        {
            if (l >= LONG_STRAIGHT_MIN_MM)
            {
                lapMap[i].straightClass = STRAIGHT_LONG;
            }
            else
            {
                lapMap[i].straightClass = STRAIGHT_SHORT;
            }
        }
        pos += l;
    }

    lapMm = pos;
}


//lokalizace
/*prepnuti z mapovani do zavodu -  pripravi predikce a zavodni hodnoty*/
static void initRaceTracking(void)
{
    uint8_t j;
    if (mapCnt == 0)
        return;

    //nastaveni pred. rovinky na STRAIGHT_PREDICT_PCT z mapy - priblizeni se k zavodni rychlosti
    for (j = 0; j < mapCnt; j++)       
    {
        if (lapMap[j].type == STRAIGHT)
        {
            lapMap[j].predictedLen = (uint16_t)(((uint32_t)lapMap[j].len * STRAIGHT_PREDICT_PCT)/ 100
                );
        }
    }


  


    raceIndex = sigCount % mapCnt;
    raceTicks = seg[segCount - 1].len;
    raceYawSum = seg[segCount - 1].yawSum;


    racePendingType = 0xFF;
    racePendingCnt = 0;
    racePendingYawSum = 0;

    raceMismatchType = 0xFF;
    raceMismatchCnt = 0;
    raceMismatchYawSum = 0;

    raceLapCount = 0;

    skipPredictionOnce = 0;

    trackStatus = TRACK_LOCALIZED;
}

/*kontrola, zda se projelo mapovaci kolo, pri splneni, se postavi mapa a inicializuje zavod*/
static uint8_t checkLap(void)
{
    uint8_t closed = segCount - 1;      //dokoncen je vzdy predposledni seg

    uint8_t j;
    uint8_t m;

    if (!sigCount)
        return 0;

    if (closed < 2 * sigCount + 1)      //musi byt nacten aspon 2x vzor
        return 0;
    

    m = closed - sigCount;              //okno velikosti vzoru

    for (j = 0; j < sigCount; j++)
    {
        if (!similar(&seg[1 + j], &seg[m + j]))       //porovnani vzoru s aktualne projetymi useky
            return 0;
    }

    buildMap(m);
    lapDone = 1;
    initRaceTracking();

    return 1;
}


//predikce

/*update predikce*/
static void updatePrediction(uint8_t index, uint16_t actualTicks)
{
    uint32_t predicted;

    if (actualTicks == 0)
        return;

    if (index >= mapCnt)
        return;

    predicted = lapMap[index].predictedLen;
    //1:1 vahovani projeteho segmentu s mapou (2:2 z duvodu mozne rychle upravy na 3:1)
    lapMap[index].predictedLen = (uint16_t)((2UL * predicted + 2UL * actualTicks + 2UL) / 4UL);         

        uint16_t minAllowed = (uint16_t)(((uint32_t)lapMap[index].len * 65UL) / 100UL);  //65% z predchoziho min hranice, nasobeni pro jistotu v 32bit
        if (actualTicks < minAllowed)
        actualTicks = minAllowed;
}



/*nuluje promene na kandidata/skip/mismatch*/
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



static void startRelocalization(uint8_t state, uint16_t len, uint32_t yawSum)
{
    trackStatus = TRACK_LOST;


    relocHistoryCount = 0;
    relocCompletedTotal = 0;
    relocStartType = state;
    relocCurrentType = state;
    relocCurrentLen = len;
    relocCurrentYawSum = yawSum;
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


    
    //rovinka
    if (lapMap[raceIndex].type == STRAIGHT)
    {
        if (lapMap[raceIndex].predictedLen == 0)
            return 0;
        

        limit = ((uint32_t)lapMap[raceIndex].predictedLen * STRAIGHT_OVERRUN_PCT) / 100UL;
        return raceTicks > limit;
    }


    
    //zatacka
    return percentExceeded32(raceYawSum, lapMap[raceIndex].yawSum, TURN_OVERRUN_PCT );
}


//relokalizace

/* Prida prejety seg. do historie pro hledani ztracene polohy.
 * Historie - posuvne okno poslednich RELOC_HISTORY_LEN useku:
 * Kdyz je plna, nejstarsi usek se zahodi.
 * offset = poradi useku od zacatku hledani. */
static void addRelocHistory(uint8_t type, uint16_t len, uint32_t yawSum, uint16_t offset)
{
    uint8_t i;

    if (RELOC_HISTORY_LEN == 0)
        return;


    if (relocHistoryCount < RELOC_HISTORY_LEN)
    {
        i = relocHistoryCount;
        relocHistoryCount++;
    }
    else
    {
        for (i = 1; i < RELOC_HISTORY_LEN; i++)
        {
            relocHistory[i - 1] = relocHistory[i];
        }

        i = RELOC_HISTORY_LEN - 1;
    }


    relocHistory[i].type = type;
    relocHistory[i].len = len;
    relocHistory[i].yawSum = yawSum;
    relocHistory[i].offset = offset;
}

/*hodnoti kandidata: jak dobre zaznamenana jizda po ztrate stopy
 * (relocHistory + prvni a otevreny usek) sedi na mapu, kdyz auto zacalo
 * v segmentu startIndex. Vraci skore (nizsi = lepsi) nebo 0xFFFF = nesedi.
 * Skore = penalizace za typ prvniho useku + prumerna odchylka
 * delek rovinek a yaw zatacek v procentech. */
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


    
    //prvni segment - zacal se sledovat v prubehu - penalizace jen za spatny typ
    if (lapMap[startIndex].type != relocStartType)
    {
        score += RELOC_PARTIAL_TYPE_SCORE;
    }


   //aktualni segment - take jen typ, jeho delka jeste neni konecna
    openIndex = mapOffset(startIndex, relocCompletedTotal + 1);

    if (lapMap[openIndex].type != relocCurrentType)
    {
        score += RELOC_OPEN_TYPE_SCORE;
    }


    //dokoncene segmenty - typ musi sedet (jinak vyrazeni), secte se delka rovinek zaznamenanych a z mapy
    

    for (i = 0; i < relocHistoryCount; i++)
    {
        mapIndex =  mapOffset(startIndex, relocHistory[i].offset);

        if (lapMap[mapIndex].type != relocHistory[i].type)
        {
            return 0xFFFF;
        }


        if (relocHistory[i].type == STRAIGHT)
        {
            straightObserved += relocHistory[i].len;

            straightReference += lapMap[mapIndex].len;

            straightCount++;
        }
    }


    /* Meritko rovinek - o kolik je jizda rychlejsi/pomalejsi nez mapa, pocita se az ze dvou rovinek */

    if (straightCount >= 2 && straightReference != 0)
    {
        straightScale = (straightObserved * 1000UL) / straightReference;
    }


     /* Skore segmentu: odchylka v % od mapy */

    for (i = 0; i < relocHistoryCount; i++)
    {
        mapIndex = mapOffset(startIndex, relocHistory[i].offset);


        if (relocHistory[i].type == STRAIGHT)
        {
            uint32_t expected;
            uint16_t metric;

            if (straightCount < 2)   // neni meritko -> rovinku neporovnavame
                continue;

            // ocekavana delka - mapovana delka prepoctena na aktualni rychlost (vyuziti meritka)
            expected = ((uint32_t) lapMap[mapIndex].len * straightScale) / 1000UL;


            metric = metricScore(relocHistory[i].len, expected, RELOC_STRAIGHT_TOL_PCT);


            if (metric == 0xFFFF)
                return 0xFFFF;


            metricSum += metric;

            metricCount++;
        }
        else
        {
            uint16_t metric;

            // zatacka - rovnou yawSum (nezavisi na rychlosti) 
            metric = metricScore(relocHistory[i].yawSum, lapMap[mapIndex].yawSum, RELOC_TURN_TOL_PCT);


            if (metric == 0xFFFF)
                return 0xFFFF;


            metricSum +=
                metric;

            metricCount++;
        }
    }


    if (metricCount)
    {
        /*skore = penalizace + prumerna odchylka */
        score += (uint16_t)(metricSum / metricCount);
    }


    return score;
}

/* pokusi se najit polohu po ztrate stopy - ohodnoti kazdy segment mapy jako a nejlepsiho prijme
 */
static uint8_t tryRelocalize(void)
{
    uint8_t i;
    uint8_t bestStart = 0xFF;
    uint16_t score;
    uint16_t bestScore = 0xFFFF;
    uint16_t secondScore = 0xFFFF;


    if (mapCnt == 0)
        return 0;

    // projde vsechny mozne starty, drzi nejlepsi a druhe nejlepsi skore
    for (i = 0; i < mapCnt; i++)
    {
        score = scoreCandidate(i);


        if (score < bestScore)
        {
            secondScore = bestScore;
            bestScore = score;
            bestStart = i;
        }
        else if (score < secondScore)
        {
            secondScore = score;
        }
    }

    // zadny kandidat neni dobry, nebo je nejlepsi moc slaby
    if (bestStart == 0xFF || bestScore > RELOC_SCORE_MAX)
    {
        return 0;
    }

    // kdyz existuje druhy kandidat, musi byt vzrazne horsi
    if (secondScore != 0xFFFF)
    {
        if (secondScore <= bestScore)
            return 0;

        if ((secondScore - bestScore) < RELOC_SCORE_MARGIN)     //moc blizko u sebe
        {
            return 0;
        }
    }


    //pri uspechu nastaveni zpet na zavod

    raceIndex = mapOffset(bestStart,relocCompletedTotal + 1);       //aktualni usek = start + dokoncene useky + 1
    raceTicks = relocCurrentLen;
    raceYawSum = relocCurrentYawSum;
    clearRaceCandidates();
    skipPredictionOnce = 1;                                         //nebudou se aktualizovat predikce z neciste projetych useku
    trackStatus = TRACK_LOCALIZED;


    return 1;
}

/*stav TRACK_LOST - sbira historii projetych segmentu (relocHistory) a po kazdem prechodu zkusi najit polohu (tryRelocalize) */
static void updateLostTracking(uint8_t state,
                               uint32_t yawAbs)
{
    
    //stav se shoduje s tim, ve kterem auto je
    if (state == relocCurrentType)
    {
        relocCurrentLen += 1 + relocPendingCnt;
        relocCurrentYawSum += yawAbs + relocPendingYawSum;
        relocPendingType = 0xFF;
        relocPendingCnt = 0;
        relocPendingYawSum = 0;


        return;
    }


    //Kandidat na novy usek - stav je jiny nez aktualni

    if (state == relocPendingType)
    {
        // kandidat nebyl vyloucen
        relocPendingCnt++;
        relocPendingYawSum += yawAbs;
    }
    else
    {
        // predchozi kandidat byl vyloucen, vzorky vrat do aktualniho useku a zacni sledovat noveho kandidata
        relocCurrentLen += relocPendingCnt;
        relocCurrentYawSum += relocPendingYawSum;
        relocPendingType = state;
        relocPendingCnt = 1;
        relocPendingYawSum =  yawAbs;
    }


    if (relocPendingCnt < MIN_SEG_SAMPLES)      // kandidat je zatim kratky
    {
        return;
    }


    //aktualni segment dokoncen

    if (relocFirstPartial) //prvni segment vyrazen (neni od zacatku)
    {
        relocFirstPartial = 0;
    }
    else
    {
        // hotovy seggment do historie
        relocCompletedTotal++;
        addRelocHistory(relocCurrentType, relocCurrentLen, relocCurrentYawSum, relocCompletedTotal);
    }

    //kandidat se stava aktual. segmentem
    relocCurrentType = relocPendingType;
    relocCurrentLen = relocPendingCnt;
    relocCurrentYawSum = relocPendingYawSum;
    relocPendingType = 0xFF;
    relocPendingCnt = 0;
    relocPendingYawSum = 0;
    tryRelocalize();        //zkusi najit polohu v mape
}


//Lokalizace

/*Sledovani polohy v zavode*/
static void updateRaceTracking(uint8_t state, uint32_t yawAbs)
{
    uint8_t currentType;
    uint8_t nextIndex;
    uint8_t nextType;


    if (!lapDone || mapCnt == 0)    // mapa neni hotova
        return;
    


    if (trackStatus == TRACK_LOST)      //Lost status
    {
        updateLostTracking(state, yawAbs);
        return;
    }


    currentType = lapMap[raceIndex].type;


    nextIndex = raceIndex + 1;

    if (nextIndex >= mapCnt)
        nextIndex = 0;


    nextType = lapMap[nextIndex].type;


    
    //aktualni segment sedi
    if (state == currentType)
    {
        // kandidati byli noise, jejich vzorky patri do aktualniho useku
        raceTicks += 1 + racePendingCnt + raceMismatchCnt;
        raceYawSum += yawAbs + racePendingYawSum + raceMismatchYawSum;
        clearRaceCandidates();


        if (currentSegmentOverrun())  //segment je delsi nez dovoluje mapa
        {
            startRelocalization(currentType, raceTicks, raceYawSum);
        }


        return;
    }


    
    //stav se shoduje s ocekavanym nasledujicim segmentem
    if (state == nextType)
    {
        raceSkipCnt = 0;
        raceSkipYawSum = 0;

        if (raceMismatchCnt) //mismatch byl noise v prechodu - vzorky se prictou k aktual. seg.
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
        uint8_t reqSamples = MIN_SEG_SAMPLES;
        if (currentType == STRAIGHT
            && lapMap[raceIndex].straightClass == STRAIGHT_LONG
            && raceTicks < ((uint32_t)lapMap[raceIndex].len * 65UL) / 100UL)
        {
            reqSamples = 14;   // vyžaduj 140 ms souvislého zatáčení místo 60 ms pro dlouhou rovinku, ktera jeste nedojela do 65% (nakonec se nepouziva
        }                      // -bylo lepsi auto stabilizovat nizsi rychlosti)
        if (racePendingCnt < MIN_SEG_SAMPLES)  //nebo racePendingCnt < reqSamples
            return;

        //Prechod segmentu
        if (skipPredictionOnce)
            skipPredictionOnce = 0;
        else
            updatePrediction(raceIndex, raceTicks);  //ulozi se zaznamenana delka

        raceIndex = nextIndex;

        if (raceIndex == 0)     //projeti kola
            raceLapCount++;

        //novy usek zacina vzorky z kandidata
        raceTicks = racePendingCnt;
        raceYawSum = racePendingYawSum;

        clearRaceCandidates();
        return;
    }


    
    //preskoceni kratke rovinky - mapa pomalejsi rychlost, pri zavode nemusi mit dostatek vzorku - preskoci do useku za ni
    if (mapCnt >= 3
        && nextType == STRAIGHT
        && lapMap[nextIndex].len <= SHORT_STRAIGHT_SKIP_MAX_TICKS)
    {
        uint8_t skipIndex = nextIndex + 1;
        if (skipIndex >= mapCnt)
            skipIndex = 0;

        uint8_t skipType = lapMap[skipIndex].type;

        if (state == skipType)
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


    //necekany stav - nesedi aktualni, ani nasledujici stav ani skip

    if (racePendingCnt)
    {
        //kandidat neprosel, vzorky patri aktual. segmentu
        raceTicks += racePendingCnt;
        raceYawSum += racePendingYawSum;
        racePendingType = 0xFF;
        racePendingCnt = 0;
        racePendingYawSum = 0;
    }


    if (raceMismatchType == state)
    {
        // stejny neocekavany stav pokracuje
        raceMismatchCnt++;
        raceMismatchYawSum += yawAbs;
    }
    else
    {
        // jiny neocekavany stav: predchozi mismatch byl noise
        raceTicks += raceMismatchCnt;
        raceYawSum += raceMismatchYawSum;
        raceMismatchType = state;
        raceMismatchCnt = 1;
        raceMismatchYawSum = yawAbs;
    }

    // neocekavany stav trva moc dlouho -> LOST
    if (raceMismatchCnt >= LOST_MISMATCH_TICKS)
    {
        startRelocalization(state, raceMismatchCnt, raceMismatchYawSum);
    }
}

/*restart trati - vynulovani hodnot*/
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


    raceIndex = 0;
    raceTicks = 0;
    raceYawSum = 0;


    clearRaceCandidates();


    raceLapCount = 0;
    skipPredictionOnce = 0;


    trackStatus = TRACK_LOCALIZED;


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

/*Zpracuje jeden vzorek (stav zatacky + yaw) - vola se z main kazdy vzorek*/
uint8_t Track_update(uint8_t state, int32_t yaw)
{
    Segment *cur;

    uint32_t yawAbs = absYaw(yaw);


    
    //lokalizace behem zavodu
    if (lapDone)
    {
        updateRaceTracking(state,yawAbs);
        return 0;
    }


    
    //prvni seg.
    if (segCount == 0)
    {
        push(state,1,yawAbs);
        return 0;
    }


    cur = &seg[segCount - 1];


    
    //vzorek patri do aktual. segmentu
    if (state == cur->type)
    {
        cur->len += 1 + pendingCnt;


        cur->yawSum += yawAbs + pendingYawSum;


        pendingCnt = 0;
        pendingType = 0xFF;
        pendingYawSum = 0;


        return 0;
    }


    //vzorek je jiny nez aktualni usek - kandidat, po MIN_SEG_SAMPLES se zalozi novy seg.

    if (state == pendingType)
    {
        //kandidat pokracuje
        pendingCnt++;

        pendingYawSum += yawAbs;
    }
    else
    {
        //kandidat vyloucen, vrati vzorky do aktual. seg.
        cur->len += pendingCnt;
        cur->yawSum +=pendingYawSum;
        pendingType = state;
        pendingCnt = 1;
        pendingYawSum = yawAbs;
    }


    if (pendingCnt < MIN_SEG_SAMPLES)  //kandidat zatim moc kratky
    {
        return 0;
    }


    
    //novy segment
    push(pendingType, pendingCnt, pendingYawSum);


    pendingType = 0xFF;
    pendingCnt = 0;
    pendingYawSum = 0;


    updateSignature();  
    return checkLap();
}

/*existuje vzor pro ukonceni mapovani*/
uint8_t Track_sigReady(void)
{
    return sigCount != 0;
}

/*true pri dokonceni mapovani*/
uint8_t Track_isDone(void) 
{
    return lapDone;
}

/*preteceni pole seg.*/
uint8_t Track_overflow(void)
{
    return overflow;
}

/*pocet segmentu v hotove mape*/
uint8_t Track_mapCount(void)
{
    return mapCnt;
}

/* Vraci ukazatel na i-ty segment hotove mapy*/
const MapSeg *Track_mapGet(uint8_t i)
{
    return &lapMap[i];
}

/*vraci delku mapy v mm*/
uint32_t Track_lapLenMm(void)
{
    return lapMm;
}



/*vraci stav localized/lost*/
TrackStatus Track_status(void)
{
    return trackStatus;
}

/*vraci typ aktualniho segmentu*/
uint8_t Track_currentType(void)
{
    if (!lapDone|| mapCnt == 0)
    {
        return 0xFF;
    }

    return lapMap[raceIndex].type;
}

/*vraci typ nasledujiciho seg.*/
uint8_t Track_nextType(void)
{
    uint8_t nextIndex;

    if (!lapDone || mapCnt == 0)
    {
        return 0xFF;
    }


    nextIndex = raceIndex + 1;


    if (nextIndex >= mapCnt)
        nextIndex = 0;


    return lapMap[nextIndex].type;
}

/*vraci index aktual. seg.*/
uint8_t Track_currentIndex(void)
{
    return raceIndex;
}

/*vraci typ aktualni rovinky*/
StraightClass Track_currentStraightClass(void)
{
    if (!lapDone || mapCnt == 0)
    {
        return STRAIGHT_NONE;
    }

    return (StraightClass)
        lapMap[raceIndex].straightClass;
}

/*vraci typ nasledujici rovinky*/
StraightClass Track_nextStraightClass(void)
{
    uint8_t nextIndex;

    if (!lapDone || mapCnt == 0)
    {
        return STRAIGHT_NONE;
    }


    nextIndex = raceIndex + 1;


    if (nextIndex >= mapCnt)
        nextIndex = 0;


    return (StraightClass)
        lapMap[nextIndex].straightClass;
}

/*Vrati pocet vzorku (ticku), ktere auto stravilo v aktualnim useku*/
uint16_t Track_segmentTicks(void)
{
    return raceTicks;
}

/*vraci pocet predicted ticku aktualniho seg.*/
uint16_t Track_predictedTicks(void)
{
    if (!lapDone
        || mapCnt == 0)
    {
        return 0;
    }

    return lapMap[raceIndex].predictedLen;
}



/*vraci procentualni prujezd zatackou*/
uint8_t Track_turnProgressReached(uint8_t percent)
{
    uint32_t refYaw;
    uint32_t threshold;


    if (!lapDone || mapCnt == 0)
    {
        return 0;
    }


    if (lapMap[raceIndex].type == STRAIGHT)
    {
        return 0;
    }


    if (percent > 100)
        percent = 100;


    refYaw = lapMap[raceIndex].yawSum;


    if (refYaw == 0)
        return 0;


    threshold = (refYaw / 100UL) * percent;


    threshold += ((refYaw % 100UL) * percent) / 100UL;


    return raceYawSum >= threshold;
}

/*vraci pocet ujetych kol*/
uint8_t Track_raceLapCount(void)
{
    return raceLapCount;
}