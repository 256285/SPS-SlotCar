#ifndef PARAMS_H_
#define PARAMS_H_


#define SAMPLE_RATE_HZ 100

//Hardware / I2C / gyro

#define I2C_RX_BUFFER_SIZE       6

#define GYRO_CAL_SAMPLES         32
#define GYRO_WARMUP_SAMPLES      20

#define I2C_READ_DELAY           16000
#define GYRO_SAMPLE_DELAY        160000


//Detekce zatáčky 

#define TURN_ON_THRESHOLD        4600
#define TURN_OFF_THRESHOLD       1300


//Rychlosti

#define SPEED_LEARN              15
#define SPEED_RACE_SHORT         35     // rychlost krátké rovinky
#define SPEED_RACE_LONG          68     // rychlost dlouhé rovinky
#define SPEED_RACE_TURN          15
#define SPEED_LOST               18     // bezpečná rychlost při ztrátě


//krátká rovinka

#define BRAKE_SHORT_PCT          15      // aktivní brzdění krátké rovinky
#define BRAKE_SHORT_MIN_TICKS    2
#define BRAKE_SHORT_MAX_TICKS    12

#define COAST_SHORT_PCT          8      // dojezd krátké rovinky
#define COAST_SHORT_MIN_TICKS    2
#define COAST_SHORT_MAX_TICKS    15


//Dlouhá rovinka

#define BRAKE_LONG_PCT           28     // aktivní brzdění dlouhé rovinky
#define BRAKE_LONG_MIN_TICKS     22
#define BRAKE_LONG_MAX_TICKS     60

#define COAST_LONG_PCT           20     // dojezd dlouhé rovinky
#define COAST_LONG_MIN_TICKS     6
#define COAST_LONG_MAX_TICKS     100


#define TURN_ACCEL_PERCENT       90     // část zatáčky, od které se zrychluje


//LED / logování

#define LOST_LED_TICKS           25     // půlperioda blikání modré LED
#define LOG_DUMP_AFTER_MAP       0      // 1 = po mapování odešle log


//Mapování trati

#define MAX_SEGMENTS             60
#define SIG_MM                   2000   // délka podpisu trati
#define MIN_SEG_SAMPLES          6      // potvrzení změny segmentu
#define LEN_TOL_PCT              29     // tolerance délky podpisu
#define LEN_TOL_ABS_MM           300    // minimální tolerance podpisu
#define REF_SPEED_MM_S           1000   // rychlost učicího kola
#define WARMUP_SAMPLES           120    // rozjezd před mapováním
#define STRAIGHT_PREDICT_PCT     68     // první odhad času závodní rovinky
#define SHORT_STRAIGHT_SKIP_MAX_TICKS  16
#define LONG_STRAIGHT_MIN_MM     850    // hranice dlouhé rovinky


//Detekce ztráty

#define LOST_MISMATCH_TICKS      150    // doba neočekávaného stavu
#define TURN_OVERRUN_PCT         250    // max. yawSum zatáčky proti mapě
#define STRAIGHT_OVERRUN_PCT     500    // max. čas rovinky proti predikci


//Relokalizace

#define RELOC_HISTORY_LEN         4     // počet celých segmentů pro hledání
#define RELOC_TURN_TOL_PCT        40    // tolerance yawSum zatáčky
#define RELOC_STRAIGHT_TOL_PCT    45    // tolerance poměru délek rovinek
#define RELOC_PARTIAL_TYPE_SCORE  15    // penalizace neúplného prvního typu
#define RELOC_OPEN_TYPE_SCORE     30    // penalizace aktuálního otevřeného typu
#define RELOC_SCORE_MAX           50    // max. skóre pro uznání; nižší = lepší
#define RELOC_SCORE_MARGIN        20    // min. rozdíl kandidátů; vyšší = jistější

#endif /* PARAMS_H_ */