#include <msp430.h>
#include <stdint.h>
#include "include/UART.h"
#include "include/I2C.h"
#include "include/LED.h"
#include "include/motor.h"
#include "include/main.h"
#include "include/L3GD20H.h"
#include "include/track.h"
#include "include/params.h"



void initClockTo16MHz(void);

void SensorReset(void);

//vzorkovani
static uint8_t Sample_ready(void);
static volatile uint8_t sampleReady = 0;






//I2C
uint8_t RX_buffer[I2C_RX_BUFFER_SIZE] = {0};
volatile uint8_t RXByteCtr = 0;
volatile uint8_t ReceiveIndex = 0;


//Gyroskop
static void readGyroscope(void);
static void calibrateYawOffset(void);
int16_t gyroX = 0;
int16_t gyroY = 0;
int16_t gyroZ = 0;

int16_t yawOffset = 0;
int32_t yaw = 0;



//rizeni
static void updateTurnState(void);
static void updateOutputs(void);
static void updateTrackStatusLEDs(void);

TurnState turnState = STRAIGHT;
static TrackStatus lastTrackStatus  = TRACK_LOCALIZED;
static uint8_t lostLedCounter = 0;
static uint8_t lostLedState = 0;
static uint16_t warmup = 0;


//main
int main(void)
{
    //---------INICIALIZACE---------

    WDTCTL =  WDTPW | WDTHOLD;
    initClockTo16MHz();
    _BIS_SR(GIE);
    SensorReset();


    //I2C
    P3DIR |= BIT0 | BIT3;
    P3OUT |=  BIT0;
    P3OUT &= ~BIT3;
    __delay_cycles(1600000);
    I2C_init(L3GD20H_I2C_ADDR);


    //Gyroskop
    I2C_write_byte(CTRL1, BIT0 | BIT1 | BIT2 | BIT3);
    I2C_write_byte(CTRL2,0);
    I2C_write_byte(CTRL4, BIT7);

    __delay_cycles(3200000);

    UART_init();
    LED_init();
    RGB_LED_init();
    Motor_init();
    H_MODE1_OFF();
    Motor_setSpeed(0);
 
    calibrateYawOffset();
    Sampling_timer_init();
    __delay_cycles(32000000);


    //zahajeni jizdy
    Track_reset();
    warmup = 0;
    Motor_setSpeed(SPEED_LEARN);

    //-----------program loop-----------
        //-----------program loop-----------
    while (1)
    {
        //vzorkovani
        if (!Sample_ready())
            continue;


        //cteni gyroskopu a rozpoznavani zatacek
        readGyroscope();
        yaw = (int32_t)gyroZ - yawOffset;
        updateTurnState();
        updateOutputs();

        if (warmup < WARMUP_SAMPLES) //warmup pro zrychleni na konst. rychlost - sviti CERVENA
        {
            warmup++;
            RGB_RED_ON();
        }
        else
        {
            RGB_RED_OFF();
            Track_update(turnState, yaw);
            updateTrackStatusLEDs();

            //blikani zadnimi LED pri stavbe mapy, 2 Hz
            static uint16_t mapBlinkCnt   = 0;
            static uint8_t  mapBlinkState = 0;

            //vars pro UART komunikaci
            static uint8_t  lastIDX   = 0xFF;
            static uint8_t  lastType  = 0;
            static uint32_t lastPred  = 0;
            static uint32_t lastTicks = 0;
            static uint16_t lastLap   = 0;

            uint8_t idx = Track_currentIndex();


            //blikani pri mapovani
            if (!Track_isDone())
            {
                mapBlinkCnt++;

                if (mapBlinkCnt >= SAMPLE_RATE_HZ / 4)   // pulperioda 250 ms
                {
                    mapBlinkCnt = 0;
                    mapBlinkState ^= 1;
                }

                if (mapBlinkState)
                {
                    LED_RL_ON();
                    LED_RR_ON();
                }
                else
                {
                    LED_RL_OFF();
                    LED_RR_OFF();
                }
            }
            else if (mapBlinkState)         // mapa hotova, zhasni naposled
            {
                LED_RL_OFF();
                LED_RR_OFF();
                mapBlinkState = 0;
            }


            //---- UART log po dokonceni mapovani ----
            if (Track_isDone())
            {
                if (idx != lastIDX)
                {
                    if (lastIDX != 0xFF)
                    {   //poslani info o predchozim segmentu pri prejeti na novy
                        UART_send_int(lastLap);   UART_send_string(",");
                        UART_send_int(lastIDX);   UART_send_string(",");
                        UART_send_int(lastType);  UART_send_string(",");
                        UART_send_int(lastPred);  UART_send_string(",");
                        UART_send_int(lastTicks); UART_send_string("||");
                    }
                    lastIDX  = idx;
                    lastType = Track_currentType();
                    lastPred = Track_predictedTicks();
                    lastLap  = Track_raceLapCount();
                }
                //aktualizuje se dokud segment bezi
                lastTicks = Track_segmentTicks();
            }


            if (Track_overflow())
                RGB_RED_ON();
        }   
    }       
}           




/*cteni dat z gyro senzoru*/
static void readGyroscope(void)
{
    ReceiveIndex = 0;


    I2C_read_byte(OUT_X_L, 6);  //precte X_L, X_H, Y_L, Y_H a Z_L, Z_H a ulozi je do RX_buffer
    __delay_cycles(I2C_READ_DELAY); 
    while (RXByteCtr != 0);

    //vycten z RX_buffer a slozeni low a high do jedne 
    gyroX = (int16_t)(((uint16_t)RX_buffer[1] << 8) | RX_buffer[0] );


    gyroY = (int16_t)(((uint16_t)RX_buffer[3] << 8) | RX_buffer[2]);


    gyroZ = (int16_t)(((uint16_t)RX_buffer[5] << 8)| RX_buffer[4]);
}



/*kalibrace offsetu senzoru pri v = 0*/
static void calibrateYawOffset(void)
{
    uint8_t i;
    int32_t offsetSum = 0;


    
    //warmup
    for (i = 0; i < GYRO_WARMUP_SAMPLES; i++)
    {
        readGyroscope();
        __delay_cycles(GYRO_SAMPLE_DELAY);
    }


    
    //offset
    for (i = 0;i < GYRO_CAL_SAMPLES; i++)
    {
        readGyroscope();
        offsetSum += gyroZ;
        __delay_cycles(GYRO_SAMPLE_DELAY);
    }


    yawOffset =(int16_t)(offsetSum/ GYRO_CAL_SAMPLES);
}

/*Orizne v do rozsahu <lo, hi> (saturace, bez preteceni)*/
static uint16_t clampU16(uint32_t v,
                         uint16_t lo,
                         uint16_t hi)
{
    if (v < lo) return lo;

    if (v > hi) return hi;

    return (uint16_t)v;
}



/*detekce useku: straight/left/right*/
static void updateTurnState(void)
{
    switch (turnState)
    {
    case STRAIGHT:

        if (yaw > TURN_ON_THRESHOLD) // Left
        {  
            turnState = LEFT_TURN;
        }
        else if (yaw < -TURN_ON_THRESHOLD) // Right
        {
            turnState = RIGHT_TURN;
        }

        break;


    case LEFT_TURN:

        if (yaw < -TURN_ON_THRESHOLD) // Right
        {
            turnState = RIGHT_TURN;
        }
        else if (yaw < TURN_OFF_THRESHOLD)  // Straight
        {
            turnState = STRAIGHT;
        }
        break;


    case RIGHT_TURN:

        if (yaw > TURN_ON_THRESHOLD) // Left
        {
            turnState = LEFT_TURN;
        }
        else if (yaw > -TURN_OFF_THRESHOLD) // Straight
        {
            turnState = STRAIGHT;
        }
        break;
    }
}



/*update RGB dle stavu programu;
*modra - nacitani vzoru; zelena - race; cervena - chyba/warmup; blikajici modra - lost
*/
static void updateTrackStatusLEDs(void)
{
    TrackStatus status;

    if (!Track_isDone()) //mapovani
    {
        RGB_GREEN_OFF();


        if (Track_sigReady()) //sviti modra, pokud se nacita vzor
            RGB_BLUE_OFF();
        else
            RGB_BLUE_ON();


        lostLedCounter = 0;
        lostLedState = 0;

        lastTrackStatus = TRACK_LOCALIZED;


        return;
    }


    status = Track_status();


    
    //LOST
    if (status == TRACK_LOST)
    {
        RGB_GREEN_OFF();


        if (lastTrackStatus != TRACK_LOST)
        {
            lostLedCounter = 0;
            lostLedState = 1;
        }
        //blikani modre LED - nacitani counter do hodnoty LOST_LED_TICKS a prepnuti ON/OFF
        else
        {
            lostLedCounter++;
            if (lostLedCounter >= LOST_LED_TICKS)  
            {
                lostLedCounter = 0;
                lostLedState ^= 1;
            }
        }
        if (lostLedState)
            RGB_BLUE_ON();
        else
            RGB_BLUE_OFF();
    }


    
    //normal (race) stav - sviti Green
    else
    {
        RGB_GREEN_ON();
        RGB_BLUE_OFF();


        lostLedCounter = 0;
        lostLedState = 0;
    }


    lastTrackStatus = status;
}



/*update outputu - LEDs a motor*/
static void updateOutputs(void)
{
    uint8_t currentType;
    uint8_t nextType;
    uint16_t predictedTicks;
    uint16_t segmentTicks;

    StraightClass straightClass; //none/long/short straight


    
    //------LEDs------
    switch (turnState)
    {
    case LEFT_TURN:
        LED_FL_ON();
        LED_FR_OFF();
        break;


    case RIGHT_TURN:
        LED_FR_ON();
        LED_FL_OFF();
        break;


    case STRAIGHT:
        LED_FL_OFF();
        LED_FR_OFF();
        break;
    }


    //------Rychlost------

    //mapovani
    if (!Track_isDone())
    {
        Motor_setSpeed(SPEED_LEARN); //konst mapovaci rychlost
        return;
    }


    //Lost
    if (Track_status() == TRACK_LOST)
    {
        Motor_setSpeed(SPEED_LOST);   //konst lost rychlost
        return;
    }


    
    //Race
    currentType = Track_currentType();
    nextType = Track_nextType();


    
    //Straight
    if (currentType == STRAIGHT)
    {
        uint8_t straightSpeed;

        uint16_t brakePct;
        uint16_t brakeMin;
        uint16_t brakeMax;

        uint16_t coastPct;
        uint16_t coastMin;
        uint16_t coastMax;

        uint16_t brakeLead;
        uint16_t coastLead;

        //nacteni hodnot o segmentu
        predictedTicks = Track_predictedTicks();
        segmentTicks = Track_segmentTicks();
        straightClass = Track_currentStraightClass();


        //prirazeni hodnot z definic
        //long straight
        if (straightClass == STRAIGHT_LONG)
        {
            straightSpeed = SPEED_RACE_LONG;

            brakePct = BRAKE_LONG_PCT;
            brakeMin = BRAKE_LONG_MIN_TICKS;
            brakeMax = BRAKE_LONG_MAX_TICKS;

            coastPct = COAST_LONG_PCT;
            coastMin = COAST_LONG_MIN_TICKS;
            coastMax = COAST_LONG_MAX_TICKS;
        }


        
        //short straight
        else
        {
            straightSpeed = SPEED_RACE_SHORT;

            brakePct = BRAKE_SHORT_PCT;
            brakeMin = BRAKE_SHORT_MIN_TICKS;
            brakeMax = BRAKE_SHORT_MAX_TICKS;

            coastPct = COAST_SHORT_PCT;
            coastMin = COAST_SHORT_MIN_TICKS;
            coastMax = COAST_SHORT_MAX_TICKS;
        }


        brakeLead = clampU16(((uint32_t)predictedTicks* brakePct)/ 100, brakeMin,brakeMax); //vypocet delky brzdeni

        coastLead = clampU16(((uint32_t)predictedTicks* coastPct) / 100, coastMin, coastMax); //vypocet delky coast (konec rovinky bezpecna rychlost)


        if (nextType != STRAIGHT && predictedTicks > 0)
        {
        
            if (predictedTicks <= coastLead + brakeLead)       //pojistka
            {
                Motor_brake();
            }
            else if (segmentTicks + coastLead >= predictedTicks)    //coast
            {
                Motor_setSpeed(SPEED_RACE_TURN);    
            }
            else if (segmentTicks + coastLead + brakeLead >= predictedTicks)  //brake
            {
                Motor_brake();
            }
            else
            {
                Motor_setSpeed(straightSpeed);      //race rychlost
            }
        }
        else
        {
            Motor_setSpeed(straightSpeed);
        }
    }


    

    //turns
    else
    {
        uint8_t nextIdx = Track_currentIndex() + 1;     //index dalsiho segmentu
        if (nextIdx >= Track_mapCount())    
            nextIdx = 0;

        
        //po dojeti do def. procenta zatacky se zrychli pred rovinkou, ktera neni moc kratka
        if (Track_turnProgressReached(TURN_ACCEL_PERCENT) && nextType == STRAIGHT  && Track_mapGet(nextIdx)->len > SHORT_STRAIGHT_SKIP_MAX_TICKS)
        {
            Motor_setSpeed(
                (SPEED_RACE_SHORT + SPEED_RACE_TURN) / 2  //ne plne zrychleni
            );
        }
        else
        {
            Motor_setSpeed(SPEED_RACE_TURN);
        }
    }
}


/* I2C interrupt */
#pragma vector = USCI_B0_VECTOR
__interrupt void USCI_B0_ISR(void)
{
    uint8_t rx_val = 0;


    switch (
        __even_in_range(
            UCB0IV,
            12
        ))
    {
    case 0:
        break;

    case 2:
        break;

    case 4:
        break;

    case 6:
        break;

    case 8:
        break;


    case USCI_I2C_UCRXIFG:

        rx_val =
            UCB0RXBUF;


        if (RXByteCtr)
        {
            RX_buffer[
                ReceiveIndex++
            ] = rx_val;

            RXByteCtr--;
        }


        if (RXByteCtr == 1)
        {
            UCB0CTL1 |=
                UCTXSTP;
        }
        else if (RXByteCtr == 0)
        {
            UCB0IE &=
                ~UCRXIE;
        }

        break;


    case 12:
        break;


    default:
        break;
    }
}


/* Clock */
void initClockTo16MHz(void)
{
    UCSCTL3 |=
        SELREF_2;

    UCSCTL4 |=
        SELA_2;


    __bis_SR_register(
        SCG0
    );


    UCSCTL0 =
        0x0000;

    UCSCTL1 =
        DCORSEL_5;

    UCSCTL2 =
        FLLD_0 + 487;


    __bic_SR_register(
        SCG0
    );


    __delay_cycles(
        500000
    );


    do
    {
        UCSCTL7 &=
            ~(XT2OFFG
            + XT1LFOFFG
            + DCOFFG);


        SFRIFG1 &=
            ~OFIFG;
    }
    while (
        SFRIFG1
        & OFIFG
    );
}

/*inicializace casovace vzorkovani*/
void Sampling_timer_init(void)
{
    sampleReady = 0;

    // perioda casovace: 16 MHz / 8 = 2 MHz takt casovace
    // 2 000 000 / SAMPLE_RATE_HZ = pocet taktu na jeden vzorek
    TA1CCR0  = (16000000UL / 8 / SAMPLE_RATE_HZ) - 1;       //-1 ... index od nuly

    // povoli preruseni CCR0
    TA1CCTL0 = CCIE;

    // TASSEL__SMCLK: zdroj taktu je SMCLK
    // ID__8:         delicka /8
    // MC__UP:        pocita od 0 do TA1CCR0, pak znovu od 0
    // TACLR:         vynuluje citac a delicku, casovac startuje cisty
    TA1CTL   = TASSEL__SMCLK | ID__8 | MC__UP | TACLR;
}



//reset senzoru
void SensorReset(void)
{
    SENSOR_POWER_OFF();
    __delay_cycles(1600000);


    SENSOR_POWER_DIRPORT |= SENSOR_POWER_PIN;

    SENSOR_POWER_ON();
    __delay_cycles(1600000);
}

\

static uint8_t Sample_ready(void)
{
    if (sampleReady)
    {
        sampleReady = 0;
        return 1;
    }
    return 0;
}

//preruseni vzorkovani
#pragma vector = TIMER1_A0_VECTOR
__interrupt void TA1_ISR(void)
{
    sampleReady = 1;
}