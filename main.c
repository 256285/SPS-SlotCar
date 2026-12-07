#include <msp430.h>
#include <stdint.h>

#include "include/UART.h"
#include "include/I2C.h"
#include "include/LED.h"
#include "include/motor.h"
#include "include/main.h"
#include "include/L3GD20H.h"
#include "include/logging.h"
#include "include/track.h"
#include "include/ADC.h"
#include "include/params.h"

/* Functions */

void initClockTo16MHz(void);
void SensorReset(void);

static void readGyroscope(void);
static void calibrateYawOffset(void);

static void updateTurnState(void);
static void updateOutputs(void);
static void updateTrackStatusLEDs(void);


/* I2C */

uint8_t RX_buffer[I2C_RX_BUFFER_SIZE] = {0};

volatile uint8_t RXByteCtr = 0;
volatile uint8_t ReceiveIndex = 0;


/* Gyroscope */

int16_t gyroX = 0;
int16_t gyroY = 0;
int16_t gyroZ = 0;

int16_t yawOffset = 0;

int32_t yaw = 0;


/* Current */

uint16_t motorCurrent = 0;


/* Driving */

TurnState turnState = STRAIGHT;

static TrackStatus lastTrackStatus =
    TRACK_LOCALIZED;

static uint8_t lostLedCounter = 0;
static uint8_t lostLedState = 0;
static uint16_t warmup = 0;

/* Main */

int main(void)
{
    WDTCTL =
        WDTPW | WDTHOLD;


    initClockTo16MHz();

    _BIS_SR(GIE);


    SensorReset();


    /* I2C */

    P3DIR |=
        BIT0 | BIT3;

    P3OUT |=
        BIT0;

    P3OUT &=
        ~BIT3;


    __delay_cycles(
        1600000
    );


    I2C_init(
        L3GD20H_I2C_ADDR
    );


    /* Gyroscope */

    I2C_write_byte(
        CTRL1,
        BIT0 | BIT1 | BIT2 | BIT3
    );

    I2C_write_byte(
        CTRL2,
        0
    );

    I2C_write_byte(
        CTRL4,
        BIT7
    );


    __delay_cycles(
        3200000
    );


    /* Communication */

    UART_init();


    /* ADC */

    ADC_init();


    /* Outputs */

    LED_init();

    RGB_LED_init();


    Motor_init();

    H_MODE1_OFF();

    Motor_setSpeed(0);


    /* Gyroscope calibration */

    calibrateYawOffset();


    /* Initialization finished */

    RGB_RED_OFF();


    __delay_cycles(
        32000000
    );


    /* Tracking */

    Track_reset();

    warmup = 0;


    Log_init();


    Motor_setSpeed(
        SPEED_LEARN
    );


    /* Main loop */

    while (1)
    {
        if (!Log_sampleReady())
            continue;


        /* Gyroscope */

        readGyroscope();


        yaw =
            (int32_t)gyroZ
            - yawOffset;


        /* Current */

        motorCurrent =
            ADC_readCurrent();


        /* Turn detection */

        updateTurnState();


        /* Warmup */

        if (warmup < WARMUP_SAMPLES)
        {
            warmup++;

            RGB_RED_ON();
        }
        else
        {
            uint8_t mapFinished;


            RGB_RED_OFF();


            /* Logging */

            Log_add(
                (int16_t)yaw,
                motorCurrent
            );


            /* Track */

           
            static uint8_t  lastIDX   = 0xFF;
            static uint8_t  lastType  = 0;
            static uint32_t lastPred  = 0;
            static uint32_t lastTicks = 0;   // poslední známá hodnota ticků běžícího segmentu
            static uint16_t lastLap   = 0;

            mapFinished = Track_update(turnState, yaw, motorCurrent);

            uint8_t idx = Track_currentIndex();

            if (Track_isDone())
            {
                if (idx != lastIDX)
                {
                    // segment se právě změnil -> pošli data PŘEDCHOZÍHO segmentu
                    if (lastIDX != 0xFF)
                    {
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
                // průběžně aktualizuj, dokud segment běží
                lastTicks = Track_segmentTicks();
            }





            updateTrackStatusLEDs();


            if (Track_overflow())
                RGB_RED_ON();
        }


        updateOutputs();
    }
    
}


/* Gyroscope read */

static void readGyroscope(void)
{
    ReceiveIndex = 0;


    I2C_read_byte(
        OUT_X_L,
        6
    );


    __delay_cycles(
        I2C_READ_DELAY
    );


    while (RXByteCtr != 0);


    gyroX =
        (int16_t)(
            ((uint16_t)RX_buffer[1] << 8)
            | RX_buffer[0]
        );


    gyroY =
        (int16_t)(
            ((uint16_t)RX_buffer[3] << 8)
            | RX_buffer[2]
        );


    gyroZ =
        (int16_t)(
            ((uint16_t)RX_buffer[5] << 8)
            | RX_buffer[4]
        );
}


/* Gyroscope calibration */

static void calibrateYawOffset(void)
{
    uint8_t i;

    int32_t offsetSum = 0;


    /* Warmup */

    for (i = 0;
         i < GYRO_WARMUP_SAMPLES;
         i++)
    {
        readGyroscope();

        __delay_cycles(
            GYRO_SAMPLE_DELAY
        );
    }


    /* Offset */

    for (i = 0;
         i < GYRO_CAL_SAMPLES;
         i++)
    {
        readGyroscope();

        offsetSum +=
            gyroZ;


        __delay_cycles(
            GYRO_SAMPLE_DELAY
        );
    }


    yawOffset =
        (int16_t)(
            offsetSum
            / GYRO_CAL_SAMPLES
        );
}


static uint16_t clampU16(uint32_t v,
                         uint16_t lo,
                         uint16_t hi)
{
    if (v < lo)
        return lo;

    if (v > hi)
        return hi;

    return (uint16_t)v;
}


/* Turn detection */

static void updateTurnState(void)
{
    switch (turnState)
    {
    case STRAIGHT:

        if (yaw > TURN_ON_THRESHOLD)
        {
            // Left

            turnState =
                LEFT_TURN;
        }
        else if (yaw < -TURN_ON_THRESHOLD)
        {
            // Right

            turnState =
                RIGHT_TURN;
        }

        break;


    case LEFT_TURN:

        if (yaw < -TURN_ON_THRESHOLD)
        {
            // Right

            turnState =
                RIGHT_TURN;
        }
        else if (yaw < TURN_OFF_THRESHOLD)
        {
            // Straight

            turnState =
                STRAIGHT;
        }

        break;


    case RIGHT_TURN:

        if (yaw > TURN_ON_THRESHOLD)
        {
            // Left

            turnState =
                LEFT_TURN;
        }
        else if (yaw > -TURN_OFF_THRESHOLD)
        {
            // Straight

            turnState =
                STRAIGHT;
        }

        break;
    }
}


/* Track status LEDs */

static void updateTrackStatusLEDs(void)
{
    TrackStatus status;


    if (!Track_isDone())
    {
        RGB_GREEN_OFF();


        if (Track_sigReady())
            RGB_BLUE_OFF();
        else
            RGB_BLUE_ON();


        lostLedCounter = 0;
        lostLedState = 0;

        lastTrackStatus =
            TRACK_LOCALIZED;


        return;
    }


    status =
        Track_status();


    /* Lost */

    if (status == TRACK_LOST)
    {
        RGB_GREEN_OFF();


        if (lastTrackStatus
            != TRACK_LOST)
        {
            lostLedCounter = 0;
            lostLedState = 1;
        }
        else
        {
            lostLedCounter++;


            if (lostLedCounter
                >= LOST_LED_TICKS)
            {
                lostLedCounter = 0;

                lostLedState ^=
                    1;
            }
        }


        if (lostLedState)
            RGB_BLUE_ON();
        else
            RGB_BLUE_OFF();
    }


    /* Localized */

    else
    {
        RGB_GREEN_ON();

        RGB_BLUE_OFF();


        lostLedCounter = 0;
        lostLedState = 0;
    }


    lastTrackStatus =
        status;
}


/* Outputs */

static void updateOutputs(void)
{
    uint8_t currentType;
    uint8_t nextType;

    uint16_t predictedTicks;
    uint16_t segmentTicks;

    StraightClass straightClass;


    /* LEDs */

    switch (turnState)
    {
    case LEFT_TURN:

        // Left

        LED_FL_ON();
        LED_FR_OFF();

        break;


    case RIGHT_TURN:

        // Right

        LED_FR_ON();
        LED_FL_OFF();

        break;


    case STRAIGHT:

        // Straight

        LED_FL_OFF();
        LED_FR_OFF();

        break;
    }


    /* Learning */

    if (!Track_isDone())
    {
        Motor_setSpeed(
            SPEED_LEARN
        );

        return;
    }


    /* Lost */

    if (Track_status()
        == TRACK_LOST)
    {
        Motor_setSpeed(
            SPEED_LOST
        );

        return;
    }


    /* Race */

    currentType =
        Track_currentType();

    nextType =
        Track_nextType();


    /* Straight */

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


        predictedTicks =
            Track_predictedTicks();

        segmentTicks =
            Track_segmentTicks();

        straightClass =
            Track_currentStraightClass();


        /* Long straight */

        if (straightClass == STRAIGHT_LONG)
        {
            straightSpeed =
                SPEED_RACE_LONG;

            brakePct =
                BRAKE_LONG_PCT;

            brakeMin =
                BRAKE_LONG_MIN_TICKS;

            brakeMax =
                BRAKE_LONG_MAX_TICKS;

            coastPct =
                COAST_LONG_PCT;

            coastMin =
                COAST_LONG_MIN_TICKS;

            coastMax =
                COAST_LONG_MAX_TICKS;
        }


        /* Short straight */

        else
        {
            straightSpeed =
                SPEED_RACE_SHORT;

            brakePct =
                BRAKE_SHORT_PCT;

            brakeMin =
                BRAKE_SHORT_MIN_TICKS;

            brakeMax =
                BRAKE_SHORT_MAX_TICKS;

            coastPct =
                COAST_SHORT_PCT;

            coastMin =
                COAST_SHORT_MIN_TICKS;

            coastMax =
                COAST_SHORT_MAX_TICKS;
        }


        brakeLead =
            clampU16(
                ((uint32_t)predictedTicks
                * brakePct)
                / 100,
                brakeMin,
                brakeMax
            );


        coastLead =
            clampU16(
                ((uint32_t)predictedTicks
                * coastPct)
                / 100,
                coastMin,
                coastMax
            );


        if (nextType != STRAIGHT
            && predictedTicks > 0)
        {
            uint16_t totalBrakeZone =
                coastLead
                + brakeLead;


            if (predictedTicks
                <= totalBrakeZone)
            {
                // Short straight

                Motor_brake();
            }
            else if (segmentTicks
                     + coastLead
                     >= predictedTicks)
            {
                // Coast

                Motor_setSpeed(
                    SPEED_RACE_TURN
                );
            }
            else if (segmentTicks
                     + coastLead
                     + brakeLead
                     >= predictedTicks)
            {
                // Brake

                Motor_brake();
            }
            else
            {
                Motor_setSpeed(
                    straightSpeed
                );
            }
        }
        else
        {
            Motor_setSpeed(
                straightSpeed
            );
        }
    }


    /* Turn */


    else
    {
        uint8_t nextIdx = Track_currentIndex() + 1;
        if (nextIdx >= Track_mapCount())
            nextIdx = 0;

        /* Accelerate before exit - only if next straight is long enough */
        if (Track_turnProgressReached(TURN_ACCEL_PERCENT)
            && nextType == STRAIGHT
            && Track_mapGet(nextIdx)->len > SHORT_STRAIGHT_SKIP_MAX_TICKS)
        {
            Motor_setSpeed(
                (SPEED_RACE_SHORT + SPEED_RACE_TURN) / 2
            );
        }
        else
        {
            Motor_setSpeed(
                SPEED_RACE_TURN
            );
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


void Sampling_timer_init(void)
{
    TA0CCR0 =
        (16000000UL
        / 8
        / SAMPLE_RATE_HZ)
        - 1;

    TA0CCTL0 =
        CCIE;

    TA0CTL =
        TASSEL_2
        | ID_3
        | MC_1
        | TACLR;
}


/* Sensor reset */

void SensorReset(void)
{
    SENSOR_POWER_OFF();


    __delay_cycles(
        1600000
    );


    SENSOR_POWER_DIRPORT |=
        SENSOR_POWER_PIN;

    SENSOR_POWER_ON();


    __delay_cycles(
        1600000
    );
}