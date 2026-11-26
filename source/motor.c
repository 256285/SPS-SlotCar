/*
 * motor.c
 *
 *  Created on: 29. 9. 2020
 *      Author: dosedel
 */


#include "include/motor.h"
#include "include/LED.h"

/*
 * Motor_init - nastaví piny H můstku a spustí PWM na ENABLE (P8.4 = TA0.4)
 * Po inicializaci motor stojí (střída 0 %), nastaven smer forward.
 */
void Motor_init(void)
{
    P10DIR |= 0x06;                  // MODE1 (P10.2) a PHASE (P10.1) jako výstupy
    P8DIR  |= BIT4;                  // ENABLE (P8.4) jako výstup
    P8SEL  |= BIT4;                  // P8.4 = výstup časovače TA0.4 (PWM)

    TA0CCR0  = MOTOR_PWM_PERIOD - 1; // perioda PWM
    TA0CCR4  = 0;                    // střída 0 % = motor stojí
    TA0CCTL4 = OUTMOD_7;             // reset/set: výstup HIGH od začátku periody do CCR4
    TA0CTL   = TASSEL__SMCLK | MC__UP | TACLR;   // SMCLK (16 MHz), up mode

    H_PHASE_FW();                    //nastavi smer na forward
}

/*
 * Motor_setSpeed - nastaví střídu PWM na ENABLE
 * percent - 0 = stop, 1 - 100 = rozsah původního PWM 60 - 100 %
 */
void Motor_brake(void)
{
    LED_RL_ON();
    LED_RR_ON();
    TA0CCR4 = 0;        // bez pohonu
    H_MODE1_ON();       // aktivní brzda DRV8801
}

void Motor_setSpeed(uint8_t percent)
{
    uint16_t scaled;
    LED_RL_OFF();
    LED_RR_OFF();
    H_MODE1_OFF();      // vždy pustit brzdu

    if (percent > 100)
        percent = 100;

    if (percent == 0)
    {
        TA0CCR4 = 0;
        return;
    }

    scaled = 600 + (uint16_t)percent * 4;

    TA0CCR4 = ((uint32_t)scaled * MOTOR_PWM_PERIOD) / 1000UL;
}