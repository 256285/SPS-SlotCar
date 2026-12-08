/*
 * LED.c
 *
 *  Created on: 24. 9. 2020
 *      Author: dosedel
 */

#include "include/LED.h"

void LED_init(void)
{
    P5DIR |= 0x30;  // P5.4 a P5.5 jako  output
    P4DIR |= 0xC0;  // P4.6 a P4.7 jako output

    //vypnuti LED
    LED_FL_OFF();
    LED_FR_OFF();
    LED_RL_OFF();
    LED_RR_OFF();

}

void RGB_LED_init(void)
{
    P8DIR |= BIT0;  // RED led jako output
    P7DIR |= BIT3;  // GREEN led jako output
    P7DIR |= BIT2;  // BLUE led jako output

    //vypnuti RGB LED
    RGB_BLUE_OFF();
    RGB_GREEN_OFF();
    RGB_RED_OFF();
}
