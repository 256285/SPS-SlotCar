/*
 * ADC.c
 *
 *  Created on: 24. 9. 2020
 *      Author: dosedel
 */

#include "include/ADC.h"

#define CURRENT_ADC_SAMPLES  4       // počet vzorků pro průměrování proudu


void ADC_init(void)
{
    P6SEL |= 0xF8;      // P6.3 - P6.7 as ADC

    ADC12CTL0 = ADC12ON
              + ADC12MSC
              + ADC12SHT0_2;

    ADC12CTL1 = ADC12SHP
              + ADC12CONSEQ_1
              + ADC12CSTARTADD_3;

    ADC12MCTL3 = ADC12INCH_3;                 // A3 = proud motoru
    ADC12MCTL4 = ADC12INCH_4;
    ADC12MCTL5 = ADC12INCH_5;
    ADC12MCTL6 = ADC12INCH_6;
    ADC12MCTL7 = ADC12INCH_7 + ADC12EOS;

    ADC12IE = 0;
    ADC12CTL0 |= ADC12ENC;
}


uint16_t ADC_readCurrent(void)
{
    uint8_t i;
    uint32_t sum = 0;

    for (i = 0; i < CURRENT_ADC_SAMPLES; i++)
    {
        ADC12CTL0 |= ADC12SC;

        while (ADC12CTL1 & ADC12BUSY);

        sum += ADC12MEM3;
    }

    return (uint16_t)(sum / CURRENT_ADC_SAMPLES);
}