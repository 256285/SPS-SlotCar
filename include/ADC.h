/*
 * ADC.h
 *
 *  Created on: 24. 9. 2020
 *      Author: dosedel
 */

#ifndef ADC_H_
#define ADC_H_


#include "stdint.h"
#include <msp430.h>


// functions prototypes
void ADC_init(void);
uint16_t ADC_readCurrent(void);


#endif /* ADC_H_ */