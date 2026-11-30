#ifndef LOGGING_H_
#define LOGGING_H_

#include <stdint.h>

#define SAMPLE_RATE_HZ   100
#define LOG_RATE_DIV     2       // logovací perioda = 20 ms
#define LOG_SIZE         2500

void     Log_init(void);
uint8_t  Log_sampleReady(void);

void     Log_add(int16_t yaw, uint16_t current);

uint8_t  Log_isFull(void);
uint16_t Log_count(void);

int16_t  Log_getYaw(uint16_t index);
uint16_t Log_getCurrent(uint16_t index);

void     Log_reset(void);
void     Log_send(void);

#endif /* LOGGING_H_ */