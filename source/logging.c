#include <msp430.h>
#include "include/logging.h"
#include "include/UART.h"


static int16_t logYaw[LOG_SIZE];
static uint8_t logCurrent[LOG_SIZE];

static volatile uint16_t logCount = 0;
static volatile uint8_t sampleFlag = 0;

static uint8_t logDivider = 0;


void Log_init(void)
{
    logCount = 0;
    sampleFlag = 0;
    logDivider = 0;

    TA1CCR0  = (16000000UL / 8 / SAMPLE_RATE_HZ) - 1;   // 2 MHz / 100
    TA1CCTL0 = CCIE;
    TA1CTL   = TASSEL__SMCLK | ID__8 | MC__UP | TACLR;
}


uint8_t Log_sampleReady(void)
{
    if (sampleFlag)
    {
        sampleFlag = 0;
        return 1;
    }

    return 0;
}


void Log_add(int16_t yaw, uint16_t current)
{
    uint16_t compressedCurrent;

    if (logDivider != 0)
    {
        logDivider++;

        if (logDivider >= LOG_RATE_DIV)
            logDivider = 0;

        return;
    }

    logDivider = 1;

    if (logCount >= LOG_SIZE)
        return;


    compressedCurrent =
        (current + 8) >> 4;

    if (compressedCurrent > 255)
        compressedCurrent = 255;


    logYaw[logCount] =
        yaw;

    logCurrent[logCount] =
        (uint8_t)compressedCurrent;

    logCount++;
}


void Log_send(void)
{
    uint16_t i;
    uint16_t n = Log_count();

    uint32_t timeMs;


    UART_send_string(
        "#LOG,time_ms,yaw,current_adc\r\n"
    );


    for (i = 0; i < n; i++)
    {
        timeMs =
            ((uint32_t)i
            * LOG_RATE_DIV
            * 1000UL)
            / SAMPLE_RATE_HZ;


        UART_send_int(
            timeMs
        );

        UART_send_string(",");


        UART_send_int(
            Log_getYaw(i)
        );

        UART_send_string(",");


        UART_send_int(
            Log_getCurrent(i)
        );

        UART_send_string("\r\n");
    }
}


uint8_t Log_isFull(void)
{
    return logCount >= LOG_SIZE;
}


uint16_t Log_count(void)
{
    return logCount;
}


int16_t Log_getYaw(uint16_t index)
{
    return logYaw[index];
}


uint16_t Log_getCurrent(uint16_t index)
{
    return ((uint16_t)logCurrent[index]) << 4;
}


void Log_reset(void)
{
    logCount = 0;
    logDivider = 0;
}


#pragma vector = TIMER1_A0_VECTOR
__interrupt void TA1_ISR(void)
{
    sampleFlag = 1;
}