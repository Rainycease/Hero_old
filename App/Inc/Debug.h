#ifndef DEBUG_H
#define DEBUG_H

#include "main.h"

/* 调试串口：USART2 (PA2 = TX, PA3 = RX) */
#define DEBUG_UART_BAUDRATE 115200u

/* 上报周期(ms)，与底盘/云台控制周期 10ms 对齐 */
#define DEBUG_SAMPLE_MS 10u

/* VOFA+ JustFloat 通道数，改这里要同步改 Debug.c 里的通道映射 */
#define DEBUG_CH_NUM 8u

void Debug_Init(void);

#endif
