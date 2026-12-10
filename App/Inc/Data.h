#ifndef DATA_H
#define DATA_H

#include "main.h"
#include "remote_control.h"
#include "motor.h"
#include "INS.h"
#include "c2c.h"
#include "referee.h"
#include "UART_miniPC.h"


void Data_Task();
void usart_printf(UART_HandleTypeDef *huart, const char *fmt, ...);

#endif