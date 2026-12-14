#ifndef GIMBAL_H
#define GIMBAL_H

#define PID_Vel_KP 320.0f
#define PID_Vel_KI 5.0f
#define PID_Vel_KD 0.0f
#define PID_Vel_I_MAX 5000.0f
#define PID_Vel_OUT_MAX 20000.0f

#define PID_Pos_KP 5.0f
#define PID_Pos_KI 1.0f
#define PID_Pos_KD 0.0f
#define PID_Pos_I_MAX 0.0f
#define PID_Pos_OUT_MAX 300.0f

#include "main.h"
#include "remote_control.h"
#include "motor.h"
#include "INS.h"
#include "c2c.h"
#include "referee.h"
#include "UART_miniPC.h"
#include "Data.h"
#include "PID.h"

void Gimbal_Task(void);
void Init();

#endif