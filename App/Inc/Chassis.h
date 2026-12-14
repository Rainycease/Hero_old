#ifndef CHASSIS_H
#define CHASSIS_H

#define ecd_zero 60
#define follow_feedforward 3300.0f

#define PID_Vel_KP 10.0f
#define PID_Vel_KI 0.5f
#define PID_Vel_KD 0.0f
#define PID_Vel_I_MAX 3000.0f
#define PID_Vel_OUT_MAX 16384.0f

#define PID_Follow_KP 3.0f
#define PID_Follow_KI 10.0f
#define PID_Follow_KD 0.0f
#define PID_Follow_I_MAX 0.0f
#define PID_Follow_OUT_MAX 1500.0f

#define PID_Buffer_KP 1.0f
#define PID_Buffer_KI 0.1f
#define PID_Buffer_KD 0.0f
#define PID_Buffer_I_MAX 10.0f
#define PID_Buffer_OUT_MAX 0.0f

#include "main.h"
#include "remote_control.h"
#include "motor.h"
#include "INS.h"
#include "c2c.h"
#include "referee.h"
#include "UART_miniPC.h"
#include "Data.h"
#include "PID.h"

#include <math.h>

void Chassis_Task();
void Init();

#endif