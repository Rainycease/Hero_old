#ifndef CHASSIS_H
#define CHASSIS_H

/* 0x205 编码器与云台前向对齐，遥控器 X 横向、Y 纵向。 */
#define CHASSIS_ECD_ZERO          60
#define CHASSIS_FOLLOW_DEAD_ECD   12
#define CHASSIS_RC_DEAD           2.0f
#define CHASSIS_XY_SLEW           3.0f   /* 归一化单位/s */
#define CHASSIS_FOLLOW_KP         0.0006f
#define CHASSIS_FOLLOW_MAX        0.30f
#define CHASSIS_FOLLOW_FF         0.66f
#define CHASSIS_SPIN              0.50f  /* 有符号的混控权重 */
#define CHASSIS_MOTOR_TIMEOUT_MS  50U

void Chassis_Task(void const *argument);

#endif
