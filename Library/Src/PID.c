#include "PID.h"
#include "math.h"


/**
  * @brief  PID计算
  * @param  pid  PID结构体地址
  * @param  Kp  P
  * @param  Ki  I
  * @param  Kd  D
  * @param  i_max  I最大值
  * @param  max_out  最大输出值
  */
void PID_init(pid_type_def* pid , float Kp , float Ki , float Kd , float i_max , float max_out)
{
    pid->Kp = Kp;
    pid->Ki = Ki;
    pid->Kd = Kd;
    pid->i_max = i_max;
    pid->out_max = max_out;
    pid->error = pid->last_error = 0.0f;
    pid->pout = pid->iout = pid->dout = 0.0f;
    pid->set  = pid->fdb  = pid->out  = 0.0f;
}

/**
  * @brief  PID计算
  * @param  pid  PID结构体地址
  * @param  ref  实际值
  * @param  set  预期值
  * @param  max  反馈最大值，如无限制则为0
  * @retval PID计算结果
  */
float PID_Calc(pid_type_def* pid , float ref , float set , int max)
{
    pid->fdb = ref;
    pid->set = set;
    pid->last_error = pid->error;
    pid->error = set - ref;

    if(max != 0)
    {
        if(pid->error >= (max >> 1))
        {
            pid->error -= max;
        }
        if(pid->error < -(max >> 1))
        {
            pid->error += max;
        }
    }
    
    pid->pout = pid->error * pid->Kp;
    pid->iout += pid->error * pid->Ki;
    pid->dout = (pid->error - pid->last_error) * pid->Kd;

    if(pid->iout >= pid->i_max)
    {
        pid->iout = pid->i_max;
    }
    if(pid->iout <= -pid->i_max)
    {
        pid->iout = -pid->i_max;
    }

    pid->out = pid->pout + pid->iout + pid->dout;
    
    if(pid->out >= pid->out_max)
    {
        pid->out = pid->out_max;
    }
    if(pid->out <= -pid->out_max)
    {
        pid->out = -pid->out_max;
    }
    return pid->out;
}
