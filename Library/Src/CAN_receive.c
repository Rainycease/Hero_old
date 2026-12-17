#include "CAN_receive.h"
#include "c2c.h"

extern data_motor_t data_motor;
extern data_g2c_gimbal_t data_g2c_gimbal;
extern data_g2c_chassis_t data_g2c_chassis;
extern data_c2g_gimbal_t data_c2g_gimbal;
extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;


void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef rx_header;
    uint8_t rx_data[8];

    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data) != HAL_OK ||
        rx_header.IDE != CAN_ID_STD || rx_header.RTR != CAN_RTR_DATA ||
        rx_header.DLC != 8U) return;
    if(hcan == &hcan1)
    {
        switch (rx_header.StdId)
        {
            case Chassis_M1_ID:
                DJ_motor_fbdata(&data_motor.Chassis_motor_measure[0], rx_data);
                break;
            case Chassis_M2_ID:
                DJ_motor_fbdata(&data_motor.Chassis_motor_measure[1], rx_data);
                break;
            case Chassis_M3_ID:
                DJ_motor_fbdata(&data_motor.Chassis_motor_measure[2], rx_data);
                break;
            case Chassis_M4_ID:
                DJ_motor_fbdata(&data_motor.Chassis_motor_measure[3], rx_data);
                break;
            case Yaw_ID:
                DJ_motor_fbdata(&data_motor.Yaw_motor_measure[0], rx_data);
                break;
            default:
                break;
        }
    }
    else if(hcan == &hcan2)
    {
        switch (rx_header.StdId)
        {
            default:
                break;
        }
    }
}