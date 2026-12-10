#include "Data.h"
extern data_rc_t data_rc;
extern data_motor_t data_motor;
extern data_ins_t data_ins;
extern data_g2c_gimbal_t data_g2c_gimbal;
extern data_g2c_chassis_t data_g2c_chassis;
extern data_c2g_gimbal_t data_c2g_gimbal;
extern data_referee_t data_referee;

void Data_Task()
{
    while(1)
    {
        rc_read_data(&data_rc);
        referee_unpack_fifo_data();
        osDelay(10);
    }
}

void usart_printf(UART_HandleTypeDef *huart, const char *fmt, ...)
{
    static uint8_t tx_buf[256] = {0};
    static va_list ap;
    static uint16_t len;
    va_start(ap, fmt);
    len = vsnprintf((char*)tx_buf, sizeof(tx_buf), fmt, ap);
    va_end(ap);
    HAL_UART_Transmit_DMA(huart, tx_buf, len);
}