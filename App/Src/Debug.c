#include "Debug.h"
#include "cmsis_os.h"
#include "motor.h"
#include "PID.h"
#include "Data.h"

extern data_motor_t data_motor;
extern data_rc_t    data_rc;
extern pid_type_def chassis_pid_vel[4];

UART_HandleTypeDef huart2;
static DMA_HandleTypeDef hdma_usart2_tx;

/* JustFloat 帧：DEBUG_CH_NUM 个小端 float + 0x00 0x00 0x80 0x7F 帧尾 */
typedef struct
{
    float   ch[DEBUG_CH_NUM];
    uint8_t tail[4];
} debug_frame_t;

static debug_frame_t    dbg_frame;
static volatile uint8_t dbg_busy = 0;

static void Debug_Task(void const *argument);
osThreadDef(DebugTask, Debug_Task, osPriorityLow, 0, 256);

/**
  * @brief USART2 初始化。不走 CubeMX 的 usart.c，全部在此自包含，
  *        这样重新生成工程也不会被覆盖。
  */
static void Debug_Uart_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_USART2_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();

    /* PA2 -> USART2_TX, PA3 -> USART2_RX */
    GPIO_InitStruct.Pin = GPIO_PIN_2 | GPIO_PIN_3;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF7_USART2;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* USART2_TX 走 DMA1_Stream6 / Channel4（DMA1_Stream1 已被 USART3_RX 占用） */
    hdma_usart2_tx.Instance = DMA1_Stream6;
    hdma_usart2_tx.Init.Channel = DMA_CHANNEL_4;
    hdma_usart2_tx.Init.Direction = DMA_MEMORY_TO_PERIPH;
    hdma_usart2_tx.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_usart2_tx.Init.MemInc = DMA_MINC_ENABLE;
    hdma_usart2_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_usart2_tx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    hdma_usart2_tx.Init.Mode = DMA_NORMAL;
    hdma_usart2_tx.Init.Priority = DMA_PRIORITY_LOW;
    hdma_usart2_tx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&hdma_usart2_tx) != HAL_OK)
    {
        Error_Handler();
    }
    __HAL_LINKDMA(&huart2, hdmatx, hdma_usart2_tx);

    HAL_NVIC_SetPriority(DMA1_Stream6_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(DMA1_Stream6_IRQn);

    huart2.Instance = USART2;
    huart2.Init.BaudRate = DEBUG_UART_BAUDRATE;
    huart2.Init.WordLength = UART_WORDLENGTH_8B;
    huart2.Init.StopBits = UART_STOPBITS_1;
    huart2.Init.Parity = UART_PARITY_NONE;
    huart2.Init.Mode = UART_MODE_TX_RX;
    huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart2.Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(&huart2) != HAL_OK)
    {
        Error_Handler();
    }

    dbg_frame.tail[0] = 0x00;
    dbg_frame.tail[1] = 0x00;
    dbg_frame.tail[2] = 0x80;
    dbg_frame.tail[3] = 0x7F;   /* 0x7F800000 = +inf，JustFloat 帧尾 */
}

void Debug_Init(void)
{
    Debug_Uart_Init();
    osThreadCreate(osThread(DebugTask), NULL);
}

/**
  * @brief 100Hz 打包电机反馈，DMA 非阻塞发送。
  *        dbg_busy 必须自己维护：上一帧没发完时 HAL_UART_Transmit_DMA 会直接
  *        返回 HAL_BUSY，若不管会把正在被 DMA 读取的缓冲区改掉。
  */
static void Debug_Task(void const *argument)
{
    (void)argument;

    for (;;)
    {
        if (!dbg_busy)
        {
            /* 通道映射：改这里即可，通道数要和 DEBUG_CH_NUM 一致 */
            dbg_frame.ch[0] = chassis_pid_vel[0].set;                                   /* M1 目标转速 */
            dbg_frame.ch[1] = chassis_pid_vel[0].fdb;                                   /* M1 实际转速 */
            dbg_frame.ch[2] = chassis_pid_vel[0].out;                                   /* M1 PID 输出 */
            dbg_frame.ch[3] = (float)data_motor.Chassis_motor_measure[0].given_current; /* M1 实际电流 */
            dbg_frame.ch[4] = (float)data_motor.Chassis_motor_measure[1].speed_rpm;     /* M2 实际转速 */
            dbg_frame.ch[5] = (float)data_motor.Chassis_motor_measure[2].speed_rpm;     /* M3 实际转速 */
            dbg_frame.ch[6] = (float)data_motor.Chassis_motor_measure[3].speed_rpm;     /* M4 实际转速 */
            dbg_frame.ch[7] = (float)data_rc.speed_x;                                   /* 摇杆纵向目标 */

            if (HAL_UART_Transmit_DMA(&huart2, (uint8_t *)&dbg_frame, sizeof(dbg_frame)) == HAL_OK)
            {
                dbg_busy = 1;
            }
        }
        osDelay(DEBUG_SAMPLE_MS);
    }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        dbg_busy = 0;
    }
}

void DMA1_Stream6_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&hdma_usart2_tx);
}
