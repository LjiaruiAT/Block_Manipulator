#include "Task_Init.h"
#include "app.h"

/* 本板地址：Block_Manipulator = 0x01，GripFirstBlock = 0x02 */
#define RS485_SELF_ADDR     0x01u

TaskHandle_t Rs485_Task_Handle;

static void Rs485_Task(void *pvParameters);

void Task_Init()
{
    RS485_Init(RS485_ROLE_SLAVE, RS485_SELF_ADDR);

    xTaskCreate(Block_Manipulator,
                "Block_Manipulator",
                256,
                NULL,
                4,
                &Block_Manipulator_Handle);

    xTaskCreate(Rs485_Task,
                "Rs485_Task",
                256,
                NULL,
                3,
                &Rs485_Task_Handle);
}

/* RS485 接收任务：收一帧 -> 处理 -> 回一帧。
   优先级低于电机环，阻塞收发不会打断 2 ms 控制周期 */
static void Rs485_Task(void *pvParameters)
{
    uint8_t from;
    uint8_t cmd;
    uint8_t len;
    uint8_t req[RS485_MAX_PAYLOAD];
    uint8_t resp[1];

    (void)pvParameters;

    for (;;)
    {
        if (RS485_Recv(&from, &cmd, req, &len, 20) != 0) {
            continue;                       /* 超时是正常的，继续等 */
        }

        /* 广播帧或发给本机的帧才处理 */
        if ((from != RS485_SELF_ADDR) && (from != RS485_ADDR_BROADCAST)) {
            continue;
        }

        if ((cmd == 0x01) && (len >= 1u) && (req[0] <= (uint8_t)TURN_BACK_12)) {
            BR_get_score_state = (BR_get_score_state_t)req[0];
        }

        /* 回帧：当前状态 */
        resp[0] = (uint8_t)BR_get_score_state;
        (void)RS485_Send(RS485_ADDR_MASTER, cmd, resp, 1);
    }
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size)
{
    if (huart->Instance == USART1) {
        RS485_RxEventCallback(huart, size);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) {
        RS485_ErrorCallback(huart);
    }
}
