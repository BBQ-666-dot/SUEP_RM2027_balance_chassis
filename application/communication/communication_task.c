/**
  * @brief      板间 UART 通信任务
  * @note       USART6（C 板 3pin UART1）只用于云台板间通信；
  *             USART1（C 板 4pin UART2）已改为裁判系统专用。
  *             VOFA 任务已删除。
  */
#include "communication_task.h"

#include "communication.h"
#include "cmsis_os.h"

#if INCLUDE_uxTaskGetStackHighWaterMark
uint32_t communication_high_water;
#endif

// 任务启动后等待一段时间，让其他外设/任务完成初始化
#define BOARD_UART_TASK_INIT_TIME_MS 100U
// 板间 UART 轮询周期，2ms 足够覆盖 10ms/16ms 的云台数据包
#define BOARD_UART_TASK_PERIOD_MS 2U

void communication_task(void const *pvParameters)
{
    (void)pvParameters;

    // 初始化 USART6：接收云台发来的 Rc/Gimbal 数据
    Usart6Init();

    vTaskDelay(pdMS_TO_TICKS(BOARD_UART_TASK_INIT_TIME_MS));

    while (1) {
        // 解析 USART6 接收到的数据包；底盘不再发送 Rc
        Uart2TaskLoop();

        vTaskDelay(pdMS_TO_TICKS(BOARD_UART_TASK_PERIOD_MS));

#if INCLUDE_uxTaskGetStackHighWaterMark
        communication_high_water = uxTaskGetStackHighWaterMark(NULL);
#endif
    }
}
