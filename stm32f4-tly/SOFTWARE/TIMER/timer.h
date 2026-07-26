#ifndef __TIMER_H
#define __TIMER_H

#include <stdint.h>

/* 定时器中断频率与 ICM42688 当前 100 Hz 输出数据率保持一致。 */
#define TIMER_IMU_UPDATE_HZ       ((uint32_t)100)
#define TIMER_IMU_PRINT_PERIOD_S  ((uint16_t)10)

/* 初始化 TIM7，并开启周期性 IMU 更新中断。 */
void TIMER_Init(void);

/* 在主循环中执行传感器读取和串口输出，避免在 TIM7 中断中阻塞。 */
void TIMER_Task(void);

#endif /* __TIMER_H */
