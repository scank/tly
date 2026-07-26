#include "timer.h"
#include "stm32f4xx_conf.h"
#include "imu.h"

#define TIMER_COUNTER_HZ          ((uint32_t)1000000)
static volatile uint8_t timer_update_pending;
static uint16_t timer_print_counter;

/*
 * 功能：获取 TIM7 实际使用的定时器时钟。
 * 说明：APB1 分频器不为 1 时，STM32F4 会自动把定时器时钟加倍。
 */
static uint32_t timer_get_tim7_clock(void)
{
    RCC_ClocksTypeDef clocks;

    RCC_GetClocksFreq(&clocks);
    if ((RCC->CFGR & RCC_CFGR_PPRE1) == 0)
        return clocks.PCLK1_Frequency;

    return clocks.PCLK1_Frequency * 2U;
}

/*
 * 功能：配置 TIM7，以固定频率触发姿态更新中断。
 * 当前设置：100 Hz，与 ICM42688 的默认加速度计/陀螺仪 ODR 一致。
 * 注意：调用前应先设置 NVIC 优先级分组，并完成 IMU_Init()。
 */
void TIMER_Init(void)
{
    TIM_TimeBaseInitTypeDef time_base;
    NVIC_InitTypeDef nvic;
    uint32_t timer_clock;
    uint32_t prescaler_div;
    uint32_t period_div;

    timer_clock = timer_get_tim7_clock();
    prescaler_div = timer_clock / TIMER_COUNTER_HZ;
    if (prescaler_div == 0U)
        prescaler_div = 1U;
    period_div = TIMER_COUNTER_HZ / TIMER_IMU_UPDATE_HZ;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM7, ENABLE);

    TIM_TimeBaseStructInit(&time_base);
    time_base.TIM_Prescaler = (uint16_t)(prescaler_div - 1U);
    time_base.TIM_CounterMode = TIM_CounterMode_Up;
    time_base.TIM_Period = period_div - 1U;
    time_base.TIM_ClockDivision = TIM_CKD_DIV1;
    time_base.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM7, &time_base);

    TIM_SetCounter(TIM7, 0);
    TIM_ClearITPendingBit(TIM7, TIM_IT_Update);
    timer_update_pending = 0;
    timer_print_counter = 0;
    TIM_ITConfig(TIM7, TIM_IT_Update, ENABLE);

    nvic.NVIC_IRQChannel = TIM7_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 1;
    nvic.NVIC_IRQChannelSubPriority = 0;
    nvic.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nvic);

    TIM_Cmd(TIM7, ENABLE);
}

/*
 * TIM7 更新中断：每 10 ms 读取一次 ICM42688 并更新姿态。
 * IMU_PrintAngles() 内部有输出分频，所以不会每个定时器周期都打印。
 */
void TIM7_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM7, TIM_IT_Update) != RESET)
    {
        TIM_ClearITPendingBit(TIM7, TIM_IT_Update);
        if (timer_update_pending < 2U)
            timer_update_pending++;
    }
}

/* Run sensor I/O and serial output in the main context, not inside TIM7 IRQ. */
void TIMER_Task(void)
{
    if (timer_update_pending == 0U)
        return;

    timer_update_pending--;
    (void)IMU_Update();

    timer_print_counter++;
    if (timer_print_counter >=
        (uint16_t)(TIMER_IMU_UPDATE_HZ * TIMER_IMU_PRINT_PERIOD_S))
    {
        timer_print_counter = 0;
        IMU_PrintAngles();
    }
}
