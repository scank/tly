#include <stdint.h>
#include "stm32f4xx.h"
#include "usart.h"
#include "delay.h"
#include "bsp_led.h"
#include "mmc5603.h"
#include "imu.h"
#include "timer.h"

// 模式选择需要在icm42688.h里选择宏定义ICM_USE_HARD_SPI/ICM_USE_I2C

// VCC--------5V或者3.3V都可以
// SPI1 模式接线
// PA4 ------------------------CS
// PA5 ------------------------SCLK
// PA6------------------------MISO
// PA7------------------------MOSI
//SPI2 模式接线 *****
// PA2------------------------CS
// PB13------------------------SCLK
// PB14------------------------MISO
// PB15------------------------MOSI
//IIC 模式接线
// PB10------------------------SCL
// PB11------------------------SDA
// AD0默认上拉可以不接


int main(void)
{
    int8_t imu_status;
    mmc5603_status_t mmc_status;

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    uart_init(115200);
    bsp_led_init();
    delay_init(84);
    printf("\r\nhello world\r\n");

    imu_status = IMU_Init();
    if (imu_status != IMU_OK)
    {
        printf("IMU init failed: %d\r\n", (int)imu_status);
        while (1)
        {
        }
    }

    mmc_status = MMC5603_Init();
    if (mmc_status == MMC5603_OK)
    {
        if (MMC5603_SetContinuousMode(1, 50) == MMC5603_OK)
        {
            IMU_SetMagnetometerEnabled(1);
            printf("MMC5603 ready, yaw EKF enabled\r\n");
        }
        else
        {
            IMU_SetMagnetometerEnabled(0);
            printf("MMC5603 continuous mode failed, six-axis yaw only\r\n");
        }
    }
    else
    {
        IMU_SetMagnetometerEnabled(0);
        printf("MMC5603 init failed: %d\r\n", (int)mmc_status);
    }

    /* TIM7 中断每 10 ms 执行一次 IMU_Update 和 IMU_PrintAngles。 */
    TIMER_Init();

    while (1)
    {
        TIMER_Task();
        delay_ms(1);
    }
}
