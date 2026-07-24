#include <stdint.h>
#include "stm32f4xx.h"
#include "usart.h"
#include "delay.h"
#include "bsp_led.h"
#include "mmc5603.h"
#include "imu.h"

#define MMC5603_PRINT_DIVIDER ((uint8_t)10)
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
    mmc5603_status_t mmc_status;
    mmc5603_mag_data_t magnetic_data;
    uint8_t mag_print_divider;

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    uart_init(115200);
    bsp_led_init();
    delay_init(84);
    printf("\r\nhello world\r\n");

    IMU_Init();

    mmc_status = MMC5603_Init();
    if (mmc_status == MMC5603_OK)
    {
        printf("MMC5603 ready\r\n");
    }
    else
    {
        printf("MMC5603 init failed: %d\r\n", (int)mmc_status);
    }

    mag_print_divider = 0;

    while (1)
    {
        IMU_Update();
        IMU_PrintAngles();
		
//        if (mmc_status == MMC5603_OK)
//        {
//            mag_print_divider++;
//            if (mag_print_divider >= MMC5603_PRINT_DIVIDER)
//            {
//                mag_print_divider = 0;
//                if (MMC5603_ReadMag(&magnetic_data) == MMC5603_OK)
//                {
//                    printf("MMC5603 X=%ld Y=%ld Z=%ld\r\n",
//                           (long)magnetic_data.x,
//                           (long)magnetic_data.y,
//                           (long)magnetic_data.z);
//                }
//            }
//        }

        delay_ms(10);
    }
}
