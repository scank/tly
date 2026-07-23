#include <stdlib.h>
#include <string.h>
#include "stm32f4xx.h"
#include "usart.h"
#include "delay.h"
#include "bsp_led.h"
#include "mmc5603.h"

int main(void)
{
    mmc5603_status_t mmc_status;
    mmc5603_mag_data_t magnetic_data;

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    uart_init(9600);
    bsp_led_init();
    delay_init(84);
    //printf("\r\nhello world\r\n");

    mmc_status = MMC5603_Init();
    if (mmc_status == MMC5603_OK) {
        printf("MMC5603 ready\r\n");
    } else {
        printf("MMC5603 init failed: %d\r\n", (int)mmc_status);
    }

    while (1) {
        if (mmc_status == MMC5603_OK &&
            MMC5603_ReadMag(&magnetic_data) == MMC5603_OK) {
            printf("MMC5603 X=%ld Y=%ld Z=%ld\r\n",
                   (long)magnetic_data.x,
                   (long)magnetic_data.y,
                   (long)magnetic_data.z);
        }
        delay_ms(100);
    }
}

