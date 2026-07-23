#include <stdlib.h>
#include <string.h>
#include "stm32f4xx.h"
#include "usart.h"
#include "delay.h"
#include "bsp_led.h"

int main(void)
{
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    uart_init(9600);
    bsp_led_init();
    delay_init(84);
    printf("\r\nhello world\r\n");

    while (1) {
        
    }
}

