#include "my_main.h"

#include "usart.h"

uint8_t send_data = 0;

static uint8_t gpio_read()
{
   return (INA_A_0 << 0) |
        (INA_A_1 << 1) |
        (INA_A_2 << 2) |
        (INA_A_3 << 3) |
        (INA_A_4 << 4) |
        (INA_A_5 << 5) |
        (INA_A_6 << 6) |
        (INA_A_7 << 7) ;
}

void loop()
{
    send_data = gpio_read();
    HAL_UART_Transmit(&huart1,&send_data,1,10);
    HAL_Delay(2);
}