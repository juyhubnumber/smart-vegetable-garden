#include "led.h"
void LED_Init(void)
{
    GPIO_InitTypeDef GPIO_Init = {0};
    __HAL_RCC_GPIOF_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();  

    GPIO_Init.Mode  = GPIO_MODE_OUTPUT_PP;    
    GPIO_Init.Pull  = GPIO_NOPULL;            
    GPIO_Init.Speed = GPIO_SPEED_FREQ_LOW;    

    GPIO_Init.Pin = LED1_PIN | LED2_PIN;
    HAL_GPIO_Init(LED1_PORT, &GPIO_Init);

    GPIO_Init.Pin = LED3_PIN | LED4_PIN;
    HAL_GPIO_Init(LED3_PORT, &GPIO_Init);

    HAL_GPIO_WritePin(LED1_PORT, LED1_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(LED2_PORT, LED2_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(LED3_PORT, LED3_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(LED4_PORT, LED4_PIN, GPIO_PIN_SET);
}
