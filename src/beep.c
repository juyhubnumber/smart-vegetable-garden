#include"beep.h"
void BEEP_Init(void)
{
//1.使能GPIO分组的时钟
__HAL_RCC_GPIOF_CLK_ENABLE();//PF分组
//2.初始化GPIO
GPIO_InitTypeDef GPIO_Init ={0};
GPIO_Init.Mode = GPIO_MODE_OUTPUT_PP;//推挽输出
GPIO_Init.Pin = GPIO_PIN_8;//PF8
GPIO_Init.Pull = GPIO_NOPULL;//无上下拉
GPIO_Init.Speed = GPIO_SPEED_FREQ_LOW;//低速2MHz
HAL_GPIO_Init(GPIOF, &GPIO_Init);
//3.操作GPIO
HAL_GPIO_WritePin(GPIOF,GPIO_PIN_8,GPIO_PIN_RESET);
}
