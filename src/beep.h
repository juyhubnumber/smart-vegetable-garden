#ifndef __BEEP_H__
#define __BEEP_H__

#include "stm32f4xx_hal.h"

#define BEEP_ON     HAL_GPIO_WritePin(GPIOF, GPIO_PIN_8, GPIO_PIN_SET)
#define BEEP_OFF    HAL_GPIO_WritePin(GPIOF, GPIO_PIN_8, GPIO_PIN_RESET)
#define BEEP_Toggle HAL_GPIO_TogglePin(GPIOF, GPIO_PIN_8)

void BEEP_Init(void);

#endif
