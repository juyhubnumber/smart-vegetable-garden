#ifndef __MAIN_H
#define __MAIN_H

#include "stm32f4xx_hal.h"

/* Peripheral handles defined in their own .c files */
extern UART_HandleTypeDef huart1;   /* USART1: PC/serial commands, PA9/PA10 */
extern UART_HandleTypeDef huart2;   /* USART2: GY39 sensor port A, PA2/PA3 (RX2/TX2 header) */
extern UART_HandleTypeDef huart3;   /* USART3: GY39 sensor port B, PB10/PB11 (TX3/RX3 socket) */

void Error_Handler(void);

#endif
