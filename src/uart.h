#ifndef __UART_H__
#define __UART_H__

#include "stm32f4xx_hal.h"

/* 串口1句柄，供中断服务函数与发送函数使用 */
extern UART_HandleTypeDef huart1;

/* 接收到的字符 */
extern uint8_t uart_rx_data;
/* 接收完成标志：1 表示收到一个字符，主循环处理完清零 */
extern uint8_t uart_rx_lag;

void UART1_Init(void);
void UART1_SendChar(uint8_t ch);
void UART1_SendString(char *str);

#endif
