#ifndef __GY39_H
#define __GY39_H
#include "main.h"

#define GY39_VALID_LIGHT  0x01U
#define GY39_VALID_AIR    0x02U

typedef struct {
    float temperature;
    float humidity;
    uint32_t light;       /* 光照，单位 lux（四舍五入到整数） */
    uint32_t light_x100;  /* 原始光照值，实际 lux = light_x100 / 100 */
    uint32_t pressure;
    float altitude;
} GY39_Data_t;

extern uint8_t gy39_rx_byte;

extern volatile uint32_t gy39_rx_count;
extern volatile uint32_t gy39_rx3_count;
extern volatile uint32_t gy39_light_cnt;
extern volatile uint32_t gy39_bme_cnt;
extern volatile uint32_t gy39_err_cnt;

void GY39_Rx_Handler(UART_HandleTypeDef *huart);
void GY39_Query(void);
uint8_t GY39_Read(GY39_Data_t *data);
uint8_t GY39_Parse(GY39_Data_t *data);

#endif
