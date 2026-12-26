#include "gy39.h"
#include "usart.h"

/*
 * GY-39 串口协议（9600 8N1，模块 S0/PinA=1 为串口模式，上电自动上报）
 *  光照帧:  5A 5A 15 04 [Lux:4B] SUM                          (9 字节)
 *  温湿压海拔: 5A 5A 45 0A [T:2B][P:4B][H:2B][Alt:2B] SUM      (15 字节)
 *  校验和 = 校验和之前所有字节累加的低 8 位
 */

uint8_t gy39_rx_byte;

/* 调试计数 */
volatile uint32_t gy39_rx_count  = 0;   /* USART2 收到的字节数 */
volatile uint32_t gy39_rx3_count = 0;   /* USART3 收到的字节数 */
volatile uint32_t gy39_light_cnt = 0;
volatile uint32_t gy39_bme_cnt   = 0;
volatile uint32_t gy39_err_cnt   = 0;

#define GY39_TIMEOUT_MS  3500U

/* 查询命令（与课程例程一致）：GY39 默认不主动上报，需要发指令才回一帧 */
static const uint8_t GY39_CMD_LIGHT[3] = {0xA5, 0x51, 0xF6};  /* 读光照强度 */
static const uint8_t GY39_CMD_BME[3]   = {0xA5, 0x52, 0xF7};  /* 读温度/气压/湿度/海拔 */

static GY39_Data_t gy39_data;
static uint32_t gy39_light_tick = 0;
static uint32_t gy39_bme_tick   = 0;
static uint8_t  gy39_buf[16];
static uint8_t  gy39_len  = 0;
static uint8_t  gy39_need = 0;

void GY39_Rx_Handler(UART_HandleTypeDef *huart)
{
    uint8_t b = gy39_rx_byte;
    uint8_t i;
    uint8_t sum;

    /* 记录字节来自哪个串口，便于确认模块实际接线位置 */
    if (huart->Instance == USART2)
    {
        gy39_rx_count++;
    }
    else if (huart->Instance == USART3)
    {
        gy39_rx3_count++;
    }

    if (gy39_len == 0)
    {
        if (b == 0x5A) gy39_buf[gy39_len++] = b;
    }
    else if (gy39_len == 1)
    {
        if (b == 0x5A) gy39_buf[gy39_len++] = b;
        else gy39_len = 0;
    }
    else if (gy39_len == 2)
    {
        if (b == 0x15 || b == 0x45 || b == 0x55)
        {
            gy39_buf[gy39_len++] = b;
        }
        else
        {
            gy39_len = 0;
            if (b == 0x5A) gy39_buf[gy39_len++] = b;
        }
    }
    else if (gy39_len == 3)
    {
        if ((gy39_buf[2] == 0x15 && b == 0x04) ||
            (gy39_buf[2] == 0x45 && b == 0x0A) ||
            (gy39_buf[2] == 0x55 && b == 0x01))
        {
            gy39_buf[gy39_len++] = b;
            gy39_need = (uint8_t)(gy39_len + b + 1);
        }
        else
        {
            gy39_len  = 0;
            gy39_need = 0;
            if (b == 0x5A) gy39_buf[gy39_len++] = b;
        }
    }
    else
    {
        gy39_buf[gy39_len++] = b;
        if (gy39_need != 0 && gy39_len >= gy39_need)
        {
            sum = 0;
            for (i = 0; i < (uint8_t)(gy39_need - 1); i++)
            {
                sum += gy39_buf[i];
            }

            if (sum == gy39_buf[gy39_need - 1])
            {
                if (gy39_buf[2] == 0x15)
                {
                    uint32_t raw = ((uint32_t)gy39_buf[4] << 24) | ((uint32_t)gy39_buf[5] << 16) |
                                   ((uint32_t)gy39_buf[6] << 8)  |  (uint32_t)gy39_buf[7];
                    gy39_data.light_x100 = raw;
                    gy39_data.light = (raw + 50U) / 100U;
                    gy39_light_tick = HAL_GetTick();
                    gy39_light_cnt++;
                }
                else if (gy39_buf[2] == 0x45)
                {
                    int16_t  t_raw   = (int16_t)(((uint16_t)gy39_buf[4] << 8) | gy39_buf[5]);
                    uint32_t p_raw   = ((uint32_t)gy39_buf[6] << 24) | ((uint32_t)gy39_buf[7] << 16) |
                                       ((uint32_t)gy39_buf[8] << 8)  |  (uint32_t)gy39_buf[9];
                    uint16_t h_raw   = (uint16_t)(((uint16_t)gy39_buf[10] << 8) | gy39_buf[11]);
                    int16_t  alt_raw = (int16_t)(((uint16_t)gy39_buf[12] << 8) | gy39_buf[13]);

                    gy39_data.temperature = (float)t_raw / 100.0f;
                    gy39_data.humidity    = (float)h_raw / 100.0f;
                    gy39_data.pressure    = p_raw / 100;
                    gy39_data.altitude    = (float)alt_raw;
                    gy39_bme_tick         = HAL_GetTick();
                    gy39_bme_cnt++;
                }
            }
            else
            {
                gy39_err_cnt++;
            }

            gy39_len  = 0;
            gy39_need = 0;
        }
        else if (gy39_len >= sizeof(gy39_buf))
        {
            gy39_len  = 0;
            gy39_need = 0;
        }
    }

    /* 用触发本次中断的串口重新挂接收中断，两个口独立工作 */
    HAL_UART_Receive_IT(huart, &gy39_rx_byte, 1);
}

/*
 * GY39_Query: 每次只查询一类数据，下一次查询另一类。
 * 避免连续发送两条命令时，模块尚未处理完第一条就收到第二条。
 */
void GY39_Query(void)
{
    static uint8_t query_bme = 0;
    const uint8_t *cmd;

    if (query_bme)
    {
        cmd = GY39_CMD_BME;
    }
    else
    {
        cmd = GY39_CMD_LIGHT;
    }
    query_bme ^= 1U;

    /* 两个串口都发：模块插在哪个口上，哪个口就会返回数据帧 */
    HAL_UART_Transmit(&huart2, (uint8_t *)cmd, 3, 100);
    HAL_UART_Transmit(&huart3, (uint8_t *)cmd, 3, 100);
}

/*
 * 返回 GY39_VALID_LIGHT / GY39_VALID_AIR 的组合。
 * 光照和温湿度分别判断，任何一类先收到都可以立即显示。
 */
uint8_t GY39_Read(GY39_Data_t *data)
{
    uint32_t now = HAL_GetTick();
    uint8_t valid = 0;

    if ((gy39_light_cnt != 0U) && ((now - gy39_light_tick) <= GY39_TIMEOUT_MS))
    {
        data->light = gy39_data.light;
        data->light_x100 = gy39_data.light_x100;
        valid |= GY39_VALID_LIGHT;
    }

    if ((gy39_bme_cnt != 0U) && ((now - gy39_bme_tick) <= GY39_TIMEOUT_MS))
    {
        data->temperature = gy39_data.temperature;
        data->humidity    = gy39_data.humidity;
        data->pressure    = gy39_data.pressure;
        data->altitude    = gy39_data.altitude;
        valid |= GY39_VALID_AIR;
    }

    return valid;
}

/* 兼容原接口：0 = 空气温湿度有效，1 = 暂无有效温湿度 */
uint8_t GY39_Parse(GY39_Data_t *data)
{
    return ((GY39_Read(data) & GY39_VALID_AIR) != 0U) ? 0U : 1U;
}
