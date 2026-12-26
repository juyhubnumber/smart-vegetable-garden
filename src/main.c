#include "main.h"
#include "led.h"
#include "beep.h"
#include "uart.h"
#include "usart.h"
#include "oled.h"
#include "gy39.h"
#include "delay.h"

/* ---------------- 参数配置 ---------------- */
#define SENSOR_PERIOD_MS  1000    /* 传感器刷新周期 (ms) */
#define TEMP_HIGH         25.0f   /* 高温报警阈值 (C) */
#define TEMP_LOW          15.0f   /* 低温报警阈值 (C) */
#define LIGHT_LOW         50.0f   /* 光照不足阈值 (lux) */

/* ---------------- 按键配置 ----------------
 * 默认按常见布局填写，若按键无反应，对照板上丝印修改下面 4 组宏
 * 按下为低电平（下拉到 GND），任意一个按键按下都切换页面
 */
#define KEY1_PORT GPIOE
#define KEY1_PIN  GPIO_PIN_4
#define KEY2_PORT GPIOE
#define KEY2_PIN  GPIO_PIN_3
#define KEY3_PORT GPIOE
#define KEY3_PIN  GPIO_PIN_2
#define KEY4_PORT GPIOA
#define KEY4_PIN  GPIO_PIN_0

/* ---------------- 滑动平均滤波参数 ----------------
 * FILT_N    : 参与平均的样本数
 * OUT_xxx   : 异常剔除门限，新样本偏离当前均值超过该值即丢弃
 */
#define FILT_N     8
#define OUT_TEMP   5.0f    /* 温度跳变门限 (C) */
#define OUT_HUMI   15.0f   /* 湿度跳变门限 (%) */
#define OUT_LIGHT  3000.0f /* 光照跳变门限 (lux) */
#define OUT_PRES   5.0f    /* 气压跳变门限 (hPa) */

/* 趋势判断：每 10s 与参考值比较一次，超过死区才判定上升/下降 */
#define TREND_PERIOD_MS  10000U
#define TREND_DEAD_T     0.3f
#define TREND_DEAD_H     3.0f
#define TREND_DEAD_L     30.0f

/* ---------------- 滤波器 ---------------- */
typedef struct
{
    float    buf[FILT_N];
    float    avg;
    uint8_t  idx;
    uint8_t  cnt;
    uint32_t rej;       /* 被剔除的异常样本数 */
} Filter_t;

static void Filter_Reset(Filter_t *f)
{
    uint8_t i;

    for (i = 0; i < FILT_N; i++) { f->buf[i] = 0.0f; }
    f->avg = 0.0f;
    f->idx = 0;
    f->cnt = 0;
    f->rej = 0;
}

/*
 * Filter_Push: 滑动平均 + 异常剔除
 * 缓冲已满时，新样本与均值偏差超过 max_jump 视为毛刺，直接丢弃
 */
static float Filter_Push(Filter_t *f, float v, float max_jump)
{
    uint8_t i;
    float sum = 0.0f;

    if ((f->cnt == FILT_N) &&
        ((v - f->avg > max_jump) || (f->avg - v > max_jump)))
    {
        f->rej++;
        return f->avg;
    }

    f->buf[f->idx] = v;
    f->idx = (uint8_t)((f->idx + 1U) % FILT_N);
    if (f->cnt < FILT_N) { f->cnt++; }
    for (i = 0; i < f->cnt; i++) { sum += f->buf[i]; }
    f->avg = sum / (float)f->cnt;
    return f->avg;
}

/* ---------------- 运行数据 ---------------- */
static Filter_t ft_t;   /* 温度 */
static Filter_t ft_h;   /* 湿度 */
static Filter_t ft_l;   /* 光照 lux */
static Filter_t ft_p;   /* 气压 hPa */

static uint8_t  air_ok   = 0;
static uint8_t  light_ok = 0;
static float    cur_t    = 0.0f;
static float    cur_h    = 0.0f;
static float    cur_l    = 0.0f;
static float    cur_p    = 0.0f;

/* 极值统计（开机以来） */
static uint8_t  ext_has  = 0;
static float    ext_tmin, ext_tmax;
static float    ext_hmin, ext_hmax;
static float    ext_lmin, ext_lmax;

/* 趋势 '^' 上升 / 'v' 下降 / '-' 平稳 */
static char trend_t = '-';
static char trend_h = '-';
static char trend_l = '-';
static float trend_ref_t, trend_ref_h, trend_ref_l;
static uint32_t trend_tick = 0;

/* 联动状态 */
static uint8_t lamp_on = 0;   /* LED2 补光灯：光照不足 */
static uint8_t fan_on  = 0;   /* LED3 通风提示：高温 */
static uint8_t heat_on = 0;   /* LED4 加热提示：低温 */
static uint8_t alarm   = 0;   /* 1 = 蜂鸣器 + LED1 闪烁 */

/* 页面状态机：0 实时数据 1 极值统计 2 联动控制 */
static uint8_t page = 0;

static void SystemClock_Config(void);
static void Error_Handler(void);

/* ---------------- 按键 ---------------- */
static void Key_Init(void)
{
    GPIO_InitTypeDef g;

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();

    g.Pin       = KEY1_PIN | KEY2_PIN | KEY3_PIN;
    g.Mode      = GPIO_MODE_INPUT;
    g.Pull      = GPIO_PULLUP;
    g.Speed     = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOE, &g);

    g.Pin = KEY4_PIN;
    HAL_GPIO_Init(GPIOA, &g);
}

static uint8_t Key_Level(uint8_t idx)
{
    switch (idx)
    {
    case 0:  return (uint8_t)HAL_GPIO_ReadPin(KEY1_PORT, KEY1_PIN);
    case 1:  return (uint8_t)HAL_GPIO_ReadPin(KEY2_PORT, KEY2_PIN);
    case 2:  return (uint8_t)HAL_GPIO_ReadPin(KEY3_PORT, KEY3_PIN);
    default: return (uint8_t)HAL_GPIO_ReadPin(KEY4_PORT, KEY4_PIN);
    }
}

/*
 * Key_Scan: 检测下降沿（松开->按下），返回键号 1..4，无按键返回 0
 * 200ms 事件锁存防连击
 */
static uint8_t Key_Scan(void)
{
    static uint8_t last[4] = {1, 1, 1, 1};
    static uint32_t last_evt = 0;
    uint8_t i;
    uint8_t k = 0;

    for (i = 0; i < 4; i++)
    {
        uint8_t now = Key_Level(i);
        if ((last[i] != 0U) && (now == 0U) &&
            ((HAL_GetTick() - last_evt) > 200U))
        {
            k = (uint8_t)(i + 1U);
            last_evt = HAL_GetTick();
        }
        last[i] = now;
    }
    return k;
}

/*
 * Trend_Char: 与参考值比较，超过死区才返回方向
 */
static char Trend_Char(float cur, float ref, float dead)
{
    if ((cur - ref) > dead) { return '^'; }
    if ((ref - cur) > dead) { return 'v'; }
    return '-';
}

/* ---------------- 联动控制输出 ---------------- */
static void Control_Apply(void)
{
    uint8_t new_alarm = 0;

    lamp_on = (uint8_t)(light_ok && (cur_l < LIGHT_LOW));
    fan_on  = (uint8_t)(air_ok   && (cur_t > TEMP_HIGH));
    heat_on = (uint8_t)(air_ok   && (cur_t < TEMP_LOW));

    if (fan_on || heat_on || lamp_on) { new_alarm = 1; }

    if (lamp_on) { LED2_ON;  } else { LED2_OFF; }
    if (fan_on)  { LED3_ON;  } else { LED3_OFF; }
    if (heat_on) { LED4_ON;  } else { LED4_OFF; }

    if (new_alarm != 0U && alarm == 0U)
    {
        BEEP_ON;    /* 新报警立即响，主循环里闪烁 LED1 */
    }
    else if (new_alarm == 0U && alarm != 0U)
    {
        BEEP_OFF;
        LED1_OFF;
    }
    alarm = new_alarm;
}

/* ---------------- 传感器采样 + 数据处理 ---------------- */
static void Sensor_Update(void)
{
    GY39_Data_t gy = {0};
    uint8_t gy_valid;
    uint32_t now = HAL_GetTick();

    gy_valid = GY39_Read(&gy);
    air_ok   = ((gy_valid & GY39_VALID_AIR)   != 0U) ? 1U : 0U;
    light_ok = ((gy_valid & GY39_VALID_LIGHT) != 0U) ? 1U : 0U;

    if (air_ok != 0U)
    {
        cur_t = Filter_Push(&ft_t, gy.temperature, OUT_TEMP);
        cur_h = Filter_Push(&ft_h, gy.humidity,    OUT_HUMI);
        cur_p = Filter_Push(&ft_p, (float)gy.pressure, OUT_PRES);
    }
    if (light_ok != 0U)
    {
        cur_l = Filter_Push(&ft_l, (float)gy.light_x100 / 100.0f, OUT_LIGHT);
    }

    /* 极值统计（基于滤波后的值） */
    if ((air_ok != 0U) || (light_ok != 0U))
    {
        if (ext_has == 0U)
        {
            ext_has  = 1;
            ext_tmin = ext_tmax = cur_t;
            ext_hmin = ext_hmax = cur_h;
            ext_lmin = ext_lmax = cur_l;
            trend_ref_t = cur_t;
            trend_ref_h = cur_h;
            trend_ref_l = cur_l;
        }
        else
        {
            if (air_ok != 0U)
            {
                if (cur_t < ext_tmin) { ext_tmin = cur_t; }
                if (cur_t > ext_tmax) { ext_tmax = cur_t; }
                if (cur_h < ext_hmin) { ext_hmin = cur_h; }
                if (cur_h > ext_hmax) { ext_hmax = cur_h; }
            }
            if (light_ok != 0U)
            {
                if (cur_l < ext_lmin) { ext_lmin = cur_l; }
                if (cur_l > ext_lmax) { ext_lmax = cur_l; }
            }
        }
    }

    /* 每 10s 更新一次趋势方向 */
    if (ext_has != 0U && (now - trend_tick) >= TREND_PERIOD_MS)
    {
        trend_tick = now;
        trend_t = Trend_Char(cur_t, trend_ref_t, TREND_DEAD_T);
        trend_h = Trend_Char(cur_h, trend_ref_h, TREND_DEAD_H);
        trend_l = Trend_Char(cur_l, trend_ref_l, TREND_DEAD_L);
        trend_ref_t = cur_t;
        trend_ref_h = cur_h;
        trend_ref_l = cur_l;
    }

    Control_Apply();
}

/* ---------------- OLED 页面绘制 ---------------- */
static void Page_Render(void)
{
    int32_t t10, h10;
    uint32_t t_abs;

    t10   = (int32_t)(cur_t * 10.0f + (cur_t >= 0.0f ? 0.5f : -0.5f));
    h10   = (int32_t)(cur_h * 10.0f + 0.5f);
    t_abs = (uint32_t)((t10 < 0) ? -t10 : t10);

    OLED_Clear();

    if (page == 0)
    {
        /* 第 1 页：实时数据 */
        OLED_ShowChinese(0, 0, "\xE7\xA9\xBA\xE6\xB0\x94");   /* 空气 */
        if (air_ok != 0U)
        {
            OLED_Printf(32, 0, OLED_8X16, "%s%d.%dC %d.%d%%",
                        (t10 < 0) ? "-" : "",
                        (int)(t_abs / 10U), (int)(t_abs % 10U),
                        (int)(h10 / 10), (int)(h10 % 10));
        }
        else
        {
            OLED_ShowString(32, 0, "--.-C --.-%", OLED_8X16);
        }
        OLED_ShowChar(120, 0, trend_t, OLED_8X16);

        OLED_ShowChinese(0, 16, "\xE5\x85\x89\xE7\x85\xA7");   /* 光照 */
        if (light_ok != 0U)
        {
            OLED_Printf(32, 16, OLED_8X16, "%lu.%02lulux",
                        (unsigned long)(cur_l),
                        (unsigned long)((cur_l * 100.0f)) % 100U);
        }
        else
        {
            OLED_ShowString(32, 16, "--.--lux", OLED_8X16);
        }
        OLED_ShowChar(120, 16, trend_l, OLED_8X16);

        OLED_ShowString(0, 32, "P=", OLED_8X16);
        if (air_ok != 0U)
        {
            OLED_Printf(16, 32, OLED_8X16, "%lu.%02luhPa",
                        (unsigned long)(cur_p),
                        (unsigned long)((cur_p * 100.0f)) % 100U);
        }
        else
        {
            OLED_ShowString(16, 32, "---.--hPa", OLED_8X16);
        }

        if (fan_on != 0U)
        {
            OLED_ShowChinese(32, 48, "\xE9\xAB\x98\xE6\xB8\xA9\xE6\x8A\xA5\xE8\xAD\xA6");   /* 高温报警 */
        }
        else if (heat_on != 0U)
        {
            OLED_ShowChinese(32, 48, "\xE4\xBD\x8E\xE6\xB8\xA9\xE6\x8A\xA5\xE8\xAD\xA6");   /* 低温报警 */
        }
        else if (lamp_on != 0U)
        {
            OLED_ShowChinese(32, 48, "\xE5\x85\x89\xE7\x85\xA7\xE4\xB8\x8D\xE8\xB6\xB3");   /* 光照不足 */
        }
        else
        {
            OLED_ShowChinese(32, 48, "\xE7\x8A\xB6\xE6\x80\x81\xE6\xAD\xA3\xE5\xB8\xB8");   /* 状态正常 */
        }
    }
    else if (page == 1)
    {
        /* 第 2 页：极值统计（开机以来） */
        OLED_ShowString(0, 0, "MIN  MAX", OLED_8X16);
        if (ext_has != 0U)
        {
            OLED_Printf(0, 16, OLED_8X16, "T %4.1f %4.1f %c", ext_tmin, ext_tmax, trend_t);
            OLED_Printf(0, 32, OLED_8X16, "H %4.1f %4.1f %c", ext_hmin, ext_hmax, trend_h);
            OLED_Printf(0, 48, OLED_8X16, "L %5.1f %5.1f %c", ext_lmin, ext_lmax, trend_l);
        }
        else
        {
            OLED_ShowString(0, 16, "T --.-  --.-", OLED_8X16);
            OLED_ShowString(0, 32, "H --.-  --.-", OLED_8X16);
            OLED_ShowString(0, 48, "L --.-  --.-", OLED_8X16);
        }
    }
    else
    {
        /* 第 3 页：自动联动控制状态 */
        OLED_ShowString(0, 0, "AUTO CONTROL", OLED_8X16);
        OLED_Printf(0, 16, OLED_8X16, "LAMP %s", (lamp_on != 0U) ? "ON " : "OFF");
        OLED_Printf(0, 32, OLED_8X16, "FAN  %s", (fan_on != 0U)  ? "ON " : "OFF");
        OLED_Printf(0, 48, OLED_8X16, "HEAT %s", (heat_on != 0U) ? "ON " : "OFF");
    }

    OLED_Update();
}

/*
 * UART1_SendUInt: send an unsigned integer without stdio/sprintf
 */
static void UART1_SendUInt(uint32_t v)
{
    char buf[11];
    uint8_t i = 0;

    if (v == 0)
    {
        UART1_SendChar('0');
        return;
    }
    while (v > 0)
    {
        buf[i++] = (char)('0' + (v % 10));
        v /= 10;
    }
    while (i > 0)
    {
        UART1_SendChar((uint8_t)buf[--i]);
    }
}

/*
 * UART1_SendTenths: send a float with one decimal, no sprintf
 */
static void UART1_SendTenths(float v)
{
    int32_t x10 = (int32_t)(v * 10.0f + (v >= 0.0f ? 0.5f : -0.5f));

    if (x10 < 0)
    {
        UART1_SendChar('-');
        x10 = -x10;
    }
    UART1_SendUInt((uint32_t)(x10 / 10));
    UART1_SendChar('.');
    UART1_SendChar((uint8_t)('0' + (x10 % 10)));
}

/* ---------------- 串口实时报告 ---------------- */
static void Sensor_Report(void)
{
    if (air_ok != 0U)
    {
        UART1_SendString("AIR  T=");
        UART1_SendTenths(cur_t);
        UART1_SendString("C  H=");
        UART1_SendTenths(cur_h);
        UART1_SendString("%  P=");
        UART1_SendTenths(cur_p);
        UART1_SendString("hPa\r\n");
    }
    else
    {
        UART1_SendString("AIR no data [rx=");
        UART1_SendUInt(gy39_rx_count);
        UART1_SendString(" rx3=");
        UART1_SendUInt(gy39_rx3_count);
        UART1_SendString(" light=");
        UART1_SendUInt(gy39_light_cnt);
        UART1_SendString(" bme=");
        UART1_SendUInt(gy39_bme_cnt);
        UART1_SendString(" err=");
        UART1_SendUInt(gy39_err_cnt);
        UART1_SendString("]\r\n");
    }

    if (light_ok != 0U)
    {
        UART1_SendString("LIGHT L=");
        UART1_SendTenths(cur_l);
        UART1_SendString("lux\r\n");
    }
    else
    {
        UART1_SendString("LIGHT no data\r\n");
    }

    UART1_SendString("FLT rej T=");
    UART1_SendUInt(ft_t.rej);
    UART1_SendString(" H=");
    UART1_SendUInt(ft_h.rej);
    UART1_SendString(" L=");
    UART1_SendUInt(ft_l.rej);
    UART1_SendString(" P=");
    UART1_SendUInt(ft_p.rej);
    UART1_SendString("\r\n");
}

/* ---------------- 串口发送按键电平（接线调试用） ---------------- */
static void Key_Report(void)
{
    uint8_t i;

    for (i = 0; i < 4; i++)
    {
        UART1_SendString("KEY");
        UART1_SendUInt(i + 1U);
        UART1_SendChar('=');
        UART1_SendUInt(Key_Level(i));
        UART1_SendChar(' ');
    }
    UART1_SendString("\r\n(1=up 0=pressed)\r\n");
}

int main(void)
{
    uint32_t blink_tick = 0;
    uint32_t gy_query_tick = 0;
    uint32_t sensor_tick = 0;

    /* 1. HAL init */
    HAL_Init();

    /* 2. System clock */
    SystemClock_Config();

    /* 3. Peripheral init */
    LED_Init();
    BEEP_Init();
    Key_Init();
    UART1_Init();               /* USART1: PC serial commands, 9600 */
    MX_USART2_UART_Init();      /* USART2: GY39 sensor (RX2/TX2 header), 9600 */
    MX_USART3_UART_Init();      /* USART3: GY39 backup port, 9600 */
    HAL_UART_Receive_IT(&huart2, &gy39_rx_byte, 1);
    HAL_UART_Receive_IT(&huart3, &gy39_rx_byte, 1);

    /* 4. OLED init (software I2C: SCL=PB8, SDA=PB9) */
    OLED_Init();

    UART1_SendString("\r\n===== SMART GARDEN SYSTEM v2 =====\r\n");
    if (OLED_CheckAck(0x3C) == 1)
    {
        UART1_SendString("OLED OK (0x3C)\r\n");
    }
    else
    {
        UART1_SendString("OLED no ACK\r\n");
    }

    Filter_Reset(&ft_t);
    Filter_Reset(&ft_h);
    Filter_Reset(&ft_l);
    Filter_Reset(&ft_p);

    /* boot splash */
    OLED_Clear();
    OLED_ShowChinese(32, 12, "\xE6\x99\xBA\xE8\x83\xBD\xE8\x8F\x9C\xE5\x9C\xB0");   /* 智能菜地 */
    OLED_ShowChinese(32, 36, "\xE7\x9B\x91\xE6\xB5\x8B\xE7\xB3\xBB\xE7\xBB\x9F");   /* 监测系统 */
    OLED_Update();

    UART1_SendString("KEY: any key = next page\r\n");
    UART1_SendString("CMD: C=beep on  D=beep off  R=read now\r\n");
    UART1_SendString("     K=show key levels\r\n");

    HAL_Delay(1500);
    OLED_Clear();
    OLED_Update();

    sensor_tick = HAL_GetTick();
    trend_tick  = HAL_GetTick();

    while (1)
    {
        /* ---------- 按键翻页：0 实时 -> 1 极值 -> 2 联动 ---------- */
        if (Key_Scan() != 0U)
        {
            page = (uint8_t)((page + 1U) % 3U);
            Page_Render();
            UART1_SendString("PAGE ");
            UART1_SendUInt(page + 1U);
            UART1_SendString("\r\n");
        }

        /* ---------- UART1 commands ---------- */
        if (uart_rx_lag == 1)
        {
            uint8_t cmd;

            uart_rx_lag = 0;
            cmd = uart_rx_data;
            if (cmd >= 'a' && cmd <= 'z')
            {
                cmd = (uint8_t)(cmd - 32);
            }

            switch (cmd)
            {
            case 'C':   /* buzzer on */
                BEEP_ON;
                UART1_SendString("BEEP_ON\r\n");
                break;

            case 'D':   /* buzzer off */
                BEEP_OFF;
                UART1_SendString("BEEP_OFF\r\n");
                break;

            case 'R':   /* read sensors right now */
                UART1_SendString("READ NOW\r\n");
                Sensor_Update();
                Sensor_Report();
                Page_Render();
                sensor_tick = HAL_GetTick();
                break;

            case 'K':   /* key levels for wiring debug */
                Key_Report();
                break;

            case '\r': case '\n': case ' ':
                break;

            default:
                break;
            }
        }

        /* ---------- GY39 query: 定时发指令取一帧 ---------- */
        if ((HAL_GetTick() - gy_query_tick) >= 300)
        {
            gy_query_tick = HAL_GetTick();
            GY39_Query();
        }

        /* ---------- 报警时 LED1 闪烁，正常时熄灭 ---------- */
        if ((HAL_GetTick() - blink_tick) >= 500U)
        {
            blink_tick = HAL_GetTick();
            if (alarm != 0U)
            {
                LED1_TOGGLE;
            }
            else
            {
                LED1_OFF;
            }
        }

        /* ---------- 传感器刷新 every 1s ---------- */
        if ((HAL_GetTick() - sensor_tick) >= SENSOR_PERIOD_MS)
        {
            sensor_tick = HAL_GetTick();
            Sensor_Update();
            Sensor_Report();
            Page_Render();
        }
    }
}

/**
 * @brief  System clock: HSE 8MHz -> PLL(M=8,N=336,P=2,Q=7) -> 168MHz
 */
static void SystemClock_Config(void)
{
    RCC_ClkInitTypeDef RCC_ClkInitStruct;
    RCC_OscInitTypeDef RCC_OscInitStruct;

    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState       = RCC_HSE_ON;
    RCC_OscInitStruct.PLL.PLLState   = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource  = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLM       = 8;
    RCC_OscInitStruct.PLL.PLLN       = 336;
    RCC_OscInitStruct.PLL.PLLP       = RCC_PLLP_DIV2;
    RCC_OscInitStruct.PLL.PLLQ       = 7;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
    {
        Error_Handler();
    }

    RCC_ClkInitStruct.ClockType      = (RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK |
                                        RCC_CLOCKTYPE_PCLK1  | RCC_CLOCKTYPE_PCLK2);
    RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;
    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
    {
        Error_Handler();
    }

    if (HAL_GetREVID() >= 0x1001)
    {
        __HAL_FLASH_PREFETCH_BUFFER_ENABLE();
    }
}

static void Error_Handler(void)
{
    for (;;)
    {
    }
}
