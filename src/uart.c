#include "uart.h"
#include "gy39.h"

UART_HandleTypeDef huart1;

uint8_t uart_rx_data;               /* ���յ����ַ� */
uint8_t uart_rx_lag;                /* ������ɱ�־ */
static uint8_t uart_rx_temp = 0;    /* �жϽ�����ʱ���� */

/*
 * UART1_Init: ����1��ʼ��
 * USART1 ----> PA9(TX)  PA10(RX)  ������ 9600  8N1  �����ж�
 */
void UART1_Init(void)
{
    GPIO_InitTypeDef GPIO_Init = {0};

    /* 1. ʹ�� GPIO �� USART1 ʱ�� */
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_USART1_CLK_ENABLE();

    /* 2. PA9/PA10 ����Ϊ USART1 */
    GPIO_Init.Mode      = GPIO_MODE_AF_PP;          /* ����������� */
    GPIO_Init.Pin       = GPIO_PIN_9 | GPIO_PIN_10; /* PA9 TX  PA10 RX */
    GPIO_Init.Pull      = GPIO_PULLUP;              /* ��������֤���иߵ�ƽ */
    GPIO_Init.Speed     = GPIO_SPEED_FREQ_HIGH;
    GPIO_Init.Alternate = GPIO_AF7_USART1;          /* ���ù��� AF7 */
    HAL_GPIO_Init(GPIOA, &GPIO_Init);

    /* 3. ���ڲ��� */
    huart1.Instance          = USART1;
    huart1.Init.BaudRate     = 9600;
    huart1.Init.WordLength   = UART_WORDLENGTH_8B;
    huart1.Init.StopBits     = UART_STOPBITS_1;
    huart1.Init.Parity       = UART_PARITY_NONE;
    huart1.Init.Mode         = UART_MODE_TX_RX;
    huart1.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    huart1.Init.OverSampling = UART_OVERSAMPLING_16;
    HAL_UART_Init(&huart1);

    /* 4. �ж����ȼ���ʹ�� USART1 �ж� */
    HAL_NVIC_SetPriority(USART1_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(USART1_IRQn);

    /* 5. ���������жϣ�ÿ�ν��� 1 ���ַ� */
    HAL_UART_Receive_IT(&huart1, &uart_rx_temp, 1);
}

/*
 * UART1_SendChar: ����1����һ���ַ�
 */
void UART1_SendChar(uint8_t ch)
{
    HAL_UART_Transmit(&huart1, &ch, 1, 100);
}

/*
 * UART1_SendString: ����1����һ���ַ���
 */
void UART1_SendString(char *str)
{
    while (*str != '\0')
    {
        UART1_SendChar((uint8_t)(*str));
        str++;
    }
}

/*
 * USART1_IRQHandler: ����1�жϷ�����
 */
void USART1_IRQHandler(void)
{
    HAL_UART_IRQHandler(&huart1);
}

/*
 * HAL_UART_RxCpltCallback: ���ڽ�����ɻص�
 * ÿ�յ� 1 ���ַ�����һ�Σ������ַ������¿�������
 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        uart_rx_data = uart_rx_temp;                        /* �����յ����ַ� */
        uart_rx_lag  = 1;                                   /* ��λ������ɱ�־ */
        HAL_UART_Receive_IT(&huart1, &uart_rx_temp, 1);     /* ����������һ���ַ� */
    }
    else if (huart->Instance == USART2)
    {
        GY39_Rx_Handler(huart);                             /* GY39 sensor data (port A) */
    }
    else if (huart->Instance == USART3)
    {
        GY39_Rx_Handler(huart);                             /* GY39 sensor data (port B) */
    }
}
