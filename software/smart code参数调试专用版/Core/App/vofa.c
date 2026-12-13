#include "vofa.h"
#include <stdio.h>

static char frame[64];

/* 角速度保留两位小数，避免在控制中断中调用浮点 printf。 */
static int rate_field(char *dst, float rate, char end)
{
    int value = (int)(rate * 100.0f + (rate < 0 ? -0.5f : 0.5f));
    int magnitude = value < 0 ? -value : value;
    return sprintf(dst, "%s%d.%02d%c", value < 0 ? "-" : "",
                   magnitude / 100, magnitude % 100, end);
}

void VOFA_Init(void)
{
    GPIO_InitTypeDef io = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_USART1_CLK_ENABLE();
    __HAL_RCC_DMA2_CLK_ENABLE();
    io.Pin = GPIO_PIN_9;
    io.Mode = GPIO_MODE_AF_PP;
    io.Pull = GPIO_PULLUP;
    io.Speed = GPIO_SPEED_FREQ_HIGH;
    io.Alternate = GPIO_AF7_USART1;
    HAL_GPIO_Init(GPIOA, &io);

    USART1->BRR = (HAL_RCC_GetPCLK2Freq() + VOFA_BAUD / 2u) / VOFA_BAUD;
    USART1->CR3 = USART_CR3_DMAT;
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE;

    /* USART1_TX 对应 DMA2 Stream7 Channel4，字节传输，普通模式。 */
    DMA2_Stream7->CR = DMA_SxCR_CHSEL_2 | DMA_SxCR_DIR_0 | DMA_SxCR_MINC;
    DMA2_Stream7->PAR = (uint32_t)&USART1->DR;
    DMA2_Stream7->M0AR = (uint32_t)&frame;
}

void VOFA_Send(const Steering_State *s)
{
    int length;
    /* 上帧仍在传输时跳过本帧，控制中断不等待串口。 */
    if (DMA2_Stream7->CR & DMA_SxCR_EN)
        return;

    switch (Test_Mode)
    {
    case TEST_LEFT:
        length = sprintf(frame, "%d,%d,%d\n", (int)s->left_target, s->left_rpm, s->left_pwm);
        break;
    case TEST_RIGHT:
        length = sprintf(frame, "%d,%d,%d\n", (int)s->right_target, s->right_rpm, s->right_pwm);
        break;
    case TEST_SPEED:
        length = sprintf(frame, "%d,%d,%d,%d,%d,%d\n",
                         (int)s->left_target, s->left_rpm, (int)s->right_target,
                         s->right_rpm, s->left_pwm, s->right_pwm);
        break;
    case TEST_RATE:
        length = rate_field(frame, s->rate_target, ',');
        length += rate_field(frame + length, s->rate_actual, ',');
        length += rate_field(frame + length, s->rate_target - s->rate_actual, '\n');
        break;
    default:
        return;
    }
    DMA2->HIFCR = DMA_HIFCR_CTCIF7 | DMA_HIFCR_CHTIF7 | DMA_HIFCR_CTEIF7 |
                  DMA_HIFCR_CDMEIF7 | DMA_HIFCR_CFEIF7;
    DMA2_Stream7->NDTR = length;
    __DMB();
    DMA2_Stream7->CR |= DMA_SxCR_EN;
}
