/* 依据实际底板的编码器、定时器及控制参考代码；左轮使用定时器2，右轮使用定时器3并取反。连续计数后求差，避免读数清零造成脉冲丢失。 */
#include "encoder.h"
static TIM_HandleTypeDef left_timer, right_timer;
static uint16_t previous_left, previous_right;

static void init_timer(TIM_HandleTypeDef *h, TIM_TypeDef *instance)
{
    TIM_Encoder_InitTypeDef c = {0};
    h->Instance = instance;
    h->Init.Prescaler = 0;
    h->Init.CounterMode = TIM_COUNTERMODE_UP;
    h->Init.Period = 65535;
    h->Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    h->Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    c.EncoderMode = TIM_ENCODERMODE_TI12;
    c.IC1Polarity = c.IC2Polarity = TIM_ICPOLARITY_RISING;
    c.IC1Selection = c.IC2Selection = TIM_ICSELECTION_DIRECTTI;
    c.IC1Prescaler = c.IC2Prescaler = TIM_ICPSC_DIV1;
    c.IC1Filter = c.IC2Filter = 0;
    if (HAL_TIM_Encoder_Init(h, &c) != HAL_OK)
        Error_Handler();
    __HAL_TIM_SET_COUNTER(h, 0);
    if (HAL_TIM_Encoder_Start(h, TIM_CHANNEL_ALL) != HAL_OK)
        Error_Handler();
}

void Encoder_Init(void)
{
    GPIO_InitTypeDef io = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_TIM2_CLK_ENABLE();
    __HAL_RCC_TIM3_CLK_ENABLE();
    io.Mode = GPIO_MODE_AF_PP;
    io.Pull = GPIO_PULLUP;
    io.Speed = GPIO_SPEED_FREQ_LOW;
    io.Alternate = GPIO_AF1_TIM2;
    io.Pin = GPIO_PIN_15;
    HAL_GPIO_Init(GPIOA, &io);
    io.Pin = GPIO_PIN_3;
    HAL_GPIO_Init(GPIOB, &io);
    io.Alternate = GPIO_AF2_TIM3;
    io.Pin = GPIO_PIN_4 | GPIO_PIN_5;
    HAL_GPIO_Init(GPIOB, &io);
    init_timer(&left_timer, TIM2);
    init_timer(&right_timer, TIM3);
    Encoder_ResetSample();
}

void Encoder_ResetSample(void)
{
    previous_left = (uint16_t)__HAL_TIM_GET_COUNTER(&left_timer);
    previous_right = (uint16_t)__HAL_TIM_GET_COUNTER(&right_timer);
}

void Encoder_Sample(int *left, int *right)
{
    uint16_t l = (uint16_t)__HAL_TIM_GET_COUNTER(&left_timer);
    uint16_t r = (uint16_t)__HAL_TIM_GET_COUNTER(&right_timer);
    *left = (int16_t)(uint16_t)(l - previous_left);
    *right = -(int)(int16_t)(uint16_t)(r - previous_right);
    previous_left = l;
    previous_right = r;
}
