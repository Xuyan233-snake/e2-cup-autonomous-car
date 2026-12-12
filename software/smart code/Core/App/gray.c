#include "gray.h"
static GPIO_TypeDef *const ports[8] = {GPIOC, GPIOC, GPIOA, GPIOA, GPIOA, GPIOA, GPIOD, GPIOD};
static const uint16_t pins[8] = {GPIO_PIN_9, GPIO_PIN_8, GPIO_PIN_2, GPIO_PIN_3,
                                 GPIO_PIN_7, GPIO_PIN_6, GPIO_PIN_1, GPIO_PIN_0};
/* S1 is leftmost; S8 is rightmost. */
static const int8_t weights[8] = {-7, -5, -3, -1, 1, 3, 5, 7};
static volatile uint8_t values[8], valid;
static volatile int32_t error1000;
static uint8_t sums[8], count;

/* 初始化八路灰度输入引脚，使用上拉输入模式。 */
void Gray_Init(void)
{
    GPIO_InitTypeDef io = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    io.Mode = GPIO_MODE_INPUT;
    io.Pull = GPIO_PULLUP;
    for (unsigned i = 0; i < 8; i++)
    {
        io.Pin = pins[i];
        HAL_GPIO_Init(ports[i], &io);
    }
}

/* 每 1ms 采样一次，五次多数表决后计算加权偏差；丢线时保留上次偏差并清除有效标志。 */
void Gray_Sample1ms(void)
{
    int32_t numerator = 0;
    unsigned denominator = 0;
    for (unsigned i = 0; i < 8; i++)
        sums[i] += (HAL_GPIO_ReadPin(ports[i], pins[i]) == GRAY_BLACK_LEVEL);
    if (++count < 5)
        return;
    count = 0;
    /* Five-sample majority filter for digital inputs, then weighted centroid. */
    for (unsigned i = 0; i < 8; i++)
    {
        values[i] = (sums[i] >= 3);
        sums[i] = 0;
        numerator += weights[i] * values[i];
        denominator += values[i];
    }
    valid = (denominator != 0);
    if (valid)
        error1000 = numerator * 1000 / (int32_t)denominator;
    /* Lost line: retain last error, report LOST separately. */
}

/* 在临界区读取八路灰度及偏差快照；state 必须有效，偏差值放大了 1000 倍。 */
void Gray_GetState(Gray_State *state)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    for (unsigned i = 0; i < 8; i++)
        state->values[i] = values[i];
    state->error1000 = error1000;
    state->valid = valid;
    __set_PRIMASK(mask);
}
