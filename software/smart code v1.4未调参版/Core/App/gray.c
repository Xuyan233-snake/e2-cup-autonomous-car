#include "gray.h"
static GPIO_TypeDef *const ports[8] = {GPIOC, GPIOC, GPIOA, GPIOA, GPIOA, GPIOA, GPIOD, GPIOD};
static const uint16_t pins[8] = {GPIO_PIN_9, GPIO_PIN_8, GPIO_PIN_2, GPIO_PIN_3,
                                 GPIO_PIN_7, GPIO_PIN_6, GPIO_PIN_1, GPIO_PIN_0};
/* 第一路位于最左侧，第八路位于最右侧。 */
static const int8_t weights[8] = GRAY_SENSOR_WEIGHTS;
static volatile uint8_t values[8], valid;
static volatile int32_t error1000;
static uint8_t sums[8], count;

/* 初始化八路灰度输入，采用上拉模式。 */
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

/* 每1毫秒采样，滤波后计算加权偏差；丢线保留上次偏差。 */
void Gray_Sample1ms(void)
{
    int32_t numerator = 0;
    unsigned denominator = 0;
    for (unsigned i = 0; i < 8; i++)
        sums[i] += (HAL_GPIO_ReadPin(ports[i], pins[i]) == GRAY_BLACK_LEVEL);
    if (++count < GRAY_FILTER_SAMPLES)
        return;
    count = 0;
    /* 对数字输入进行多数表决，再计算加权中心。 */
    for (unsigned i = 0; i < 8; i++)
    {
        values[i] = (sums[i] >= GRAY_BLACK_THRESHOLD);
        sums[i] = 0;
        numerator += weights[i] * values[i];
        denominator += values[i];
    }
    valid = (denominator != 0);
    if (valid)
        error1000 = numerator * 1000 / (int32_t)denominator;
    /* 丢线时保留上次偏差，另行报告丢线状态。 */
}

/* 在临界区复制状态快照，输出指针必须有效；偏差放大1000倍。 */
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
