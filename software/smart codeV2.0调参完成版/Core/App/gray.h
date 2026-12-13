#ifndef GRAY_H
#define GRAY_H

/* 从左到右八路权重，各值范围为负128至127；中心应对称。 */
#define GRAY_SENSOR_WEIGHTS {-7, -5, -3, -1, 1, 3, 5, 7}

/* 判黑所需票数，范围1至滤波采样次数。 */
#define GRAY_BLACK_THRESHOLD 3

/* 滤波采样次数，范围1至255；每次采样间隔1毫秒。 */
#define GRAY_FILTER_SAMPLES 5
#include "main.h"
/* 传感器说明书第2.4节：黑色输出低电平，白色输出高电平。 */
#define GRAY_BLACK_LEVEL GPIO_PIN_RESET

typedef struct
{
    uint8_t values[8];
    uint8_t valid;
    int32_t error1000;
} Gray_State;

void Gray_Init(void);
void Gray_Sample1ms(void);
void Gray_GetState(Gray_State *state);

#endif
