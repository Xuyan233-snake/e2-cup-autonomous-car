#ifndef GRAY_H
#define GRAY_H
#include "main.h"
/* Sensor manual section 2.4: black = low, white = high. */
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
