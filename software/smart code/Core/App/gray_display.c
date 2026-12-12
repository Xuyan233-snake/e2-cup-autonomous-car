#include "gray_display.h"
#include "gray.h"
#include "pid.h"
#include "oled.h"
#include <stdio.h>
#include <string.h>

/* 初始化 OLED 所需 GPIO 和显示控制器，包含屏幕复位延时。 */
void GrayDisplay_Init(void)
{
    GPIO_InitTypeDef io = {0};
    __HAL_RCC_GPIOD_CLK_ENABLE();
    io.Pin = GPIO_PIN_11 | GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14;
    io.Mode = GPIO_MODE_OUTPUT_PP;
    io.Pull = GPIO_NOPULL;
    io.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOD, &io);
    OLED_Init();
}

/* 显示灰度输入、偏差、丢线状态及电机转速快照，并刷新屏幕。 */
void GrayDisplay_Update(void)
{
    uint8_t snapshot[8], found;
    int32_t e;
    char line[24];
    Gray_State state;
    Steering_State motor;
    Steering_GetState(&motor);
    Gray_GetState(&state);
    for (unsigned i = 0; i < 8; i++)
        snapshot[i] = state.values[i];
    e = state.error1000;
    found = state.valid;
    memset(OLED_GRAM, 0, sizeof(OLED_GRAM));
    for (unsigned i = 0; i < 8; i++)
        line[i] = (char)('0' + snapshot[i]);
    line[8] = 0;
    OLED_ShowString(0, 0, (const uint8_t *)line);
    snprintf(line, sizeof(line), "E:%ld %s", (long)e, found ? "OK" : "LOST");
    OLED_ShowString(0, 16, (const uint8_t *)line);
    snprintf(line, sizeof(line), "L:%d R:%d", motor.left_rpm, motor.right_rpm);
    OLED_ShowString(0, 32, (const uint8_t *)line);
    snprintf(line, sizeof(line), "T:%d RPM", motor.target_rpm);
    OLED_ShowString(0, 48, (const uint8_t *)line);
    OLED_Refresh_Gram();
}
