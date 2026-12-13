#ifndef VOFA_H
#define VOFA_H

#include "pid.h"

/* USART1 TX = PA9，115200 8N1，FireWater，每 5 ms 一帧。
 * ASCII 数字以英文逗号分隔，换行结束。接收区选 Abc。
 * 按 CH0 起的发送顺序，轮速单位 RPM，PWM 千分比，角速度单位度/秒。
 * 1、2 单轮：所选轮目标速度、实际速度、PWM。
 * 3 双轮：左目标、左实际、右目标、右实际、左 PWM、右 PWM。
 * 4 角速度：目标、实际、误差（目标减实际）。
 * 5~8 仅在 OLED 显示，不上传。
 */
#define VOFA_BAUD 115200u

void VOFA_Init(void);
void VOFA_Send(const Steering_State *s);

#endif
