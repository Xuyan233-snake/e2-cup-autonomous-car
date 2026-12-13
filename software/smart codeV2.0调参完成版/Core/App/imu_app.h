#pragma once
#include "main.h"
void IMU_Init(void);
/* TIM7 每 5 ms 请求一次，仅由低优先级 PendSV 调用。 */
void IMU_Tick5ms(void);
void IMU_Page(void);
const char *IMU_Status(void);

void IMU_DiagPage(void);

void IMU_I2CPage(void);

uint8_t IMU_GetYawRate(float *rate);
uint32_t IMU_ControlAgeMs(void);

/* 校准稳定保持时间，单位毫秒，取正值。 */
#define IMU_STABLE_MS 1000U

/* 控制样本最大有效时间，单位毫秒，至少覆盖一次采样周期。 */
#define IMU_SAMPLE_MAX_AGE_MS 30U

/* 校准总超时，单位毫秒，应大于稳定保持时间。 */
#define IMU_CAL_TIMEOUT_MS 30000U

/* 校准帧最大间隔，单位毫秒，超时判为故障。 */
#define IMU_FRAME_TIMEOUT_MS 500U
