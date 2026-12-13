#ifndef APP_ENCODER_H
#define APP_ENCODER_H
#include "main.h"
/* 实际减速比28，硬件参数，不作为控制增益调整。 */
#define ENCODER_MOTOR_REDUCTION 28.0f
/* 电机轴每圈霍尔线数，沿用底板参考值13。 */
#define ENCODER_HALL_LINES 13.0f
/* 编码器四倍频倍率，固定硬件配置。 */
#define ENCODER_MULTIPLIER 4.0f
#define ENCODER_COUNTS_REV (ENCODER_MOTOR_REDUCTION * ENCODER_HALL_LINES * ENCODER_MULTIPLIER)
/* 轮径用于距离换算，不改变转速反馈。 */
/* 轮径，单位毫米，取正值；影响距离换算。 */
#define ENCODER_WHEEL_DIAMETER_MM 67.0f
/* 新系数等于旧系数乘实测距离再除以反馈距离；反馈1000毫米、实测950毫米时系数为0.95。 */
/* 距离修正系数，取正值；按实测距离除以反馈距离修正。 */
#define ENCODER_DISTANCE_CALIBRATION 1.0f
#define ENCODER_MM_PER_COUNT \
    (3.14159265359f * ENCODER_WHEEL_DIAMETER_MM * ENCODER_DISTANCE_CALIBRATION / ENCODER_COUNTS_REV)
void Encoder_Init(void);
/* 仅由5毫秒控制任务读取，两轮前进均为正。 */
void Encoder_Sample(int *left, int *right);
/* 开始新的距离运行时，在关闭中断的临界区内调用。 */
void Encoder_ResetSample(void);
#endif
