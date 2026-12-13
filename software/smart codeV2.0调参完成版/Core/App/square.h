#pragma once
#include "pid.h"

/* 正方形任务与巡线共用 Steering_TargetRPM，作为直线位置环的转速上限。
 * 修改宏后需重新编译下载。 */

#define SQUARE_SIDE_MM       (2000.0f)
/* 功能与范围：每条直线的目标距离，单位 mm，取正值。每次转弯完成后重新计距。 */

#define SQUARE_POSITION_KP   STEERING_POSITION_KP
/* 功能与范围：位置环比例增益，单位 RPM/mm，取正值。默认沿用 pid.h，增大后减速更晚。 */

#define SQUARE_TOL_MM        (1.0f)
/* 功能与范围：剩余距离小于等于此值时开始转弯，单位 mm，取非负值且小于边长。 */

#define SQUARE_TURN_DEG      (90.0f)
/* 功能与范围：每次右转的航向增量，单位度，顺时针为正。正方形固定为 90 度。 */

#define SQUARE_TOL_DEG       (0.5f)
/* 功能与范围：转弯到位允许的航向误差绝对值上限，单位度，取非负值。 */

#define SQUARE_SETTLE_DPS    (2.0f)
/* 功能与范围：判定转稳时的角速度绝对值上限，单位度/秒，取非负值。 */

#define SQUARE_SETTLE_MS     (100u)
/* 功能与范围：航向误差和角速度同时达标的连续时间，单位 ms，取 5 ms 的正整数倍。 */

typedef enum { SQ_IDLE, SQ_STRAIGHT, SQ_TURN, SQ_DONE, SQ_IMU_STOP } SquarePhase;
extern volatile SquarePhase Square_Phase;
extern volatile unsigned Square_Side;

void Square_Start(void);
void Square_Stop(void);
void Square_Update(float rate, float step_mm, float *base, float *target_rate);
