#ifndef PID_H
#define PID_H

#include "main.h"

/* 修改宏后需重新编译下载；当前值为初始值，尚未实车整定。
 * 仅整理现有控制参数，不照搬截图中其他车型的数值或功能。 */

/* 转向外环：灰度误差 -> 右转角速度目标；误差范围约 -7 ~ +7 */
#define STEERING_POS_KP (20.0f)
/* 功能与范围：比例增益，单位 (deg/s)/误差；增大可增强纠偏，过大容易摆动。 */

#define STEERING_POS_KI (0.0f)
/* 功能与范围：积分增益，积分按秒计算；初次调试保持 0。 */

#define STEERING_POS_KD (0.2f)
/* 功能与范围：微分增益，误差变化率按秒计算；过大会放大灰度跳变。 */

#define STEERING_POS_OUT_MAX (250.0f)
/* 功能与范围：目标角速度绝对值上限，单位 deg/s，取非负值。 */

#define STEERING_POS_INTEGRAL_MAX (100.0f)
/* 功能与范围：误差积分绝对值上限，单位 误差·s，取非负值。 */

/* 角速度中环：目标角速度 - 实测角速度 -> 左右轮速差（位置式 PI） */
#define STEERING_RATE_KP (0.5f)
/* 功能与范围：比例增益，单位 RPM/(deg/s)；右转反馈采用校准后的 -Z。 */

#define STEERING_RATE_KI (0.0f)
/* 功能与范围：积分增益，单位 RPM/deg；初次调试保持 0，积分按秒计算。 */

#define STEERING_RATE_INTEGRAL_MAX (100.0f)
/* 功能与范围：角速度误差积分绝对值上限，单位 deg，取非负值；轮速差受两轮目标余量限制。 */

/* 速度内环：左右目标 RPM - 实测 RPM -> PWM（两轮独立位置式 PI） */
#define STEERING_SPEED_LEFT_KP (2.0f)
/* 功能与范围：左轮比例增益，单位 PWM千分比/RPM，取非负值。 */
#define STEERING_SPEED_LEFT_KI (8.0f)
/* 功能与范围：左轮积分增益，单位 PWM千分比/(RPM·s)，取非负值。 */
#define STEERING_SPEED_RIGHT_KP (2.0f)
/* 功能与范围：右轮比例增益，单位 PWM千分比/RPM，取非负值。 */
#define STEERING_SPEED_RIGHT_KI (8.0f)
/* 功能与范围：右轮积分增益，单位 PWM千分比/(RPM·s)，取非负值。 */

#define STEERING_SPEED_INTEGRAL_MAX (300.0f)
/* 功能与范围：轮速误差积分绝对值上限，单位 RPM·s，取非负值。 */

#define STEERING_SPEED_PWM_MAX (600.0f)
/* 功能与范围：PWM绝对值上限，范围 0 ~ 1000；600 表示最大 60% 指令。 */

#define STEERING_WHEEL_RPM_MAX (300.0f)
/* 功能与范围：单轮目标转速上限，单位 RPM，取正值；实际转速仍需实车验证。 */

/* 运行指令与固定硬件配置 */
#define STEERING_RUN_ENABLE (0u)
/* 功能与范围：上电运行开关，0=停止，1=允许运行；还需灰度与陀螺仪有效。 */

#define STEERING_TARGET_RPM (120.0f)
/* 功能与范围：基础前进轮速，单位 RPM；范围 0 ~ WHEEL_RPM_MAX，0=停车。 */

#define STEERING_BASE_PWM (100)
/* 功能与范围：旧接口兼容变量，不参与当前串级控制，无需调节。 */

#define STEERING_LOOP_PERIOD_MS (5u)
/* 功能与范围：基础中断与速度内环周期，固定 5ms。 */

/* 分频周期：必须为内层周期的整数倍；修改后重新编译下载。 */
#define STEERING_RATE_PERIOD_MS (10u)
/* 角速度中环周期，默认 10ms（100Hz）。 */
#define STEERING_POS_PERIOD_MS (20u)
/* 位置外环周期，默认 20ms（50Hz）。 */
#define STEERING_RATE_DIV (STEERING_RATE_PERIOD_MS / STEERING_LOOP_PERIOD_MS)
#define STEERING_POS_DIV (STEERING_POS_PERIOD_MS / STEERING_LOOP_PERIOD_MS)
#define STEERING_RATE_DT (STEERING_RATE_PERIOD_MS * 0.001f)
#define STEERING_POS_DT (STEERING_POS_PERIOD_MS * 0.001f)
#if STEERING_RATE_PERIOD_MS < STEERING_LOOP_PERIOD_MS || STEERING_RATE_PERIOD_MS % STEERING_LOOP_PERIOD_MS != 0
#error Invalid rate loop period
#endif
#if STEERING_POS_PERIOD_MS < STEERING_RATE_PERIOD_MS || STEERING_POS_PERIOD_MS % STEERING_RATE_PERIOD_MS != 0
#error Invalid position loop period
#endif

#define STEERING_MOTOR_REDUCTION (28.0f)
/* 功能与范围：实际电机减速比 28，硬件参数，不是 PID 调参项。 */

#define STEERING_HALL_LINES (13.0f)
/* 功能与范围：霍尔每电机轴圈线数，沿用 SE 参考值 13。 */

#define STEERING_ENCODER_MULTIPLIER (4.0f)
/* 功能与范围：正交编码器四倍频；每轮圈计数为 28×13×4=1456。 */

#define STEERING_PWM_FREQUENCY_HZ (10000u)
/* 功能与范围：PWM频率，单位 Hz；当前 10kHz，通常无需修改。 */

#define STEERING_LOOP_DT (STEERING_LOOP_PERIOD_MS * 0.001f)
#define STEER_COUNTS_REV (STEERING_HALL_LINES * STEERING_ENCODER_MULTIPLIER * STEERING_MOTOR_REDUCTION)

#if STEERING_LOOP_PERIOD_MS != 5u
#error Steering control requires a 5ms period
#endif

/* Rate gains: RPM/(deg/s); speed gains: per-mille/RPM. Ki uses seconds. */
extern volatile float Steering_RateKp, Steering_RateKi;
extern volatile float Steering_SpeedLeftKp, Steering_SpeedLeftKi;
extern volatile float Steering_SpeedRightKp, Steering_SpeedRightKi;
extern volatile float Steering_Kp;
extern volatile float Steering_Ki;
extern volatile float Steering_Kd;
extern volatile float Steering_TargetRPM;
extern volatile int Steering_BasePWM;
extern volatile uint8_t Steering_Enable;

typedef struct
{
    float rate_target, rate_actual;  /* deg/s, right positive */
    float left_target, right_target; /* RPM */
    int left_pwm, right_pwm;         /* per mille */
    int left_rpm;
    int right_rpm;
    int target_rpm;
} Steering_State;

/* 预留角度环与位置环，未启用；使用前配置增益及限幅并复位历史。
 * dt 使用秒，位置单位由调用者统一，输出单位由增益决定。 */
typedef struct
{
    float kp, ki, kd;
    float integral_max, output_max;
    float integral, previous;
    uint8_t have_previous;
} PID_Loop;

extern PID_Loop Steering_AnglePID;
extern PID_Loop Steering_PositionPID;

void PID_LoopReset(PID_Loop *p);
float Steering_AngleUpdate(float target, float actual, float dt);
float Steering_PositionUpdate(float target, float actual, float dt);

void Steering_SetEnabled(uint8_t enabled);
void PID_Init(void);
void Steering_Tick5ms(void);
void Steering_GetState(Steering_State *s);

#endif
