#ifndef PID_H
#define PID_H

#include "main.h"
#include "encoder.h"
#include "element.h"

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

#define STEERING_TARGET_RPM (60.0f)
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
#if STEERING_RATE_PERIOD_MS < STEERING_LOOP_PERIOD_MS || \
    STEERING_RATE_PERIOD_MS % STEERING_LOOP_PERIOD_MS != 0
#error Invalid rate loop period
#endif
#if STEERING_POS_PERIOD_MS < STEERING_RATE_PERIOD_MS || \
    STEERING_POS_PERIOD_MS % STEERING_RATE_PERIOD_MS != 0
#error Invalid position loop period
#endif

#define STEERING_MOTOR_REDUCTION ENCODER_MOTOR_REDUCTION
/* 功能与范围：实际电机减速比 28，硬件参数，不是 PID 调参项。 */

#define STEERING_HALL_LINES ENCODER_HALL_LINES
/* 功能与范围：霍尔每电机轴圈线数，沿用 SE 参考值 13。 */

#define STEERING_ENCODER_MULTIPLIER ENCODER_MULTIPLIER
/* 功能与范围：正交编码器四倍频；每轮圈计数为 28×13×4=1456。 */

#define STEERING_PWM_FREQUENCY_HZ (10000u)
/* 功能与范围：PWM频率，单位 Hz；当前 10kHz，通常无需修改。 */

#define STEERING_LOOP_DT (STEERING_LOOP_PERIOD_MS * 0.001f)
#define STEER_COUNTS_REV \
    (STEERING_HALL_LINES * STEERING_ENCODER_MULTIPLIER * STEERING_MOTOR_REDUCTION)

#if STEERING_LOOP_PERIOD_MS != 5u
#error Steering control requires a 5ms period
#endif

/* 角速度增益单位为转速除以角速度；速度增益单位为千分比除以转速，积分按秒计算。 */
extern volatile float Steering_RateKp, Steering_RateKi;
extern volatile float Steering_SpeedLeftKp, Steering_SpeedLeftKi;
extern volatile float Steering_SpeedRightKp, Steering_SpeedRightKi;
extern volatile float Steering_Kp;
extern volatile float Steering_Ki;
extern volatile float Steering_Kd;
extern volatile float Steering_TargetRPM;
extern volatile int Steering_BasePWM;
extern volatile uint8_t Steering_Enable;

typedef struct Steering_State
{
    float corner_advance_mm; /* 确认转弯后的行驶距离。 */
    float distance_mm;       /* 两轮平均有符号距离，单位毫米。 */
    uint8_t distance_done;   /* 保持完成标志直到下一次启动。 */
    uint8_t stop_reason;     /* 停车原因：0无，1未使能，2灰度无效，3转速目标无效，4惯性传感器无效。 */
    uint32_t stop_imu_age;
    float stop_yaw, stop_target;
    Steering_CornerState stop_corner_state;
    Steering_CornerState corner_state;
    float corner_yaw, corner_target; /* 相对角度，右转为正。 */
    float rate_target, rate_actual;  /* 角速度，右转为正，单位度每秒。 */
    float left_target, right_target; /* 转速，单位每分钟转数。 */
    int left_pwm, right_pwm;         /* 千分比。 */
    int left_rpm;
    int right_rpm;
    int target_rpm;
} Steering_State;

/* 角度环：航向角误差 -> 目标角速度；修改宏后需重新编译下载。 */
#define STEERING_ANGLE_KP (3.0f)
/* 功能与范围：比例增益，单位 (deg/s)/deg。 */

#define STEERING_ANGLE_KI (0.0f)
/* 功能与范围：积分增益，积分按秒计算；初次调试保持 0。 */

#define STEERING_ANGLE_KD (0.0f)
/* 功能与范围：微分增益，误差变化率按秒计算。 */

#define STEERING_ANGLE_INTEGRAL_MAX (30.0f)
/* 功能与范围：角度误差积分绝对值上限，单位 deg·s，取非负值。 */

#define STEERING_ANGLE_OUT_MAX (150.0f)
/* 功能与范围：目标角速度绝对值上限，单位 deg/s，取非负值。 */

#define STEERING_POSITION_KP (0.15f)
/* 功能与范围：位置环比例增益，输入 mm、输出 RPM，增益单位 RPM/mm。 */

#define STEERING_POSITION_KI (0.0f)
/* 功能与范围：位置环积分增益，积分按秒计算；初次调试保持 0。 */

#define STEERING_POSITION_KD (0.0f)
/* 功能与范围：位置环微分增益，误差变化率按秒计算。 */

#define STEERING_POSITION_INTEGRAL_MAX (0.0f)
/* 功能与范围：位置误差积分绝对值上限，单位 mm·s，取非负值。 */

#define STEERING_POSITION_OUT_MAX (60.0f)
/* 功能与范围：位置环输出绝对值上限，取非负值；单位 RPM。 */

/* 前进距离模式，每次启动重置原点，初始增益需要实车整定。 */
/* 距离模式开关，0连续巡线，1启用距离目标。 */
#define STEERING_DISTANCE_ENABLE 0u /* 连续巡线模式，保留现有转弯处理。 */
/* 前进目标距离，单位毫米，取正值。 */
#define STEERING_DISTANCE_TARGET_MM 1000.0f
/* 到位容差，单位毫米，取非负值。 */
#define STEERING_DISTANCE_TOLERANCE_MM 5.0f
extern volatile uint8_t Steering_DistanceEnable;
extern volatile float Steering_DistanceTargetMm;
#define STEERING_ANGLE_PERIOD_MS STEERING_POS_PERIOD_MS
/* 距离环周期，单位毫秒，须为基础控制周期的正整数倍。 */
#define STEERING_POSITION_PERIOD_MS (20u)
#define STEERING_ANGLE_DT (STEERING_ANGLE_PERIOD_MS * 0.001f)
#define STEERING_POSITION_DT (STEERING_POSITION_PERIOD_MS * 0.001f)
#if STEERING_POSITION_PERIOD_MS < STEERING_LOOP_PERIOD_MS || \
    STEERING_POSITION_PERIOD_MS % STEERING_LOOP_PERIOD_MS != 0
#error Invalid distance loop period
#endif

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
float Steering_AngleUpdate(float target, float actual);
float Steering_PositionUpdate(float target, float actual);

/* 预留串级计算接口：初始化后每20毫秒调用，仅返回结果，不操作硬件。
 * 各实例独立保存历史；切换模式或重新启动时重新初始化。 */
#define STEERING_CASCADE_PERIOD_MS (20u)
#define STEERING_CASCADE_DT (STEERING_CASCADE_PERIOD_MS * 0.001f)

typedef struct
{
    PID_Loop position, track, angle, rate, left, right;
    float base_rpm, rate_target, diff_rpm;
    float left_target, right_target;
    int left_pwm, right_pwm;
} Steering_Cascade;

void Steering_CascadeInit(Steering_Cascade *s);
/* 距离单位mm，灰度误差使用error1000/1000，角速度右转为正，轮速单位RPM。 */
void Steering_PositionTrackUpdate(Steering_Cascade *s, float target_mm, float actual_mm,
                                  float gray_error, float rate, float left_rpm, float right_rpm);
/* 角度单位deg、角速度单位deg/s，均右转为正；返回左右轮半差速RPM。 */
float Steering_AngleRateUpdate(Steering_Cascade *s, float target, float actual, float rate);

void Steering_SetEnabled(uint8_t enabled);
void PID_Init(void);
void Steering_Tick5ms(void);
void Steering_GetState(Steering_State *s);

#endif
