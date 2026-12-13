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

#define STEERING_POS_KD (0.20f)
/* 功能与范围：微分增益，误差变化率按秒计算；过大会放大灰度跳变。 */

#define STEERING_POS_OUT_MAX (250.0f)
/* 功能与范围：目标角速度绝对值上限，单位 deg/s，取非负值。 */

/* 角速度中环：目标角速度 - 实测角速度 -> 左右轮速差（位置式 PI） */
#define STEERING_RATE_KP (0.2f)
/* 功能与范围：比例增益，单位 RPM/(deg/s)；右转反馈采用校准后的 -Z。 */

#define STEERING_RATE_KI (2.0f)
/* 功能与范围：积分增益，单位 RPM/deg；初次调试保持 0，积分按秒计算。 */

#define STEERING_RATE_INTEGRAL_MAX (100.0f)
/* 功能与范围：角速度误差积分绝对值上限，单位 deg，取非负值；轮速差受两轮目标余量限制。 */

/* 速度内环：左右目标 RPM - 实测 RPM -> PWM（两轮独立位置式 PI） */
#define STEERING_SPEED_LEFT_KP (20.0f)
/* 功能与范围：左轮比例增益，单位 PWM千分比/RPM，取非负值。 */
#define STEERING_SPEED_LEFT_KI (150.0f)
/* 功能与范围：左轮积分增益，单位 PWM千分比/(RPM·s)，取非负值。 */
#define STEERING_SPEED_RIGHT_KP (20.0f)
/* 功能与范围：右轮比例增益，单位 PWM千分比/RPM，取非负值。 */
#define STEERING_SPEED_RIGHT_KI (150.0f)
/* 功能与范围：右轮积分增益，单位 PWM千分比/(RPM·s)，取非负值。 */

#define STEERING_SPEED_INTEGRAL_MAX (300.0f)
/* 功能与范围：轮速误差积分绝对值上限，单位 RPM·s，取非负值。 */

#define STEERING_SPEED_PWM_MAX (600.0f)
/* 功能与范围：PWM绝对值上限，范围 0 ~ 1000；600 表示最大 60% 指令。 */

#define STEERING_WHEEL_RPM_MAX (300.0f)
/* 功能与范围：单轮目标转速上限，单位 RPM，取正值；实际转速仍需实车验证。 */

/* 运行指令与固定硬件配置 */
#define STEERING_RUN_ENABLE (0u)
/* 功能与范围：上电运行开关，保持 0，由菜单启动。 */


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
extern volatile float Steering_Kd;

extern volatile uint8_t Steering_Enable;

typedef struct Steering_State
{
    float line_error;
    float corner_advance_mm; /* 确认转弯后的行驶距离。 */
    float meter_left_mm, meter_right_mm; /* 手推标定的左右轮原始里程。 */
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
#define STEERING_ANGLE_KP (3.5f)
/* 功能与范围：比例增益，单位 (deg/s)/deg。 */

#define STEERING_ANGLE_OUT_MAX (150.0f)
/* 功能与范围：目标角速度绝对值上限，单位 deg/s，取非负值。 */

#define STEERING_POSITION_KP (0.5f)
/* 功能与范围：位置环比例增益，输入 mm、输出 RPM，增益单位 RPM/mm。 */

typedef enum {
    TEST_LEFT, TEST_RIGHT, TEST_SPEED, TEST_RATE, TEST_LINE,
    TEST_METER, TEST_POSITION, TEST_ANGLE, TEST_COUNT
} TestMode;
extern volatile float Test_Rpm[TEST_COUNT];
extern volatile TestMode Test_Mode;
extern volatile float Test_Rate, Test_Angle, Test_PositionKp, Test_AngleKp;
extern volatile float Test_Scale, Steering_DistanceTargetMm;
#define STEERING_DISTANCE_TOLERANCE_MM 5.0f
#define TEST_ANGLE_TOLERANCE 1.0f
/* 距离环周期，单位毫秒，须为基础控制周期的正整数倍。 */
#define STEERING_POSITION_PERIOD_MS (20u)
#if STEERING_POSITION_PERIOD_MS < STEERING_LOOP_PERIOD_MS || \
    STEERING_POSITION_PERIOD_MS % STEERING_LOOP_PERIOD_MS != 0
#error Invalid distance loop period
#endif

float Steering_AngleUpdate(float target, float actual);

void Steering_SetEnabled(uint8_t enabled);
void PID_Init(void);
void Steering_Tick5ms(void);
void Steering_GetState(Steering_State *s);

#endif
