
#include "pid.h"
#include "vofa.h"
#include "test_targets.h"
#include <math.h>
#include "gray.h"
#include "imu_app.h"
/* 依据实际底板的电机及初始化参考代码；灰度偏差经角速度及轮速控制后输出千分比脉宽调制。 */
volatile float Steering_Kp = STEERING_POS_KP;
volatile float Steering_Kd = STEERING_POS_KD;
/* 按 TestMode 顺序排列，角度模式原地转动。 */
volatile float Test_Rpm[TEST_COUNT] = {
    TEST_LEFT_RPM, TEST_RIGHT_RPM,
    TEST_SPEED_RPM, TEST_RATE_BASE_RPM, TEST_LINE_RPM,
    0, TEST_POSITION_MAX_RPM, 0
};
volatile uint8_t Steering_Enable = STEERING_RUN_ENABLE; /* 调试器中设为1可允许运行。 */
volatile float Steering_RateKp = STEERING_RATE_KP, Steering_RateKi = STEERING_RATE_KI;
volatile float Steering_SpeedLeftKp = STEERING_SPEED_LEFT_KP,
               Steering_SpeedLeftKi = STEERING_SPEED_LEFT_KI;
volatile float Steering_SpeedRightKp = STEERING_SPEED_RIGHT_KP,
               Steering_SpeedRightKi = STEERING_SPEED_RIGHT_KI;
static float rate_i, wheel_integral[2];
static float previous;
static uint8_t have_previous;
static uint32_t pos_tick, rate_tick;
volatile TestMode Test_Mode;
volatile float Test_Rate = TEST_RATE_DPS, Test_Angle = TEST_ANGLE_DEG;
volatile float Test_PositionKp = STEERING_POSITION_KP, Test_AngleKp = STEERING_ANGLE_KP;
volatile float Test_Scale = TEST_POSITION_SCALE;
volatile float Steering_DistanceTargetMm = TEST_POSITION_MM;
static unsigned coast;
static int64_t distance_counts;
static Steering_State state;
static int32_t meter_left, meter_right;

/* 手推标定按原始计数累计，回推时扣减里程。 */
static void meter_add(int dl, int dr)
{
    const float mm = ENCODER_MM_PER_COUNT / ENCODER_DISTANCE_CALIBRATION;
    meter_left += dl;
    meter_right += dr;
    state.meter_left_mm = meter_left * mm;
    state.meter_right_mm = meter_right * mm;
    state.distance_mm = (state.meter_left_mm + state.meter_right_mm) * 0.5f;
}
static uint32_t distance_tick;
static float distance_rpm;


/* 将输入限制在指定上下限之间。 */
static float limit(float v, float a, float b)
{
    return v < a ? a : (v > b ? b : v);
}

/* 航向误差取最短转向，单位为度。 */
float Steering_AngleUpdate(float target, float actual)
{
    float e = fmodf(target - actual, 360.0f);
    if (e > 180.0f)
        e -= 360.0f;
    if (e < -180.0f)
        e += 360.0f;
    return limit(Test_AngleKp * e, -STEERING_ANGLE_OUT_MAX, STEERING_ANGLE_OUT_MAX);
}
/* 配置上拉、高速推挽复用引脚。 */
static void af(GPIO_TypeDef *port, uint32_t pin, uint32_t alternate)
{
    GPIO_InitTypeDef io = {0};
    io.Pin = pin;
    io.Mode = GPIO_MODE_AF_PP;
    io.Pull = GPIO_PULLUP;
    io.Speed = GPIO_SPEED_FREQ_HIGH;
    io.Alternate = alternate;
    HAL_GPIO_Init(port, &io);
}

/* 按给定周期启动脉宽调制，双通道标志有效时启用第二通道。 */
static void pwm(TIM_TypeDef *t, uint32_t period, int dual)
{
    t->CR1 = 0;
    t->PSC = 0;
    t->ARR = period - 1;
    t->CCMR1 = dual ? 0x6868 : 0x68;
    t->CCER = dual ? 0x11 : 1;
    t->CCR1 = period;
    t->CCR2 = period;
    t->EGR = 1;
    t->CR1 = 0x81;
}

/* 左右轮输出限幅至正负1000千分比，零值停车。 */
static void output(int l, int r)
{
    uint32_t period = TIM9->ARR + 1;
    l = (int)(limit((float)l, -1000, 1000) * (float)period / 1000);
    r = (int)(limit((float)r, -1000, 1000) * (float)period / 1000);
    /* 该底板桥臂两端均为高电平时停车。 */
    TIM10->CCR1 = l > 0 ? period : period + l;
    TIM11->CCR1 = l > 0 ? period - l : period;
    TIM9->CCR1 = r > 0 ? period : period + r;
    TIM9->CCR2 = r > 0 ? period - r : period;
}

/* 初始化电机输出及编码器，初始停车。 */
void PID_Init(void)
{
    GPIO_InitTypeDef buzzer_io = {0};
    uint32_t clock = HAL_RCC_GetPCLK2Freq();
    if (RCC->CFGR & RCC_CFGR_PPRE2)
        clock *= 2;
    __HAL_RCC_GPIOA_CLK_ENABLE();
    /* 实际底板蜂鸣器位于第八号端口引脚，高电平有效，依据厂家资源表。 */
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_RESET);
    buzzer_io.Pin = GPIO_PIN_8;
    buzzer_io.Mode = GPIO_MODE_OUTPUT_PP;
    buzzer_io.Pull = GPIO_NOPULL;
    buzzer_io.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &buzzer_io);
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();
    __HAL_RCC_TIM2_CLK_ENABLE();
    __HAL_RCC_TIM3_CLK_ENABLE();
    __HAL_RCC_TIM9_CLK_ENABLE();
    __HAL_RCC_TIM10_CLK_ENABLE();
    __HAL_RCC_TIM11_CLK_ENABLE();
    pwm(TIM9, clock / STEERING_PWM_FREQUENCY_HZ, 1);
    pwm(TIM10, clock / STEERING_PWM_FREQUENCY_HZ, 0);
    pwm(TIM11, clock / STEERING_PWM_FREQUENCY_HZ, 0);
    af(GPIOB, GPIO_PIN_8, GPIO_AF3_TIM10);
    af(GPIOB, GPIO_PIN_9, GPIO_AF3_TIM11);
    af(GPIOE, GPIO_PIN_5 | GPIO_PIN_6, GPIO_AF3_TIM9);
    Encoder_Init();
    output(0, 0);
}

/* 清空积分、历史、分频计数、目标及输出。 */
static void reset_control(void)
{
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_RESET);
    state.corner_advance_mm = 0;
    Element_Reset();
    state.corner_state = STEERING_TRACK;
    state.corner_yaw = state.corner_target = 0;

    previous = rate_i = 0;
    have_previous = 0;
    pos_tick = rate_tick = 0;
    wheel_integral[0] = wheel_integral[1] = 0;
    state.rate_target = state.rate_actual = state.left_target = state.right_target = 0;
    state.left_pwm = state.right_pwm = 0;
}

/* 位置式比例积分速度控制：输出为千分比，转速为每分钟转数，积分按秒计算；饱和时允许反向消除积分。 */
/* 计算单轮速度控制，轮索引选择左右轮，输出单位为千分比。 */
static int speed_pi(int n, float target, float actual)
{
    /* 索引0为左轮，1为右轮；增益及积分相互独立。 */
    float kp = n == 0 ? Steering_SpeedLeftKp : Steering_SpeedRightKp;
    float ki = n == 0 ? Steering_SpeedLeftKi : Steering_SpeedRightKi;
    float e = target - actual;
    float candidate = limit(wheel_integral[n] + e * STEERING_LOOP_DT, -STEERING_SPEED_INTEGRAL_MAX,
                            STEERING_SPEED_INTEGRAL_MAX);
    float u = kp * e + ki * candidate;
    if ((u <= STEERING_SPEED_PWM_MAX && u >= -STEERING_SPEED_PWM_MAX) ||
        (u > STEERING_SPEED_PWM_MAX && e < 0) || (u < -STEERING_SPEED_PWM_MAX && e > 0))
        wheel_integral[n] = candidate;
    return (int)limit(kp * e + ki * wheel_integral[n], -STEERING_SPEED_PWM_MAX,
                      STEERING_SPEED_PWM_MAX);
}

static void wheels(float lr, float rr)
{
    state.left_pwm = Test_Mode == TEST_RIGHT ? 0 : speed_pi(0, state.left_target, lr);
    state.right_pwm = Test_Mode == TEST_LEFT ? 0 : speed_pi(1, state.right_target, rr);
    output(state.left_pwm, state.right_pwm);
}

static void drive(float base, float rate, float lr, float rr, int pivot)
{
    float re, bound, candidate, diff;
    state.rate_actual = rate;
    if (rate_tick == 0)
    {
        re = state.rate_target - rate;
        bound = pivot ? STEERING_WHEEL_RPM_MAX :
            (float)(base < STEERING_WHEEL_RPM_MAX - base ? base : STEERING_WHEEL_RPM_MAX - base);
        /* 仅原地转向允许两轮目标反向。 */
        candidate = limit(rate_i + re * STEERING_RATE_DT, -STEERING_RATE_INTEGRAL_MAX,
                          STEERING_RATE_INTEGRAL_MAX);
        diff = Steering_RateKp * re + Steering_RateKi * candidate;
        if ((diff <= bound && diff >= -bound) || diff * re < 0)
            rate_i = candidate;
        diff = limit(Steering_RateKp * re + Steering_RateKi * rate_i, -bound, bound);
        state.left_target = base + diff;
        state.right_target = base - diff;
    }
    rate_tick = (rate_tick + 1u) % STEERING_RATE_DIV;
    wheels(lr, rr);
}

/* 停车后继续采集一秒，保留惯性滑行产生的误差。 */
static void stop_test(uint8_t reason)
{
    Steering_Enable = 0;
    state.stop_reason = reason;
    state.distance_done = reason == 0;
    state.left_target = state.right_target = state.rate_target = 0;
    state.left_pwm = state.right_pwm = 0;
    output(0, 0);
    coast = 1000u / STEERING_LOOP_PERIOD_MS;
}

static void control_tick(void)
{
    Gray_State gray;
    float lr, rr, rate = 0, e, d;
    float base = Test_Rpm[Test_Mode];
    int dl, dr;
    Encoder_Sample(&dl, &dr);
    if (!Steering_Enable && !coast)
        return;
    if (Test_Mode == TEST_METER)
    {
        meter_add(dl, dr);
        return;
    }
    distance_counts += dl + dr;
    state.distance_mm = (float)distance_counts * (0.5f * ENCODER_MM_PER_COUNT /
                        ENCODER_DISTANCE_CALIBRATION);
    if (Test_Mode == TEST_POSITION)
        state.distance_mm *= Test_Scale;
    lr = dl * (60.0f / STEERING_LOOP_DT) / STEER_COUNTS_REV;
    rr = dr * (60.0f / STEERING_LOOP_DT) / STEER_COUNTS_REV;
    state.left_rpm = (int)lr;
    state.right_rpm = (int)rr;
    if (coast)
    {
        --coast;
        if ((Test_Mode == TEST_ANGLE || Test_Mode == TEST_POSITION) && IMU_GetYawRate(&rate))
        {
            state.rate_actual = rate;
            if (Test_Mode == TEST_ANGLE)
                state.corner_yaw += rate * STEERING_LOOP_DT;
        }
        return;
    }
    if (Test_Mode <= TEST_SPEED)
    {
        state.left_target = Test_Mode == TEST_RIGHT ? 0 : base;
        state.right_target = Test_Mode == TEST_LEFT ? 0 : base;
        wheels(lr, rr);
        return;
    }
    if (!IMU_GetYawRate(&rate))
    {
        stop_test(4);
        return;
    }
    switch (Test_Mode)
    {
    case TEST_RATE:
        state.rate_target = Test_Rate;
        break;
    case TEST_LINE:
        Gray_GetState(&gray);
        if (!gray.valid)
        {
            stop_test(2);
            return;
        }
        state.line_error = gray.error1000 * 0.001f;
        if (!pos_tick)
        {
            e = state.line_error;
            d = have_previous ? (e - previous) / STEERING_POS_DT : 0;
            state.rate_target = limit(Steering_Kp * e + Steering_Kd * d,
                                      -STEERING_POS_OUT_MAX, STEERING_POS_OUT_MAX);
            previous = e;
            have_previous = 1;
        }
        pos_tick = (pos_tick + 1u) % STEERING_POS_DIV;
        break;
    case TEST_POSITION:
        e = Steering_DistanceTargetMm - state.distance_mm;
        if (e <= STEERING_DISTANCE_TOLERANCE_MM)
        {
            stop_test(0);
            return;
        }
        if (!distance_tick)
            distance_rpm = limit(Test_PositionKp * e, 0, base);
        distance_tick = (distance_tick + 1u) % (STEERING_POSITION_PERIOD_MS / STEERING_LOOP_PERIOD_MS);
        base = distance_rpm;
        state.rate_target = 0;
        break;
    case TEST_ANGLE:
        state.corner_yaw += rate * STEERING_LOOP_DT;
        e = Test_Angle - state.corner_yaw;
        if ((Test_Angle >= 0 ? e : -e) <= TEST_ANGLE_TOLERANCE)
        {
            stop_test(0);
            return;
        }
        if (!rate_tick)
            state.rate_target = limit(Test_AngleKp * e, -STEERING_ANGLE_OUT_MAX, STEERING_ANGLE_OUT_MAX);
        break;
    default:
        break;
    }
    drive(base, rate, lr, rr, base == 0);
}

/* 仅在速度环和角速度环运行期间上传本周期反馈。 */
void Steering_Tick5ms(void)
{
    control_tick();
    if (Steering_Enable && Test_Mode <= TEST_RATE)
        VOFA_Send(&state);
}

/* 在临界区复制电机状态，输出指针必须有效。 */
void Steering_GetState(Steering_State *s)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    *s = state;
    __set_PRIMASK(mask);
}

/* 设置运行使能，清空控制历史并将当前输出归零。 */
void Steering_SetEnabled(uint8_t enabled)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    coast = 0;
    state.line_error = 0;
    state.stop_reason = 0;
    state.stop_yaw = state.stop_target = 0;
    state.stop_corner_state = STEERING_TRACK;
    if (enabled)
    {
        Encoder_ResetSample();
        distance_counts = 0;
        state.distance_mm = 0;
        state.distance_done = 0;
    }
    distance_tick = 0;
    distance_rpm = 0;
    if (Test_Mode == TEST_METER)
    {
        if (enabled)
        {
            meter_left = meter_right = 0;
            state.meter_left_mm = state.meter_right_mm = 0;
        }
        else if (Steering_Enable)
        {
            /* 锁定前补上最后不足 5 ms 的计数。 */
            int dl, dr;
            Encoder_Sample(&dl, &dr);
            meter_add(dl, dr);
        }
    }
    Steering_Enable = enabled ? 1u : 0u;
    reset_control();
    if (Test_Mode == TEST_METER && enabled)
    {
        /* SE 的 AT8236 双低为高阻滑行，结束或退出后恢复双高制动。 */
        TIM10->CCR1 = TIM11->CCR1 = 0;
        TIM9->CCR1 = TIM9->CCR2 = 0;
    }
    else
        output(0, 0);
    __set_PRIMASK(mask);
}
