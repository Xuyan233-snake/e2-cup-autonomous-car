#include "pid.h"
#include <math.h>
#include "gray.h"
#include "imu_app.h"
/* L150 SE reference: App/motor.c, encoder.c and vehicle_init.h.
 * Gains use sensor-weight error and seconds. PWM units: per mille.
 * Cascade: gray -> right-positive deg/s -> RPM -> PWM. */
volatile float Steering_Kp = STEERING_POS_KP;
volatile float Steering_Ki = STEERING_POS_KI;
volatile float Steering_Kd = STEERING_POS_KD;
volatile float Steering_TargetRPM = STEERING_TARGET_RPM;
volatile int Steering_BasePWM = STEERING_BASE_PWM;
volatile uint8_t Steering_Enable = STEERING_RUN_ENABLE; /* Set to 1 in debugger to run. */
volatile float Steering_RateKp = STEERING_RATE_KP, Steering_RateKi = STEERING_RATE_KI;
volatile float Steering_SpeedLeftKp = STEERING_SPEED_LEFT_KP, Steering_SpeedLeftKi = STEERING_SPEED_LEFT_KI;
volatile float Steering_SpeedRightKp = STEERING_SPEED_RIGHT_KP, Steering_SpeedRightKi = STEERING_SPEED_RIGHT_KI;
static float rate_i, wheel_integral[2];
static float integral, previous;
static uint8_t have_previous;
static uint32_t pos_tick, rate_tick;
static uint16_t last_left, last_right;
static Steering_State state;

/* 将 v 限制在 [a, b] 范围内。 */
static float limit(float v, float a, float b)
{
    return v < a ? a : (v > b ? b : v);
}

/* 预留控制环：增益和限幅默认置零，未接入定时控制流程。 */
PID_Loop Steering_AnglePID = {0};
PID_Loop Steering_PositionPID = {0};

/* 清空控制历史，保留增益和限幅参数。 */
void PID_LoopReset(PID_Loop *p)
{
    p->integral = p->previous = 0;
    p->have_previous = 0;
}

/* 计算位置式 PID；dt 单位为秒，输出及积分均限幅。 */
static float loop_pid(PID_Loop *p, float e, float dt, uint8_t angle)
{
    float d, candidate, u;
    if (!(dt > 0) || !(p->output_max > 0) || !(p->integral_max >= 0))
    {
        PID_LoopReset(p);
        return 0;
    }
    d = p->have_previous ? e - p->previous : 0;
    if (angle && d > 180.0f)
        d -= 360.0f;
    if (angle && d < -180.0f)
        d += 360.0f;
    d /= dt;
    candidate = limit(p->integral + e * dt, -p->integral_max, p->integral_max);
    u = p->kp * e + p->ki * candidate + p->kd * d;
    if ((u <= p->output_max && u >= -p->output_max) || (u > p->output_max && e < 0) || (u < -p->output_max && e > 0))
        p->integral = candidate;
    p->previous = e;
    p->have_previous = 1;
    return limit(p->kp * e + p->ki * p->integral + p->kd * d, -p->output_max, p->output_max);
}

/* 航向角度环：输入为有限角度，单位 deg、正方向一致；采用最短转角。 */
float Steering_AngleUpdate(float target, float actual, float dt)
{
    float e = fmodf(target - actual, 360.0f);
    if (e > 180.0f)
        e -= 360.0f;
    if (e < -180.0f)
        e += 360.0f;
    return loop_pid(&Steering_AnglePID, e, dt, 1);
}

/* 行驶位置环：目标和反馈使用相同位置单位，仅返回计算结果。 */
float Steering_PositionUpdate(float target, float actual, float dt)
{
    return loop_pid(&Steering_PositionPID, target - actual, dt, 0);
}

/* 配置指定引脚的复用功能，采用上拉、高速推挽输出。 */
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

/* 初始化编码器定时器，清零计数并启动计数。 */
static void encoder(TIM_TypeDef *t)
{
    t->CR1 = 0;
    t->PSC = 0;
    t->ARR = 65535;
    t->CCMR1 = 0x3131;
    t->CCER = 0;
    t->SMCR = 3;
    t->EGR = 1;
    t->CNT = 0;
    t->SR = 0;
    t->CR1 = 1;
}

/* 配置 PWM 周期并启动定时器；dual 非零时同时启用第二通道。 */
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

/* 输出左右轮 PWM，输入按千分比限幅到 ±1000；零值停车。 */
static void output(int l, int r)
{
    uint32_t period = TIM9->ARR + 1;
    l = (int)(limit((float)l, -1000, 1000) * (float)period / 1000);
    r = (int)(limit((float)r, -1000, 1000) * (float)period / 1000);
    /* SE bridge polarity: both channels high means stop. */
    TIM10->CCR1 = l > 0 ? period : period + l;
    TIM11->CCR1 = l > 0 ? period - l : period;
    TIM9->CCR1 = r > 0 ? period : period + r;
    TIM9->CCR2 = r > 0 ? period - r : period;
}

/* 初始化电机 PWM、编码器及对应引脚，初始输出为停车。 */
void PID_Init(void)
{
    uint32_t clock = HAL_RCC_GetPCLK2Freq();
    if (RCC->CFGR & RCC_CFGR_PPRE2)
        clock *= 2;
    __HAL_RCC_GPIOA_CLK_ENABLE();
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
    af(GPIOA, GPIO_PIN_15, GPIO_AF1_TIM2);
    af(GPIOB, GPIO_PIN_3, GPIO_AF1_TIM2);
    af(GPIOB, GPIO_PIN_4 | GPIO_PIN_5, GPIO_AF2_TIM3);
    encoder(TIM2);
    encoder(TIM3);
    output(0, 0);
}

/* 清空控制积分、历史误差和分频计数，复位目标值及输出状态。 */
static void reset_control(void)
{
    integral = previous = rate_i = 0;
    have_previous = 0;
    pos_tick = rate_tick = 0;
    wheel_integral[0] = wheel_integral[1] = 0;
    state.rate_target = state.rate_actual = state.left_target = state.right_target = 0;
    state.left_pwm = state.right_pwm = 0;
}

/* Position PI: PWM per mille, speed RPM, Ki uses seconds.
 * Conditional integration permits unwinding while output is saturated. */
/* 计算单轮速度 PI；n 为轮索引，target/actual 单位为 RPM，返回 PWM 千分比。 */
static int speed_pi(int n, float target, float actual)
{
    /* n=0: left, n=1: right; gains and integrals are independent. */
    float kp = n == 0 ? Steering_SpeedLeftKp : Steering_SpeedRightKp;
    float ki = n == 0 ? Steering_SpeedLeftKi : Steering_SpeedRightKi;
    float e = target - actual;
    float candidate = limit(wheel_integral[n] + e * STEERING_LOOP_DT, -STEERING_SPEED_INTEGRAL_MAX, STEERING_SPEED_INTEGRAL_MAX);
    float u = kp * e + ki * candidate;
    if ((u <= STEERING_SPEED_PWM_MAX && u >= -STEERING_SPEED_PWM_MAX) || (u > STEERING_SPEED_PWM_MAX && e < 0) || (u < -STEERING_SPEED_PWM_MAX && e > 0))
        wheel_integral[n] = candidate;
    return (int)limit(kp * e + ki * wheel_integral[n], -STEERING_SPEED_PWM_MAX, STEERING_SPEED_PWM_MAX);
}

/* 每 5ms 在定时中断中调用，更新测速及现有控制计算；使能或传感器条件不满足时停车。 */
void Steering_Tick5ms(void)
{
    Gray_State gray;
    float e, d, u, candidate, headroom, rate, re, diff, bound;
    float lr, rr;
    int base;
    uint16_t left = (uint16_t)TIM2->CNT, right = (uint16_t)TIM3->CNT;
    int dl = (int16_t)(left - last_left), dr = -(int)(int16_t)(right - last_right);
    last_left = left;
    last_right = right;
    lr = dl * (60.0f / STEERING_LOOP_DT) / STEER_COUNTS_REV;
    state.left_rpm = (int)lr;
    rr = dr * (60.0f / STEERING_LOOP_DT) / STEER_COUNTS_REV;
    state.right_rpm = (int)rr;
    state.target_rpm = (int)limit(Steering_TargetRPM, 0, STEERING_WHEEL_RPM_MAX);
    Gray_GetState(&gray);
    base = state.target_rpm;
    if (!Steering_Enable || !gray.valid || !base || !IMU_GetYawRate(&rate))
    {
        output(0, 0);
        reset_control();
        return;
    }
    /* Run all stages on the first valid tick; hold outer outputs between updates. */
    if (pos_tick == 0)
    {
    headroom = STEERING_POS_OUT_MAX;
    e = gray.error1000 / 1000.0f;
    d = have_previous ? (e - previous) / STEERING_POS_DT : 0;
    candidate = limit(integral + e * STEERING_POS_DT, -STEERING_POS_INTEGRAL_MAX,
                      STEERING_POS_INTEGRAL_MAX);
    u = Steering_Kp * e + Steering_Ki * candidate + Steering_Kd * d;
    if ((u <= headroom && u >= -headroom) || (u > headroom && e < 0) || (u < -headroom && e > 0))
        integral = candidate;
    u = limit(Steering_Kp * e + Steering_Ki * integral + Steering_Kd * d, -headroom, headroom);
    previous = e;
    have_previous = 1;
    /* Line on right -> positive error -> left wheel faster. */
    state.rate_target = u;
    }
    pos_tick = (pos_tick + 1u) % STEERING_POS_DIV;
    state.rate_actual = rate;
    if (rate_tick == 0)
    {
    re = state.rate_target - rate;
    bound = (float)(base < STEERING_WHEEL_RPM_MAX - base ? base : STEERING_WHEEL_RPM_MAX - base);
    candidate = limit(rate_i + re * STEERING_RATE_DT, -STEERING_RATE_INTEGRAL_MAX, STEERING_RATE_INTEGRAL_MAX);
    diff = Steering_RateKp * re + Steering_RateKi * candidate;
    if ((diff <= bound && diff >= -bound) || diff * re < 0)
        rate_i = candidate;
    diff = limit(Steering_RateKp * re + Steering_RateKi * rate_i, -bound, bound);
    state.left_target = base + diff;
    state.right_target = base - diff;
    }
    rate_tick = (rate_tick + 1u) % STEERING_RATE_DIV;
    state.left_pwm = speed_pi(0, state.left_target, lr);
    state.right_pwm = speed_pi(1, state.right_target, rr);
    output(state.left_pwm, state.right_pwm);
}

/* 在临界区复制电机状态快照；s 必须指向有效的输出结构体。 */
void Steering_GetState(Steering_State *s)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    *s = state;
    __set_PRIMASK(mask);
}

/* 设置运行使能，同时清空控制历史并将当前电机输出归零。 */
void Steering_SetEnabled(uint8_t enabled)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    Steering_Enable = enabled ? 1u : 0u;
    reset_control();
    output(0, 0);
    __set_PRIMASK(mask);
}
