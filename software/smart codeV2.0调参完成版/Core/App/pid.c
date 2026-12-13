#include "square.h"
#include "pid.h"
#include <math.h>
#include "gray.h"
#include "imu_app.h"
/* 依据实际底板的电机及初始化参考代码；灰度偏差经角速度及轮速控制后输出千分比脉宽调制。 */
volatile float Steering_Kp = STEERING_POS_KP;
volatile float Steering_Kd = STEERING_POS_KD;
volatile float Steering_TargetRPM = STEERING_TARGET_RPM;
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
volatile uint8_t Steering_DistanceEnable = STEERING_DISTANCE_ENABLE;
volatile float Steering_DistanceTargetMm = STEERING_DISTANCE_TARGET_MM;
static int64_t distance_counts;
static uint32_t distance_tick;
static float distance_rpm;
static Steering_State state;
static uint32_t corner_tick;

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
    return limit(STEERING_ANGLE_KP * e, -STEERING_ANGLE_OUT_MAX, STEERING_ANGLE_OUT_MAX);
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
    corner_tick = 0;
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
    state.left_pwm = speed_pi(0, state.left_target, lr);
    state.right_pwm = speed_pi(1, state.right_target, rr);
    output(state.left_pwm, state.right_pwm);
}

/* 每5毫秒调用，更新反馈和控制；必要输入无效时停车。 */
void Steering_Tick5ms(void)
{
    Gray_State gray;
    float e, d, rate;
    float target_rpm = limit(Steering_TargetRPM, 0, STEERING_WHEEL_RPM_MAX);
    SquarePhase phase = Square_Phase;
    float lr, rr;
    float base;
    uint8_t stop_reason, event;
    int dl, dr;
    Encoder_Sample(&dl, &dr);
    if (Steering_Enable)
        distance_counts += dl + dr;
    state.distance_mm = (float)distance_counts * (0.5f * ENCODER_MM_PER_COUNT);
    lr = dl * (60.0f / STEERING_LOOP_DT) / STEER_COUNTS_REV;
    state.left_rpm = (int)lr;
    rr = dr * (60.0f / STEERING_LOOP_DT) / STEER_COUNTS_REV;
    state.right_rpm = (int)rr;
    if (phase == SQ_STRAIGHT || phase == SQ_TURN)
    {
        if (!IMU_GetYawRate(&rate))
            Square_Phase = SQ_IMU_STOP;
        else
            Square_Update(rate, (dl + dr) * (0.5f * ENCODER_MM_PER_COUNT),
                          &base, &state.rate_target);
        if (phase != Square_Phase)
        {
            rate_tick = 0;
            rate_i = wheel_integral[0] = wheel_integral[1] = 0;
        }
        if (Square_Phase == SQ_DONE || Square_Phase == SQ_IMU_STOP)
        {
            output(0, 0);
            reset_control();
            return;
        }
        drive(limit(base, 0, target_rpm), rate, lr, rr, Square_Phase == SQ_TURN);
        return;
    }
    base = target_rpm;
    state.target_rpm = (int)base;
    if (Steering_Enable && Steering_DistanceEnable &&
        (state.distance_done || !(Steering_DistanceTargetMm > 0) ||
         state.distance_mm >= Steering_DistanceTargetMm - STEERING_DISTANCE_TOLERANCE_MM))
    {
        state.distance_done = 1;
        output(0, 0);
        reset_control();
        return;
    }
    Gray_GetState(&gray);
    stop_reason = !Steering_Enable                                        ? 1u
                  : !base                                                 ? 3u
                  : !IMU_GetYawRate(&rate)                                ? 4u
                  : (state.corner_state == STEERING_TRACK && !gray.valid) ? 2u
                                                                          : 0u;
    if (stop_reason)
    {
        if (!state.stop_reason)
        {
            state.stop_reason = stop_reason;
            state.stop_imu_age = IMU_ControlAgeMs();
            state.stop_yaw = state.corner_yaw;
            state.stop_target = state.corner_target;
            state.stop_corner_state = state.corner_state;
        }
        output(0, 0);
        reset_control();
        distance_tick = 0;
        return;
    }
    /* 有效控制周期结束上一次停车事件。 */
    state.stop_reason = 0;
    /* 按5毫秒周期积分校准后的角速度，右转为正。 */
    if (state.corner_state != STEERING_TRACK)
        state.corner_yaw += rate * STEERING_LOOP_DT;
    if (++corner_tick >= STEERING_CORNER_DIV)
    {
        corner_tick = 0;
        event = Element_Update(&state, &gray);
        if (event == ELEMENT_FINISHED)
            reset_control();
        else if (event == ELEMENT_RESET_LOOPS)
        {
            previous = rate_i = 0;
            have_previous = 0;
            wheel_integral[0] = wheel_integral[1] = 0;
            pos_tick = rate_tick = 0;
        }
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8,
                          state.corner_state == STEERING_TRACK ? GPIO_PIN_RESET : GPIO_PIN_SET);
    }
    /* Apply the arc speed before mixing left/right targets. */
    if (state.corner_state == STEERING_ARC && base > ELEMENT_ARC_BASE_RPM)
    {
        base = ELEMENT_ARC_BASE_RPM;
        state.target_rpm = (int)base;
    }
    if (Steering_DistanceEnable)
    {
        if (distance_tick == 0)
            distance_rpm = STEERING_POSITION_KP * (Steering_DistanceTargetMm - state.distance_mm);
        distance_tick =
            (distance_tick + 1u) % (STEERING_POSITION_PERIOD_MS / STEERING_LOOP_PERIOD_MS);
        base = limit(distance_rpm, 0, base);
    }
    /* 首次有效周期执行各环，后续在外环更新间隔内保持输出。 */
    if (pos_tick == 0)
    {
        if (state.corner_state == STEERING_ARC)
            state.rate_target = Element_ArcRate();
        else
        {
            e = gray.error1000 / 1000.0f;
            d = have_previous ? (e - previous) / STEERING_POS_DT : 0;
            state.rate_target = limit(Steering_Kp * e + Steering_Kd * d,
                                      -STEERING_POS_OUT_MAX, STEERING_POS_OUT_MAX);
            previous = e;
            have_previous = 1;
        }
    }
    pos_tick = (pos_tick + 1u) % STEERING_POS_DIV;
    drive(base, rate, lr, rr, 0);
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
    Steering_Enable = enabled ? 1u : 0u;
    reset_control();
    output(0, 0);
    __set_PRIMASK(mask);
}
