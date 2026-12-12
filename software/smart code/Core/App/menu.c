#include "menu.h"
#include "main.h"
#include "oled.h"
#include "gray_display.h"
#include "imu_app.h"
#include "pid.h"
#include "gray.h"
#include <stdio.h>
#include <string.h>
/* PE0 active low; short on release, long once after 700ms. */
static unsigned page, cursor, param, action, loop;
static int value;
static uint8_t raw_prev = 1, stable = 1, held;
static uint32_t changed, pressed, last_draw;

enum
{
    HOME,
    GRAY,
    MOTOR,
    TRACK,
    IMU,
    LOOPS,
    PARAM,
    ACTION,
    EDIT
};

static const char *loops[] = {"Steering PID", "Yaw rate PI", "Speed PI", "Back"};
static const char *names[3][6] = {
    {"Kp", "Ki", "Kd", "Back"},
    {"Kp", "Ki", "Back", 0},
    {"Left Kp", "Left Ki", "Right Kp", "Right Ki", "Target RPM", "Back"}};
static volatile float *gains[3][5] = {
    {&Steering_Kp, &Steering_Ki, &Steering_Kd},
    {&Steering_RateKp, &Steering_RateKi, 0},
    {&Steering_SpeedLeftKp, &Steering_SpeedLeftKi, &Steering_SpeedRightKp, &Steering_SpeedRightKi, &Steering_TargetRPM}};

/* 返回当前控制环的菜单项数量，包含返回项。 */
static unsigned param_count(void)
{
    return loop == 2 ? 6u : (loop == 1 ? 3u : 4u);
}

/* 判断当前编辑项是否为目标转速，以选择数值单位和步长。 */
static int is_rpm(void)
{
    return loop == 2 && param == 4;
}

/* 扫描 PE0 按键并进行 25ms 消抖；返回 0 无事件、1 松手短按、2 达到 700ms 的单次长按。 */
static int key(void)
{
    uint32_t now = HAL_GetTick();
    uint8_t raw = HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_0);
    if (raw != raw_prev)
    {
        raw_prev = raw;
        changed = now;
    }
    if (raw != stable && now - changed >= 25)
    {
        stable = raw;
        if (!stable)
        {
            pressed = now;
            held = 0;
        }
        else if (!held)
            return 1;
    }
    if (!stable && !raw && !held && now - pressed >= 700)
    {
        held = 1;
        return 2;
    }
    return 0;
}

/* 在第 r 行显示文本，每行间隔 16 像素；这里只写显存。 */
static void line(unsigned r, const char *s)
{
    OLED_ShowString(0, r * 16, (const uint8_t *)s);
}

/* 绘制当前菜单或监控页面，并将显存刷新到 OLED。 */
static void draw(void)
{
    char b[24];
    unsigned i, n;
    const char *home[] = {"Start tracking", "Gray monitor", "Motor monitor", "PID settings", "IMU monitor"};
    const char *ops[] = {"Increase", "Decrease", "Done"};
    if (page == GRAY)
    {
        GrayDisplay_Update();
        return;
    }
    if (page == IMU)
    {
        IMU_Page();
        return;
    }
    memset(OLED_GRAM, 0, sizeof(OLED_GRAM));
    if (page == HOME || page == LOOPS || page == PARAM)
    {
        for (i = 0; i < 4; i++)
        {
            n = cursor / 4 * 4 + i;
            if (n >= (page == HOME ? 5u : page == LOOPS ? 4u
                                                        : param_count()))
                break;
            snprintf(b, sizeof(b), "%c%s", n == cursor ? '>' : ' ', page == HOME ? home[n] : page == LOOPS ? loops[n]
                                                                                                           : names[loop][n]);
            line(i, b);
        }
    }
    else if (page == TRACK)
    {
        Gray_State g;
        Steering_State motor;
        float rate;
        Gray_GetState(&g);
        Steering_GetState(&motor);
        if (!Steering_Enable) line(0,"STOPPED");
        else if (!g.valid) line(0,"WAIT: GRAY");
        else if (motor.target_rpm <= 0) line(0,"WAIT: RPM=0");
        else if (!IMU_GetYawRate(&rate)) line(0,"WAIT: IMU");
        else line(0,"RUNNING");
        snprintf(b,sizeof(b),"L:%d R:%d",motor.left_rpm,motor.right_rpm);
        line(1,b);
        line(2,Steering_Enable?"Long: stop":"Long: start");
        line(3,"Short: back/stop");
    }
    else if (page == ACTION || page == EDIT)
    {
        if (is_rpm())
            snprintf(b, sizeof(b), "RPM:%d", value);
        else
            snprintf(b, sizeof(b), "%s:%d.%02d", names[loop][param], value / 100, value % 100);
        line(0, b);
        if (page == ACTION)
            for (i = 0; i < 3; i++)
            {
                snprintf(b, sizeof(b), "%c%s", action == i ? '>' : ' ', ops[i]);
                line(i + 1, b);
            }
        else
        {
            line(1, ops[action]);
            line(2, "Short: step");
            line(3, "Long: back");
        }
    }
    else
    {
        Steering_State s;
        Steering_GetState(&s);
        line(0, Steering_Enable ? "RUN S:STOP" : "STOP L:BACK");
        snprintf(b, sizeof(b), "L:%d R:%d", s.left_rpm, s.right_rpm);
        line(1, b);
        snprintf(b, sizeof(b), "Target:%d RPM", s.target_rpm);
        line(2, b);
        line(3, "5ms cascade PID");
    }
    OLED_Refresh_Gram();
}

/* 初始化菜单按键，选择首页并使首次轮询立即刷新。 */
void Menu_Init(void)
{
    GPIO_InitTypeDef io = {0};
    __HAL_RCC_GPIOE_CLK_ENABLE();
    io.Pin = GPIO_PIN_0;
    io.Mode = GPIO_MODE_INPUT;
    io.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOE, &io);
    page = HOME;
    cursor = 0;
    last_draw = HAL_GetTick() - 100u;
}

/* 在主循环处理按键、页面切换和参数编辑；有事件或间隔达到 100ms 时刷新页面。 */
void Menu_Poll(void)
{
    int e = key();
    if (page == TRACK && e)
    {
        if (e == 2) Steering_SetEnabled(!Steering_Enable);
        else {Steering_SetEnabled(0);page=HOME;cursor=0;}
    }
    else if (Steering_Enable && e)
    {
        Steering_SetEnabled(0);
        page = HOME;
        cursor = 0;
    }
    else if (e)
    {
        if (page == HOME)
        {
            if (e == 1)
                cursor = (cursor + 1) % 5;
            else
                switch (cursor)
                {
                case 0:
                    page = TRACK;
                    break;
                case 1:
                    page = GRAY;
                    break;
                case 2:
                    page = MOTOR;
                    break;
                case 3:
                    page = LOOPS;
                    cursor = 0;
                    break;
                case 4:
                    page = IMU;
                    break;
                default:
                    page = HOME;
                    cursor = 0;
                    break;
                }
        }
        else if (page == LOOPS)
        {
            if (e == 1)
                cursor = (cursor + 1) % 4;
            else if (cursor == 3)
            {
                page = HOME;
                cursor = 3;
            }
            else
            {
                loop = cursor;
                page = PARAM;
                cursor = 0;
            }
        }
        else if (page == PARAM)
        {
            if (e == 1)
                cursor = (cursor + 1) % param_count();
            else if (cursor == param_count() - 1)
            {
                page = LOOPS;
                cursor = loop;
            }
            else
            {
                param = cursor;
                action = 0;
                page = ACTION;
                value = (int)(*gains[loop][param] * (is_rpm() ? 1.0f : 100.0f) + 0.5f);
            }
        }
        else if (page == ACTION)
        {
            if (e == 1)
                action = (action + 1) % 3;
            else if (action == 2)
            {
                if (!Steering_Enable)
                    *gains[loop][param] = value / (is_rpm() ? 1.0f : 100.0f);
                page = PARAM;
                cursor = param;
            }
            else
                page = EDIT;
        }
        else if (page == EDIT)
        {
            if (e == 2)
                page = ACTION;
            else
            {
                int step = is_rpm() ? 1 : ((param == 0 || (loop == 2 && param == 2)) ? 10 : 1);
                int max = is_rpm() ? (int)STEERING_WHEEL_RPM_MAX : 10000;
                value += action == 0 ? step : -step;
                if (value < 0)
                    value = 0;
                if (value > max)
                    value = max;
            }
        }
        else if (e == 2)
        {
            page = HOME;
            cursor = 0;
        }
    }
    /* Monitor short presses do not add blocking OLED transfers. */
    if ((e && !((page == IMU || page == GRAY) && e == 1)) || HAL_GetTick() - last_draw >= 100)
    {
        last_draw = HAL_GetTick();
        draw();
    }
}
