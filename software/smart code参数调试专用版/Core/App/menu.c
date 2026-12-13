#include "menu.h"
#include "pid.h"
#include "test_targets.h"
#include "oled.h"
#include <stdio.h>
#include <string.h>

enum { HOME, READY, RESULT };
static unsigned page, first;
static const char *names[TEST_COUNT] = {
    "1 Left RPM", "2 Right RPM", "3 Both RPM", "4 Yaw rate",
    "5 Line PD", "6 Encoder", "7 Position", "8 Angle"
};
static uint8_t stopped;
static uint8_t raw_prev=1, stable=1, held;
static uint32_t changed, pressed, last_draw;
/* 按键消抖：返回0表示无事件，1表示短按松手，2表示一次长按。 */
static int key(void)
{
    uint32_t now = HAL_GetTick();
    uint8_t raw = HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_0);
    if (raw != raw_prev)
    {
        raw_prev = raw;
        changed = now;
    }
    if (raw != stable && now - changed >= MENU_DEBOUNCE_MS)
    {
        stable = raw;
        if (!stable)
        {
            pressed = now;
            held = 0;
            /* 按下即停车，松手再判断是否退出，避免长按误启动。 */
            stopped = Steering_Enable && Test_Mode != TEST_METER;
            if (stopped)
                Steering_SetEnabled(0);
        }
        else if (!held)
            return 1;
    }
    if (!stable && !raw && !held && now - pressed >= MENU_LONG_PRESS_MS)
    {
        held = 1;
        return 2;
    }
    return 0;
}

/* 按16像素行距绘制文字，只写显存。 */
static void line(unsigned r, const char *s)
{
    OLED_ShowString(0, r * 16, (const uint8_t *)s);
}

void Menu_Init(void)
{
    GPIO_InitTypeDef io = {0};
    __HAL_RCC_GPIOE_CLK_ENABLE();
    io.Pin = GPIO_PIN_0;
    io.Mode = GPIO_MODE_INPUT;
    io.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOE, &io);
    page = HOME;
    first = 0;
    Test_Mode = TEST_LEFT;
    last_draw = HAL_GetTick() - MENU_REFRESH_MS;
}



static void handle(int event)
{
    if (page == HOME)
    {
        if (event == 2)
            page = READY;
        else
        {
            Test_Mode = (TestMode)((Test_Mode + 1) % TEST_COUNT);
            if (Test_Mode == 0) first = 0;
            if (Test_Mode >= first + 4) first++;
        }
    }
    else if (event == 1)
    {
        if (!stopped) Steering_SetEnabled(0);
        page = HOME;
    }
    else if (!stopped)
    {
        Steering_SetEnabled(!Steering_Enable);
        page = RESULT;
    }
}

static void list_modes(void)
{
    unsigned i;
    char b[20];
    for (i = 0; i < 4; ++i)
    {
        snprintf(b,sizeof b,"%c %s",first+i == Test_Mode ? '>' : ' ',names[first+i]);
        line(i,b);
    }
}

static int rounded_mm(float mm)
{
    return (int)(mm + (mm < 0 ? -0.5f : 0.5f));
}

static void meter_page(const Steering_State *s)
{
    char b[32];
    if (page == READY)
    {
        line(1, "READY");
        snprintf(b, sizeof b, "Push %d mm", rounded_mm(TEST_METER_MM));
        line(2, b);
    }
    else if (Steering_Enable)
    {
        line(1, "MEASURING");
        snprintf(b, sizeof b, "L: %d mm", rounded_mm(s->meter_left_mm));
        line(2, b);
        snprintf(b, sizeof b, "R: %d mm", rounded_mm(s->meter_right_mm));
        line(3, b);
    }
    else
    {
        snprintf(b, sizeof b, "AVG: %d mm", rounded_mm(s->distance_mm));
        line(1, b);
        snprintf(b, sizeof b, "ERR: %+d mm", rounded_mm(s->distance_mm - TEST_METER_MM));
        line(2, b);
        if (s->distance_mm > 0)
        {
            int k = (int)(TEST_METER_MM * 10000.0f / s->distance_mm + 0.5f);
            snprintf(b, sizeof b, "K: %d.%04d", k / 10000, k % 10000);
            line(3, b);
        }
        else
            line(3, "K: --");
    }
}

static void results(void)
{
    Steering_State s = {0};
    char b[32];
    int rpm = (int)Test_Rpm[Test_Mode];
    float goal, actual;
    if (page == RESULT) Steering_GetState(&s);
    line(0,names[Test_Mode]);
    if (Test_Mode == TEST_METER)
    {
        meter_page(&s);
        return;
    }
    line(1,page == READY ? "READY" : Steering_Enable ? "RUN" :
         s.stop_reason == 4 ? "IMU invalid" : s.stop_reason == 2 ? "Line lost" :
         s.distance_done ? "DONE" : "STOP");
    if (Test_Mode <= TEST_SPEED)
    {
        snprintf(b,sizeof b,"L%d/%d P%d",s.left_rpm,Test_Mode == TEST_RIGHT ? 0 : rpm,s.left_pwm);
        line(2,b);
        snprintf(b,sizeof b,"R%d/%d P%d",s.right_rpm,Test_Mode == TEST_LEFT ? 0 : rpm,s.right_pwm);
    }
    else if (Test_Mode == TEST_RATE || Test_Mode == TEST_LINE)
    {
        snprintf(b,sizeof b,"d/s %d/%d",(int)s.rate_actual,
                 (int)(Test_Mode == TEST_RATE ? Test_Rate : s.rate_target));
        line(2,b);
        if (Test_Mode == TEST_LINE)
            snprintf(b,sizeof b,"E%d RPM%d",(int)(s.line_error*1000),rpm);
        else
            snprintf(b,sizeof b,"L%d R%d",s.left_rpm,s.right_rpm);
    }
    else
    {
        goal = Test_Mode == TEST_ANGLE ? Test_Angle : Steering_DistanceTargetMm;
        actual = Test_Mode == TEST_ANGLE ? s.corner_yaw : s.distance_mm;
        snprintf(b,sizeof b,"%s %d/%d",Test_Mode == TEST_ANGLE ? "deg":"mm",(int)actual,(int)goal);
        line(2,b);
        snprintf(b,sizeof b,"Err x10 %d",(int)((goal-actual)*10));
    }
    line(3,b);
}


void Menu_Poll(void)
{
    int event = key();
    if (event) handle(event);
    if (!event && HAL_GetTick()-last_draw < MENU_REFRESH_MS) return;
    last_draw = HAL_GetTick();
    memset(OLED_GRAM,0,sizeof OLED_GRAM);
    if (page == HOME) list_modes();
    else results();
    OLED_Refresh_Gram();
}
