#pragma once
void Menu_Init(void);
void Menu_Poll(void);

/* 按键消抖时间，单位毫秒，取正值。 */
#define MENU_DEBOUNCE_MS 25

/* 积分及微分增益微调步长，以百分之一为单位，取正整数。 */
#define MENU_GAIN_FINE_STEP 1

/* 菜单增益上限，以百分之一为单位；10000表示100.00。 */
#define MENU_GAIN_MAX 10000

/* 比例增益调节步长，以百分之一为单位；10表示0.10，取正整数。 */
#define MENU_GAIN_COARSE_STEP 10

/* 页面刷新周期，单位毫秒，取正值。 */
#define MENU_REFRESH_MS 100

/* 长按阈值，单位毫秒，应大于消抖时间。 */
#define MENU_LONG_PRESS_MS 700
