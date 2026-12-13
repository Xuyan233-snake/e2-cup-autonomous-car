#pragma once
void Menu_Init(void);
void Menu_Poll(void);

/* 按键消抖时间，单位毫秒，取正值。 */
#define MENU_DEBOUNCE_MS 25

/* 页面刷新周期，单位毫秒，取正值。 */
#define MENU_REFRESH_MS 100

/* 长按阈值，单位毫秒，应大于消抖时间。 */
#define MENU_LONG_PRESS_MS 700
