#ifndef APP_ELEMENT_H
#define APP_ELEMENT_H
#include <stdint.h>
#include "gray.h"
/* 八路灰度从左到右对应位0至位7，黑线为1。 */
/* 左弯必须为黑的通道位，低八位有效，第一路对应最低位。 */
#define ELEMENT_LEFT_BLACK_MASK 0x0Fu
/* 左弯必须为白的通道位，低八位有效。 */
#define ELEMENT_LEFT_WHITE_MASK 0xC0u
/* 右弯必须为黑的通道位，低八位有效。 */
#define ELEMENT_RIGHT_BLACK_MASK 0xF0u
/* 右弯必须为白的通道位，低八位有效。 */
#define ELEMENT_RIGHT_WHITE_MASK 0x03u
/* 居中判定通道位，至少命中其中一路。 */
#define ELEMENT_CENTER_MASK 0x18u
/* 退出转弯时必须无黑线的边缘通道位。 */
#define ELEMENT_EDGE_MASK 0x81u
/* 元素识别周期，单位毫秒；须为基础控制周期的正整数倍。 */
#define STEERING_CORNER_PERIOD_MS 10u
#define STEERING_CORNER_DIV (STEERING_CORNER_PERIOD_MS / STEERING_LOOP_PERIOD_MS)
/* 连续同向确认次数，至少1；增大可抑制误判，但识别更慢。 */
#define STEERING_CORNER_CONFIRM_TICKS 3u
/* 弧线参数的角速度单位为度每秒，基础前进转速保持不变。 */
/* 弧线灰度反馈倍率，无量纲，取非负值。 */
#define ELEMENT_ARC_GRAY_GAIN 1.5f
/* 未居中时的最小转弯角速度，单位度每秒，范围0至最大角速度。 */
#define ELEMENT_ARC_MIN_RATE_DPS 60.0f
/* 丢线时沿锁定方向转弯的角速度，单位度每秒，取非负值。 */
#define ELEMENT_ARC_LOST_RATE_DPS 120.0f
/* 有灰度反馈时的角速度上限，单位度每秒，取正值。 */
#define ELEMENT_ARC_MAX_RATE_DPS 180.0f
/* 防止刚确认转弯就重新捕获原来的直线。 */
/* 允许退出转弯前的最小转角，单位度，取非负值。 */
#define ELEMENT_ARC_EXIT_MIN_DEG 20.0f
/* 居中偏差绝对值上限，偏差放大1000倍，取非负值。 */
#define ELEMENT_ARC_CENTER_ERROR_MAX 1000
/* 连续居中确认次数，至少1；保持时间为次数乘元素识别周期。 */
#define ELEMENT_ARC_EXIT_TICKS 5u /* 默认居中稳定时间为5个10毫秒周期。 */

typedef enum
{
    STEERING_TRACK,
    STEERING_ARC
} Steering_CornerState;

enum
{
    ELEMENT_NONE,
    ELEMENT_RESET_LOOPS,
    ELEMENT_FINISHED
};
struct Steering_State;
void Element_Reset(void);
uint8_t Element_Update(struct Steering_State *state, const Gray_State *gray);
float Element_ArcRate(const Gray_State *gray, float gray_rate);
#if STEERING_CORNER_CONFIRM_TICKS < 1 || ELEMENT_ARC_EXIT_TICKS < 1
#error Invalid element confirmation count
#endif
#endif
