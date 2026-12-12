#include "element.h"
#include "pid.h"
static uint32_t confirm, centered;
static int8_t direction;
static uint8_t left_corner;

void Element_Reset(void)
{
    confirm = centered = 0;
    direction = 0;
    left_corner = 0;
}

/* 按设定周期运行转弯状态机，不使用距离接近、角度目标或超时。 */
uint8_t Element_Update(Steering_State *s, const Gray_State *g)
{
    uint8_t bits = 0, same_corner;
    unsigned i;
    int8_t detected = 0;
    for (i = 0; i < 8; ++i)
        if (g->values[i])
            bits |= (uint8_t)(1u << i);
    if ((bits & ELEMENT_LEFT_BLACK_MASK) == ELEMENT_LEFT_BLACK_MASK &&
        !(bits & ELEMENT_LEFT_WHITE_MASK))
        detected = -1;
    if ((bits & ELEMENT_RIGHT_BLACK_MASK) == ELEMENT_RIGHT_BLACK_MASK &&
        !(bits & ELEMENT_RIGHT_WHITE_MASK))
        detected = 1;
    if (s->corner_state == STEERING_TRACK)
    {
        if (detected && detected == direction)
            ++confirm;
        else
        {
            direction = detected;
            confirm = detected ? 1u : 0u;
        }
        if (confirm >= STEERING_CORNER_CONFIRM_TICKS)
        {
            s->corner_state = STEERING_ARC;
            s->corner_yaw = s->corner_target = 0;
            centered = 0;
            left_corner = 0;
            return ELEMENT_RESET_LOOPS;
        }
    }
    else
    {
        same_corner = detected == direction;
        if (!same_corner)
            left_corner = 1;
        if (left_corner && direction * s->corner_yaw >= ELEMENT_ARC_EXIT_MIN_DEG && g->valid &&
            (bits & ELEMENT_CENTER_MASK) && !(bits & ELEMENT_EDGE_MASK) &&
            g->error1000 >= -ELEMENT_ARC_CENTER_ERROR_MAX &&
            g->error1000 <= ELEMENT_ARC_CENTER_ERROR_MAX)
        {
            if (++centered >= ELEMENT_ARC_EXIT_TICKS)
                return ELEMENT_FINISHED;
        }
        else
            centered = 0;
    }
    return ELEMENT_NONE;
}

/* 转弯期间保留灰度反馈；丢线时沿锁定方向转弯，居中后允许纠偏稳定再退出。 */
float Element_ArcRate(const Gray_State *g, float gray_rate)
{
    float u;
    if (!g->valid)
        return direction * ELEMENT_ARC_LOST_RATE_DPS;
    u = gray_rate * ELEMENT_ARC_GRAY_GAIN;
    if (!centered && direction * u < ELEMENT_ARC_MIN_RATE_DPS)
        u = direction * ELEMENT_ARC_MIN_RATE_DPS;
    if (u > ELEMENT_ARC_MAX_RATE_DPS)
        u = ELEMENT_ARC_MAX_RATE_DPS;
    if (u < -ELEMENT_ARC_MAX_RATE_DPS)
        u = -ELEMENT_ARC_MAX_RATE_DPS;
    return u;
}
