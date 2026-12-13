#include "square.h"
#include <math.h>

volatile SquarePhase Square_Phase;
volatile unsigned Square_Side;
static float yaw, heading, distance;
static unsigned settled_ms;

void Square_Start(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    Steering_SetEnabled(0);
    Encoder_ResetSample();
    yaw = heading = distance = 0;
    settled_ms = 0;
    Square_Side = 1;
    Square_Phase = SQ_STRAIGHT;
    __set_PRIMASK(mask);
}

void Square_Stop(void)
{
    Square_Phase = SQ_IDLE;
    Steering_SetEnabled(0);
}

/* 起步航向为零，右转为正。每条边单独计距，转向不计入边长。 */
void Square_Update(float rate, float step_mm, float *base, float *target_rate)
{
    yaw += rate * STEERING_LOOP_DT;
    *base = 0;
    if (Square_Phase == SQ_STRAIGHT)
    {
        distance += step_mm;
        if (distance >= SQUARE_SIDE_MM - SQUARE_TOL_MM)
        {
            heading += SQUARE_TURN_DEG;
            Square_Phase = SQ_TURN;
        }
        else
        {
            *base = SQUARE_POSITION_KP * (SQUARE_SIDE_MM - distance);
        }
    }
    else
    {
        if (fabsf(heading - yaw) <= SQUARE_TOL_DEG && fabsf(rate) <= SQUARE_SETTLE_DPS)
            settled_ms += STEERING_LOOP_PERIOD_MS;
        else
            settled_ms = 0;
        if (settled_ms >= SQUARE_SETTLE_MS)
        {
            settled_ms = 0;
            distance = 0;
            if (Square_Side == 4)
                Square_Phase = SQ_DONE;
            else
            {
                ++Square_Side;
                Square_Phase = SQ_STRAIGHT;
            }
        }
    }
    *target_rate = Steering_AngleUpdate(heading, yaw);
}
