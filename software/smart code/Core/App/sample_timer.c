#include "sample_timer.h"
#include "gray.h"
#include "pid.h"

/* 启动 TIM6 的 1ms 灰度采样中断和 TIM7 的 5ms 控制中断；应在相关模块初始化后调用。 */
void SampleTimer_Init(void)
{
    uint32_t clock = HAL_RCC_GetPCLK1Freq();
    /* APB1 timer clock doubles when its prescaler is not 1. */
    if ((RCC->CFGR & RCC_CFGR_PPRE1) != 0)
        clock *= 2;
    __HAL_RCC_TIM6_CLK_ENABLE();
    TIM6->CR1 = 0;
    TIM6->PSC = clock / 1000000U - 1U;
    TIM6->ARR = 999;
    TIM6->EGR = TIM_EGR_UG;
    TIM6->SR = 0;
    TIM6->DIER = TIM_DIER_UIE;
    HAL_NVIC_SetPriority(TIM6_DAC_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);
    /* Independent 5ms control interrupt; gray sampling retains its 1ms period. */
    __HAL_RCC_TIM7_CLK_ENABLE();
    TIM7->CR1 = 0;
    TIM7->PSC = clock / 1000000U - 1U;
    TIM7->ARR = STEERING_LOOP_PERIOD_MS * 1000U - 1U;
    TIM7->EGR = TIM_EGR_UG;
    TIM7->SR = 0;
    TIM7->DIER = TIM_DIER_UIE;
    HAL_NVIC_SetPriority(TIM7_IRQn, 3, 0);
    HAL_NVIC_EnableIRQ(TIM7_IRQn);
    TIM6->CR1 = TIM_CR1_CEN;
    TIM7->CR1 = TIM_CR1_CEN;
}

/* 处理 TIM6 更新中断，清除标志后执行一次灰度采样。 */
void TIM6_DAC_IRQHandler(void)
{
    if (TIM6->SR & TIM_SR_UIF)
    {
        TIM6->SR = ~TIM_SR_UIF;
        Gray_Sample1ms();
    }
}

/* 处理 TIM7 更新中断，清除标志后执行一次控制更新。 */
void TIM7_IRQHandler(void)
{
    if (TIM7->SR & TIM_SR_UIF)
    {
        TIM7->SR = ~TIM_SR_UIF;
        Steering_Tick5ms();
    }
}
