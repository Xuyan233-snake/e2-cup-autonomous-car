#include "sample_timer.h"
#include "gray.h"
#include "pid.h"


/* 相关模块初始化后，启动1毫秒采样及5毫秒控制中断。 */
void SampleTimer_Init(void)
{
    uint32_t clock = HAL_RCC_GetPCLK1Freq();
    /* 总线分频不为1时，定时器时钟为总线时钟的两倍。 */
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
    /* 控制中断独立运行，灰度保持1毫秒采样。 */
    __HAL_RCC_TIM7_CLK_ENABLE();
    TIM7->CR1 = 0;
    TIM7->PSC = clock / 1000000U - 1U;
    TIM7->ARR = STEERING_LOOP_PERIOD_MS * 1000U - 1U;
    TIM7->EGR = TIM_EGR_UG;
    TIM7->SR = 0;
    TIM7->DIER = TIM_DIER_UIE;
    HAL_NVIC_SetPriority(PendSV_IRQn, 15, 0);
    HAL_NVIC_SetPriority(TIM7_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(TIM7_IRQn);
    TIM6->CR1 = TIM_CR1_CEN;
    TIM7->CR1 = TIM_CR1_CEN;
}

/* 清除定时器6更新标志并采样灰度。 */
void TIM6_DAC_IRQHandler(void)
{
    if (TIM6->SR & TIM_SR_UIF)
    {
        TIM6->SR = ~TIM_SR_UIF;
        Gray_Sample1ms();
    }
}

/* 清除定时器7更新标志并执行控制任务。 */
void TIM7_IRQHandler(void)
{
    if (TIM7->SR & TIM_SR_UIF)
    {
        TIM7->SR = ~TIM_SR_UIF;
        Steering_Tick5ms();
        /* 控制结束后请求一次 IMU 采集，所有模式及待机均执行。 */
        SCB->ICSR = SCB_ICSR_PENDSVSET_Msk;
    }
}
