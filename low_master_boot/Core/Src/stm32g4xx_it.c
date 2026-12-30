#include "main.h"
#include "stm32g4xx_it.h"

void NMI_Handler(void)
{
    while (1) {}
}

void HardFault_Handler(void)
{
    /* 若搬运或校验期间发生异常（如掉电残余 ECC 错误），触发软复位让状态机决策恢复 */
    NVIC_SystemReset();
    while (1) {}
}

void MemManage_Handler(void)
{
    while (1) {}
}

void BusFault_Handler(void)
{
    while (1) {}
}

void UsageFault_Handler(void)
{
    while (1) {}
}

void SVC_Handler(void)
{
}

void DebugMon_Handler(void)
{
}

void PendSV_Handler(void)
{
}

void SysTick_Handler(void)
{
    HAL_IncTick();
}
