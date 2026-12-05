#include "stm32f10x.h"
#include "board.h"
#include "gnss.h"
#include "imu.h"

void NMI_Handler(void)        { }
void HardFault_Handler(void)  { while (1) { } }
void MemManage_Handler(void)  { while (1) { } }
void BusFault_Handler(void)   { while (1) { } }
void UsageFault_Handler(void) { while (1) { } }
void SVC_Handler(void)        { }
void DebugMon_Handler(void)   { }
void PendSV_Handler(void)     { }

void USART1_IRQHandler(void)
{
    GNSS_RxIRQ();
}

void TIM3_IRQHandler(void)
{
    IMU_TimerIRQ();
}
