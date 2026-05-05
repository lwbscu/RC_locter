#ifndef __TIMER_h
#define __TIMER_h

#include "sys.h"

#define LOCATOR_USART1_SENDCOUNT 20  // USART1 PG packet period: 2ms, 500Hz
#define VOFA_SENDCOUNT 500           // USART3 VOFA print period: 50ms, 20Hz
#define CALCOUNT 20                  // Locator calculation period: 2ms, 500Hz
#define INITCOUNT 15000 //计算传感器的偏移量所取的次数

//计时控制使用到的标志位，1为有效
extern uint8_t locatorSendflag;
extern uint8_t locatorVofaSendflag;
extern uint8_t locatorCalflag;
extern uint8_t locatorInitflag;

void TIMER_TASK_TIM3_Init(void);

#endif
