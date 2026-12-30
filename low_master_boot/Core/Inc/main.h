#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32g4xx_hal.h"

void Error_Handler(void);

/* 与 low_master 硬件一致的三色状态指示灯引脚 (PC13/PC14/PC15) */
#define RGB_R_Pin       GPIO_PIN_13
#define RGB_R_GPIO_Port GPIOC
#define RGB_G_Pin       GPIO_PIN_14
#define RGB_G_GPIO_Port GPIOC
#define RGB_B_Pin       GPIO_PIN_15
#define RGB_B_GPIO_Port GPIOC

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
