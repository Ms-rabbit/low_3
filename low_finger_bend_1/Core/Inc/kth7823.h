#ifndef _KTH7823_H_
#define _KTH7823_H_

#include "main.h"
#include "spi.h"

extern uint16_t g_hall_angle;

/* 供 STM32CubeMonitor 等调试工具实时观测波形的全局变量 (单位: 度 °) */
extern volatile float g_hall_angle_deg;
extern volatile float g_bend_angle;

void kth7823_init(void);
uint16_t kth7823_read(void);

/* SPI 采样数据到角度转化函数 */
float kth7823_raw_to_angle(uint16_t raw_data);
float spi_data_to_angle(uint16_t raw_data);
float kth7823_read_angle(void);

#endif