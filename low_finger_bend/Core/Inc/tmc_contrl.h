#ifndef TMC_CONTRL_H_
#define TMC_CONTRL_H_

/* 包含必要的系统头文件 */
#include "main.h"      // 提供 STM32 HAL 库和引脚宏定义
#include <stdint.h>    // 提供标准整数类型 (uint8_t, uint32_t 等)
#include <stdbool.h>   // 提供布尔类型 (bool, true, false)

/* 包含 TMC6460 官方头文件 */
#include "TMC6460.h"

/* ==================================================================== */
/* 宏定义区域*/
/* ==================================================================== */
#define MOTOR_IC_ID  0   // 定义TMC6460 芯片 ID，默认用 1


/* ==================================================================== */
/* 函数声明区域 (向外暴露你写的自定义函数)                              */
/* ==================================================================== */

/**
 * @brief  初始化 TMC6460 的硬件相关设置（比如复位芯片）
 * 如果你在 main.c 里不想写一堆 GPIO 操作，可以把它封装到这里
 */
void TMC_Control_Init(void);

typedef enum {
    MOTOR_MODE_NONE = 0,
    MOTOR_MODE_STOP,
    MOTOR_MODE_CURRENT,
    MOTOR_MODE_TORQUE,
    MOTOR_MODE_VELOCITY,
    MOTOR_MODE_POSITION,
    MOTOR_MODE_ZEROING
} MotorControlMode_t;

void TMC_Set_Motor_Cmd(MotorControlMode_t mode, float target_val);
void TMC_Motor_Execute_1ms(void);
void TMC_Get_Motor_State(int32_t *pos, int32_t *vel, int32_t *tqe);

//uint32_t TMC_Read_Encoder_Angle(void);
//void TMC6460_SPI_Test(void);
//void Check_SPI_Hardware_Status(void);

void TMC_Test_Direct_Run(float speed_rpm);
void TMC_Test_Direct_Stop(void);
void TMC_Test_Direct_Position(float target_angle_deg);
#endif /* TMC_CONTRL_H_ */