#ifndef _MOTOR_H_
#define _MOTOR_H_

#include "main.h"
#include <stdint.h>
#include "PID.h"

#include "PID.h"

typedef struct {
    uint16_t last_angle;
    int32_t speed;
} MotorSpeed_t;

extern volatile float motor_real_rpm;

extern PIDController motor_pid;

 
void motor_enable(void);
void motor_disable(void);
void motor_set_pwm(uint16_t pwm);
void motor_set_dir(uint8_t dir);
//测速函数
int32_t motor_calc_speed(MotorSpeed_t *m, uint16_t current_angle, float dt);
//停转检测函数
void motor_check_timeout(void);

//处理 CAN 控制指令并调用 PID
void motor_can_ctrl_handler(uint8_t enable, uint8_t dir, uint8_t target_val);

#endif

