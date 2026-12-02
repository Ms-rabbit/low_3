#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include "main.h"
#include "PID.h"


// 针对当前高减速比、大死区电机的特?PID 参数
#define MOTOR_PID_KP       15.0f
#define MOTOR_PID_KI       0.5f
#define MOTOR_PID_KD       0.0f
#define MOTOR_PID_TAU      0.02f
#define MOTOR_PID_LIM_MIN -100.0f
#define MOTOR_PID_LIM_MAX  100.0f
#define MOTOR_PID_LIM_MIN_INT -40.0f
#define MOTOR_PID_LIM_MAX_INT  40.0f
#define MOTOR_PID_SAMPLE_TIME  0.001f

// 函数声明
void Motor_Control_Init(PIDController *pid);
void Motor_Control_Update(PIDController *pid, uint8_t motor_id, float target_angle, float current_angle);

#endif /* MOTOR_CONTROL_H */
