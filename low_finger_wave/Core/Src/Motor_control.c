#include "Motor_control.h"
#include "can_app.h"
#include <math.h>
/**
  * @brief  初始化电机 PID 控制器
  * @param  pid: 指向 PIDController 结构体的指针
  */
void Motor_Control_Init(PIDController *pid)
{
    // 使用 C99 指定初始化器直接整体赋值，未指定的内部状态会自动被清零 (设为0)
    *pid = (PIDController) {
        .Kp = MOTOR_PID_KP,
        .Ki = MOTOR_PID_KI,
        .Kd = MOTOR_PID_KD,
        .tau = MOTOR_PID_TAU,
        .limMin = MOTOR_PID_LIM_MIN,
        .limMax = MOTOR_PID_LIM_MAX,
        .limMinInt = MOTOR_PID_LIM_MIN_INT,
        .limMaxInt = MOTOR_PID_LIM_MAX_INT,
        .T = MOTOR_PID_SAMPLE_TIME
    };
    
    // 保险起见，再调用一次底层的初始化清空历史状态
    PIDController_Init(pid);
}

/**
  * @brief  电机单次控制更新 (PID运算 + CAN发送)
  * @param  pid: 指向对应电机 PID 控制器的指针
  * @param  motor_id: 电机节点 ID
  * @param  target_angle: 目标角度
  * @param  current_angle: 真实反馈角度
  */
void Motor_Control_Update(PIDController *pid, uint8_t motor_id, float target_angle, float current_angle)
{
    // 1. 进行 PID 计算
    float out = PIDController_Update(pid, target_angle, current_angle);
    
    // 2. 将 PID 浮点输出转换为 PWM 占空比 (0-100) 和方向
    uint8_t dir = 1; // 假设 1 为正向
    if (out < 0) {
        dir = 0; // 反向
        out = -out; // 取绝对值
    }
    
    // 限制最大 PWM 为 100
    if (out > 100.0f) {
        out = 100.0f;
    }
    uint8_t pwm_val = (uint8_t)out;
    
    // 3. 将计算出的控制量通过 CAN 下发给电机节点 (使能位为 1)
    CAN_Send_Motor_Ctrl(motor_id, 1, dir, pwm_val);
}
