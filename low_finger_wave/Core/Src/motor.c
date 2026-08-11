#include "motor.h"
#include "tim.h"
#include "gpio.h"
#include "PID.h"
PIDController motor_pid; // 定义电机 PID 控制器
extern uint32_t SystemCoreClock; // 170MHz
volatile float motor_real_rpm = 0.0f;
volatile uint32_t last_capture = 0;
// 0. 使能电机 (打开 PWM)
void motor_enable(void)
{
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_1);
}

// 0. 失能电机 (关闭 PWM)
void motor_disable(void)
{
    HAL_TIM_PWM_Stop(&htim8, TIM_CHANNEL_1);
}

// 1. 设置电机 PWM 速度
// pwm 取值范围 0 ~ 100 (假设 TIM8 的 Period 也设为了 99)
void motor_set_pwm(uint16_t pwm)
{
    if (pwm > 100) pwm = 100;
	uint16_t real_pwm=100-pwm;
    __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_1, real_pwm);
}

// 2. 设置电机正反转方向
// dir: 1 为正转, 0 为反转 (可根据实际硬件连线调整)
void motor_set_dir(uint8_t dir)
{
    if (dir)
    {
        HAL_GPIO_WritePin(MOTOR_DIR_GPIO_Port, MOTOR_DIR_Pin, GPIO_PIN_SET);
    }
    else
    {
        HAL_GPIO_WritePin(MOTOR_DIR_GPIO_Port, MOTOR_DIR_Pin, GPIO_PIN_RESET);
    }
}

// 3. 测速函数 (使用绝对值编码器计算差值的方法)
// 在固定周期下(如1ms/10ms任务)读取角度，从而算出速度。
// 因为你是用的 SPI 角度传感器，这里本质上是位置差分测速 (类似于 M 法)。
// 假设传感器返回的是 16bit 数据 (0~65535 代表 0~360度)
int32_t motor_calc_speed(MotorSpeed_t *m, uint16_t current_angle, float dt)
{
    int32_t delta = (int32_t)current_angle - (int32_t)m->last_angle;
    
    // 处理过零点的情况 (比如从 65535 转到 0)
    // 假设传感器满量程是 65535，差值超过半圈则认为是跨过了零点
    if (delta > 32767) {
        delta -= 65536;
    } else if (delta < -32767) {
        delta += 65536;
    }
    
    m->last_angle = current_angle;
    
    // 计算速度，单位可以自定义。此处返回的差值比例
    // speed = (角度变化量) / dt
    m->speed = (int32_t)((float)delta / dt);
    
    return m->speed;
}

// ==================== 硬件 T 法 (输入捕获测速) ====================
// 4. 定时器输入捕获中断回调函数 (硬件自动调用)
void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM2 && htim->Channel == HAL_TIM_ACTIVE_CHANNEL_3)
    {
        uint32_t current_capture = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_3);
        
        // 算出两次脉冲之间经历了多少个 170MHz 时钟周期
        uint32_t delta_ticks = current_capture - last_capture;
        last_capture = current_capture;
        
        if (delta_ticks > 0)
        {
            float const_multiplier = (SystemCoreClock * 60.0f) / 9.0f;
            motor_real_rpm = const_multiplier / (float)delta_ticks;
        }
    }
}

// 5. 停转超时检测 (放在 10ms 循环中调用)
void motor_check_timeout(void)
{
    // 获取 TIM2 当前的计数值
    uint32_t current_time = __HAL_TIM_GET_COUNTER(&htim2);
    
    // 如果超过 0.2 秒没有捕获到新的脉冲，强制速度清零
    // 0.2 秒对应的 ticks = SystemCoreClock / 5
    if ((current_time - last_capture) > (SystemCoreClock / 5))
    {
        motor_real_rpm = 0.0f;
    }
}

//6. 处理 CAN 控制指令并调用 PID
void motor_can_ctrl_handler(uint8_t enable, uint8_t dir, uint8_t target_val)
{
    if (enable == 0)
    {
        motor_disable();
        return;
    }

    motor_enable();
    motor_set_dir(dir);

    // 调用 PID 函数计算输出 (此处以 motor_real_rpm 作为当前反馈值示例)
    float out = PIDController_Update(&motor_pid, (float)target_val, motor_real_rpm);

    // 取绝对值作为 PWM 设定，并限制在 0~100 之间
    if (out < 0.0f) out = -out;
    if (out > 100.0f) out = 100.0f;

    motor_set_pwm((uint16_t)out);
}
