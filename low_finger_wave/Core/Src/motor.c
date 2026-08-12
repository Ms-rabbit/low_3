#include "motor.h"
#include "tim.h"
#include "gpio.h"

extern uint32_t SystemCoreClock; // 170MHz
volatile float motor_real_rpm = 0.0f;

volatile uint8_t motor_target_enable = 0;
volatile uint8_t motor_target_dir = 0;
volatile uint8_t motor_target_value = 0;

PIDController motor_pid;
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

// ==================== M/T 法 (输入捕获 + 高频时钟测速) ====================
volatile uint32_t global_m1_pulses = 0; 
uint32_t last_pulse_count = 0;
uint32_t last_time_count = 0;

// 4. 定时器输入捕获中断回调函数 (硬件自动调用)
void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM2 && htim->Channel == HAL_TIM_ACTIVE_CHANNEL_3)
    {
        global_m1_pulses++;
        last_capture = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_3);
    }
}

// 5. 定时器溢出中断回调函数 (TIM7 结算窗口)
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM7) 
    {
        uint32_t current_pulse_count; 
        uint32_t current_time_count;

        // 使用 do-while 循环进行原子读取
        do {
            current_pulse_count = global_m1_pulses;
            current_time_count = last_capture;
        } while (current_pulse_count != global_m1_pulses);

        uint32_t delta_m1 = current_pulse_count - last_pulse_count; 
        uint32_t delta_m2 = current_time_count - last_time_count;

        last_pulse_count = current_pulse_count;
        last_time_count = current_time_count;

        // 【新增逻辑】：如果主机下发的指令是停止 (PWM=0 或未使能)
        if (motor_target_enable == 0)
        {
            motor_real_rpm = 0.0f; // 直接钳位为 0
            // 注意：此时 last_pulse_count 和 last_time_count 依然在同步更新
            // 这样假脉冲就会被无视，且下次启动时不会产生积累的错误差值
            return; 
        }

        // 【双重保险】如果在当前窗口内压根没有收到新脉冲，或者时间戳没变
        if (delta_m1 == 0 || delta_m2 == 0) 
        {
            motor_real_rpm = 0.0f; // 直接归零，防止残留上次的滤波值
        }
        else 
        {
            float m2_freq = (float)SystemCoreClock; // 170MHz
            float Z = 9.0f;             // 电机每圈脉冲数
            
            float raw_RPM = (delta_m1 * m2_freq * 60.0f) / ((float)delta_m2 * Z);
            
            // 一阶低通滤波
            motor_real_rpm = (0.3f * raw_RPM) + (0.7f * motor_real_rpm);
        }
    }
}

// 6. 停转超时检测 (放在 10ms 循环中调用)
void motor_check_timeout(void)
{
    // 获取 TIM2 当前的计数值
    uint32_t current_time = __HAL_TIM_GET_COUNTER(&htim2);
    
    // 如果超过 0.2 秒没有捕获到新的脉冲，强制速度清零
    // 0.2 秒对应的 ticks = SystemCoreClock / 5
    if ((current_time - last_capture) > (SystemCoreClock / 5))
    {
        motor_real_rpm = 0.0f;
        
        // 【重要】顺便把脉冲快照同步，防止电机重新启动时产生巨大的瞬时速度跳变
        last_pulse_count = global_m1_pulses;
        last_time_count = last_capture;
    }
}

// PID 控制计算
void motor_pid_control(void)
{
    if (!motor_target_enable)
    {
        motor_disable();
        PIDController_Init(&motor_pid); // 重置 PID 状态（如积分和历史误差）
        return;
    }
    
    // 设置方向
    motor_set_dir(motor_target_dir);
    
    // 计算 PID 输出
    float output = PIDController_Update(&motor_pid, (float)motor_target_value, motor_real_rpm);
    
    // 确保 PWM 为非负 (0~100)
    if (output < 0.0f) output = 0.0f;
    else if (output > 100.0f) output = 100.0f;
    
    // 设置 PWM
    motor_set_pwm((uint16_t)output);
    motor_enable();
}
