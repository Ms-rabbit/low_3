/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : app_freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"
#include "usb_device.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "protocol.h"
#include "RGB.h"
#include "pump_fan.h"
#include "can_app.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
// 全局反馈状态，CAN接收任务负责更新它，其它任务可以读取它
Fb_Snapshot_t g_sys_feedback;

// ==========================================
// Protection Logic States
// ==========================================
typedef enum {
    PROTECT_NONE = 0,
    PROTECT_STALL,       // 电机堵转 / 过载: 单轴电流持续高于阈值 -> 逐级降低 PWM 功率，超限切断动力 -> 红灯闪烁
    PROTECT_OVERHEAT,    // 腔体过热: 温度＞65℃ -> 整机动力锁死，降温后方可复位 -> 红灯常亮
    PROTECT_OVERLIMIT,   // 行程超限: 霍尔上限开关触发 -> 电机反向回缩限位区间 -> 黄灯闪烁
    PROTECT_COMM_LOSS,   // 通信中断: 1s 未接收到上位机指令 -> 手指缓慢张开，退回安全待机位 -> 黄灯常亮
    PROTECT_VOLTAGE      // 电源电压异常: 供电电压偏离额定区间 -> 整机硬件断电保护 -> 红灯快速闪烁
} System_Protect_State_t;

volatile System_Protect_State_t g_protect_state = PROTECT_NONE;
extern uint32_t g_last_host_cmd_tick;

// 模拟外部供电电压，需要替换为真实的 ADC 读取或从 CAN 接收
volatile float g_SysVoltage = 24.0f; 
#define SYS_VOLTAGE_MIN 20.0f
#define SYS_VOLTAGE_MAX 28.0f

#define TEMP_THRESHOLD 65
#define TEMP_RESET_THRESHOLD 60

#define CURRENT_THRESHOLD_STALL 3000 // 假设阈值 3000
#define OVERCURRENT_DURATION_MS 1000 // 持续时间 1000ms

uint32_t over_current_start[5] = {0};
float g_power_scale[5] = {1.0f, 1.0f, 1.0f, 1.0f, 1.0f}; // 降功率系数

// ==========================================
// ST-Link 实时调试专用的变量
// ==========================================
volatile uint8_t  dbg_node_id = 2;         // 目标控制的电机 ID (1~5)
volatile float    dbg_target_torque = 0.0f;// 目标力矩 (mA)
volatile float    dbg_target_velocity = 0.0f;// 目标速度 (dps 或 rad/s，视电机协议而定)
volatile float    dbg_target_position = 0.0f;// 目标位置
volatile uint8_t  dbg_pos_trigger = 0;     // 触发一次位置控制 (置1触发，不需要目标时间/倒计时)
volatile uint32_t dbg_run_timer = 0;       // 运行倒计时 (ms)，用于速度和力矩控制
/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .priority = (osPriority_t) osPriorityNormal,
  .stack_size = 128 * 4
};
/* Definitions for myCANRouterTask */
osThreadId_t myCANRouterTaskHandle;
const osThreadAttr_t myCANRouterTask_attributes = {
  .name = "myCANRouterTask",
  .priority = (osPriority_t) osPriorityRealtime,
  .stack_size = 128 * 4
};
/* Definitions for myMotionPlanTas */
osThreadId_t myMotionPlanTasHandle;
const osThreadAttr_t myMotionPlanTas_attributes = {
  .name = "myMotionPlanTas",
  .priority = (osPriority_t) osPriorityHigh,
  .stack_size = 128 * 4
};
/* Definitions for myPumpControlTa */
osThreadId_t myPumpControlTaHandle;
const osThreadAttr_t myPumpControlTa_attributes = {
  .name = "myPumpControlTa",
  .priority = (osPriority_t) osPriorityNormal,
  .stack_size = 128 * 4
};
/* Definitions for myRGBTask */
osThreadId_t myRGBTaskHandle;
const osThreadAttr_t myRGBTask_attributes = {
  .name = "myRGBTask",
  .priority = (osPriority_t) osPriorityLow,
  .stack_size = 128 * 4
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);
void StartCANRouterTask(void *argument);
void StartMotionPlanTask(void *argument);
void StartPumpControlTask(void *argument);
void StartRGBTasksk05(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* creation of myCANRouterTask */
  myCANRouterTaskHandle = osThreadNew(StartCANRouterTask, NULL, &myCANRouterTask_attributes);

  /* creation of myMotionPlanTas */
  myMotionPlanTasHandle = osThreadNew(StartMotionPlanTask, NULL, &myMotionPlanTas_attributes);

  /* creation of myPumpControlTa */
  myPumpControlTaHandle = osThreadNew(StartPumpControlTask, NULL, &myPumpControlTa_attributes);

  /* creation of myRGBTask */
  myRGBTaskHandle = osThreadNew(StartRGBTasksk05, NULL, &myRGBTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* init code for USB_Device */
  MX_USB_Device_Init();
  /* USER CODE BEGIN StartDefaultTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END StartDefaultTask */
}

/* USER CODE BEGIN Header_StartCANRouterTask */
/**
* @brief Function implementing the myCANRouterTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartCANRouterTask */
void StartCANRouterTask(void *argument)
{
  /* USER CODE BEGIN StartCANRouterTask */
  // 1. 初始化反馈数据
  g_sys_feedback.sys_state = 0x00; // 默认停机
  g_sys_feedback.err_code = 0;
  
  /* Infinite loop */
  for(;;)
  {
    // 2. 从外设获取真实的反馈状态
    // 将 g_BendNodes 和 g_WaveNodes 数据同步到 g_sys_feedback
    for (int i = 0; i < 3; i++) {
        // 将 TMC6460 的原始 32 位位置转换为真实角度 (度)
        float real_angle = (float)g_BendNodes[i].MotorPos / 1858149.0f * 360.0f;
        // 向上位机反馈的是 0.01 度单位
        g_sys_feedback.cur_p[i] = (int16_t)(real_angle * 100.0f);
        
        // 真实的力矩/电流直接赋给 cur_i
        g_sys_feedback.cur_i[i] = (int16_t)g_BendNodes[i].MotorTqe;
    }
    for (int i = 0; i < 2; i++) {
        g_sys_feedback.cur_p[3+i] = g_WaveNodes[i].Angle; 
        // g_WaveNodes 没有电流，默认0或做其他处理
        g_sys_feedback.cur_i[3+i] = 0; 
    }

    // 3. 安全处理机制 (故障检测)
    g_sys_feedback.err_code = 0; // 重置错误码
    uint32_t current_tick = HAL_GetTick();

    // 保护优先级检测 (高优先级优先响应)
    System_Protect_State_t new_state = PROTECT_NONE;

    // (5) 电源电压异常: 供电电压偏离额定区间
    if (g_SysVoltage < SYS_VOLTAGE_MIN || g_SysVoltage > SYS_VOLTAGE_MAX) {
        new_state = PROTECT_VOLTAGE;
        g_sys_feedback.err_code |= ERR_OVER_VOLTAGE; // 这里复用 ERR_OVER_VOLTAGE 标志
    }
    // (4) 通信中断: 1s 未接收到上位机指令
    else if (current_tick - g_last_host_cmd_tick > 1000) {
        new_state = PROTECT_COMM_LOSS;
        g_sys_feedback.err_code |= ERR_USB_TIMEOUT;
    }
    // (2) 腔体过热保护: 温度＞65℃
    else {
        uint8_t is_overheat = 0;
        uint8_t all_cool = 1;
        // 临时屏蔽温度保护，避免因为下位机发送的温度值异常导致报 0x4000 (ERR_TEMP_PROTECT)
        // for (int i = 0; i < 3; i++) {
        //     if (g_BendNodes[i].Temperature > TEMP_THRESHOLD) is_overheat = 1;
        //     if (g_BendNodes[i].Temperature >= TEMP_RESET_THRESHOLD) all_cool = 0;
        // }
        // for (int i = 0; i < 2; i++) {
        //     if (g_WaveNodes[i].Temperature > TEMP_THRESHOLD) is_overheat = 1;
        //     if (g_WaveNodes[i].Temperature >= TEMP_RESET_THRESHOLD) all_cool = 0;
        // }

        if (g_protect_state == PROTECT_OVERHEAT) {
            // 降温后方可复位
            if (!all_cool) new_state = PROTECT_OVERHEAT; 
        } else if (is_overheat) {
            new_state = PROTECT_OVERHEAT;
        }

        if (new_state == PROTECT_OVERHEAT) {
            g_sys_feedback.err_code |= ERR_TEMP_PROTECT;
        }
    }

    // (3) 行程超限: 霍尔上限开关触发 (假设通过 MotorFault Bit0 或某个位置限制表示)
    // 假设 MotorFault 的 Bit 0 代表霍尔上限开关
    if (new_state == PROTECT_NONE) {
        for (int i = 0; i < 3; i++) {
            if (g_BendNodes[i].MotorFault & 0x01) { 
                new_state = PROTECT_OVERLIMIT;
                break;
            }
        }
        // 对于 WaveNodes 类似，如果有关联的霍尔故障
    }

    // (1) 电机堵转 / 过载: 单轴电流持续高于阈值
    if (new_state == PROTECT_NONE || new_state == PROTECT_OVERLIMIT) {
        uint8_t is_stall = 0;
        for (int i = 0; i < 5; i++) {
            int32_t current = g_sys_feedback.cur_i[i];
            if (current > CURRENT_THRESHOLD_STALL || current < -CURRENT_THRESHOLD_STALL) {
                if (over_current_start[i] == 0) {
                    over_current_start[i] = current_tick;
                } else if (current_tick - over_current_start[i] > OVERCURRENT_DURATION_MS) {
                    // 持续高于阈值，逐级降低功率
                    g_power_scale[i] -= 0.1f;
                    if (g_power_scale[i] <= 0.0f) {
                        g_power_scale[i] = 0.0f;
                        is_stall = 1; // 彻底超限
                    }
                }
            } else {
                over_current_start[i] = 0;
                // 缓慢恢复或保持
                if (g_power_scale[i] < 1.0f) g_power_scale[i] += 0.01f;
                if (g_power_scale[i] > 1.0f) g_power_scale[i] = 1.0f;
            }
        }
        if (is_stall) {
            new_state = PROTECT_STALL;
        }
    }

    // 更新全局保护状态
    g_protect_state = new_state;

    // 如果有故障或保护，系统状态置为 0xFF
    if (g_protect_state != PROTECT_NONE && g_protect_state != PROTECT_OVERLIMIT && g_protect_state != PROTECT_COMM_LOSS) {
        g_sys_feedback.sys_state = 0xFF;
    }

    // 4. 将打包好的状态写入协议层，USB 会在后台自动回传上位机
    Protocol_UpdateFeedback(&g_sys_feedback);

    osDelay(5); // 较高频的轮询或等待队列
  }
  /* USER CODE END StartCANRouterTask */
}

/* USER CODE BEGIN Header_StartMotionPlanTask */
/**
* @brief Function implementing the myMotionPlanTas thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartMotionPlanTask */
void StartMotionPlanTask(void *argument)
{
  /* USER CODE BEGIN StartMotionPlanTask */
  Cmd_Snapshot_t cmd;

  /* Infinite loop */
  for(;;)
  {
      Protocol_GetCmd(&cmd);

      // ==========================================
      // 处理 USB 下发的绝对角度置零指令
      // ==========================================
      if (g_zero_calib_trigger) {
          uint8_t target_node = g_zero_calib_node;
          g_zero_calib_trigger = 0;

          // 1. 下发 CAN 置零报文 (MSG_TYPE_ZEROING)
          if (target_node == 0) {
              // 全节点置零: 1~3 为 Bend 弯曲节点，4~5 为 Wave 侧摆节点
              for (uint8_t id = 1; id <= 5; id++) {
                  CAN_Send_Zeroing(id);
              }
          } else {
              CAN_Send_Zeroing(target_node);
          }

          // 2. 同步重置主控本地缓存的实际位置与反馈角度
          for (int i = 0; i < 3; i++) {
              if (target_node == 0 || target_node == (i + 1)) {
                  g_BendNodes[i].MotorPos = 0;
                  g_sys_feedback.cur_p[i] = 0;
              }
          }
          for (int i = 0; i < 2; i++) {
              if (target_node == 0 || target_node == (i + 4)) {
                  g_WaveNodes[i].Angle = 0;
                  g_sys_feedback.cur_p[3 + i] = 0;
              }
          }
          Protocol_UpdateFeedback(&g_sys_feedback);
      }

      // 根据安全状态覆盖指令或执行保护动作
      if (g_protect_state == PROTECT_VOLTAGE || g_protect_state == PROTECT_OVERHEAT || g_protect_state == PROTECT_STALL) {
          // 断电保护 / 锁死 / 超限切断
          CAN_Send_BendMotor_Stop(1);
          CAN_Send_BendMotor_Stop(2);
          CAN_Send_BendMotor_Stop(3);
          CAN_Send_Motor_Ctrl(4, 0, 0, 0);
          CAN_Send_Motor_Ctrl(5, 0, 0, 0);
      } 
      else if (g_protect_state == PROTECT_COMM_LOSS) {
          // 通信中断: 手指缓慢张开，退回安全待机位
          // 假设目标值 0 为安全张开位，且给予一个比较小的控制量
          CAN_Send_BendMotor_Position(1, 0); // 假定位控回到0
          CAN_Send_BendMotor_Position(2, 0);
          CAN_Send_BendMotor_Position(3, 0);
          CAN_Send_Motor_Ctrl(4, 1, 0, 20);  // 波轮电机缓慢转回
          CAN_Send_Motor_Ctrl(5, 1, 0, 20);
      }
      else if (g_protect_state == PROTECT_OVERLIMIT) {
          // 行程超限: 电机反向回缩限位区间
          // 假设需要反向一段距离或力矩，这里发送一个反向安全指令 (根据实际协议调整)
          CAN_Send_BendMotor_Torque(1, -500);
          CAN_Send_BendMotor_Torque(2, -500);
          CAN_Send_BendMotor_Torque(3, -500);
          CAN_Send_Motor_Ctrl(4, 1, 0, 30); // 假定方向0为反向
          CAN_Send_Motor_Ctrl(5, 1, 0, 30);
      }
      else {
          // 正常运行态: 根据系统使能状态决定是否驱动电机
          if (cmd.sys_ctrl == SYS_CTRL_ENABLE) {
              g_sys_feedback.sys_state = 0x01; // 更新状态为 Running
              // 1, 2, 3 号是 Bend 电机 (对应 target_val[0], [1], [2])
              // 结合降功率系数 g_power_scale
              CAN_Send_BendMotor_Position(1, cmd.target_val[0] * g_power_scale[0]/100);
              CAN_Send_BendMotor_Position(2, cmd.target_val[1] * g_power_scale[1]/100);
              CAN_Send_BendMotor_Position(3, cmd.target_val[2] * g_power_scale[2]/100);

              // 4 号是 Wave 电机 (对应 target_val[3])
              uint8_t dir4 = (cmd.target_val[3] >= 0) ? 1 : 0;
              float abs_val4 = (cmd.target_val[3] >= 0) ? cmd.target_val[3] : -cmd.target_val[3];
              abs_val4 *= g_power_scale[3];
              uint8_t pwm4 = (abs_val4 > 100.0f) ? 100 : (uint8_t)abs_val4;
              CAN_Send_Motor_Ctrl(4, 1, dir4, pwm4);

              // 5 号是 Wave 电机 (对应 target_val[4])
              uint8_t dir5 = (cmd.target_val[4] >= 0) ? 1 : 0;
              float abs_val5 = (cmd.target_val[4] >= 0) ? cmd.target_val[4] : -cmd.target_val[4];
              abs_val5 *= g_power_scale[4];
              uint8_t pwm5 = (abs_val5 > 100.0f) ? 100 : (uint8_t)abs_val5;
              CAN_Send_Motor_Ctrl(5, 1, dir5, pwm5);

          } else {
              g_sys_feedback.sys_state = 0x00; // 更新状态为 Disabled
              // 停机态
              CAN_Send_BendMotor_Stop(1);
              CAN_Send_BendMotor_Stop(2);
              CAN_Send_BendMotor_Stop(3);
              CAN_Send_Motor_Ctrl(4, 0, 0, 0);
              CAN_Send_Motor_Ctrl(5, 0, 0, 0);
          }
      }

//      // ==========================================
//      // 调试控制覆写逻辑 (优先级最高，覆盖前面的指令)
//      // ==========================================
//      
//      // 【1. 位置测试模式】 (触发一次)
//      // 在 Keil Watch 窗口中将 dbg_pos_trigger 改为 1，即可触发一次位置下发
//      if (dbg_pos_trigger == 1) {
//          dbg_pos_trigger = 0; // 发完立刻清零
//          if (dbg_node_id >= 1 && dbg_node_id <= 3) {
//              CAN_Send_BendMotor_Position(dbg_node_id, dbg_target_position);
//          }
//      }
//      
//      // 【2. 速度/力矩测试模式】 (持续下发)
//      // 在 Watch 窗口中给 dbg_run_timer 赋值 (如 999999)，即可持续下发。倒计时到 0 时会自动停机。
//      if (dbg_run_timer > 0) {
//          dbg_run_timer--;
//          
//          if (dbg_run_timer == 0) {
//              // 时间到了，发送停止指令
//              if (dbg_node_id >= 1 && dbg_node_id <= 3) {
//                  CAN_Send_BendMotor_Stop(dbg_node_id);
//              } else if (dbg_node_id == 4 || dbg_node_id == 5) {
//                  CAN_Send_Motor_Ctrl(dbg_node_id, 0, 0, 0); // 停止使能
//              }
//          } else {
//              if (dbg_node_id >= 1 && dbg_node_id <= 3) {
//                  // 发送速度控制或力矩控制
//                  CAN_Send_BendMotor_Velocity(dbg_node_id, dbg_target_velocity);
//              } else if (dbg_node_id == 4 || dbg_node_id == 5) {
//                  uint8_t dir = (dbg_target_velocity >= 0) ? 1 : 0;
//                  float abs_val = (dbg_target_velocity >= 0) ? dbg_target_velocity : -dbg_target_velocity;
//                  uint8_t pwm = (abs_val > 100.0f) ? 100 : (uint8_t)abs_val;
//                  CAN_Send_Motor_Ctrl(dbg_node_id, 1, dir, pwm);
//              }
//          }
//      }
      osDelay(1); 
  }
  /* USER CODE END StartMotionPlanTask */
}

/* USER CODE BEGIN Header_StartPumpControlTask */
/**
* @brief Function implementing the myPumpControlTa thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartPumpControlTask */
void StartPumpControlTask(void *argument)
{
  /* USER CODE BEGIN StartPumpControlTask */
  PWM_FAN_Init();
  Cmd_Snapshot_t cmd;
  
  /* Infinite loop */
  for(;;)
  {
    Protocol_GetCmd(&cmd);
    
    // 如果系统进入了运行态，则开启气泵和风扇，否则关闭
    if (g_sys_feedback.sys_state == 0x01) {
        // Pump_Enable();
        // Fan_SetSpeed(100);
    } else {
        // Pump_Disable();
        // Fan_SetSpeed(0);
    }
    
    osDelay(50);
  }
  /* USER CODE END StartPumpControlTask */
}

/* USER CODE BEGIN Header_StartRGBTasksk05 */
/**
* @brief Function implementing the myRGBTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartRGBTasksk05 */
void StartRGBTasksk05(void *argument)
{
  /* USER CODE BEGIN StartRGBTasksk05 */
  /* Infinite loop */
  for(;;)
  {
//    switch (g_protect_state) {
//        case PROTECT_VOLTAGE:
//            // 电源电压异常 -> 红灯快速闪烁
//            RGB_SetColor(RGB_RED);
//            osDelay(50);
//            RGB_SetColor(RGB_OFF);
//            osDelay(50);
//            break;
//            
//        case PROTECT_STALL:
//            // 电机堵转 / 过载 -> 红灯闪烁
//            RGB_SetColor(RGB_RED);
//            osDelay(200);
//            RGB_SetColor(RGB_OFF);
//            osDelay(200);
//            break;
//            
//        case PROTECT_OVERHEAT:
//            // 腔体过热 -> 红灯常亮
//            RGB_SetColor(RGB_RED);
//            osDelay(500);
//            break;
//            
//        case PROTECT_OVERLIMIT:
//            // 行程超限 -> 黄灯闪烁
//            RGB_SetColor(RGB_YELLOW);
//            osDelay(200);
//            RGB_SetColor(RGB_OFF);
//            osDelay(200);
//            break;
//            
//        case PROTECT_COMM_LOSS:
//            // 通信中断 -> 黄灯常亮
//            RGB_SetColor(RGB_YELLOW);
//            osDelay(500);
//            break;
//            
//        case PROTECT_NONE:
//        default:
//            if (g_sys_feedback.sys_state == 0x01) {
//                // 运行中：绿灯
//                RGB_SetColor(RGB_GREEN);
//                osDelay(500);
//            } else if (g_sys_feedback.sys_state == 0xFF) {
//                // 一般故障
//                RGB_SetColor(RGB_RED);
//                osDelay(200);
//                RGB_SetColor(RGB_OFF);
//                osDelay(200);
//            } else {
//                // 停机待命：蓝灯
//                RGB_SetColor(RGB_BLUE);
//                osDelay(500);
//            }
//            break;
//    }
  }
  /* USER CODE END StartRGBTasksk05 */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

