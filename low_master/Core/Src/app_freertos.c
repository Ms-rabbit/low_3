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
#include "Motor_control.h"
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
// ST-Link 实时调试专用的变量
// ==========================================
volatile uint8_t  dbg_node_id = 1;         // 目标控制的电机 ID (1~5)
volatile float    dbg_target_torque = 0.0f;// 目标力矩 (mA)
volatile uint32_t dbg_run_timer = 0;       // 运行倒计时 (ms)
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
  // --- 恢复 USB 协议相关的初始化 ---
  MX_USB_Device_Init();
  Protocol_Init();
  
  // CAN 接口初始化
  CAN_App_Host_Init(); 

  /* Infinite loop */
  for(;;)
  {
    // 默认任务目前只做简单的心跳或维持运行
    osDelay(1000); 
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
    // 2. 从外设获取真实的反馈状态 (这里需替换为您实际的变量)
    // 假设 g_FingerNodes 保存了通过 CAN 接收到的各节点实时信息
    // g_sys_feedback.cur_p[0] = g_FingerNodes[FINGER1_ID].Angle * 100; // 转换为 0.01 度单位
    // g_sys_feedback.cur_p[1] = g_FingerNodes[FINGER2_ID].Angle * 100;
    // ...以此类推

    // 3. 安全处理机制 (故障检测)
    g_sys_feedback.err_code = 0; // 重置错误码
    
    // 示例：电流过大检测
    // for (int i = 0; i < 5; i++) {
    //     if (g_FingerNodes[i].Current > MAX_CURRENT) {
    //         g_sys_feedback.err_code |= (1 << (2 + i)); // 触发过流错误位
    //     }
    // }
    
    // 如果有故障，将状态置为 0xFF
    if (g_sys_feedback.err_code != 0) {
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
      if (dbg_run_timer > 0) {
          // ==============================================
          // 倒计时未结束，发送指令让电机运行
          // ==============================================
          if (dbg_node_id <= 3) {
              // 1, 2, 3 号是 Bend 电机
              // 因为下位机目前只解析了 Torque 指令 (0x0A)，所以必须用 Torque 发送！
              CAN_Send_BendMotor_Torque(dbg_node_id, dbg_target_torque);
          } 
          else if (dbg_node_id == 4 || dbg_node_id == 5) {
              // 4, 5 号是 Wave 电机 (普通直流，PWM 控制)
              // 把 dbg_target_torque (当做 PWM 占空比来用) 转换为方向和 PWM 大小
              uint8_t direction = (dbg_target_torque >= 0) ? 1 : 0;
              float abs_val = (dbg_target_torque >= 0) ? dbg_target_torque : -dbg_target_torque;
              uint8_t pwm_val = (abs_val > 100.0f) ? 100 : (uint8_t)abs_val;
              
              CAN_Send_Motor_Ctrl(dbg_node_id, 1, direction, pwm_val);
          }
          
          dbg_run_timer--; // 递减毫秒数
          
          if (dbg_run_timer == 0) {
              // 倒计时刚好到 0，触发立刻停止
              if (dbg_node_id <= 3) {
                  CAN_Send_BendMotor_Stop(dbg_node_id);
              } else if (dbg_node_id == 4 || dbg_node_id == 5) {
                  CAN_Send_Motor_Ctrl(dbg_node_id, 0, 0, 0); // Disable
              }
          }
      } else {
          // 倒计时为 0 时保持安静
      }
      
      // 控制主循环的频率为 1ms 一次，所以 dbg_run_timer 是准确的毫秒数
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
    // 根据系统当前状态，实时显示对应的灯效
    if (g_sys_feedback.sys_state == 0x01) {
        // 运行中：绿灯
        // RGB_SetColor(RGB_GREEN);
        osDelay(500);
    } 
    else if (g_sys_feedback.sys_state == 0xFF) {
        // 故障发生：红灯闪烁警报
        // RGB_SetColor(RGB_RED);
        osDelay(200);
        // RGB_SetColor(RGB_OFF);
        osDelay(200);
    } 
    else {
        // 停机待命：蓝灯
        // RGB_SetColor(RGB_BLUE);
        osDelay(500);
    }
  }
  /* USER CODE END StartRGBTasksk05 */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

