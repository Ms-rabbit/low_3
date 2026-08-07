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
  /* 暂时注释掉 USB 协议相关的初始化，专注于纯粹的 CAN-FD 报文测试 */
  // MX_USB_Device_Init();
  // Protocol_Init();
   CAN_App_Host_Init(); 
  // --- 纯粹的 CAN-FD 发送测试 ---
  uint8_t test_bend_id = 1;      // 测试 ID 为 1 的弯曲电机
  float test_target_pos = 10.0f; // 测试的目标位置 (度/圈)


  /* Infinite loop */
  for(;;)
  {
    // ========================================================
    // 您可以在这里任意调用刚才对齐好的控制函数
    // ========================================================
//    if (toggle == 0) {
////        CAN_Send_BendMotor_Position(test_bend_id, test_target_pos);
//        
//        // 也可以测试电流模式（记得注释掉上面的 Position）:
        CAN_Send_BendMotor_Current(test_bend_id, 1.0f); 
        
//        toggle = 1;
//    } else {
////        CAN_Send_BendMotor_Position(test_bend_id, 0.0f);
//        
//          CAN_Send_BendMotor_Current(test_bend_id, 0.0f); 

//        toggle = 0;
//    }
//    HAL_Delay(10); 
    // 延时 2 秒
    osDelay(2000); 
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
  extern FDCAN_HandleTypeDef hfdcan2; 
//  
//  // 1. 为5根手指分别初始化PID控制器
//  PIDController pids[5];
//  for (int i = 0; i < 5; i++) {
//      Motor_Control_Init(&pids[i]);
//  }
//  
//  float target_angles[5] = {0}; 
//  Cmd_Snapshot_t cmd;

  /* Infinite loop */
  for(;;)
  {
//      // 2. 原子性地获取上位机最新的下发指令
//      Protocol_GetCmd(&cmd);
//      
//      // 3. 状态机逻辑处理
//      if (g_sys_feedback.sys_state == 0xFF) { 
//          // 故障状态：紧急失能所有电机
//          for (int i = 0; i < 5; i++) {
//              CAN_Send_Motor_Ctrl(i, 0, 0, 0); // Disable = 0, PWM = 0
//          }
//          
//          if (cmd.sys_ctrl == SYS_CTRL_CLEAR_FAULT) {
//              g_sys_feedback.sys_state = 0x00; // 收到清除故障指令，重置为停机状态
//          }
//      } 
//      else if (cmd.sys_ctrl == SYS_CTRL_ENABLE) {
//          g_sys_feedback.sys_state = 0x01; // 切换至运行状态
//          
//          for (int i = 0; i < 5; i++) {
//              // 将上位机指令 (0.01度) 转换为 PID 期待的物理单位 (例如 1度)
//              target_angles[i] = cmd.target_p[i] / 100.0f;
//              
//              // 获取当前指尖的角度反馈 (注意这里的缩放需要和你下位机上报的格式匹配)
//              // 这里假设下位机按度数 1:1 传递，或你根据需要 *0.01 等
//              float current_angle = (float)g_WaveNodes[i].Angle; 
//              
//              // 核心逻辑：执行 PID 并将得到的 PWM 发送给节点 i
//              Motor_Control_Update(&pids[i], i, target_angles[i], current_angle);
//          }
//      } 
//      else { 
//          // Disable 状态：待机/失能
//          g_sys_feedback.sys_state = 0x00;
//          for (int i = 0; i < 5; i++) {
//              CAN_Send_Motor_Ctrl(i, 0, 0, 0); // 停止发力
//          }
//      }
      
      // 控制下发的频率 1ms (1000Hz)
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

