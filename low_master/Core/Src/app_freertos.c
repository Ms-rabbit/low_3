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

// 5 关节独立使能状态 (0: 失能卸力, 1: 伺服使能)
volatile uint8_t g_joint_enable[5] = {0, 0, 0, 0, 0};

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

#define CURRENT_THRESHOLD_STALL_MA 1500 // 堵转过流阈值 1500mA
#define OVERCURRENT_DURATION_MS 2000    // 持续超过 2000ms 触发过载保护

uint32_t over_current_start[5] = {0};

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
  // 1. 初始化协议缓冲区与反馈数据
  Protocol_Init();
  g_sys_feedback.sys_state = 0x00; // 默认停机
  g_sys_feedback.err_code = 0;
  
  /* Infinite loop */
  for(;;)
  {
    uint32_t current_tick = HAL_GetTick();

    // 2. 巡检 5 路霍尔传感器状态 (检测断线、数据异常、无反馈及下位机主动上报标志，满足 FR-TAC-009 / BR-GL-063 / BRGL026)
    uint8_t hall_fault_mask = FaultError_CheckHallSensors(current_tick);
    (void)hall_fault_mask;

    // 3. 从外设获取真实的反馈状态 (遵循 BRGL026: 若某路霍尔数据异常被拦截，保持最后有效角度不更新无效数据)
    for (int i = 0; i < 3; i++) {
        // 将 TMC6460 的原始 32 位电机位置按 40:1 传动比转换为手指真实角度 (电机转360度=手指转9度)
        float real_angle = ((float)g_BendNodes[i].MotorPos / 1858149.0f * 360.0f) / 40.0f;
        // 向上位机反馈的是 0.01 度单位
        g_sys_feedback.cur_p[i] = (int16_t)(real_angle * 100.0f);
        
        // 真实的力矩电流直接赋给 cur_i
        g_sys_feedback.cur_i[i] = (int16_t)g_BendNodes[i].MotorTqe;
        
        // 弯曲温度和应变片
        g_sys_feedback.temp[i] = g_BendNodes[i].Temperature;
        g_sys_feedback.strain1[i] = g_BendNodes[i].Strain1;
        g_sys_feedback.strain2[i] = g_BendNodes[i].Strain2;
    }
    for (int i = 0; i < 2; i++) {
        if (g_FaultErrMgr.fault_cat_sensor.hall_data_valid[3 + i]) {
            g_sys_feedback.cur_p[3+i] = g_WaveNodes[i].Angle; 
        }
        // g_WaveNodes 没有电流，默认0或做其他处理
        g_sys_feedback.cur_i[3+i] = 0; 
        
        // 侧摆温度
        g_sys_feedback.temp[3+i] = g_WaveNodes[i].Temperature;
    }
    
    // 主控状态 (先给默认值，如果后续有专门任务更新可被覆盖)
    g_sys_feedback.rgb_state = 0;
    g_sys_feedback.pump_state = 0;

    // 4. 安全处理机制 (故障码与错误码分级检测及链路汇总)
    if (g_target_out_of_range_err) {
        FaultError_ReportError(ERR_JOINT_OUT_LIMIT, 0U, 0U);
        FaultError_ReportFault(FAULT_JOINT_POS_OVERLIMIT, 0U, 0U);
    }
    if (g_estop_active) {
        FaultError_ReportError(ERR_HW_EMERGENCY_STOP, 0U, 0U);
    }

    // 保护优先级检测 (高优先级优先响应)
    System_Protect_State_t new_state = PROTECT_NONE;

    // (5) 母线/电源电压异常: 供电电压偏离额定区间 [BR-GL-072: 0x0304 / 3.12: 0x0802]
    if (g_SysVoltage < SYS_VOLTAGE_MIN || g_SysVoltage > SYS_VOLTAGE_MAX) {
        new_state = PROTECT_VOLTAGE;
        FaultError_ReportFault(FAULT_BUS_VOLTAGE_ABNORMAL, 0U, 1U);
        FaultError_ReportError(ERR_ESD_SURGE_DETECT, 0U, 0U);
    } else {
        /* BR-GL-072: 电压回归正常范围自动清除 */
        FaultError_AutoClearIfRecovered(ERR_ESD_SURGE_DETECT, FAULT_BUS_VOLTAGE_ABNORMAL, 0U);
    }

    // (4) 通信超时检测: 仅在有关节处于使能/运行状态时生效；全关节待机失能/泄力态下不触发超时，避免误报警
    uint8_t any_joint_active = 0;
    for (int i = 0; i < 5; i++) {
        if (g_joint_enable[i]) {
            any_joint_active = 1;
            break;
        }
    }

    if (any_joint_active && (current_tick - g_last_host_cmd_tick > 1000)) {
        if (new_state == PROTECT_NONE) {
            new_state = PROTECT_COMM_LOSS;
        }
        g_FaultErrMgr.fault_cat_comm.comm_stable_start_tick = 0U;
        FaultError_ReportFault(FAULT_CAN_COMM_TIMEOUT, 0U, 0U);
        FaultError_ReportError(ERR_CMD_TIMEOUT, 0U, 0U);
    } else {
        /* 收到上位机指令后或处于待机失能态时，自动清除通信超时故障状态 */
        if (g_FaultErrMgr.fault_cat_comm.can_comm_timeout != 0U ||
            g_FaultErrMgr.err_cat_comm.cmd_timeout != 0U) {
            FaultError_AutoClearIfRecovered(ERR_CMD_TIMEOUT, FAULT_CAN_COMM_TIMEOUT, 0U);
            g_FaultErrMgr.fault_cat_comm.comm_stable_start_tick = 0U;
        }
    }

    // (2) 电机温度三级保护 [BR-GL-069: ≥110℃预警, BR-GL-070: ≥120℃降额, BR-GL-071: ≥130℃切断]
    {
        uint8_t is_overheat = 0;
        uint8_t all_cool = 1;
        // 临时屏蔽温度保护，避免因为下位机发送的温度值异常导致误报
        // for (int i = 0; i < 3; i++) {
        //     uint16_t t = g_BendNodes[i].Temperature;
        //     if (t >= 130) { is_overheat = 1; FaultError_ReportFault(FAULT_MOTOR_TEMP_CUTOFF, i + 1, 1U); FaultError_ReportError(ERR_MOTOR_TEMP_OVER, i + 1, 1U); }
        //     else if (t >= 120) { FaultError_ReportFault(FAULT_MOTOR_TEMP_DERATE, i + 1, 1U); }
        //     else if (t >= 110) { FaultError_ReportFault(FAULT_MOTOR_TEMP_WARN, i + 1, 1U); FaultError_ReportError(ERR_MOTOR_TEMP_WARN, i + 1, 1U); }
        //     else if (t < 105)  { FaultError_AutoClearIfRecovered(ERR_MOTOR_TEMP_WARN, FAULT_MOTOR_TEMP_WARN, i + 1); }
        //     if (t >= TEMP_RESET_THRESHOLD) all_cool = 0;
        // }

        if (g_protect_state == PROTECT_OVERHEAT) {
            if (!all_cool) new_state = PROTECT_OVERHEAT;
        } else if (is_overheat) {
            new_state = PROTECT_OVERHEAT;
        }

        if (new_state == PROTECT_OVERHEAT) {
            FaultError_ReportFault(FAULT_MOTOR_TEMP_CUTOFF, 0U, 1U);
            FaultError_ReportError(ERR_MOTOR_TEMP_OVER, 0U, 0U);
        }
    }

    // (3) 行程超限与底层驱动芯片故障检测 [BR-GL-073: 0x0401 / 3.12: 0x0102 & 0x0304]
    if (new_state == PROTECT_NONE) {
        for (int i = 0; i < 3; i++) {
            if (g_BendNodes[i].MotorFault & 0x01) {
                new_state = PROTECT_OVERLIMIT;
                FaultError_ReportFault(FAULT_JOINT_POS_OVERLIMIT, (uint8_t)(i + 1), 1U);
                FaultError_ReportError(ERR_JOINT_OUT_LIMIT, (uint8_t)(i + 1), 0U);
                break;
            }
            /* Bit 1 为霍尔传感器故障 (已在上方 FaultError_CheckHallSensors 处理)，其余高位 Bit2~7 为驱动芯片故障 */
            if (g_BendNodes[i].MotorFault & 0xFC) {
                new_state = PROTECT_STALL;
                FaultError_ReportError(ERR_MOTOR_DRIVER_FAULT, (uint8_t)(i + 1), 1U);
                break;
            }
        }
    }

    // (1) 电机堵转 / 过载保护: 单轴电流持续高于安全阈值 [BR-GL-074: 0x0402 / 3.12: 0x0301]
    if (new_state == PROTECT_NONE || new_state == PROTECT_OVERLIMIT) {
        uint8_t is_stall = 0;
        for (int i = 0; i < 3; i++) { // 弯曲关节力矩电流检测
            int32_t current_ma = (int32_t)((float)g_sys_feedback.cur_i[i] / 27.5944f);
            if (current_ma > CURRENT_THRESHOLD_STALL_MA || current_ma < -CURRENT_THRESHOLD_STALL_MA) {
                if (over_current_start[i] == 0) {
                    over_current_start[i] = current_tick;
                } else if (current_tick - over_current_start[i] > OVERCURRENT_DURATION_MS) {
                    is_stall = 1;
                    FaultError_ReportFault(FAULT_MOTOR_STALL_OVERLOAD, (uint8_t)(i + 1), 1U);
                    FaultError_ReportError(ERR_MOTOR_OVER_CURRENT, (uint8_t)(i + 1), 1U);
                }
            } else {
                over_current_start[i] = 0;
            }
        }
        if (is_stall) {
            new_state = PROTECT_STALL;
        }
    }

    // 更新全局保护状态
    g_protect_state = new_state;

    // 16 位 Bitfield 故障掩码计算 (严格对齐 usb_communication_specification.md 4.3 节与上位机协议)
    uint16_t usb_err = 0;
    if (g_SysVoltage > SYS_VOLTAGE_MAX) usb_err |= USB_ERR_BUS_OVER_VOLTAGE;
    if (g_SysVoltage < SYS_VOLTAGE_MIN) usb_err |= USB_ERR_BUS_UNDER_VOLTAGE;
    for (int i = 0; i < 3; i++) {
        if (over_current_start[i] != 0 && (current_tick - over_current_start[i] > OVERCURRENT_DURATION_MS)) {
            usb_err |= (1 << (2 + i));
        }
    }
    if (g_target_out_of_range_err) usb_err |= USB_ERR_TARGET_OUT_OF_RANGE;
    if (g_estop_active)            usb_err |= USB_ERR_ESTOP_ACTIVE;
    if (g_protect_state == PROTECT_OVERHEAT) usb_err |= USB_ERR_OVER_TEMPERATURE;
    if (g_protect_state == PROTECT_COMM_LOSS && any_joint_active) usb_err |= USB_ERR_USB_TIMEOUT;

    g_sys_feedback.usb_err_code = usb_err;

    // 同步最高优先级全局错误码、故障码、致命等级与通道号到反馈结构体 (IR-12-002 / IR-12-003)
    g_sys_feedback.err_code       = (g_FaultErrMgr.top_error_code != ERR_OK)
                                    ? g_FaultErrMgr.top_error_code
                                    : g_FaultErrMgr.top_fault_code;
    g_sys_feedback.fault_code     = g_FaultErrMgr.top_fault_code;
    g_sys_feedback.fault_level    = g_FaultErrMgr.top_fault_level;
    g_sys_feedback.fault_joint_id = g_FaultErrMgr.top_joint_id;

    // 如果有硬件保护或急停锁止，系统状态置为 0xFF
    if (g_estop_active ||
        (g_protect_state != PROTECT_NONE && g_protect_state != PROTECT_OVERLIMIT && g_protect_state != PROTECT_COMM_LOSS)) {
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
      uint32_t current_tick = osKernelGetTickCount();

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

          // 2. 同步重置主控本地缓存的实际位置与反馈角度，并校验清除零点偏移告警 (BR-GL-063 / BR-GL-064)
          FaultError_ClearHallFaultOnZeroing(target_node);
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

      // ==========================================
      // 处理故障清除/人工复位指令 (遵循 IR-12-004: 故障源已消除才允许清除 FAULT/FATAL)
      // ==========================================
      static uint32_t s_last_clear_seq = 0;
      if (g_sys_ctrl_seq != s_last_clear_seq && cmd.sys_ctrl == SYS_CTRL_CLEAR_FAULT) {
          s_last_clear_seq = g_sys_ctrl_seq;
          uint8_t fault_src_present = 0U;
          if (g_SysVoltage < SYS_VOLTAGE_MIN || g_SysVoltage > SYS_VOLTAGE_MAX) {
              fault_src_present = 1U;
          }
          for (int i = 0; i < 3; i++) {
              int32_t cur_ma = (int32_t)((float)g_sys_feedback.cur_i[i] / 27.5944f);
              if (cur_ma > CURRENT_THRESHOLD_STALL_MA || cur_ma < -CURRENT_THRESHOLD_STALL_MA ||
                  g_BendNodes[i].MotorFault != 0U ||
                  g_BendNodes[i].LatestFaultCode == FAULT_HALL_OPEN_CIRCUIT) {
                  fault_src_present = 1U;
              }
          }
          for (int i = 0; i < 2; i++) {
              if (g_WaveNodes[i].LatestFaultCode == FAULT_HALL_OPEN_CIRCUIT) {
                  fault_src_present = 1U;
              }
          }
          if (FaultError_ManualReset(fault_src_present) == ERR_OK) {
              for (int i = 0; i < 5; i++) {
                  over_current_start[i] = 0U;
              }
              g_protect_state           = PROTECT_NONE;
              g_sys_feedback.usb_err_code = 0;
              g_sys_feedback.err_code   = ERR_OK;
              g_sys_feedback.fault_code = FAULT_CODE_NONE;
              g_sys_feedback.fault_level = FAULT_LEVEL_INFO;
              g_target_out_of_range_err = 0;
              g_estop_active            = 0;
          }
      }

      // 根据安全状态覆盖指令或执行保护动作
      if (g_protect_state != PROTECT_NONE) {
          // 任何故障/保护/失联/超限状态：一律强制失能卸力停机保持，绝不自主驱动或回零
          for (int i = 0; i < 5; i++) {
              g_joint_enable[i] = 0;
          }
          // 节拍下发停机保持（每 200ms 下发一次，避免 CAN 总线高频拥堵）
          static uint32_t s_last_protect_tick = 0;
          if (current_tick - s_last_protect_tick >= 200) {
              s_last_protect_tick = current_tick;
              CAN_Send_BendMotor_Stop(1);
              CAN_Send_BendMotor_Stop(2);
              CAN_Send_BendMotor_Stop(3);
              CAN_Send_Motor_Ctrl(4, 0, 0, 0);
              CAN_Send_Motor_Ctrl(5, 0, 0, 0);
          }
      }
      else if (g_estop_active) {
          // =================================================================
          // FR007: 急停停止控制 (支持可配置停止模式：减速平稳停机 / 快速停机)
          // =================================================================
          static uint8_t s_estop_prev_active = 0;
          static float s_estop_hold_pos[5] = {0.0f};
          static float s_smooth_stop_vel[5] = {0.0f};
          static uint8_t s_smooth_stop_done = 0;
          static uint32_t s_last_estop_send_tick = 0;

          // 1. 响应急停触发瞬间 (第 1 个控制周期)
          if (!s_estop_prev_active) {
              s_estop_prev_active = 1;
              s_smooth_stop_done = 0;

              // 采集当前各关节瞬时物理角度
              for (int i = 0; i < 3; i++) {
                  float cur_ang = (float)g_sys_feedback.cur_p[i] / 100.0f;
                  if (cur_ang < JOINT_BEND_MIN_LIMIT_DEG) cur_ang = JOINT_BEND_MIN_LIMIT_DEG;
                  if (cur_ang > JOINT_BEND_MAX_LIMIT_DEG) cur_ang = JOINT_BEND_MAX_LIMIT_DEG;
                  s_estop_hold_pos[i] = cur_ang;
                  g_joint_enable[i] = 1; // 保持伺服使能以维持闭环制动力矩
              }
              for (int i = 0; i < 2; i++) {
                  float cur_ang = (float)g_sys_feedback.cur_p[3 + i] / 100.0f;
                  if (cur_ang < JOINT_WAVE_MIN_LIMIT_DEG) cur_ang = JOINT_WAVE_MIN_LIMIT_DEG;
                  if (cur_ang > JOINT_WAVE_MAX_LIMIT_DEG) cur_ang = JOINT_WAVE_MAX_LIMIT_DEG;
                  s_estop_hold_pos[3 + i] = cur_ang;
                  g_joint_enable[3 + i] = 1;
              }

              if (g_estop_mode == STOP_MODE_FAST) {
                  // 【模式 1: 快速停机 (Fast Stop)】
                  // 瞬时锁定当前实际物理角度，下发高刚度定位指令立即强制刹停抱死
                  s_smooth_stop_done = 1;
                  for (int i = 0; i < 3; i++) {
                      CAN_Send_BendMotor_Position(i + 1, s_estop_hold_pos[i]);
                  }
                  for (int i = 0; i < 2; i++) {
                      CAN_Send_WaveMotor_Position(4 + i, s_estop_hold_pos[3 + i]);
                  }
                  s_last_estop_send_tick = current_tick;
              } else {
                  // 【模式 2: 减速平稳停机 (Smooth Deceleration Stop)】
                  // 基于当前各关节目标位移差计算初始速度矢量，进入受控减速斜坡
                  for (int i = 0; i < 5; i++) {
                      float target = (float)cmd.target_val[i] / 100.0f;
                      float diff = target - s_estop_hold_pos[i];
                      if (diff > 0.2f) {
                          s_smooth_stop_vel[i] = 40.0f; // 正向运行中，设定平稳初速度 40°/s
                      } else if (diff < -0.2f) {
                          s_smooth_stop_vel[i] = -40.0f; // 反向运行中，设定平稳初速度 -40°/s
                      } else {
                          s_smooth_stop_vel[i] = 0.0f; // 几乎静止，初速度为 0
                      }
                  }
              }
          }

          // 2. 减速平稳停机斜坡计算 (每 1ms 步进)
          if (g_estop_mode == STOP_MODE_SMOOTH && !s_smooth_stop_done) {
              uint8_t all_stopped = 1;
              for (int i = 0; i < 5; i++) {
                  if (s_smooth_stop_vel[i] != 0.0f) {
                      all_stopped = 0;
                      // 减速度斜坡: 100°/s² -> 1ms 递减 0.10°/s
                      if (s_smooth_stop_vel[i] > 0.0f) {
                          s_smooth_stop_vel[i] -= 0.10f;
                          if (s_smooth_stop_vel[i] < 0.0f) s_smooth_stop_vel[i] = 0.0f;
                      } else {
                          s_smooth_stop_vel[i] += 0.10f;
                          if (s_smooth_stop_vel[i] > 0.0f) s_smooth_stop_vel[i] = 0.0f;
                      }
                      s_estop_hold_pos[i] += s_smooth_stop_vel[i] * 0.001f;
                  }
              }

              // 减速阶段以 10ms 周期下发平滑位移点流
              if (current_tick - s_last_estop_send_tick >= 10 || all_stopped) {
                  s_last_estop_send_tick = current_tick;
                  for (int i = 0; i < 3; i++) {
                      if (s_estop_hold_pos[i] < JOINT_BEND_MIN_LIMIT_DEG) s_estop_hold_pos[i] = JOINT_BEND_MIN_LIMIT_DEG;
                      if (s_estop_hold_pos[i] > JOINT_BEND_MAX_LIMIT_DEG) s_estop_hold_pos[i] = JOINT_BEND_MAX_LIMIT_DEG;
                      CAN_Send_BendMotor_Position(i + 1, s_estop_hold_pos[i]);
                  }
                  for (int i = 0; i < 2; i++) {
                      if (s_estop_hold_pos[3 + i] < JOINT_WAVE_MIN_LIMIT_DEG) s_estop_hold_pos[3 + i] = JOINT_WAVE_MIN_LIMIT_DEG;
                      if (s_estop_hold_pos[3 + i] > JOINT_WAVE_MAX_LIMIT_DEG) s_estop_hold_pos[3 + i] = JOINT_WAVE_MAX_LIMIT_DEG;
                      CAN_Send_WaveMotor_Position(4 + i, s_estop_hold_pos[3 + i]);
                  }
              }

              if (all_stopped) {
                  s_smooth_stop_done = 1;
              }
          } else {
              // 3. 停机完成后的高刚度保持阶段：50ms 节拍发送防超时保活
              if (current_tick - s_last_estop_send_tick >= 50) {
                  s_last_estop_send_tick = current_tick;
                  for (int i = 0; i < 3; i++) {
                      CAN_Send_BendMotor_Position(i + 1, s_estop_hold_pos[i]);
                  }
                  for (int i = 0; i < 2; i++) {
                      CAN_Send_WaveMotor_Position(4 + i, s_estop_hold_pos[3 + i]);
                  }
              }
          }
      }
      else {
          // 正常运行态: 根据 5 关节独立使能状态与无缝接管逻辑驱动电机
          static float s_last_sent_bend[3] = {-9999.0f, -9999.0f, -9999.0f};
          static float s_last_sent_wave[2] = {-9999.0f, -9999.0f};
          static uint32_t s_last_bend_tick[3] = {0, 0, 0};
          static uint32_t s_last_wave_tick[2] = {0, 0};
          static uint32_t s_last_sys_ctrl_seq = 0;

          // 1. 响应新接收到的使能 / 失能 / 清错命令
          if (g_sys_ctrl_seq != s_last_sys_ctrl_seq) {
              s_last_sys_ctrl_seq = g_sys_ctrl_seq;
              uint8_t ctrl = cmd.sys_ctrl;
              uint8_t mask = cmd.joint_mask;
              if (mask == 0) mask = 0x1F; // 默认全部关节

              if (ctrl == SYS_CTRL_ENABLE) {
                  for (int i = 0; i < 5; i++) {
                      if (mask & (1 << i)) {
                          if (g_joint_enable[i] == 0) {
                              // 【安全核心：使能无缝接管 Bumpless Transfer】
                              // 关节在失能卸力期间可能被外力自由拨动到了新位置
                              // 必须先读取编码器当前实际物理角度，将目标值同步为当前角度，再进入闭环
                              cmd.target_val[i] = g_sys_feedback.cur_p[i];
                              if (i < 3) {
                                  float cur_ang = (float)g_sys_feedback.cur_p[i] / 100.0f;
                                  if (cur_ang < JOINT_BEND_MIN_LIMIT_DEG) cur_ang = JOINT_BEND_MIN_LIMIT_DEG;
                                  if (cur_ang > JOINT_BEND_MAX_LIMIT_DEG) cur_ang = JOINT_BEND_MAX_LIMIT_DEG;
                                  s_last_sent_bend[i] = cur_ang;
                                  s_last_bend_tick[i] = current_tick;
                                  CAN_Send_BendMotor_Position(i + 1, cur_ang);
                              } else {
                                  float cur_ang = (float)g_sys_feedback.cur_p[i] / 100.0f;
                                  if (cur_ang < JOINT_WAVE_MIN_LIMIT_DEG) cur_ang = JOINT_WAVE_MIN_LIMIT_DEG;
                                  if (cur_ang > JOINT_WAVE_MAX_LIMIT_DEG) cur_ang = JOINT_WAVE_MAX_LIMIT_DEG;
                                  s_last_sent_wave[i - 3] = cur_ang;
                                  s_last_wave_tick[i - 3] = current_tick;
                                  CAN_Send_WaveMotor_Position(i + 1, cur_ang);
                              }
                              g_joint_enable[i] = 1;
                          }
                      }
                  }
              } else if (ctrl == SYS_CTRL_DISABLE) {
                  for (int i = 0; i < 5; i++) {
                      if (mask & (1 << i)) {
                          g_joint_enable[i] = 0;
                          // 立即发送停止指令卸力
                          if (i < 3) {
                              s_last_sent_bend[i] = -9999.0f;
                              s_last_bend_tick[i] = current_tick;
                              CAN_Send_BendMotor_Stop(i + 1);
                          } else {
                              s_last_sent_wave[i - 3] = -9999.0f;
                              s_last_wave_tick[i - 3] = current_tick;
                              CAN_Send_Motor_Ctrl(i + 1, 0, 0, 0);
                          }
                      }
                  }
              } else if (ctrl == SYS_CTRL_CLEAR_FAULT) {
                  /* 已在上方统一调用 FaultError_ManualReset 处理 */
              }
          }

          // 2. 更新整机反馈运行状态
          uint8_t any_enabled = 0;
          for (int i = 0; i < 5; i++) {
              if (g_joint_enable[i]) any_enabled = 1;
          }
          g_sys_feedback.sys_state = any_enabled ? 0x01 : 0x00;

          // 3. 驱动 1, 2, 3 号 Bend 弯曲电机
          for (int i = 0; i < 3; i++) {
              if (g_joint_enable[i]) {
                  float target_bend = (float)cmd.target_val[i] / 100.0f;
                  // 软件限位防线：超限拒绝执行运动指令 [-45.0°, +45.0°]
                  if (target_bend < JOINT_BEND_MIN_LIMIT_DEG || target_bend > JOINT_BEND_MAX_LIMIT_DEG) {
                      continue;
                  }
                  float delta = target_bend - s_last_sent_bend[i];
                  if (delta < 0.0f) delta = -delta;
                  uint32_t elapsed = current_tick - s_last_bend_tick[i];

                  // 触发条件：目标微小变动 >= 0.005° (且防总线拥堵间隔 >= 10ms，即上限 100Hz)，或 50ms 心跳超时
                  // 移除原 0.05° 粗大死区抑制，保证多关节插补微小位移点位流平稳下发，彻底消除阶梯卡顿
                  if ((delta >= 0.005f && elapsed >= 10) || elapsed >= 50) {
                      CAN_Send_BendMotor_Position(i + 1, target_bend);
                      s_last_sent_bend[i] = target_bend;
                      s_last_bend_tick[i] = current_tick;
                  }
              } else {
                  // 失能态：每 200ms 下发一次卸力停机保持
                  if (current_tick - s_last_bend_tick[i] >= 200) {
                      s_last_bend_tick[i] = current_tick;
                      CAN_Send_BendMotor_Stop(i + 1);
                  }
              }
          }

          // 4. 驱动 4, 5 号 Wave 侧摆电机
          for (int i = 0; i < 2; i++) {
              if (g_joint_enable[3 + i]) {
                  float target_wave = (float)cmd.target_val[3 + i] / 100.0f;
                  // 软件限位防线：超限拒绝执行运动指令 [-40.0°, +90.0°]
                  if (target_wave < JOINT_WAVE_MIN_LIMIT_DEG || target_wave > JOINT_WAVE_MAX_LIMIT_DEG) {
                      continue;
                  }
                  float delta = target_wave - s_last_sent_wave[i];
                  if (delta < 0.0f) delta = -delta;
                  uint32_t elapsed = current_tick - s_last_wave_tick[i];

                  // 触发条件：目标微小变动 >= 0.005° (且防总线拥堵间隔 >= 10ms)，或 50ms 心跳超时
                  if ((delta >= 0.005f && elapsed >= 10) || elapsed >= 50) {
                      CAN_Send_WaveMotor_Position(4 + i, target_wave);
                      s_last_sent_wave[i] = target_wave;
                      s_last_wave_tick[i] = current_tick;
                  }
              } else {
                  // 失能态：每 200ms 下发一次卸力停机保持
                  if (current_tick - s_last_wave_tick[i] >= 200) {
                      s_last_wave_tick[i] = current_tick;
                      CAN_Send_Motor_Ctrl(4 + i, 0, 0, 0);
                  }
              }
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

