#ifndef __CAN_APP_H_
#define __CAN_APP_H_

#include "main.h"
#include "fdcan.h"

// --- 本机设备 ID ---
#define CAN_DEVICE_ID 0x05// 改为0x04，匹配主控的物理ID4

// --- CAN ID 掩码与偏移量 ---
#define CAN_DIR_HOST_TO_BOARD (1 << 10)  // 主控发给板子
#define CAN_DIR_BOARD_TO_HOST (0 << 10)  // 板子发给主控

#define CAN_MSG_TYPE_MOTOR_CTRL   (1 << 7) // 报文类型: 电机控制/状态 (收/发)
#define CAN_MSG_TYPE_SENSOR_STATE (2 << 7) // 报文类型: 传感器状态 (曾经发)
#define CAN_MSG_TYPE_ZEROING      (3 << 7) // 报文类型: 角度置零 (收)
#define CAN_MSG_TYPE_FAULT_CODE   (4 << 7) // 报文类型: 故障码上报 (0x0101/0x0102 等, 对应 3.14)
#define CAN_MSG_TYPE_ERROR_CODE   (5 << 7) // 报文类型: 全局错误码上报 (0x0401 等, 对应 3.12)

// --- 具体组合后的报文 ID ---
// 主控发来的控制电机报文
#define CAN_ID_RX_MOTOR_CTRL  (CAN_DIR_HOST_TO_BOARD | CAN_MSG_TYPE_MOTOR_CTRL | CAN_DEVICE_ID)

// 主控发来的置零报文
#define CAN_ID_RX_ZEROING     (CAN_DIR_HOST_TO_BOARD | CAN_MSG_TYPE_ZEROING | CAN_DEVICE_ID)

// 发给主控的状态反馈
#define CAN_ID_TX_FEEDBACK    (CAN_DIR_BOARD_TO_HOST | CAN_MSG_TYPE_SENSOR_STATE | CAN_DEVICE_ID) // 改为SENSOR_STATE
#define CAN_ID_TX_FAULT_CODE  (CAN_DIR_BOARD_TO_HOST | CAN_MSG_TYPE_FAULT_CODE   | CAN_DEVICE_ID)
#define CAN_MSG_TYPE_VERSION_PARAM (6 << 7) // \xb1\xa8\xce\xc4\xc0\xe0\xd0\xcd: \xb0\xe6\xb1\xbe\xb2\xe9\xd1\xaf\xd3\xeb\xb2\xce\xca\xfd\xc5\xe4\xd6\xc3\xcd\xac\xb2\xbd
#define CAN_ID_TX_ERROR_CODE  (CAN_DIR_BOARD_TO_HOST | CAN_MSG_TYPE_ERROR_CODE   | CAN_DEVICE_ID)

// 供其他模块访问的全局 CAN 控制变量
extern volatile uint8_t can_motor_enable;
extern volatile uint8_t can_motor_dir;
extern volatile uint8_t can_motor_pwm;
extern volatile float can_motor_target_angle;
extern volatile uint8_t g_zero_calib_pending;
extern volatile uint8_t g_ota_enter_boot_pending; // 异步标零请求挂起标志位 (移出中断到前台主循环执行)

// 函数声明
void CAN_App_Init(void);
void CAN_Send_Feedback(void);
void CAN_Send_Fault_Code(uint16_t fault_code, uint8_t fault_level, uint8_t sub_reason);
void CAN_Send_Error_Code(uint16_t error_code, uint8_t fault_level, uint8_t sub_reason);
void CAN_Send_Version_Report(void);

#endif // __CAN_APP_H_
