#ifndef __CAN_APP_H
#define __CAN_APP_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stdint.h"
#include "fdcan.h"

/* 
 * 11位 CAN 标准 ID 的位域划分 (根据你提供的 bend 下位机代码)：
 * Bit 10: DIR (0: Host->Board, 1: Board->Host)
 * Bit 7~9: MSG_TYPE (3 bits)
 * Bit 6: UPGRADE (1 bit)
 * Bit 5: QUERY (1 bit)
 * Bit 0~4: DEV_ID (5 bits, 0~31)
 */
#define CAN_ID_DIR_SHIFT       10
#define CAN_ID_MSG_TYPE_SHIFT  7
#define CAN_ID_UPGRADE_SHIFT   6
#define CAN_ID_QUERY_SHIFT     5
#define CAN_ID_DEV_ID_SHIFT    0

#define CAN_DIR_HOST_TO_BOARD  0
#define CAN_DIR_BOARD_TO_HOST  1

/* 消息类型定义 (可以根据下位机实际宏定义修改) */
#define MSG_TYPE_MOTOR_CTRL    1
#define MSG_TYPE_SENSOR_FB     2
#define MSG_TYPE_ZEROING       3

#define MAKE_CAN_ID(dir, msg_type, upgrade, query, dev_id) \
    (((dir) << CAN_ID_DIR_SHIFT) | \
     ((msg_type) << CAN_ID_MSG_TYPE_SHIFT) | \
     ((upgrade) << CAN_ID_UPGRADE_SHIFT) | \
     ((query) << CAN_ID_QUERY_SHIFT) | \
     ((dev_id) << CAN_ID_DEV_ID_SHIFT))

/* 解析宏 */
#define GET_DIR(id)       (((id) >> CAN_ID_DIR_SHIFT) & 0x01)
#define GET_MSG_TYPE(id)  (((id) >> CAN_ID_MSG_TYPE_SHIFT) & 0x07)
#define GET_DEV_ID(id)    (((id) >> CAN_ID_DEV_ID_SHIFT) & 0x1F)

/* --- 区分 wave 和 bend 节点的映射 ---
 * 请根据你的实际设备 ID 分配情况修改这两个宏！
 * 这里暂时假设：0~4 是 Wave 节点，5~9 是 Bend 节点 
 */
#define IS_WAVE_NODE(id)  ((id) >= 0 && (id) <= 4)
#define IS_BEND_NODE(id)  ((id) >= 5 && (id) <= 9)

// ============================================
// Wave 节点反馈数据 (对应先前的解析逻辑)
// ============================================
typedef struct {
    uint16_t Angle;          // 当前角度 (大端传递)
    uint16_t Temperature;    // 温度 (大端传递)
    float    RPM;            // 转速 (float)
    uint32_t LastUpdateTick; // 超时看门狗
} WaveNode_t;

// ============================================
// Bend 节点反馈数据 (对应最新的解析逻辑)
// ============================================
typedef struct {
    uint16_t Strain1;        // 应变片1 (小端传递)
    uint16_t Strain2;        // 应变片2 (小端传递)
    uint16_t Angle;          // 角度 (小端传递)
    uint16_t Temperature;    // 温度 (小端传递)
    uint32_t LastUpdateTick; // 超时看门狗
} BendNode_t;

// 节点数组
#define MAX_WAVE_NODES 5
#define MAX_BEND_NODES 5

extern WaveNode_t g_WaveNodes[MAX_WAVE_NODES];
extern BendNode_t g_BendNodes[MAX_BEND_NODES];
extern FDCAN_HandleTypeDef hfdcan2; // 假设使用 hfdcan2 与下位机通信

void CAN_App_Host_Init(void);
void CAN_Send_Motor_Ctrl(uint8_t node_id, uint8_t enable, uint8_t direction, uint8_t pwm_val);
void CAN_Send_Zeroing(uint8_t node_id);

#ifdef __cplusplus
}
#endif

#endif /* __CAN_APP_H */
