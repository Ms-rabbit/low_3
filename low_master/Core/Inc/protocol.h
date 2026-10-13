#ifndef __PROTOCOL_H
#define __PROTOCOL_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stdint.h"
#include "stddef.h"

#define PROTOCOL_HEADER_VALUE   0x55AA

/* Commands */
#define CMD_SYS_CTRL            0x01
#define CMD_TARGET_CTRL         0x02
#define CMD_FORCE_CTRL          0x03
#define CMD_ZERO_CALIB          0x04
#define CMD_ZEROING             0x04
#define CMD_STATUS_FEEDBACK     0x12

/* System Control Values */
#define SYS_CTRL_DISABLE        0x00
#define SYS_CTRL_ENABLE         0x01
#define SYS_CTRL_CLEAR_FAULT    0x02

/* Control Modes */
#define CTRL_MODE_POSITION      0x01
#define CTRL_MODE_COMPLIANT     0x02

/* Error Code Bitfields */
#define ERR_OVER_VOLTAGE        (1 << 0)
#define ERR_UNDER_VOLTAGE       (1 << 1)
#define ERR_JOINT0_OVERCURRENT  (1 << 2)
#define ERR_JOINT1_OVERCURRENT  (1 << 3)
#define ERR_JOINT2_OVERCURRENT  (1 << 4)
#define ERR_JOINT3_OVERCURRENT  (1 << 5)
#define ERR_JOINT4_OVERCURRENT  (1 << 6)
#define ERR_TARGET_OUT_OF_RANGE (1 << 7) /* 目标角度超出软件限位 */
#define ERR_TEMP_PROTECT        (1 << 14)
#define ERR_USB_TIMEOUT         (1 << 15)

/* 关节角度软件限位 (单位: 0.01度) */
#define JOINT_BEND_MIN_LIMIT_0_01DEG   (-4500) /* J1~J3 弯曲关节最小角度: -45.00° */
#define JOINT_BEND_MAX_LIMIT_0_01DEG   ( 4500) /* J1~J3 弯曲关节最大角度: +45.00° */
#define JOINT_WAVE_MIN_LIMIT_0_01DEG   (-4000) /* J4~J5 侧摆关节最小角度: -40.00° */
#define JOINT_WAVE_MAX_LIMIT_0_01DEG   ( 9000) /* J4~J5 侧摆关节最大角度: +90.00° */

/* 关节角度软件限位 (单位: 度, float) */
#define JOINT_BEND_MIN_LIMIT_DEG       (-45.0f)
#define JOINT_BEND_MAX_LIMIT_DEG       ( 45.0f)
#define JOINT_WAVE_MIN_LIMIT_DEG       (-40.0f)
#define JOINT_WAVE_MAX_LIMIT_DEG       ( 90.0f)

#pragma pack(push, 1)

typedef struct {
    uint16_t header;
    uint8_t  length;
    uint8_t  command;
} Protocol_Header_t;

typedef struct {
    uint8_t sys_ctrl;    /* SYS_CTRL_DISABLE / SYS_CTRL_ENABLE / SYS_CTRL_CLEAR_FAULT */
    uint8_t joint_mask;  /* 0x00或0x1F: 全部关节; Bit 0~4: 独立控制 J1~J5 (1:目标控制, 0:保持原状) */
} Cmd_SysCtrl_Payload_t;

typedef struct {
    uint8_t  ctrl_mode;
    int16_t  target_val0;
    int16_t  target_val1;
    int16_t  target_val2;
    int16_t  target_val3;
    int16_t  target_val4;
} Cmd_TargetCtrl_Payload_t;

typedef struct {
    uint8_t node_id; /* 0: 所有节点 (1~5), 1~5: 指定节点 */
} Cmd_ZeroCalib_Payload_t;

typedef struct {
    uint8_t  sys_state; /* 0x00: Disabled, 0x01: Running, 0xFF: Fault */
    uint16_t err_code;
    int16_t  cur_p[5];
    int16_t  cur_i[5];
    uint16_t temp[5];     /* 温度 */
    uint16_t strain1[3];  /* 弯曲应变片1 */
    uint16_t strain2[3];  /* 弯曲应变片2 */
    uint8_t  rgb_state;   /* 主控RGB状态 */
    uint8_t  pump_state;  /* 主控水泵状态 */
} Ack_Status_Payload_t;

#pragma pack(pop)

/* State machine for parsing */
typedef enum {
    STATE_WAIT_HEADER_1 = 0,
    STATE_WAIT_HEADER_2,
    STATE_WAIT_LENGTH,
    STATE_WAIT_COMMAND,
    STATE_WAIT_PAYLOAD,
    STATE_WAIT_CRC_1,
    STATE_WAIT_CRC_2
} Protocol_State_t;

/* ============================================================
 * 双缓冲数据结构
 * ============================================================
 *
 * 系统中存在两个方向的共享数据，两个方向分别用独立的双缓冲保护：
 *
 * 方向 A：USB中断 ──写──> Cmd_Snapshot_t ──读──> 主循环
 *   内容：PC 下发的控制指令（目标角度、控制模式、使能状态）
 *   写入：Protocol_ParseBuffer() 内部（USB中断上下文）
 *   读取：主循环通过 Protocol_GetCmd() 获取
 *
 * 方向 B：主循环 ──写──> Fb_Snapshot_t ──读──> USB中断
 *   内容：实际电机状态（编码器角度、相电流、故障码）
 *   写入：主循环通过 Protocol_UpdateFeedback() 写入
 *   读取：Protocol_SendStatusFeedback() 内部（USB中断上下文）
 *
 * 安全性证明（适用于单核 ARM Cortex-M4）：
 *   - 中断与主循环不会真正并发执行，中断只会抢占主循环
 *   - 双缓冲保证写方和读方始终操作不同的缓冲区（索引互补）
 *   - 缓冲区切换仅需一次字节写入（STRB 指令），ARM 上天然原子
 *   - 切换发生时读方已完成（因为切换由写方在中断退出后执行），
 *     下一次中断/主循环运行时才看到新索引，不存在切换中途读取的情况
 * ============================================================ */

/**
 * @brief 命令快照：由USB中断填写，主循环读取
 *        通过 Protocol_GetCmd() 安全获取
 */
typedef struct {
    uint8_t  sys_ctrl;      /* SYS_CTRL_DISABLE / SYS_CTRL_ENABLE / SYS_CTRL_CLEAR_FAULT */
    uint8_t  joint_mask;    /* 关节掩码 (Bit 0..4 对应 J1..J5, 0x1F 为全部) */
    uint8_t  ctrl_mode;     /* CTRL_MODE_POSITION / CTRL_MODE_COMPLIANT */
    int16_t  target_val[5]; /* 目标值（可能是角度0.01°或力矩mA，具体由控制模式/应用决定） */
} Cmd_Snapshot_t;

/**
 * @brief 反馈快照：由主循环填写，USB中断读取
 *        通过 Protocol_UpdateFeedback() 安全写入
 */
typedef struct {
    uint8_t  sys_state;    /* 实际系统状态 0x00:停止 0x01:运行 0xFF:故障 */
    uint16_t err_code;     /* 故障码，各位含义见 ERR_xxx 宏定义 */
    int16_t  cur_p[5];    /* 实际关节角度，单位 0.01° */
    int16_t  cur_i[5];    /* 实际关节电流，单位 mA */
    uint16_t temp[5];     /* 温度 */
    uint16_t strain1[3];  /* 弯曲应变片1 */
    uint16_t strain2[3];  /* 弯曲应变片2 */
    uint8_t  rgb_state;   /* 主控RGB状态 */
    uint8_t  pump_state;  /* 主控水泵状态 */
} Fb_Snapshot_t;

/* ============================================================
 * 公共接口
 * ============================================================ */

/** Protocol_Init: 初始化协议层及双缓冲区 */
void Protocol_Init(void);

/** Protocol_ParseBuffer: 喂入原始字节流（在USB中断中调用）*/
void Protocol_ParseByte(uint8_t data);
void Protocol_ParseBuffer(uint8_t *buf, uint16_t len);

/**
 * @brief  Protocol_GetCmd
 *         主循环调用：原子性地读取最新指令快照
 * @param  out  指向主循环提供的本地 Cmd_Snapshot_t 变量
 * @note   内部使用双缓冲，调用时无需关中断
 */
void Protocol_GetCmd(Cmd_Snapshot_t *out);

/**
 * @brief  Protocol_UpdateFeedback
 *         主循环调用：原子性地更新反馈快照（编码器角度、相电流、故障码）
 * @param  snapshot  指向主循环填好的最新 Fb_Snapshot_t 数据
 * @note   内部使用双缓冲，调用时无需关中断
 */
void Protocol_UpdateFeedback(const Fb_Snapshot_t *snapshot);

/** USB发送底层接口，由 usbd_custom_hid_if.c 实现 */
void Protocol_SendPacket(uint8_t *data, uint16_t len);

/** 内部接口：在协议解析完成后自动发送状态回包（USB中断上下文调用）*/
void Protocol_SendStatusFeedback(void);

/** 置零指令触发标志与目标节点 (由USB接收置位，主循环/运动规划任务读取并清零) */
extern volatile uint8_t g_zero_calib_trigger;
extern volatile uint8_t g_zero_calib_node;

/** 使能控制序列与独立关节使能状态 */
extern volatile uint32_t g_sys_ctrl_seq;
extern volatile uint8_t  g_joint_enable[5];

/** 目标角度超出软件限位故障标志 */
extern volatile uint8_t  g_target_out_of_range_err;

#ifdef __cplusplus
}
#endif

#endif /* __PROTOCOL_H */
