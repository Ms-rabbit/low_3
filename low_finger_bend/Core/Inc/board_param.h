#ifndef BOARD_PARAM_H_
#define BOARD_PARAM_H_

#include "main.h"
#include <stdint.h>

/* STM32G431 128KB Flash 第 63 页 (最后 2KB) 专用于板级参数持久化 */
#define BOARD_PARAM_FLASH_ADDR   0x0801F800U
#define BOARD_PARAM_FLASH_PAGE   63U

#define BOARD_PARAM_MAGIC        0x5A5A2026U
#define BOARD_PARAM_VERSION      0x0001U

/* 未配置空白新板的专用保留 CAN ID (0x1F = 31，避开广播 0x00 及 J1~J5) */
#define BOARD_PARAM_UNCONFIGURED_ID  31U

/* 空白芯片首次上电时的默认模式: 0 = 未配置新板(ID=31，禁止电机运动，等待上位机写入) */
#ifndef DEFAULT_FINGER_BEND_ID
#define DEFAULT_FINGER_BEND_ID   0U
#endif

/* ============================================================================
 * 统一板级参数结构体 (8字节对齐，满足 STM32G431 DOUBLEWORD 编程要求)
 * 合并了原 kth7823 霍尔零偏 + CAN 设备 ID + TMC6460 电机参数 + 应变片滤波 R
 * ============================================================================ */
typedef struct __attribute__((aligned(8))) {
    uint32_t magic;           /* 固定魔数 BOARD_PARAM_MAGIC */
    uint16_t version;         /* 参数表版本号 */
    uint8_t  can_device_id;   /* CAN 设备 ID (有效范围 1~31, 弯指为 0x01/0x02/0x03) */
    uint8_t  reserved0;       /* 保留对齐字节 */
    uint16_t kth7823_offset;  /* KTH7823 霍尔磁编码器零点偏置 (原第63页数据合并至此) */
    uint16_t flux_p;          /* TMC6460 励磁电流环 P */
    uint16_t flux_i;          /* TMC6460 励磁电流环 I */
    uint16_t torque_p;        /* TMC6460 转矩电流环 P */
    uint16_t torque_i;        /* TMC6460 转矩电流环 I */
    uint16_t reserved1;       /* 保留对齐字节 */
    int32_t  phi_e_offset;    /* TMC6460 电机电角度零位偏置 */
    float    strain_r;        /* 应变片测量噪声方差 R (兼容/温度) */
    float    strain_r1;       /* 应变片通道 1 测量噪声方差 R1 */
    float    strain_r2;       /* 应变片通道 2 测量噪声方差 R2 */
    uint32_t crc32;           /* 结构体前部所有字节的 CRC32 校验和 */
} BoardParam_t;

extern BoardParam_t     g_board_param;
extern volatile uint8_t g_board_param_loaded_from_flash; /* 1: 从 Flash 成功加载; 0: 使用默认预设 */
extern volatile uint8_t g_board_param_dirty_reboot;      /* 1: ID 或电机参数已修改，固化后需重启生效 */

/* API 接口 */
void              BoardParam_Load(void);
void              BoardParam_LoadPreset(uint8_t preset_id, uint8_t preserve_hall_offset);
HAL_StatusTypeDef BoardParam_Save(void);
void              BoardParam_RequestSave(uint8_t reboot_after_save);
void              BoardParam_Process(void);

#endif /* BOARD_PARAM_H_ */
