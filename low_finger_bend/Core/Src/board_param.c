#include "board_param.h"
#include "can_app.h"
#include "kth7823.h"
#include "strains.h"
#include <stddef.h>
#include <string.h>

/* 编译期检查：确保结构体大小为 8 字节整数倍，适配 STM32G431 DOUBLEWORD 写入 */
typedef char board_param_size_must_be_mult8[(sizeof(BoardParam_t) % 8U == 0U) ? 1 : -1];

BoardParam_t     g_board_param;
volatile uint8_t g_board_param_loaded_from_flash = 0U;
volatile uint8_t g_board_param_dirty_reboot      = 0U;

static volatile uint8_t s_save_req   = 0U;
static volatile uint8_t s_reboot_req = 0U;

/* 标准软件 CRC32 (IEEE 802.3, 多项式 0xEDB88320)，不依赖硬件 CRC 外设 */
static uint32_t BoardParam_CalcCrc32(const uint8_t *data, size_t len)
{
    uint32_t crc = 0xFFFFFFFFU;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint32_t)data[i];
        for (uint8_t bit = 0; bit < 8U; bit++) {
            if (crc & 1U) {
                crc = (crc >> 1) ^ 0xEDB88320U;
            } else {
                crc >>= 1;
            }
        }
    }
    return ~crc;
}

/* 加载内置 b0-2 出厂标定预设 (preset_id: 1 / 2 / 3) */
void BoardParam_LoadPreset(uint8_t preset_id, uint8_t preserve_hall_offset)
{
    uint16_t saved_hall = preserve_hall_offset ? g_board_param.kth7823_offset : 0U;

    memset(&g_board_param, 0, sizeof(g_board_param));
    g_board_param.magic          = BOARD_PARAM_MAGIC;
    g_board_param.version        = BOARD_PARAM_VERSION;
    g_board_param.kth7823_offset = saved_hall;

    switch (preset_id) {
        case 2U: /* b0-2 bend_2 */
            g_board_param.can_device_id = 0x02U;
            g_board_param.flux_p        = 682U;
            g_board_param.flux_i        = 63U;
            g_board_param.torque_p      = 682U;
            g_board_param.torque_i      = 63U;
            g_board_param.phi_e_offset  = 10500;
            g_board_param.strain_r      = 18.33f;
            g_board_param.strain_r1     = 0.00f;
            g_board_param.strain_r2     = 18.33f;
            break;

        case 3U: /* b0-2 bend_3 */
            g_board_param.can_device_id = 0x03U;
            g_board_param.flux_p        = 676U;
            g_board_param.flux_i        = 62U;
            g_board_param.torque_p      = 676U;
            g_board_param.torque_i      = 62U;
            g_board_param.phi_e_offset  = 17500;
            g_board_param.strain_r      = 14.67f;
            g_board_param.strain_r1     = 14.67f;
            g_board_param.strain_r2     = 12.65f;
            break;

        case 1U: /* b0-2 bend_1 */
            g_board_param.can_device_id = 0x01U;
            g_board_param.flux_p        = 689U;
            g_board_param.flux_i        = 64U;
            g_board_param.torque_p      = 689U;
            g_board_param.torque_i      = 64U;
            g_board_param.phi_e_offset  = 22500;
            g_board_param.strain_r      = 29.77f;
            g_board_param.strain_r1     = 29.77f;
            g_board_param.strain_r2     = 43.09f;
            break;

        case 0U:
        default: /* 未配置空白新板默认安全状态: ID=31 (0x1F)，等待上位机写入真实 ID 与电机参数 */
            g_board_param.can_device_id = BOARD_PARAM_UNCONFIGURED_ID;
            g_board_param.flux_p        = 680U;
            g_board_param.flux_i        = 62U;
            g_board_param.torque_p      = 680U;
            g_board_param.torque_i      = 62U;
            g_board_param.phi_e_offset  = 0;
            g_board_param.strain_r      = 20.00f;
            g_board_param.strain_r1     = 20.00f;
            g_board_param.strain_r2     = 20.00f;
            break;
    }

    g_board_param.crc32 = BoardParam_CalcCrc32((const uint8_t *)&g_board_param,
                                               offsetof(BoardParam_t, crc32));
}

/* 上电从 Flash 第 63 页加载板级参数 (兼容旧版仅存 kth7823_offset 的数据) */
void BoardParam_Load(void)
{
    BoardParam_t flash_copy;
    memcpy(&flash_copy, (const void *)BOARD_PARAM_FLASH_ADDR, sizeof(BoardParam_t));

    uint32_t expected_crc = BoardParam_CalcCrc32((const uint8_t *)&flash_copy,
                                                 offsetof(BoardParam_t, crc32));

    if ((flash_copy.magic == BOARD_PARAM_MAGIC) &&
        (flash_copy.version == BOARD_PARAM_VERSION) &&
        (flash_copy.can_device_id >= 1U) &&
        (flash_copy.can_device_id <= 31U) &&
        (flash_copy.crc32 == expected_crc)) {
        memcpy(&g_board_param, &flash_copy, sizeof(BoardParam_t));
        g_board_param_loaded_from_flash = 1U;
    } else {
        /* 未初始化或校验失败：加载默认预设 */
        BoardParam_LoadPreset(DEFAULT_FINGER_BEND_ID, 0U);
        g_board_param_loaded_from_flash = 0U;

        /* 向下兼容：若第 63 页存的是旧版单 doubleword 的 kth7823_offset，自动继承 */
        uint64_t legacy_word = *(const volatile uint64_t *)BOARD_PARAM_FLASH_ADDR;
        if (((legacy_word >> 16) == 0ULL) && ((legacy_word & 0xFFFFULL) != 0xFFFFULL)) {
            g_board_param.kth7823_offset = (uint16_t)(legacy_word & 0xFFFFULL);
        }
    }

    /* 同步至运行期模块变量 */
    g_kth7823_offset = g_board_param.kth7823_offset;
    tune_r           = g_board_param.strain_r;
    tune_r1          = g_board_param.strain_r1;
    tune_r2          = g_board_param.strain_r2;
    g_board_param_dirty_reboot = 0U;
}

/* 将当前 g_board_param 擦写固化至 STM32G431 Flash 第 63 页 (必须在主循环调用，禁止在 ISR 内调用) */
HAL_StatusTypeDef BoardParam_Save(void)
{
    /* 保存前同步最新的霍尔零偏与应变片参数 */
    g_board_param.kth7823_offset = g_kth7823_offset;
    g_board_param.strain_r       = tune_r;
    g_board_param.strain_r1      = tune_r1;
    g_board_param.strain_r2      = tune_r2;

    g_board_param.magic   = BOARD_PARAM_MAGIC;
    g_board_param.version = BOARD_PARAM_VERSION;
    if (g_board_param.can_device_id < 1U || g_board_param.can_device_id > 31U) {
        g_board_param.can_device_id = BOARD_PARAM_UNCONFIGURED_ID;
    }
    g_board_param.crc32 = BoardParam_CalcCrc32((const uint8_t *)&g_board_param,
                                               offsetof(BoardParam_t, crc32));

    HAL_FLASH_Unlock();
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);

    FLASH_EraseInitTypeDef erase_init;
    uint32_t page_error = 0U;
    erase_init.TypeErase = FLASH_TYPEERASE_PAGES;
    erase_init.Banks     = FLASH_BANK_1;
    erase_init.Page      = BOARD_PARAM_FLASH_PAGE;
    erase_init.NbPages   = 1U;

    if (HAL_FLASHEx_Erase(&erase_init, &page_error) != HAL_OK) {
        HAL_FLASH_Lock();
        return HAL_ERROR;
    }

    const uint64_t *src_words = (const uint64_t *)&g_board_param;
    size_t word_count = sizeof(BoardParam_t) / sizeof(uint64_t);
    uint32_t dst_addr = BOARD_PARAM_FLASH_ADDR;

    for (size_t i = 0; i < word_count; i++) {
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, dst_addr, src_words[i]) != HAL_OK) {
            HAL_FLASH_Lock();
            return HAL_ERROR;
        }
        dst_addr += sizeof(uint64_t);
    }

    HAL_FLASH_Lock();

    /* 写后回读校验 */
    BoardParam_t verify_copy;
    memcpy(&verify_copy, (const void *)BOARD_PARAM_FLASH_ADDR, sizeof(BoardParam_t));
    if (memcmp(&verify_copy, &g_board_param, sizeof(BoardParam_t)) != 0) {
        return HAL_ERROR;
    }

    g_board_param_loaded_from_flash = 1U;
    return HAL_OK;
}

/* ISR 安全接口：仅置位请求标志，由主循环 BoardParam_Process() 执行实际 Flash 擦写 */
void BoardParam_RequestSave(uint8_t reboot_after_save)
{
    if (reboot_after_save) {
        s_reboot_req = 1U;
    }
    s_save_req = 1U;
}

/* 在 main() 主循环中调用，安全处理异步 Flash 固化与可选重启 */
void BoardParam_Process(void)
{
    if (!s_save_req) {
        return;
    }

    uint8_t do_reboot = s_reboot_req || g_board_param_dirty_reboot;
    s_save_req   = 0U;
    s_reboot_req = 0U;

    if (BoardParam_Save() == HAL_OK) {
        g_board_param_dirty_reboot = 0U;
        CAN_Send_Version_Report();
        CAN_Send_Board_Param_Report();

        if (do_reboot) {
            HAL_Delay(20); /* 等待 CAN 响应帧发送完毕 */
            NVIC_SystemReset();
        }
    }
}
