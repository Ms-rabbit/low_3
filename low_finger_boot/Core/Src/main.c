#include "main.h"
#include "fdcan.h"
#include "ota_shared.h"
#include "ota_flash.h"
#include <string.h>

static Ota_Meta_t s_meta;
static uint32_t   s_rx_total_size   = 0U;
static uint32_t   s_rx_expected_crc = 0U;
static uint32_t   s_rx_fw_ver       = 0U;
static uint16_t   s_expect_seq      = 0U;
static bool       s_erased          = false;

static void SystemClock_Config(void);
static void Boot_HoldMotorSafeOff(uint8_t hw_type);
static void Boot_StartFdcanWithTdc(uint8_t my_dev_id);

static void Finger_SendCanAck(uint8_t cmd_echo, uint16_t seq, uint16_t err_code)
{
    FDCAN_TxHeaderTypeDef tx_hdr = {0};
    uint8_t tx_data[8] = {0};

    /* Uplink (Bit10=0), MSG_TYPE=0x4, Bit6 UPGRADE=1, Bit0..4 DEV_ID (5-bit 掩码 0x1F) */
    tx_hdr.Identifier          = (0U << 10) | (0x4U << 7) | (1U << 6) | ((uint32_t)s_meta.dev_id & 0x1FU);
    tx_hdr.IdType              = FDCAN_STANDARD_ID;
    tx_hdr.TxFrameType         = FDCAN_DATA_FRAME;
    tx_hdr.DataLength          = FDCAN_DLC_BYTES_8;
    tx_hdr.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx_hdr.BitRateSwitch       = FDCAN_BRS_ON;
    tx_hdr.FDFormat            = FDCAN_FD_CAN;
    tx_hdr.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
    tx_hdr.MessageMarker       = 0U;

    tx_data[0] = s_meta.dev_id;
    tx_data[1] = cmd_echo;
    tx_data[2] = (uint8_t)(seq & 0xFFU);
    tx_data[3] = (uint8_t)(seq >> 8U);
    tx_data[4] = (uint8_t)(err_code & 0xFFU);
    tx_data[5] = (uint8_t)(err_code >> 8U);

    uint32_t wait_cnt = 4000U;
    while ((HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) == 0U) && (--wait_cnt > 0U)) {
        __NOP();
    }
    (void)HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &tx_hdr, tx_data);
}

static void Finger_ProcessCanFrame(uint32_t std_id, const uint8_t *rx, uint8_t len)
{
    /* 严格校验：下行帧 (Bit10=1)、升级通道 (Bit6=1)、5-bit DEV_ID (Bit0..4) 匹配本机 */
    if (((std_id >> 10U) & 1U) == 0U) {
        return;
    }
    if (((std_id >> 6U) & 1U) == 0U) {
        return;
    }
    if ((std_id & 0x1FU) != s_meta.dev_id) {
        return;
    }
    if (len < 1U) {
        return;
    }

    uint8_t cmd = rx[0];

    switch (cmd) {
        case OTA_CMD_ENTER_BOOT: {
            /* 已经在 Bootloader 中，直接回应就绪 */
            Finger_SendCanAck(OTA_CMD_ENTER_BOOT, 0U, OTA_ERR_OK);
            break;
        }

        case OTA_CMD_START: {
            /* Payload: cmd(1) + total_size(4) + hw_type(2) + fw_ver(4) + crc32(4) = 15B */
            if (len < 15U) {
                Finger_SendCanAck(cmd, 0U, OTA_ERR_NOT_ALLOW);
                return;
            }

            uint32_t total_size = 0U;
            uint16_t hw_type    = 0U;
            memcpy(&total_size,        &rx[1],  4U);
            memcpy(&hw_type,           &rx[5],  2U);
            memcpy(&s_rx_fw_ver,       &rx[7],  4U);
            memcpy(&s_rx_expected_crc, &rx[11], 4U);

            if (s_meta.hw_type != 0U && hw_type != s_meta.hw_type) {
                Finger_SendCanAck(cmd, 0U, OTA_ERR_HW_MISMATCH);
                return;
            }
            if (total_size < 256U || total_size > APP_FLASH_SIZE) {
                Finger_SendCanAck(cmd, 0U, OTA_ERR_SIZE_INVALID);
                return;
            }

            /* 擦除前先在 Meta 中标记升级进行中，防止中途断电后误跳半截固件 */
            s_meta.state       = OTA_STATE_UPDATE_READY;
            s_meta.app_size    = 0U;
            s_meta.app_crc32   = 0U;
            (void)Ota_FingerSaveMeta(&s_meta);

            /* 仅按实际固件大小擦除 App 区页，严格不越过 0x0801E800 (Meta/NodeCfg/ZeroCal) */
            if (!Ota_FlashEraseRange(APP_FLASH_ADDR, total_size)) {
                Finger_SendCanAck(cmd, 0U, OTA_ERR_FLASH_WRITE);
                return;
            }

            s_rx_total_size = total_size;
            s_expect_seq    = 0U;
            s_erased        = true;
            Finger_SendCanAck(cmd, 0U, OTA_ERR_OK);
            break;
        }

        case OTA_CMD_DATA: {
            /* Payload: cmd(1) + seq(2) + data_len(1) + data[1..48] */
            if (len < 5U) {
                Finger_SendCanAck(cmd, 0U, OTA_ERR_NOT_ALLOW);
                return;
            }

            uint16_t seq  = (uint16_t)rx[1] | ((uint16_t)rx[2] << 8U);
            uint8_t  dlen = rx[3];

            if (!s_erased || dlen == 0U || dlen > OTA_DATA_CHUNK_SIZE || (uint8_t)(4U + dlen) > len) {
                Finger_SendCanAck(cmd, seq, OTA_ERR_NOT_ALLOW);
                return;
            }

            /* 幂等支持主机超时重传上一包 */
            if (s_expect_seq > 0U && (uint16_t)(seq + 1U) == s_expect_seq) {
                Finger_SendCanAck(cmd, seq, OTA_ERR_OK);
                return;
            }
            if (seq != s_expect_seq) {
                Finger_SendCanAck(cmd, seq, OTA_ERR_NOT_ALLOW);
                return;
            }

            uint32_t write_offset = (uint32_t)seq * OTA_DATA_CHUNK_SIZE;
            if ((write_offset + dlen) > s_rx_total_size) {
                Finger_SendCanAck(cmd, seq, OTA_ERR_SIZE_INVALID);
                return;
            }

            if (!Ota_FlashWrite(APP_FLASH_ADDR + write_offset, &rx[4], dlen)) {
                Finger_SendCanAck(cmd, seq, OTA_ERR_FLASH_WRITE);
                return;
            }

            s_expect_seq++;
            Finger_SendCanAck(cmd, seq, OTA_ERR_OK);
            break;
        }

        case OTA_CMD_VERIFY: {
            if (!s_erased || s_rx_total_size == 0U) {
                Finger_SendCanAck(cmd, 0U, OTA_ERR_NOT_ALLOW);
                return;
            }

            if (Ota_VerifyAppImage(APP_FLASH_ADDR, s_rx_total_size, s_rx_expected_crc)) {
                s_meta.app_size    = s_rx_total_size;
                s_meta.app_crc32   = s_rx_expected_crc;
                s_meta.app_version = s_rx_fw_ver;
                s_meta.state       = OTA_STATE_IDLE;
                s_meta.last_error  = OTA_ERR_OK;
                if (Ota_FingerSaveMeta(&s_meta)) {
                    Finger_SendCanAck(cmd, 0U, OTA_ERR_OK);
                } else {
                    Finger_SendCanAck(cmd, 0U, OTA_ERR_FLASH_WRITE);
                }
            } else {
                Finger_SendCanAck(cmd, 0U, OTA_ERR_CRC_FAIL);
            }
            break;
        }

        case OTA_CMD_REBOOT: {
            Finger_SendCanAck(cmd, 0U, OTA_ERR_OK);
            HAL_Delay(5);
            NVIC_SystemReset();
            break;
        }

        default:
            break;
    }
}

int main(void)
{
    HAL_Init();
    SystemClock_Config();

    /* 1. 检查并立即清除 SRAM 一次性驻留标志与可选节点身份信息 */
    volatile uint32_t *sram_flag = (volatile uint32_t *)OTA_SRAM_FLAG_ADDR;
    volatile uint32_t *sram_id   = (volatile uint32_t *)OTA_SRAM_ID_ADDR;
    bool force_boot = (*sram_flag == OTA_SRAM_BOOT_MAGIC);
    uint32_t sram_id_val = *sram_id;
    *sram_flag = 0U;
    *sram_id   = 0U;

    /* 2. 提取本板真实 ID 与硬件类型 (优先级: SRAM传递 > Page 62配置页 > Page 61 Meta > 默认1) */
    uint8_t cfg_dev_id  = 1U;
    uint8_t cfg_hw_type = 0U;
    Ota_FingerDetectIdentityFromCfgPage(&cfg_dev_id, &cfg_hw_type);

    if (!Ota_FingerLoadMeta(&s_meta)) {
        memset(&s_meta, 0, sizeof(s_meta));
        s_meta.state = OTA_STATE_IDLE;
    }

    if ((sram_id_val & 0xFFFF0000U) == OTA_SRAM_ID_MAGIC) {
        uint8_t id = (uint8_t)(sram_id_val & 0xFFU);
        uint8_t hw = (uint8_t)((sram_id_val >> 8U) & 0xFFU);
        if (id >= 1U && id <= 5U && (hw == HW_TYPE_FINGER_BEND || hw == HW_TYPE_FINGER_WAVE)) {
            s_meta.dev_id  = id;
            s_meta.hw_type = hw;
        }
    } else if (cfg_hw_type != 0U) {
        s_meta.dev_id  = cfg_dev_id;
        s_meta.hw_type = cfg_hw_type;
    } else if (s_meta.dev_id == 0U || s_meta.dev_id > 5U) {
        s_meta.dev_id  = 1U;
    }

    /* 3. 确保电机功率级在 Bootloader 期间处于物理关断状态 */
    Boot_HoldMotorSafeOff(s_meta.hw_type);

    /* 4. 校验 App 合法性（兼容首次 SWD 烧录及 ST-Link 按扇区重烧覆盖旧 App 的场景） */
    bool app_valid = false;
    if (s_meta.state != OTA_STATE_UPDATE_READY) {
        if (s_meta.app_size > 0U) {
            app_valid = Ota_VerifyAppImage(APP_FLASH_ADDR, s_meta.app_size, s_meta.app_crc32);
            if (!app_valid && Ota_IsVectorTablePlausible(APP_FLASH_ADDR)) {
                /* 开发者通过 ST-Link (Erase Sectors) 手动重烧了新 App，自动清除旧 Meta 放行启动 */
                s_meta.app_size    = 0U;
                s_meta.app_crc32   = 0U;
                s_meta.app_version = 0U;
                s_meta.state       = OTA_STATE_IDLE;
                (void)Ota_FingerSaveMeta(&s_meta);
                app_valid = true;
            }
        } else {
            app_valid = Ota_IsVectorTablePlausible(APP_FLASH_ADDR);
        }
    }

    if (!force_boot && app_valid) {
        Ota_JumpToApp(APP_FLASH_ADDR);
    }

    /* 5. 驻留 Bootloader：启动 FDCAN1 + 5Mbps TDC 并上报 ENTER_BOOT 就绪应答 */
    MX_FDCAN1_Init();
    Boot_StartFdcanWithTdc(s_meta.dev_id);
    Finger_SendCanAck(OTA_CMD_ENTER_BOOT, 0U, OTA_ERR_OK);

    FDCAN_RxHeaderTypeDef rx_hdr;
    uint8_t rx_buf[64];

    while (1) {
        if (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO0) > 0U) {
            if (HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO0, &rx_hdr, rx_buf) == HAL_OK) {
                if (rx_hdr.IdType == FDCAN_STANDARD_ID) {
                    /* 使用精确查表还原 STM32G4 FDCAN DLC 真实字节长度 (修复 >>16 位移错误) */
                    uint8_t dlc_bytes = Ota_FdcanDlcToBytes(rx_hdr.DataLength);
                    Finger_ProcessCanFrame(rx_hdr.Identifier, rx_buf, dlc_bytes);
                }
            }
        }
    }
}

static void Boot_HoldMotorSafeOff(uint8_t hw_type)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    __HAL_RCC_GPIOB_CLK_ENABLE();

    if (hw_type == HW_TYPE_FINGER_BEND) {
        /* Bend: PB12 = DRV_EN (拉低关断 TMC6460 功率级) */
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_RESET);
        GPIO_InitStruct.Pin   = GPIO_PIN_12;
        GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
        GPIO_InitStruct.Pull  = GPIO_PULLDOWN;
        GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
        HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
    } else if (hw_type == HW_TYPE_FINGER_WAVE) {
        /* Wave: PB15 = MOTOR_PWM (拉低关断 H 桥驱动) */
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, GPIO_PIN_RESET);
        GPIO_InitStruct.Pin   = GPIO_PIN_15;
        GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
        GPIO_InitStruct.Pull  = GPIO_PULLDOWN;
        GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
        HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
    }
}

static void Boot_StartFdcanWithTdc(uint8_t my_dev_id)
{
    FDCAN_FilterTypeDef filter = {0};

    /* 硬件级精准过滤：仅接收下行 (Bit10=1) + 升级模式 (Bit6=1) + 匹配本机 ID (Bit0..4) 的标准帧 */
    filter.IdType       = FDCAN_STANDARD_ID;
    filter.FilterIndex  = 0U;
    filter.FilterType   = FDCAN_FILTER_MASK;
    filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    filter.FilterID1    = (1U << 10) | (1U << 6) | ((uint32_t)my_dev_id & 0x1FU);
    filter.FilterID2    = (1U << 10) | (1U << 6) | 0x1FU;
    if (HAL_FDCAN_ConfigFilter(&hfdcan1, &filter) != HAL_OK) {
        Error_Handler();
    }

    HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT, FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE);

    /* 关键物理层补偿：5Mbps 数据段必须开启 TDC (发送延迟补偿)，否则回环延迟会导致首帧 ACK 报位错误 */
    HAL_FDCAN_ConfigTxDelayCompensation(&hfdcan1, hfdcan1.Init.DataTimeSeg1 * hfdcan1.Init.DataPrescaler, 0U);
    HAL_FDCAN_EnableTxDelayCompensation(&hfdcan1);

    if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK) {
        Error_Handler();
    }
}

static void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState       = RCC_HSE_ON;
    RCC_OscInitStruct.PLL.PLLState   = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource  = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLM       = RCC_PLLM_DIV6;
    RCC_OscInitStruct.PLL.PLLN       = 85;
    RCC_OscInitStruct.PLL.PLLP       = RCC_PLLP_DIV2;
    RCC_OscInitStruct.PLL.PLLQ       = RCC_PLLQ_DIV2;
    RCC_OscInitStruct.PLL.PLLR       = RCC_PLLR_DIV2;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
        Error_Handler();
    }

    RCC_ClkInitStruct.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                                     | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK) {
        Error_Handler();
    }
}

void Error_Handler(void)
{
    __disable_irq();
    while (1) {}
}
