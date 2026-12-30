#include "main.h"
#include "ota_shared.h"
#include "ota_flash.h"
#include <string.h>

/* 连续 3 次启动未能进入 FreeRTOS 正常确认则触发自动回滚 */
#define MAX_BOOT_ATTEMPTS   3U

/* 关键底层修复：
 * STM32G474 在 Single-Bank (DBANK=0) 下页大小为 4096B，Dual-Bank (DBANK=1) 下页大小为 2048B。
 * 采用 4096B 对调块尺寸，可保证单次擦写恰好覆盖 1 页 (4KB) 或 2 页 (2*2KB)，杜绝半页擦毁数据！ */
#define SWAP_CHUNK_SIZE     4096U

static uint8_t s_swap_buf_a[SWAP_CHUNK_SIZE] __attribute__((aligned(8)));
static uint8_t s_swap_buf_b[SWAP_CHUNK_SIZE] __attribute__((aligned(8)));

static void SystemClock_Config(void);
static void Boot_GpioLed_Init(void);

/* 4KB 缓冲逐块对调 App 区与 Download 区 (完成后 App 区为新固件，Download 区保留旧固件作回滚备份) */
static bool Master_SwapAppAndDownload(uint32_t swap_size)
{
    for (uint32_t offset = 0U; offset < swap_size; offset += SWAP_CHUNK_SIZE) {
        memset(s_swap_buf_a, 0xFF, SWAP_CHUNK_SIZE);
        memset(s_swap_buf_b, 0xFF, SWAP_CHUNK_SIZE);

        uint32_t chunk = ((swap_size - offset) >= SWAP_CHUNK_SIZE)
                         ? SWAP_CHUNK_SIZE
                         : (swap_size - offset);

        memcpy(s_swap_buf_a, (const void *)(APP_FLASH_ADDR + offset), chunk);
        memcpy(s_swap_buf_b, (const void *)(DL_FLASH_ADDR  + offset), chunk);

        if (!Ota_FlashEraseRange(APP_FLASH_ADDR + offset, SWAP_CHUNK_SIZE)) {
            return false;
        }
        if (!Ota_FlashWrite(APP_FLASH_ADDR + offset, s_swap_buf_b, chunk)) {
            return false;
        }

        if (!Ota_FlashEraseRange(DL_FLASH_ADDR + offset, SWAP_CHUNK_SIZE)) {
            return false;
        }
        if (!Ota_FlashWrite(DL_FLASH_ADDR + offset, s_swap_buf_a, chunk)) {
            return false;
        }
    }
    return true;
}

/* 自动回滚：将 Download 区备份的旧固件单向恢复回 App 区 */
static bool Master_RestoreFromDownload(uint32_t image_size)
{
    if (!Ota_FlashEraseRange(APP_FLASH_ADDR, image_size)) {
        return false;
    }
    return Ota_FlashWrite(APP_FLASH_ADDR, (const uint8_t *)DL_FLASH_ADDR, image_size);
}

int main(void)
{
    HAL_Init();
    SystemClock_Config();
    Boot_GpioLed_Init();

    /* 清理一次性 SRAM 标志位 */
    *(volatile uint32_t *)OTA_SRAM_FLAG_ADDR = 0U;

    Ota_Meta_t meta;
    if (!Ota_MasterLoadMeta(&meta)) {
        memset(&meta, 0, sizeof(meta));
        meta.dev_id  = 0U;
        meta.hw_type = HW_TYPE_MASTER_G474;
        meta.state   = OTA_STATE_IDLE;
        (void)Ota_MasterSaveMeta(&meta);
    }

    /* 分支 A: App 已将新固件写入 Download 区 (0x08040000)，执行校验与页对调搬运 */
    if (meta.state == OTA_STATE_UPDATE_READY) {
        /* 蓝灯点亮指示正在搬运固件 */
        HAL_GPIO_WritePin(RGB_B_GPIO_Port, RGB_B_Pin, GPIO_PIN_RESET);

        if (Ota_VerifyAppImage(DL_FLASH_ADDR, meta.dl_size, meta.dl_crc32)) {
            uint32_t swap_len = (meta.dl_size > meta.app_size) ? meta.dl_size : meta.app_size;
            if (swap_len == 0U || swap_len > APP_FLASH_SIZE) {
                swap_len = meta.dl_size;
            }

            if (Master_SwapAppAndDownload(swap_len)) {
                uint32_t old_size = meta.app_size;
                uint32_t old_crc  = meta.app_crc32;
                uint32_t old_ver  = meta.app_version;

                meta.app_size      = meta.dl_size;
                meta.app_crc32     = meta.dl_crc32;
                meta.app_version   = meta.dl_version;
                meta.dl_size       = old_size;
                meta.dl_crc32      = old_crc;
                meta.dl_version    = old_ver;
                meta.boot_attempts = 0U;
                meta.last_error    = OTA_ERR_OK;
                meta.state         = OTA_STATE_PENDING_CONFIRM;
            } else {
                meta.last_error = OTA_ERR_FLASH_WRITE;
                meta.state      = OTA_STATE_IDLE;
            }
        } else {
            meta.last_error = OTA_ERR_CRC_FAIL;
            meta.state      = OTA_STATE_IDLE;
        }
        (void)Ota_MasterSaveMeta(&meta);
        HAL_GPIO_WritePin(RGB_B_GPIO_Port, RGB_B_Pin, GPIO_PIN_SET);
    }
    /* 分支 B: 新固件处于待确认状态 -> 累加启动计数，超限则自动回滚旧版本 */
    else if (meta.state == OTA_STATE_PENDING_CONFIRM) {
        meta.boot_attempts += 1U;
        if (meta.boot_attempts > MAX_BOOT_ATTEMPTS) {
            if (Ota_VerifyAppImage(DL_FLASH_ADDR, meta.dl_size, meta.dl_crc32) &&
                Master_RestoreFromDownload(meta.dl_size)) {
                meta.app_size    = meta.dl_size;
                meta.app_crc32   = meta.dl_crc32;
                meta.app_version = meta.dl_version;
            }
            meta.last_error = OTA_ERR_BOOT_ROLLBACK;
            meta.state      = OTA_STATE_ROLLBACK_DONE;
        }
        (void)Ota_MasterSaveMeta(&meta);
    }

    /* 校验 App 区固件合法性（同时兼容首次 SWD 裸烧及 SWD 重烧覆盖旧 App 的场景） */
    bool app_valid = (meta.app_size > 0U)
                     ? Ota_VerifyAppImage(APP_FLASH_ADDR, meta.app_size, meta.app_crc32)
                     : Ota_IsVectorTablePlausible(APP_FLASH_ADDR);

    /* 若当前并非 OTA 待确认期，但旧 Meta 的 CRC 与当前 App 不匹配且向量表合法，
     * 说明开发者通过 ST-Link/SWD (Erase Sectors) 手动重烧了新 App；自动清理过期 Meta 并放行启动！ */
    if (!app_valid && meta.state != OTA_STATE_PENDING_CONFIRM &&
        Ota_IsVectorTablePlausible(APP_FLASH_ADDR)) {
        meta.app_size    = 0U;
        meta.app_crc32   = 0U;
        meta.app_version = 0U;
        meta.state       = OTA_STATE_IDLE;
        (void)Ota_MasterSaveMeta(&meta);
        app_valid = true;
    }

    /* 若主区损坏但备份区仍有完好旧镜像，执行兜底自愈恢复 */
    if (!app_valid && meta.dl_size > 0U &&
        Ota_VerifyAppImage(DL_FLASH_ADDR, meta.dl_size, meta.dl_crc32)) {
        if (Master_RestoreFromDownload(meta.dl_size)) {
            meta.app_size    = meta.dl_size;
            meta.app_crc32   = meta.dl_crc32;
            meta.app_version = meta.dl_version;
            meta.last_error  = OTA_ERR_BOOT_ROLLBACK;
            meta.state       = OTA_STATE_ROLLBACK_DONE;
            (void)Ota_MasterSaveMeta(&meta);
            app_valid = true;
        }
    }

    if (app_valid) {
        Ota_JumpToApp(APP_FLASH_ADDR);
    }

    /* 兜底安全驻留：双区均无合法固件时闪烁红灯等待 SWD 烧录 */
    while (1) {
        HAL_GPIO_TogglePin(RGB_R_GPIO_Port, RGB_R_Pin);
        HAL_Delay(200);
    }
}

static void Boot_GpioLed_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    __HAL_RCC_GPIOC_CLK_ENABLE();

    HAL_GPIO_WritePin(GPIOC, RGB_R_Pin | RGB_G_Pin | RGB_B_Pin, GPIO_PIN_SET);
    GPIO_InitStruct.Pin   = RGB_R_Pin | RGB_G_Pin | RGB_B_Pin;
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull  = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);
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
