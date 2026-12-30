#ifndef MOCK_MAIN_H
#define MOCK_MAIN_H
#define __MAIN_H
#define __SPI_H__
#define __STRAINS_H
#define __FLASH_STORAGE_H__

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

typedef enum {
    HAL_OK      = 0x00U,
    HAL_ERROR   = 0x01U,
    HAL_BUSY    = 0x02U,
    HAL_TIMEOUT = 0x03U
} HAL_StatusTypeDef;

typedef enum {
    GPIO_PIN_RESET = 0U,
    GPIO_PIN_SET   = 1U
} GPIO_PinState;

typedef struct {
    volatile uint32_t CR1;
    volatile uint32_t CR2;
    volatile uint32_t SR;
    volatile uint32_t DR;
} SPI_TypeDef;

#define SPI_CR1_SPE   (1U << 6)
#define SPI_CR1_CPOL  (1U << 1)
#define SPI_CR1_CPHA  (1U << 0)
#define SPI_SR_BSY    (1U << 7)
#define SPI_SR_OVR    (1U << 6)
#define SPI_SR_FRLVL  (3U << 9)

#define SPI_POLARITY_LOW  0U
#define SPI_POLARITY_HIGH 1U

typedef struct {
    uint32_t CLKPolarity;
} SPI_InitTypeDef;

typedef struct {
    SPI_TypeDef    *Instance;
    SPI_InitTypeDef Init;
} SPI_HandleTypeDef;

#define CLEAR_BIT(REG, BIT)       ((REG) &= ~(BIT))
#define SET_BIT(REG, BIT)         ((REG) |= (BIT))
#define MODIFY_REG(REG, CLRM, SM) ((REG) = (((REG) & (~(CLRM))) | (SM)))
#define __NOP()                   do {} while (0)
#define __IO                      volatile

/* GPIO mocks */
#define SPI1_CS_GPIO_Port ((void *)1)
#define SPI1_CS_Pin       (1U << 11)
#define TMC_CS_GPIO_Port  ((void *)1)
#define TMC_CS_Pin        (1U << 15)
#define DRV_EN_GPIO_Port  ((void *)2)
#define DRV_EN_Pin        (1U << 1)

/* Flash mocks */
#define FLASH_TYPEERASE_PAGES         0U
#define FLASH_BANK_1                  1U
#define FLASH_TYPEPROGRAM_DOUBLEWORD  0U
#define FLASH_FLAG_ALL_ERRORS         0xFFFFFFFFU

typedef struct {
    uint32_t TypeErase;
    uint32_t Banks;
    uint32_t Page;
    uint32_t NbPages;
} FLASH_EraseInitTypeDef;

/* Redirect FLASH_USER_START_ADDR dereference in kth7823_read_flash_offset via mock memory */
extern uint64_t g_mock_flash_page63;
#define FLASH_USER_START_ADDR ((uintptr_t)&g_mock_flash_page63)
extern uint32_t g_mock_flash_sr_errors;
extern uint32_t g_mock_flash_erase_cnt;
extern uint32_t g_mock_flash_prog_cnt;
extern uint32_t g_mock_spi_abort_cnt;
extern uint32_t g_mock_tick_ms;
extern GPIO_PinState g_mock_drv_en;
extern SPI_HandleTypeDef hspi1;

void HAL_GPIO_WritePin(void *GPIOx, uint16_t GPIO_Pin, GPIO_PinState PinState);
uint32_t HAL_GetTick(void);
void HAL_Delay(uint32_t Delay);
HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *hspi, uint8_t *pTxData, uint8_t *pRxData, uint16_t Size, uint32_t Timeout);
HAL_StatusTypeDef HAL_SPI_Abort(SPI_HandleTypeDef *hspi);

HAL_StatusTypeDef HAL_FLASH_Unlock(void);
HAL_StatusTypeDef HAL_FLASH_Lock(void);
void __HAL_FLASH_CLEAR_FLAG(uint32_t flags);
HAL_StatusTypeDef HAL_FLASHEx_Erase(FLASH_EraseInitTypeDef *pEraseInit, uint32_t *PageError);
HAL_StatusTypeDef HAL_FLASH_Program(uint32_t TypeProgram, uint32_t Address, uint64_t Data);

#endif
