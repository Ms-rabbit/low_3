#include "hall.h"

uint16_t hall_angle;
uint8_t hall_calibrate_flag;
uint16_t hall_offset;



void hall_init(void)
{
	HAL_GPIO_WritePin(SPI1_CS_GPIO_Port, SPI1_CS_Pin, GPIO_PIN_SET);
	Read_Flash_Offset();
}

static void hall_delay_ns(uint32_t count)
{
    while(count--) {
        __NOP();
    }
}

uint16_t hall_read_angle(void)
{
    uint8_t tx_buf[2] __ALIGNED(4) = {0x00, 0x00};
    uint8_t rx_buf[2] __ALIGNED(4) = {0x00, 0x00};
    static uint16_t last_valid_angle = 0;

    // 0. 核心防护：恢复可能因异常卡死的 SPI 状态，清空残留 FIFO 与溢出(OVR)标志
    if (hspi1.State != HAL_SPI_STATE_READY)
    {
        hspi1.State = HAL_SPI_STATE_READY;
    }
    __HAL_SPI_CLEAR_OVRFLAG(&hspi1);
    __HAL_SPI_CLEAR_MODFFLAG(&hspi1);
    while (__HAL_SPI_GET_FLAG(&hspi1, SPI_FLAG_RXNE))
    {
        volatile uint8_t dummy = *(__IO uint8_t *)&hspi1.Instance->DR;
        (void)dummy;
    }

    // 1. 片选拉低，满足 KTH7823 建立时间 t_CSS (>= 120ns)
    HAL_GPIO_WritePin(SPI1_CS_GPIO_Port, SPI1_CS_Pin, GPIO_PIN_RESET);
    hall_delay_ns(50);

    // 2. SPI 收发 16 位角度数据 (超时时间设为 20ms，避免因中断延迟导致误判超时)
    g_spi_status = HAL_SPI_TransmitReceive(&hspi1, tx_buf, rx_buf, 2, 20);
    g_spi_sr = hspi1.Instance->SR;

    // 3. 满足保持时间 t_CSH 后拉高片选，并给与芯片休止时间
    hall_delay_ns(50);
    HAL_GPIO_WritePin(SPI1_CS_GPIO_Port, SPI1_CS_Pin, GPIO_PIN_SET);
    hall_delay_ns(50);

    // 4. 保存原始接收数据供实时监控
    g_spi_rx_buf[0] = rx_buf[0];
    g_spi_rx_buf[1] = rx_buf[1];

    if (g_spi_status == HAL_OK)
    {
        g_spi_ok_cnt++;
        g_spi_raw_angle = (uint16_t)((rx_buf[0] << 8) | rx_buf[1]);
        last_valid_angle = g_spi_raw_angle;
    }
    else
    {
        g_spi_err_cnt++;
        __HAL_SPI_CLEAR_OVRFLAG(&hspi1);
    }

    return last_valid_angle;
}

void Write_Flash_Raw(uint16_t value)
{
    HAL_FLASH_Unlock();
    
    FLASH_EraseInitTypeDef EraseInitStruct;
    uint32_t PageError;
    
    EraseInitStruct.TypeErase = FLASH_TYPEERASE_PAGES;
    EraseInitStruct.Banks = FLASH_BANK_1;
    EraseInitStruct.Page = FLASH_USER_PAGE; 
    EraseInitStruct.NbPages = 1;
    
    if (HAL_FLASHEx_Erase(&EraseInitStruct, &PageError)!= HAL_OK)
    {
				HAL_FLASH_Lock();
        return;
		}
		
		uint64_t double_word = (uint64_t)value;
		HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, FLASH_USER_START_ADDR, double_word);
    
    HAL_FLASH_Lock();
}

void Read_Flash_Offset(void)
{
    uint32_t data = *(uint32_t*)FLASH_USER_START_ADDR;
    
    if (data != 0xFFFFFFFF) {
        hall_offset = data;
    } else {
        hall_offset = 0;
    }
}
