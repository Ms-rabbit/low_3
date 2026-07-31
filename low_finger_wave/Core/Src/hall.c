#include "hall.h"

uint16_t hall_angle;
uint8_t hall_calibrate_flag;
uint16_t hall_offset;

void hall_init(void)
{
	HAL_GPIO_WritePin(SPI1_CS_GPIO_Port, SPI1_CS_Pin, GPIO_PIN_SET);
	Read_Flash_Offset();
}

uint16_t hall_read_angle(void)
{
    uint8_t tx_buf[2] = {0x00, 0x00};
    uint8_t rx_buf[2] = {0};
    uint16_t raw_angle;
    HAL_GPIO_WritePin(SPI1_CS_GPIO_Port, SPI1_CS_Pin, GPIO_PIN_RESET);
    if(HAL_SPI_TransmitReceive(&hspi1, tx_buf, rx_buf, 2, 1)==HAL_OK)
		{
			raw_angle = (uint16_t)((rx_buf[0] << 8) | rx_buf[1]);
		}
    HAL_GPIO_WritePin(SPI1_CS_GPIO_Port, SPI1_CS_Pin, GPIO_PIN_SET);

    return raw_angle;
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
