#include "TMC6460.h"
#include "main.h"  

extern SPI_HandleTypeDef hspi2; 

// ============================================================================
// 1. 总线类型选择
// ============================================================================
enum TMC6460BusType tmc6460_getBusType(uint16_t icID) {
    // 强制 TMC-API 使用 SPI 总线
    return TMC6460_BUS_SPI; 
}

// ============================================================================
// 2. SPI 收发底层实现 (核心)
// ============================================================================
void tmc6460_readWriteSPI(uint16_t icID, uint8_t *data, size_t dataLength) {
    // a. 拉低 CS 片选信号，选中 TMC6460 芯片
   
    HAL_GPIO_WritePin(TMC_CS_GPIO_Port, TMC_CS_Pin, GPIO_PIN_RESET); 
    
    // b. 使用 SPI2 句柄进行数据的同时收发
    HAL_SPI_TransmitReceive(&hspi2, data, data, dataLength, 100);
    
    // c. 拉高 CS 片选信号，结束本次通讯
    HAL_GPIO_WritePin(TMC_CS_GPIO_Port, TMC_CS_Pin, GPIO_PIN_SET); 
}

// ============================================================================
// 3. UART 底层实现 (弃用)
// ============================================================================
bool tmc6460_readWriteUART(uint16_t icID, uint8_t *data, size_t writeLength, size_t readLength) {
    // 因为我们只用 SPI，所以这里直接返回 false，把 UART 接口“堵死”
    return false; 
}
void TMC_Control_Init(void) {
    // 1. 确保 SPI 片选初始状态为高电平（不选中）
    HAL_GPIO_WritePin(TMC_CS_GPIO_Port, TMC_CS_Pin, GPIO_PIN_SET);

    // 2. 初始状态关闭驱动输出，确保上电时的安全
    HAL_GPIO_WritePin(DRV_EN_GPIO_Port, DRV_EN_Pin, GPIO_PIN_RESET); 
    
    // 3. 延时一小会儿，等待 TMC6460 芯片自身上电初始化稳定
    HAL_Delay(20); 
}