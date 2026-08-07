#include "TMC6460.h"
#include "main.h"  
#include "tmc_contrl.h"
extern SPI_HandleTypeDef hspi1; 
// 用于在 Debug 模式下（Live Expressions / Watch 窗口）观察变量值
volatile uint32_t test_tmc6460_chip_id = 0;
volatile int32_t  test_tmc6460_status = 0;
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
// 增加一个全局变量，方便你在 Debug 窗口观察真实的 SPI 底层状态
volatile HAL_StatusTypeDef spi_real_status = HAL_OK;
void tmc6460_readWriteSPI(uint16_t icID, uint8_t *data, size_t dataLength) {
    
    // a. 拉低 CS 片选信号，选中 TMC6460 芯片
    HAL_GPIO_WritePin(TMC_CS_GPIO_Port, TMC_CS_Pin, GPIO_PIN_RESET); 
    
    // b. 使用 SPI2 句柄进行数据的同时收发 (原代码注释写着SPI2，实际是hspi1)
    HAL_SPI_TransmitReceive(&hspi1, data, data, dataLength, 100);
    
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
//uint32_t TMC_Read_Encoder_Angle(void) {
//    uint32_t phi_ext_a = 0;    // 存放解析后的角度值
//    uint32_t spi_raw_resp = 0; // 存放最原始的 SPI 接收报文
//    int32_t err = 0;

//    // 1. 读取由 IO Controller 自动轮询并存放的编码器角度值 (PHI_EXT_A)
//    // 根据 c-close.c 的配置，operation = 2 会自动把 MASK 过滤后的值塞到这里
//    err = tmc6460_readField(MOTOR_IC_ID, TMC6460_FEEDBACK_PHI_EXT_A_FIELD, &phi_ext_a);
//    
//    // 2. 为了底层排查，读取 IO Controller 接收到的最原始 SPI 帧报文
//    // 如果编码器带有错误标志位，通常会体现在这个原始报文的特定 bit 上
//    tmc6460_readRegister(MOTOR_IC_ID, TMC6460_IO_CONTROLLER_RESPONSE_0, &spi_raw_resp);

//    if (err == 0) {
//        
//        return phi_ext_a;
//    } else {
//        // SPI 通信失败（STM32 和 TMC6460 之间的通信出了问题）
//        return 0xFFFFFFFF; 
//    }
//}
/* ==================================================================== */
/* TMC6460 SPI 通讯单项测试函数                                         */
/* ==================================================================== */




//void TMC6460_SPI_Test(void)
//{
//    // 恢复为正常读取 TMC6460 寄存器测试
//    // 读取 TMC6460 的 CHIP_ID 寄存器 (地址 0x00)
//    test_tmc6460_status = tmc6460_readRegister(MOTOR_IC_ID, TMC6460_CHIP_ID, (uint32_t *)&test_tmc6460_chip_id);
//    
//    // 依然抓取一次底层 SPI 寄存器的状态
//    Check_SPI_Hardware_Status();
//}

//// ============================================================================
//// 调试专用：直接读取 STM32 底层 SPI 寄存器状态
//// ============================================================================
//volatile uint16_t spi_debug_SR = 0;
//volatile uint16_t spi_debug_CR1 = 0;

//void Check_SPI_Hardware_Status(void)
//{
//    // 读取 SPI1 的状态寄存器 (Status Register)
//    spi_debug_SR = SPI1->SR;
//    
//    // 读取 SPI1 的控制寄存器1 (Control Register 1)
//    spi_debug_CR1 = SPI1->CR1;
//}