//
// Created by user on 2026/12/17.
//
#include "../../Inc/bsp/bsp_w25q64.h"
#include"stdint.h"
#include"main.h"
#include"octospi.h"
#define CMD_ID 0x9FU
#define CMD_WRITE_ENABLE 0x06U
#define CMD_READ_STATUS1 0x05U
#define CMD_SECTOR_ERASE 0x20U
#define CMD_WRITE 0x02U
#define CMD_READ 0x03U
#define CMD_ADDRESS_SIZE 8*1024*1024
#define CMD_PAGE_SIZE 256
#define CMD_SECTOR_SIZE 4096
#define SR1_BUSY 0x01U
#define SR1_WEL 0x02U
uint32_t Read_id(void)
{
    uint8_t id[3] = {0};
    OSPI_RegularCmdTypeDef command = {0};
    command.OperationType = HAL_OSPI_OPTYPE_COMMON_CFG;
    command.FlashId = HAL_OSPI_FLASH_ID_1;
    command.Instruction = CMD_ID;
    command.InstructionMode = HAL_OSPI_INSTRUCTION_1_LINE;
    command.Address = HAL_OSPI_ADDRESS_NONE;
    command.DataMode = HAL_OSPI_DATA_1_LINE;
    command.DummyCycles = 0;
    command.NbData = 3;
    if (HAL_OSPI_Command(&hospi1, &command, HAL_MAX_DELAY) != HAL_OK)
    {
        return -1;
    }
    if (HAL_OSPI_Receive(&hospi1, id, HAL_MAX_DELAY) != HAL_OK)
    {
        return -2;
    }
    uint32_t val = (uint32_t)id[0]<<16 | (uint32_t)id[1]<<8 | id[2];
    return val;

}
/* 写使能：每次编程/擦除前必须先发 0x06，发完 SR1.WEL 才会置 1，否则芯片忽略写命令 */
static int8_t w25q64_write_enable(void)
{
    OSPI_RegularCmdTypeDef command = {0};
    command.OperationType = HAL_OSPI_OPTYPE_COMMON_CFG;
    command.FlashId = HAL_OSPI_FLASH_ID_1;
    command.Instruction =CMD_WRITE_ENABLE;
    command.InstructionMode = HAL_OSPI_INSTRUCTION_1_LINE;
    command.Address = HAL_OSPI_ADDRESS_NONE;
    command.DataMode =HAL_OSPI_DATA_NONE;
    command.DummyCycles = 0;
    command.NbData = 0;
    if (HAL_OSPI_Command(&hospi1, &command, HAL_MAX_DELAY) != HAL_OK)
    {
        return -3;
    }
    return 0;
}
/* 轮询状态寄存器 SR1 的 BUSY 位（0x05）：
   页编程最长 3ms，扇区擦除最长 400ms。不等 BUSY 就发下一条指令，
   W25Q64 会直接忽略这条命令；此时若断电，数据根本就没有写进 cell。
   超时用 HAL_GetTick()，那个 1ms 节拍来自 TIM4（HAL 时基）。 */
static int8_t w25q64_wait_busy(uint32_t timeout_ms)
{
    OSPI_RegularCmdTypeDef command = {0};
    uint8_t status = 0;
    uint32_t start = HAL_GetTick();
    command.OperationType = HAL_OSPI_OPTYPE_COMMON_CFG;
    command.FlashId = HAL_OSPI_FLASH_ID_1;
    command.Instruction =CMD_READ_STATUS1;
    command.InstructionMode = HAL_OSPI_INSTRUCTION_1_LINE;
    command.Address = HAL_OSPI_ADDRESS_NONE;
    command.DataMode =HAL_OSPI_DATA_1_LINE;
    command.DummyCycles = 0;
    command.NbData = 1;
    for (;;)
    {
        if (HAL_OSPI_Command(&hospi1, &command, HAL_MAX_DELAY) != HAL_OK)
        {
            return -14;
        }
        if (HAL_OSPI_Receive(&hospi1, &status, HAL_MAX_DELAY) != HAL_OK)
        {
            return -15;
        }
        if ((status & SR1_BUSY) == 0)
        {
            return 0;
        }
        if ((HAL_GetTick() - start) >= timeout_ms)
        {
            return -16;
        }
    }
}
int8_t w25q64_erase_sector(uint32_t sector_address)
{
    if (sector_address >= CMD_ADDRESS_SIZE || (sector_address % CMD_SECTOR_SIZE) != 0)
    {
        return -4;
    }
    if (w25q64_wait_busy(10) != 0)
    {
        return -4;
    }
    if (w25q64_write_enable() != 0)
    {
        return -4;
    }
    OSPI_RegularCmdTypeDef command = {0};
    command.OperationType = HAL_OSPI_OPTYPE_COMMON_CFG;
    command.FlashId = HAL_OSPI_FLASH_ID_1;
    command.Instruction =CMD_SECTOR_ERASE;
    command.InstructionMode = HAL_OSPI_INSTRUCTION_1_LINE;
    command.Address = sector_address;
    command.AddressMode = HAL_OSPI_ADDRESS_1_LINE;
    command.AddressSize = HAL_OSPI_ADDRESS_24_BITS;
    command.DataMode =HAL_OSPI_DATA_NONE;
    command.DummyCycles = 0;
    command.NbData = 0;
    if (HAL_OSPI_Command(&hospi1, &command, HAL_MAX_DELAY) != HAL_OK)
    {
        return -4;
    }
    return w25q64_wait_busy(500);/* 扇区擦除最长 400ms，必须等擦完再返回 */
}
   int8_t w25q64_writepage(uint32_t sector_address, uint8_t *write_buf, uint16_t len)
{
    if (write_buf == 0 || len == 0 || len > CMD_PAGE_SIZE)
    {
        return -5;
    }
    if (sector_address >= CMD_ADDRESS_SIZE)
    {
        return -5;
    }
    if ((sector_address % CMD_PAGE_SIZE) + len > CMD_PAGE_SIZE)
    {
        return -6;
    }
    if (w25q64_wait_busy(10) != 0)
    {
        return -6;
    }
    if (w25q64_write_enable() != 0)
    {
        return -6;
    }
    OSPI_RegularCmdTypeDef command = {0};
    command.OperationType = HAL_OSPI_OPTYPE_COMMON_CFG;
    command.FlashId = HAL_OSPI_FLASH_ID_1;
    command.Instruction =CMD_WRITE;
    command.InstructionMode = HAL_OSPI_INSTRUCTION_1_LINE;
    command.Address = sector_address;
    command.AddressMode = HAL_OSPI_ADDRESS_1_LINE;
    command.AddressSize = HAL_OSPI_ADDRESS_24_BITS;
    command.DataMode =HAL_OSPI_DATA_1_LINE;
    command.DummyCycles = 0;
    command.NbData = len;
    if (HAL_OSPI_Command(&hospi1, &command, HAL_MAX_DELAY) != HAL_OK)
    {
        return -7;
    }
    if (HAL_OSPI_Transmit(&hospi1,write_buf , HAL_MAX_DELAY) != HAL_OK)
    {
        return -8;
    }
    /* HAL_OSPI_Transmit 返回只说明数据移出了 SPI，内部编程周期才刚开始。
       等 BUSY 清零后返回，这样返回即代表数据已经真正落盘，马上断电也不丢。 */
    return w25q64_wait_busy(10);
}
int8_t w25qq64_random_write(uint32_t sector_address, uint8_t *buf, uint16_t len)
{
    if (buf == 0 || len == 0 || sector_address  + len > CMD_ADDRESS_SIZE)
    {

        return -9;
    }
    uint32_t used = 0;
    while (used < len)
    {
        uint32_t page_used = (sector_address + used) % CMD_PAGE_SIZE;
        uint16_t chunk = CMD_PAGE_SIZE - page_used;
        if (chunk > len-used)
        {
            chunk = len-used;
        }
        if (w25q64_writepage(sector_address + used, buf + used, chunk) != 0)
        {
            return -10;
        }
        used += chunk;
    }
    return 0;
}
int8_t w25q64_readpage(uint32_t sector_address, uint8_t *read_buf, uint16_t len)
{
    if (read_buf == 0 || len == 0 || sector_address  + len > CMD_ADDRESS_SIZE)
    {

        return -11;
    }
    if (w25q64_wait_busy(10) != 0)
    {
        return -11;
    }
    OSPI_RegularCmdTypeDef command = {0};
    command.OperationType = HAL_OSPI_OPTYPE_COMMON_CFG;
    command.FlashId = HAL_OSPI_FLASH_ID_1;
    command.Instruction =CMD_READ;
    command.InstructionMode = HAL_OSPI_INSTRUCTION_1_LINE;
    command.Address = sector_address;
    command.AddressMode = HAL_OSPI_ADDRESS_1_LINE;
    command.AddressSize = HAL_OSPI_ADDRESS_24_BITS;
    command.DataMode =HAL_OSPI_DATA_1_LINE;
    command.DummyCycles = 0;
    command.NbData = len;
    if (HAL_OSPI_Command(&hospi1, &command, HAL_MAX_DELAY) != HAL_OK)
    {
        return -12;
    }
    if (HAL_OSPI_Receive(&hospi1,read_buf , HAL_MAX_DELAY) != HAL_OK)
    {
        return -13;
    }
    return 0;
}