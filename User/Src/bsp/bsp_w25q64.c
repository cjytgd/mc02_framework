//
// Created by user on 2026/12/17.
//
#include "../../Inc/bsp/bsp_w25q64.h"
#include"stdint.h"
#include"main.h"
#include"octospi.h"
#define CMD_ID 0x9FU
uint32_t Read_id()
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
        return 0;
    }
    if (HAL_OSPI_Receive(&hospi1, id, HAL_MAX_DELAY) != HAL_OK)
    {
        return 0;
    }
    uint32_t val = (uint32_t)id[0]<<16 | (uint32_t)id[1]<<8 | id[2];
    return val;

}
