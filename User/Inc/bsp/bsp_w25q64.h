//
// Created by user on 2026/12/17.
//

#ifndef MC02_1_BSP_W25Q64_H
#define MC02_1_BSP_W25Q64_H
#include"stdint.h"
uint32_t Read_id(void);
int8_t w25q64_erase_sector(uint32_t sector_address);
int8_t w25q64_writepage(uint32_t sector_address, uint8_t *write_buf, uint16_t len);
int8_t w25q64_readpage(uint32_t sector_address, uint8_t *read_buf, uint16_t len);
int8_t w25qq64_random_write(uint32_t sector_address, uint8_t *buf, uint16_t len);
#endif //MC02_1_BSP_W25Q64_H
