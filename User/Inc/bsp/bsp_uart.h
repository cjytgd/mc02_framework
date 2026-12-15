//
// Created by zzz on 2026/11/4.
//

#ifndef MC02_1_BSP_UART_H
#define MC02_1_BSP_UART_H
#include "stm32h7xx_hal.h"
typedef enum
{
    UART_1 = 0,
    UART_2,
    UART_3,
    UART_4,
    UART_5,
    UART_6,
    UART_7,
    UART_8,
    UART_9,
    UART_10,
    UART_MAX,
}UART_ID_t;
extern uint8_t handle;
extern char re_buf[128];
extern uint8_t is_contrl[UART_MAX];
extern uint8_t is_pid[UART_MAX];
void uart_rx_id(UART_ID_t id,uint8_t*buf,uint16_t size);
void uart_init(UART_HandleTypeDef * huart);//开启串口和空闲中断
void uart_start(uint8_t handle,const char*information,...);
void uart_register(UART_ID_t id,UART_HandleTypeDef * huart);
#endif //MC02_1_BSP_UART_H
