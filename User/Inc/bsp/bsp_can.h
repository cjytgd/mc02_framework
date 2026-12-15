//
// Created by zzz on 2026/11/10.
//

#ifndef __BSP_FDCAN_H__
#define __BSP_FDCAN_H__
#include "main.h"

#define hcan_t FDCAN_HandleTypeDef
typedef enum
{
    fdcan1,
    fdcan2,
    fdcan3,
    FDCAN_MAX,
}CAN_ID_t;
extern volatile float count;
int8_t bsp_can_register(CAN_ID_t ch_id,FDCAN_HandleTypeDef *hfdcan);
int8_t bsp_can_check(CAN_ID_t ch_id);
void bsp_can_init(CAN_ID_t ch_id);
int8_t bsp_can_send(CAN_ID_t ch_id, uint16_t id, uint8_t *data, uint32_t len);
void can_filter_init(void);
uint8_t fdcanx_send_data(hcan_t *hfdcan, uint16_t id, uint8_t *data, uint32_t len);
uint8_t fdcanx_receive(hcan_t *hfdcan, uint16_t *rec_id, uint8_t *buf);
void fdcan1_rx_callback(void);
void fdcan2_rx_callback(void);
void fdcan3_rx_callback(void);

#endif /* __BSP_FDCAN_H_ */