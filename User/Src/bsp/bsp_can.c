//
// Created by zzz on 2026/11/10.
//

#include"fdcan.h"
#include "../../Inc/bsp/bsp_can.h"
#include "../../Inc/device/dev_motor.h"
#include "FreeRTOS.h"
#include"task.h"
// #include"FreeRTOSConfig.h"


/**
************************************************************************
* @brief:      	bsp_can_init(void)
* @param:       void
* @retval:     	void
* @details:    	CAN 使能
************************************************************************
**/

extern uint8_t motor_set_uart;
volatile float count = 0.0f;
static FDCAN_HandleTypeDef*fdcan_handle[FDCAN_MAX]={0};
int8_t bsp_can_register(CAN_ID_t ch_id,FDCAN_HandleTypeDef *hfdcan)
{
	if (ch_id >= FDCAN_MAX){return 0;}
	fdcan_handle[ch_id] = hfdcan;
	return 0;

}
void bsp_can_init(CAN_ID_t ch_id){
	if (ch_id >= FDCAN_MAX ){return;}
	can_filter_init();
	HAL_FDCAN_Start(fdcan_handle[fdcan1]);
	HAL_FDCAN_ActivateNotification(fdcan_handle[fdcan1], FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);
	HAL_FDCAN_Start(fdcan_handle[fdcan2]);
	HAL_FDCAN_ActivateNotification(fdcan_handle[fdcan2], FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);
	 HAL_FDCAN_Start(fdcan_handle[fdcan3]);
	 HAL_FDCAN_ActivateNotification(fdcan_handle[fdcan3], FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);

}
/**
************************************************************************
* @brief:      	can_filter_init(void)
* @param:       void
* @retval:     	void
* @details:    	CAN滤波器初始化
************************************************************************
**/
void can_filter_init(void)
{
	FDCAN_FilterTypeDef fdcan_filter;

	fdcan_filter.IdType = FDCAN_STANDARD_ID;                       //标准ID
	fdcan_filter.FilterIndex = 0;                                  //滤波器索引
	fdcan_filter.FilterType = FDCAN_FILTER_MASK;
	fdcan_filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;           //过滤器0关联到FIFO0
	fdcan_filter.FilterID1 = 0x00;
	fdcan_filter.FilterID2 = 0x00;
	for (int i = 0;i < FDCAN_MAX;i++)
	{
		if(fdcan_handle[i]==NULL){continue;}
		HAL_FDCAN_ConfigFilter(fdcan_handle[i],&fdcan_filter); 		 				  //接收ID2
		//拒绝接收匹配不成功的标准ID和扩展ID,不接受远程帧
		HAL_FDCAN_ConfigGlobalFilter(fdcan_handle[i],FDCAN_REJECT,FDCAN_REJECT,FDCAN_REJECT_REMOTE,FDCAN_REJECT_REMOTE);
		HAL_FDCAN_ConfigFifoWatermark(fdcan_handle[i], FDCAN_CFG_RX_FIFO0, 1);
		HAL_FDCAN_ConfigFifoWatermark(fdcan_handle[i], FDCAN_CFG_RX_FIFO1, 1);
		HAL_FDCAN_ActivateNotification(fdcan_handle[i], FDCAN_IT_TX_COMPLETE, FDCAN_TX_BUFFER0);
	}
}
/**
************************************************************************
* @brief:      	fdcanx_send_data(FDCAN_HandleTypeDef *hfdcan, uint16_t id, uint8_t *data, uint32_t len)
* @param:       hfdcan：FDCAN句柄
* @param:       id：CAN设备ID
* @param:       data：发送的数据
* @param:       len：发送的数据长度
* @retval:     	void
* @details:    	发送数据
************************************************************************
**/
uint8_t fdcanx_send_data(hcan_t *hfdcan, uint16_t id, uint8_t *data, uint32_t len)
{
    FDCAN_TxHeaderTypeDef pTxHeader;
    pTxHeader.Identifier=id;
    pTxHeader.IdType=FDCAN_STANDARD_ID;
    pTxHeader.TxFrameType=FDCAN_DATA_FRAME;

	if(len<=8)
		pTxHeader.DataLength = len;
	if(len==12)
		pTxHeader.DataLength = FDCAN_DLC_BYTES_12;
	if(len==16)
		pTxHeader.DataLength = FDCAN_DLC_BYTES_16;
	if(len==20)
		pTxHeader.DataLength = FDCAN_DLC_BYTES_20;
	if(len==24)
		pTxHeader.DataLength = FDCAN_DLC_BYTES_24;
	if(len==32)
		pTxHeader.DataLength = FDCAN_DLC_BYTES_32;
	if(len==48)
		pTxHeader.DataLength = FDCAN_DLC_BYTES_48;
	if(len==64)
		pTxHeader.DataLength = FDCAN_DLC_BYTES_64;

    pTxHeader.ErrorStateIndicator=FDCAN_ESI_ACTIVE;
    pTxHeader.BitRateSwitch=FDCAN_BRS_ON;
    pTxHeader.FDFormat=FDCAN_FD_CAN;
    pTxHeader.TxEventFifoControl=FDCAN_NO_TX_EVENTS;
    pTxHeader.MessageMarker=0;

	if(HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &pTxHeader, data)!=HAL_OK)
		return 1;


	return 0;
}
/**
************************************************************************
* @brief:      	fdcanx_receive(FDCAN_HandleTypeDef *hfdcan, uint8_t *buf)
* @param:       hfdcan：FDCAN句柄
* @param:       buf：接收数据缓存
* @retval:     	接收的数据长度
* @details:    	接收数据
************************************************************************
**/
uint8_t fdcanx_receive(hcan_t *hfdcan, uint16_t *rec_id, uint8_t *buf)
{
	FDCAN_RxHeaderTypeDef pRxHeader;
	uint8_t len;

	if(HAL_FDCAN_GetRxMessage(hfdcan,FDCAN_RX_FIFO0, &pRxHeader, buf)==HAL_OK)
	{
		*rec_id = pRxHeader.Identifier;
		if(pRxHeader.DataLength<=FDCAN_DLC_BYTES_8)
			len = pRxHeader.DataLength;
		if(pRxHeader.DataLength<=FDCAN_DLC_BYTES_12)
			len = 12;
		if(pRxHeader.DataLength<=FDCAN_DLC_BYTES_16)
			len = 16;
		if(pRxHeader.DataLength<=FDCAN_DLC_BYTES_20)
			len = 20;
		if(pRxHeader.DataLength<=FDCAN_DLC_BYTES_24)
			len = 24;
		if(pRxHeader.DataLength<=FDCAN_DLC_BYTES_32)
			len = 32;
		if(pRxHeader.DataLength<=FDCAN_DLC_BYTES_48)
			len = 48;
		if(pRxHeader.DataLength<=FDCAN_DLC_BYTES_64)
			len = 64;

		return len;//接收数据
	}
	return 0;
}



__attribute__((aligned(4))) uint8_t rx_data1[8];
uint16_t rec_id1;
void fdcan1_rx_callback(void) {
	fdcanx_receive(fdcan_handle[fdcan1], &rec_id1, rx_data1);

	motor_prase_can(rec_id1,rx_data1);
	}





	uint8_t rx_data2[8] = {0};
	uint16_t rec_id2;
	void fdcan2_rx_callback(void)
	{
		fdcanx_receive(fdcan_handle[fdcan2], &rec_id2, rx_data2);
	}
	uint8_t rx_data3[8] = {0};
	uint16_t rec_id3;
	void fdcan3_rx_callback(void)
	{
		fdcanx_receive(fdcan_handle[fdcan3], &rec_id3, rx_data3);
	}



		void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
		{
			if(hfdcan == &hfdcan1)
			{
				fdcan1_rx_callback();
			}
			if(hfdcan == fdcan_handle[fdcan2])
			{
				fdcan2_rx_callback();
			}
			if(hfdcan == fdcan_handle[fdcan3])
			{
				fdcan3_rx_callback();
			}
		}
        int8_t  bsp_can_send(CAN_ID_t ch_id, uint16_t id, uint8_t *data, uint32_t len)
	{
		if (ch_id >= FDCAN_MAX ){return 0;}
		int8_t current = fdcanx_send_data(fdcan_handle[ch_id], id, data,  len);
		return current;

	}
    int8_t bsp_can_check(CAN_ID_t ch_id)
	{
		if (ch_id >= FDCAN_MAX ){return 0;};
		int8_t val = (uint8_t)HAL_FDCAN_GetTxFifoFreeLevel(fdcan_handle[ch_id]);
		return val;
	}



