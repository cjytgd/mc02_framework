//
// Created by zzz on 2026/11/4.
//
#include "main.h"
#include "../../Inc/bsp/bsp_uart.h"
#include<stdarg.h>
#include"stdio.h"
#include"string.h"
#include"usart.h"
#include "../../Inc/device/dev_buzzer.h"
#include "../../Inc/device/dev_led.h"
#include "../../Inc/alg/alg_pid.h"
#include "../../Inc/device/dev_contrl.h"
#define MAX 128
#define UART_RX_MAX 128
char re_buf[128];//保留原有全局符号，兼容头文件/外部引用
uint8_t motor_set_uart = 1;
uint8_t i = 1;
uint16_t speed = 0;
static UART_HandleTypeDef*uart_handle[UART_MAX] ={0};
static uint8_t uart_tx_buf[UART_MAX][MAX];//给每个串口配置专门的发送区
static volatile uint8_t uart_busy[UART_MAX] = {0};//每个串口的DMA发送忙标志
static uint8_t uart_rx_buf[UART_MAX][UART_RX_MAX];//给每个串口配置专门的接收区，避免多个串口共用一个缓冲区
static uint16_t uart_rx_size[UART_MAX] = {0};       //每个串口DMA接收的缓冲区长度
uint8_t is_pid[UART_MAX] = {0};
uint8_t is_contrl[UART_MAX] = {0};
/* 根据句柄反查串口编号，找不到返回-1 */
static int uart_get_id(UART_HandleTypeDef *huart)
{
    for (int j = 0; j < UART_MAX; j++)
    {
        if (uart_handle[j] == huart)
        {
            return j;
        }
    }
    return -1;
}
/* 用该串口自己的接收数组和长度重新开启DMA+空闲中断接收 */
static void uart_rx_start(UART_ID_t id)
{
    if (id >= UART_MAX){return;}
    UART_HandleTypeDef *huart = uart_handle[id];
    if (huart == NULL){return;}
    uint16_t size = uart_rx_size[id];
    if (size == 0 || size > UART_RX_MAX)
    {
        size = UART_RX_MAX;
        uart_rx_size[id] = size;
    }
    HAL_UARTEx_ReceiveToIdle_DMA(huart, uart_rx_buf[id], size);
}
void uart_register(UART_ID_t id,UART_HandleTypeDef * huart)
{
    if (id >= UART_MAX){return;}
    uart_handle[id] =huart;
}
void uart_init(UART_HandleTypeDef * huart) {
    int id = uart_get_id(huart);
    if (id < 0){return;}
    if (uart_rx_size[id] == 0)
    {
        uart_rx_size[id] = UART_RX_MAX;
    }
    uart_rx_start((UART_ID_t)id);
}
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size) {
    int id = uart_get_id(huart);
    if (id < 0){return;}
    uint8_t *rx_buf = uart_rx_buf[id];
    uint16_t rx_max = uart_rx_size[id];
    if (rx_max == 0 || rx_max > UART_RX_MAX){rx_max = UART_RX_MAX;}
    uint8_t need_restart = 0;

    if (is_contrl[id] == 1)
    {
        contrl_math(rx_buf,Size);
        need_restart = 1;
    }
    if(is_pid[id] == 1) {
        //数据溢出进行闪烁红灯警报
        if (Size >= rx_max) {
            bsp_led_set(error,250,0,0);
        }else{
            rx_buf[Size] = '\0';//强赛一个结束符
            //大写为速度，小写为角度
            if (rx_buf[0] == 'p') {
                while (rx_buf[i]>='0' && rx_buf[i]<='9') {
                    speed=speed*10+rx_buf[i]-'0';//将ASCLL码的字符数字转化成真实数字，存入内存进行PID
                    i++;
                    pid_set_angle(speed,pid_angle.ki,pid_angle.kd);}
            }
                else if(rx_buf[0] == 'i') {
                    while (rx_buf[i]>='0' && rx_buf[i]<='9') {
                        speed=speed*10+rx_buf[i]-'0';//将ASCLL码的字符数字转化成真实数字，存入内存进行PID
                        i++;
                        pid_set_angle(pid_angle.kp,speed,pid_angle.kd);}
                }
                else if(rx_buf[0] == 'd') {
                    while (rx_buf[i]>='0' && rx_buf[i]<='9') {
                        speed=speed*10+rx_buf[i]-'0';//将ASCLL码的字符数字转化成真实数字，存入内存进行PID
                        i++;
                        pid_set_angle(pid_angle.kp,pid_angle.ki,speed);}
                }
            else if(rx_buf[0] == 'P') {
                    while (rx_buf[i]>='0' && rx_buf[i]<='9') {
                        speed=speed*10+rx_buf[i]-'0';//将ASCLL码的字符数字转化成真实数字，存入内存进行PID
                        i++;
                        pid_set_speed(speed,pid_speed.ki,pid_speed.kd);}
                }
            else if(rx_buf[0] == 'I') {
                while (rx_buf[i]>='0' && rx_buf[i]<='9') {
                    speed=speed*10+rx_buf[i]-'0';//将ASCLL码的字符数字转化成真实数字，存入内存进行PID
                    i++;
                    pid_set_speed(pid_speed.kp,speed,pid_speed.kd);}
            }
            else if(rx_buf[0] == 'D') {
                while (rx_buf[i]>='0' && rx_buf[i]<='9') {
                    speed=speed*10+rx_buf[i]-'0';//将ASCLL码的字符数字转化成真实数字，存入内存进行PID
                    i++;
                    pid_set_speed(pid_speed.kp,pid_speed.ki,speed);}
            }
            }
        need_restart = 1;
    }
    if (need_restart)
    {
        uart_rx_start((UART_ID_t)id);//按该串口自己的数组和长度重新挂DMA+空闲中断
    }
}
void uart_start( uint8_t handle,const char*information, ...) {
    if (handle >= UART_MAX){return;}
    UART_HandleTypeDef *huart = uart_handle[handle];
    if (huart == NULL) {return;}
    uint8_t *dma_buf = uart_tx_buf[handle];
    int len;
    va_list buf;
    if (uart_busy[handle] == 1) {
        return;
    }
    uart_busy[handle] = 1;
    va_start(buf,information);
    /* 注意：这里必须用 vsnprintf 的返回值作为发送长度，
       不能用 strlen(information)，那是格式字符串本身（"%.2f,..."）的长度，
       会把格式化后的数据截断！
       sizeof 必须作用于数组本身（uart_tx_buf[handle] 是数组，大小为 MAX），
       不能作用于指针 dma_buf，否则 32 位下只有 4 字节，数据只剩 3 个字符。 */
    len = vsnprintf((char *)dma_buf, sizeof(uart_tx_buf[handle]), information, buf);
    va_end(buf);
    if (len <= 0) {
        uart_busy[handle] = 0;
        return;
    }
    if (len >= (int)sizeof(uart_tx_buf[handle])) {
        len = (int)sizeof(uart_tx_buf[handle]) - 1;   /* 超长时按缓冲区实际内容发送 */
    }
    if (HAL_UART_Transmit_DMA(huart, dma_buf, (uint16_t)len) != HAL_OK) {
        uart_busy[handle] = 0;           /* 启动失败要放行，否则串口从此再也发不出数据 */
    }
}
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart) {
    for (int i = 0; i < UART_MAX; i++)
    {
        if (uart_handle[i] == huart)
        {
            uart_busy[i] = 0;
            break;
        }
    }
}
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
    int id = uart_get_id(huart);
    if (id < 0){return;}
    uart_busy[id] = 0;                //发送出错也要放行，避免发送标志永久为1
    __HAL_UART_CLEAR_OREFLAG(huart);//清空ore
    uart_rx_start((UART_ID_t)id);     //用该串口自己的接收数组和长度重新开始接收
}
void uart_rx_id(UART_ID_t id,uint8_t*buf,uint16_t size)
{
    (void)buf;//接收统一使用内部按串口编号分配的 uart_rx_buf[id]，不再共用外部缓冲区
    if (id >= UART_MAX){return;}
    UART_HandleTypeDef *huart = uart_handle[id];
    if (huart == NULL) {return;}
    if (size == 0 || size > UART_RX_MAX){size = UART_RX_MAX;}
    uart_rx_size[id] = size;
    uart_rx_start(id);
}
