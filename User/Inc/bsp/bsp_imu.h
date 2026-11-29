//
// Created by zzz on 2026/11/10.
//
//  BMI088 板载 IMU（达妙 DM-MC02 / CtrBoard-H7）
//  硬件连接：SPI2（PB13 = SCK，PC1 = MOSI，PC2_C = MISO，模式 3）
//            ACC_CS  = PC0   （加速度计片选，低有效）
//            GYRO_CS = PC3   （陀螺仪片选，低有效）
//  注意：达妙板上 PC0 是加速度计、PC3 是陀螺仪，两者不能互换。
//

#ifndef MC02_1_BSP_IMU_H
#define MC02_1_BSP_IMU_H

#include"main.h"

/* 单位：accel_x/y/z = m/s^2 ，gyro_x/y/z = deg/s
 * 对应量程 ±3g / ±2000dps，改量程时请同步修改 bsp_imu.c 里的灵敏度系数 */
typedef struct {
    float accel_x, accel_y, accel_z;
    float gyro_x, gyro_y, gyro_z;
}IMU_Data_t;

/* 初始化：只复位内部状态机并打开 SPI2 中断，立即返回。
 * 真正的软复位/ID 校验/寄存器配置由 IMU_GetData() 分步推进（非阻塞），
 * 完成状态用 IMU_IsReady() 查询。 */
void IMU_Init(void);

/* 返回 1 表示初始化脚本（软复位 + 配置 + 回读校验）已执行完毕 */
uint8_t IMU_IsReady(void);

/* 非阻塞读一次六轴数据：
 *   1. 推进初始化脚本（如果需要）；
 *   2. 总线空闲时启动一笔加速度计连续读，陀螺仪读在中断里自动接力；
 *   3. 立即拷贝最近一次已完成的样本（没有新样本时输出全 0）。
 * 本函数不会等待 SPI 传输结束，调用后立即返回。 */
void IMU_GetData(IMU_Data_t *IMU_Data);

/* 调试接口（均不阻塞）：
 *   IMU_ReadReg  —— 只返回初始化阶段缓存的芯片 ID（reg = 0x00），
 *                   其他寄存器返回 0；
 *   IMU_WriteReg —— 总线空闲时异步发出，总线忙/未初始化时直接丢弃。 */
uint8_t IMU_ReadReg(uint8_t accel, uint8_t reg);
void IMU_WriteReg(uint8_t accel, uint8_t reg, uint8_t data);

/* 芯片 ID / 配置自检：bit0 = 加速度计异常，bit1 = 陀螺仪异常，0 = 正常。
 * 结果来自初始化阶段的缓存，不会发起 SPI 传输。 */
uint8_t IMU_CheckID(void);

#endif //MC02_1_BSP_IMU_H