# RoboMaster 电控底层控制框架
本项目基于 **达妙 STM32H723 核心板** 与 **FreeRTOS** 开发，采用分层解耦和面对对象的解耦框架
## 实物视频展示
[点击此处观看B站实物视频展示]（https://www.bilibili.com/video/BV1Co1LzEEqk/?spm_id_from=333.1387.homepage.video_card.click&vd_source=0fc33cc21bf781588812872a3953363c）
## 开发环境
* **主控芯片**：达妙MC02
* **开发工具**：Clion + STM32CubeMX + CMaKe
* **操作系统**：FreeRTOS
* **烧录器**：ST-Link （OpenOCd)
## 工程目录结构
* 'bsp':硬件驱动层
* 'device':设备层
* 'alg':算法层
* 'freertos':应用层
## 硬件引脚配置
| 硬件模块 | 接口类型 | 引脚分配 | 说明 |
|:---|:---|:---|:---|
| **遥控器接收机** | UART5 | TX:PC12<br>RX:PD2|波特率：1M，偶校验 |
| **串口接收** | UART7  | TX:PE8<br>RX:PE7 |波特率：115200 |
| **蜂鸣器** | htim12 | TIM_CHANNEL_2|无源蜂鸣器 |
| **ws2812** | SPI6 |SPI6_MOSI:PA7<br>SPI6_SCK:PB3|
| **BMI088** | SPI12 | SPI12_MOSI:PC1<br>SPI12_MISO:PC2<br>SPI12_SCK:PB13 |CPOL:High<br>CPHA:2Edge|
| **电机** | FDCAN1 |TX:PD1<br>RX:PD0|波特率：1M<br>Time Seg1:13<br>Time Seg2:2|
## 核心功能与实现思路
1. **兼容电机驱动**：将电机的打包发送逻辑解耦，上层需要调用“motor_set_current（设置电流）”“motor_send_current（要放进固定时间的循环中）”，调用“motor_prase_can”进行电机数据读取
2. **遥控器数据读取**：将遥控器的打包发送逻辑解耦，通过s1,s2实现不同模式，调用“contrl_update”进行模式选择，调用“contrl_check”进行掉线检验，调用“contrl_getch”进行数据读取
3. **电机和遥控器结合**：将遥控器的数据作为电机的目标进行PID,实现遥控器控制电机转速

## 调试与测试记录

### 1.电机与遥控器闭环控制波形
<div align="center"><img src="contrl_pid/p.png" width="80%"></div>

### 2. 姿态解算
<div align="center"><img src="contrl_pid/p1.png" width="80%"></div>



