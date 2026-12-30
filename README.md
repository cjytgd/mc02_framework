# RoboMaster 电控底层控制框架
本项目基于 **达妙 STM32H723 核心板** 与 **FreeRTOS** 开发，采用分层解耦和面对对象的解耦框架
## 实物视频展示
[点击此处观看B站实物视频展示]（https://www.bilibili.com/video/BV11T2MzYEPr/?spm_id_from=333.1387.list.card_archive.click&vd_source=3a916a2c1d47a097bee4452e810a9db0）
## 开发环境
* **主控芯片**：达妙MC02
* **开发工具**：Clion + STM32CubeMX + CMaKe
* **操作系统**：FreeRTOS
* **烧录器**：ST-Link （OpenOCD)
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
| **电机** | FDCAN1 |TX:PD1<br>RX:PD0<br/>|波特率：1M<br>Time Seg1:13<br>Time Seg2:2|
 | **w25q64** | OCTOSPI1 | OCTOSPIM_P1_IO1:PA7<br>OCTOSPIM_P1_IO2:PA3<br>OCTOSPIM_P1_IO3:PA1<br>OCTOSPIM_P1_IO0:PD11<br>OCTOSPIM_P1_CLK:PB2<br>OCTOSPIM_P1_NCS:PE11|分频后维持在5-10HZ最佳|
## 核心功能与实现思路
1.**底层兼容串口和can通道**：bsp_can_register(CAN_ID_t ch_id,FDCAN_HandleTypeDef *hfdcan)进行can通道注册， motor_init(CAN_ID_t ch_id)进行读取,uart_register(UART_ID_t id,UART_HandleTypeDef * huart)进行串口注册，contrl_init(UART_ID_t id)进行遥控器串口选择，PID_Init(UART_ID_t id)进行参数在线改的串口选择，“P,I,D+数字”为速度环角度环参数设置，“p,i,d"则为角度环,uart_start(uint8_t handle,const char*information,...)进行数据的发送(可变参数列表）
<div align="center"><img src="contrl_pid/p5.png" width="50%"></div>
<div align="center"><img src="contrl_pid/p6.png" width="50%"></div>

2.**w2812进行状态反馈**：bsp_led_task(uint32_t duration)进行呼吸灯周期选则(要放入固定时间的循环), bsp_led_set(led_state state,uint8_t r,uint8_t g,uint8_t b)进行normal,error等状态和颜色选择

3.**PID的设置**：pid_set_angle( float kp, float ki, float kd),pid_set_speed(float kp, float ki, float kd)分别设置速度环，角度环的参数，pid_math_speed(float target,float current,float dt,float pro)，pid_math_angle(float target,float current,float dt,float pro)进行pid计算(pro为一阶低通滤波相信现在获取的值的信任度)

4.**无源蜂鸣器的应用**：buzzer_start(uint32_t frg,uint8_t lasting)进行频率的设置和鸣叫的周期，周期结合buzzer_task()使用

5.**兼容电机驱动**：将电机的打包发送逻辑解耦，上层需要调用“motor_set_current（设置电机类型，电机ID，目标电流）”“motor_send_current（要放进固定时间的循环中）”，调用“motor_prase_can”进行电机数据读取

6.**遥控器数据读取**：将遥控器的打包发送逻辑解耦，通过s1,s2实现不同模式（s1为3才使能，s2不同通道对应不同功能)，调用“contrl_update”进行模式选择，调用“contrl_check”进行掉线检验，调用“contrl_getch(int16_t channel)”进行数据读取

7.**电机和遥控器结合**：将遥控器的数据作为电机的目标进行PID,实现遥控器控制电机转速

8.**w25q64的简单数据保留功能**；利用w25q64_writepage进行数据写入，利用w25q64进行数据读取，利用w25q64_erase_sector进行数据擦除，利用w25qq64_random_write可任意写
## 调试与测试记录

### 1.电机与遥控器闭环控制波形
<div align="center"><img src="contrl_pid/p.png" width="80%"></div>

### 2. 姿态解算
<div align="center"><img src="contrl_pid/p2.png" width="80%"></div>

### 3. w25q64的简单数据保留
<div align="center"><img src="contrl_pid/p3.png" width="80%"></div>
<div align="center"><img src="contrl_pid/p4.png" width="80%"></div>



