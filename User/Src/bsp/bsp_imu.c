//
// Created by zzz on 2026/11/10.
//
//  BMI088 驱动（达妙 DM-MC02 / CtrBoard-H7 板载 IMU）
//  参考：达妙官方例程 Device/BMI088（BMI088Middleware.c + BMI088driver.c）
//
//  加速度计和陀螺仪挂在同一个 SPI2 上，靠两个独立片选区分：
//      PC0 = ACC_CS  （加速度计）
//      PC3 = GYRO_CS （陀螺仪）
//  两者接反时读出来的全是 0x00 / 0xFF，这是这块板最常见的坑。
//
//  SPI 时序（CubeMX 中已配好，这里只做说明）：
//      CPOL = 1、CPHA = 2Edge（模式 3），8bit，MSB first
//      加速度计读：地址(bit7=1) + 1 个哑字节 + 数据
//      陀螺仪读  ：地址(bit7=1) + 数据
//      两者写    ：地址(bit7=0) + 数据
//

#include <stddef.h>
#include <string.h>

#include "../../Inc/bsp/bsp_imu.h"
#include "../../Inc/device/dev_led.h"
#include"spi.h"

/* ========================= 硬件连接 ========================= */
#define IMU_SPI             (&hspi2)
#define IMU_CS_ACC_PORT     GPIOC
#define IMU_CS_ACC_PIN      GPIO_PIN_0
#define IMU_CS_GYRO_PORT    GPIOC
#define IMU_CS_GYRO_PIN     GPIO_PIN_3

#define IMU_BURST_MAX       8U      /* 一次连续读的最大数据字节数 */

/* ========================= 芯片 ID ========================= */
#define BMI088_ACC_CHIP_ID          0x00U
#define BMI088_ACC_CHIP_ID_VALUE    0x1EU
#define BMI088_GYRO_CHIP_ID         0x00U
#define BMI088_GYRO_CHIP_ID_VALUE   0x0FU

/* ========================= 加速度计寄存器 ========================= */
#define BMI088_ACC_XOUT_L           0x12U   /* 0x12~0x17：X/Y/Z 各 16bit，低字节在前 */
#define BMI088_ACC_CONF             0x40U
#define BMI088_ACC_RANGE            0x41U
#define BMI088_ACC_PWR_CONF         0x7CU   /* 注意是 0x7C，不是 0x78 */
#define BMI088_ACC_PWR_CTRL         0x7DU
#define BMI088_ACC_SOFTRESET        0x7EU
#define BMI088_ACC_SOFTRESET_VAL    0xB6U

#define BMI088_ACC_ENABLE_ON        0x04U   /* ACC_PWR_CTRL：打开加速度计 */
#define BMI088_ACC_ACTIVE_MODE      0x00U   /* ACC_PWR_CONF：退出 suspend */
#define BMI088_ACC_CONF_800HZ       0xABU   /* 0x80(必写) | normal 带宽 | 800Hz ODR */
#define BMI088_ACC_RANGE_3G         0x00U   /* ±3g */

/* ========================= 陀螺仪寄存器 ========================= */
#define BMI088_GYRO_X_L             0x02U   /* 0x02~0x07：X/Y/Z 各 16bit，低字节在前 */
#define BMI088_GYRO_RANGE           0x0FU
#define BMI088_GYRO_BANDWIDTH       0x10U
#define BMI088_GYRO_LPM1            0x11U
#define BMI088_GYRO_SOFTRESET       0x14U
#define BMI088_GYRO_CTRL            0x15U
#define BMI088_GYRO_SOFTRESET_VAL   0xB6U

#define BMI088_GYRO_RANGE_2000      0x00U   /* ±2000dps */
#define BMI088_GYRO_BW_1000_116     0x82U   /* 0x80(必写) | 1000Hz ODR / 116Hz 带宽 */
#define BMI088_GYRO_NORMAL_MODE     0x00U   /* LPM1：normal */
#define BMI088_GYRO_DRDY_ON         0x80U   /* INT_CTRL：使能 new data 中断 */

/* ========================= 灵敏度 ========================= */
/* 加速度计 ±3g：3 * 9.80665 / 32768 = 0.0008974358974 (m/s^2)/LSB */
#define IMU_ACCEL_SEN       0.0008974358974f
/* 陀螺仪 ±2000dps：2000 / 32768 = 0.06103515625 (deg/s)/LSB
 * 需要弧度制就换成 0.0010652644360316953f */
#define IMU_GYRO_SEN        0.06103515625f

/* 数据手册要求的上电/复位等待时间 */
#define IMU_RESET_DELAY_MS  80U
#define IMU_WAIT_DELAY_MS   1U

/* ========================= 片选操作 ========================= */
static void bmi088_cs_low(uint8_t accel) {
    if (accel) {
        HAL_GPIO_WritePin(IMU_CS_ACC_PORT, IMU_CS_ACC_PIN, GPIO_PIN_RESET);
    } else {
        HAL_GPIO_WritePin(IMU_CS_GYRO_PORT, IMU_CS_GYRO_PIN, GPIO_PIN_RESET);
    }
}

static void bmi088_cs_high(uint8_t accel) {
    if (accel) {
        HAL_GPIO_WritePin(IMU_CS_ACC_PORT, IMU_CS_ACC_PIN, GPIO_PIN_SET);
    } else {
        HAL_GPIO_WritePin(IMU_CS_GYRO_PORT, IMU_CS_GYRO_PIN, GPIO_PIN_SET);
    }
}

/* ========================= 非阻塞 SPI 状态 ========================= */
/* 所有 SPI 收发都走 HAL 中断模式：HAL_SPI_xxx_IT() 只负责启动，
 * 传输完成后在 HAL_SPI_TxCpltCallback / HAL_SPI_TxRxCpltCallback 里
 * 拉高片选并推进状态机，因此任何 API 都不会等待 SPI 结束。 */

typedef enum {
    IMU_RUN_IDLE = 0,
    IMU_RUN_ACC,
    IMU_RUN_GYRO
} imu_run_state_t;

typedef enum {
    IMU_STEP_WAIT = 0,
    IMU_STEP_WRITE,
    IMU_STEP_READ
} imu_step_kind_t;

/* 初始化脚本的一步：WAIT 用 wait_ms，WRITE/READ 用 accel/reg/val/check */
typedef struct {
    uint8_t kind;
    uint8_t accel;
    uint8_t reg;
    uint8_t val;
    uint8_t check;
    uint16_t wait_ms;
} imu_init_step_t;

/* 上电/复位时序与原来阻塞版本完全一致，只是把 HAL_Delay 换成
 * “记录起始 tick + 由 IMU_GetData() 轮询超时”的非阻塞等待 */
static const imu_init_step_t s_init_script[] = {
        /* kind,         accel, reg,                     val,                      check, wait_ms */
        {IMU_STEP_WAIT,  0U, 0U, 0U, 0U, 50U},

        /* 加速度计上电默认是 I2C：先空读一次，CS 下降沿会把接口切到 SPI */
        {IMU_STEP_READ,  1U, BMI088_ACC_CHIP_ID, 0U, 0U, 0U},
        {IMU_STEP_WAIT,  0U, 0U, 0U, 0U, IMU_WAIT_DELAY_MS},
        {IMU_STEP_WRITE, 1U, BMI088_ACC_SOFTRESET, BMI088_ACC_SOFTRESET_VAL, 0U, 0U},
        {IMU_STEP_WAIT,  0U, 0U, 0U, 0U, IMU_RESET_DELAY_MS},
        /* 复位后又会回到 I2C，再空读一次切回 SPI，之后才能读到正确 ID */
        {IMU_STEP_READ,  1U, BMI088_ACC_CHIP_ID, 0U, 0U, 0U},
        {IMU_STEP_WAIT,  0U, 0U, 0U, 0U, IMU_WAIT_DELAY_MS},
        {IMU_STEP_READ,  1U, BMI088_ACC_CHIP_ID, BMI088_ACC_CHIP_ID_VALUE, 1U, 0U},
        {IMU_STEP_WRITE, 1U, BMI088_ACC_PWR_CTRL, BMI088_ACC_ENABLE_ON, 0U, 0U},
        {IMU_STEP_WAIT,  0U, 0U, 0U, 0U, IMU_WAIT_DELAY_MS},
        {IMU_STEP_WRITE, 1U, BMI088_ACC_PWR_CONF, BMI088_ACC_ACTIVE_MODE, 0U, 0U},
        {IMU_STEP_WAIT,  0U, 0U, 0U, 0U, IMU_WAIT_DELAY_MS},
        {IMU_STEP_WRITE, 1U, BMI088_ACC_CONF, BMI088_ACC_CONF_800HZ, 0U, 0U},
        {IMU_STEP_WAIT,  0U, 0U, 0U, 0U, IMU_WAIT_DELAY_MS},
        {IMU_STEP_WRITE, 1U, BMI088_ACC_RANGE, BMI088_ACC_RANGE_3G, 0U, 0U},
        {IMU_STEP_WAIT,  0U, 0U, 0U, 0U, IMU_WAIT_DELAY_MS},
        {IMU_STEP_READ,  1U, BMI088_ACC_PWR_CTRL, BMI088_ACC_ENABLE_ON, 1U, 0U},

        /* 陀螺仪上电就是 normal 模式，直接软复位再等 80ms */
        {IMU_STEP_WRITE, 0U, BMI088_GYRO_SOFTRESET, BMI088_GYRO_SOFTRESET_VAL, 0U, 0U},
        {IMU_STEP_WAIT,  0U, 0U, 0U, 0U, IMU_RESET_DELAY_MS},
        {IMU_STEP_READ,  0U, BMI088_GYRO_CHIP_ID, BMI088_GYRO_CHIP_ID_VALUE, 1U, 0U},
        {IMU_STEP_WRITE, 0U, BMI088_GYRO_RANGE, BMI088_GYRO_RANGE_2000, 0U, 0U},
        {IMU_STEP_WAIT,  0U, 0U, 0U, 0U, IMU_WAIT_DELAY_MS},
        {IMU_STEP_WRITE, 0U, BMI088_GYRO_BANDWIDTH, BMI088_GYRO_BW_1000_116, 0U, 0U},
        {IMU_STEP_WAIT,  0U, 0U, 0U, 0U, IMU_WAIT_DELAY_MS},
        {IMU_STEP_WRITE, 0U, BMI088_GYRO_LPM1, BMI088_GYRO_NORMAL_MODE, 0U, 0U},
        {IMU_STEP_WAIT,  0U, 0U, 0U, 0U, IMU_WAIT_DELAY_MS},
        {IMU_STEP_WRITE, 0U, BMI088_GYRO_CTRL, BMI088_GYRO_DRDY_ON, 0U, 0U},
        {IMU_STEP_WAIT,  0U, 0U, 0U, 0U, IMU_WAIT_DELAY_MS},
        {IMU_STEP_READ,  0U, BMI088_GYRO_RANGE, BMI088_GYRO_RANGE_2000, 1U, 0U},
};

#define IMU_INIT_STEP_COUNT   ((uint8_t) (sizeof(s_init_script) / sizeof(s_init_script[0])))

/* SPI 收发共用缓冲：一次片选内最多 IMU_BURST_MAX 个数据字节，
 * 加速度计还要多 1 个地址 + 1 个哑字节 */
static uint8_t s_tx_buf[IMU_BURST_MAX + 2U];
static uint8_t s_rx_buf[IMU_BURST_MAX + 2U];

static volatile uint8_t s_spi_busy;   /* 1 = 有一笔 IT 传输还没完成 */
static volatile uint8_t s_spi_done;   /* 1 = 上一笔 IT 传输已完成 */
static volatile uint8_t s_spi_ok;     /* 上一笔传输是否成功 */
static volatile uint8_t s_last_rx;    /* 最近一笔读到的字节（在中断里快照） */
static uint8_t s_spi_accel;           /* 当前片选对象 */
static uint8_t s_spi_off;             /* 数据在 s_rx_buf 里的起始下标 */

static volatile uint8_t s_imu_ready;  /* 初始化脚本执行完毕 */
static uint8_t s_init_index;
static uint8_t s_init_pending;        /* 当前步骤的 SPI 传输已发出 */
static uint32_t s_init_tick;
static uint8_t s_acc_id;
static uint8_t s_gyro_id;
static uint8_t s_cfg_err;             /* bit0 = 加速度计配置异常，bit1 = 陀螺仪 */

/* 运行时采样：加速度计读完在中断里直接接力读陀螺仪 */
static volatile uint8_t s_run_state;
static uint8_t s_acc_raw[6];
static uint8_t s_gyro_raw[6];

/* 双缓冲保存原始采样，任务侧拷贝时不会和中断写冲突 */
static int16_t s_raw_buf[2][6];
static volatile uint8_t s_raw_active;
static volatile uint8_t s_raw_valid;

static void imu_runtime_on_done(void);

/* ========================= 启动一笔非阻塞传输 ========================= */
static uint8_t imu_spi_start_read(uint8_t accel, uint8_t reg, uint8_t len) {
    uint8_t total;
    uint8_t i;

    if ((s_spi_busy != 0U) || (len == 0U) || (len > IMU_BURST_MAX)) {
        return 1U;
    }

    /* 加速度计：地址 + 哑字节 + 数据；陀螺仪：地址 + 数据 */
    total = (uint8_t) (len + (accel ? 2U : 1U));
    s_tx_buf[0] = (uint8_t) (reg | 0x80U);
    for (i = 1U; i < total; i++) {
        s_tx_buf[i] = 0x55U;
    }

    s_spi_accel = accel;
    s_spi_off = (uint8_t) (total - len);
    s_spi_ok = 0U;
    s_spi_done = 0U;
    s_spi_busy = 1U;

    bmi088_cs_low(accel);
    if (HAL_SPI_TransmitReceive_IT(IMU_SPI, s_tx_buf, s_rx_buf, total) != HAL_OK) {
        bmi088_cs_high(accel);
        s_spi_busy = 0U;
        return 2U;
    }
    return 0U;
}

static uint8_t imu_spi_start_write(uint8_t accel, uint8_t reg, uint8_t data) {
    if (s_spi_busy != 0U) {
        return 1U;
    }

    s_tx_buf[0] = (uint8_t) (reg & 0x7FU);
    s_tx_buf[1] = data;

    s_spi_accel = accel;
    s_spi_off = 0U;
    s_spi_ok = 0U;
    s_spi_done = 0U;
    s_spi_busy = 1U;

    bmi088_cs_low(accel);
    if (HAL_SPI_Transmit_IT(IMU_SPI, s_tx_buf, 2U) != HAL_OK) {
        bmi088_cs_high(accel);
        s_spi_busy = 0U;
        return 2U;
    }
    return 0U;
}

/* ========================= 中断完成处理 ========================= */
static void imu_spi_finish(uint8_t ok) {
    bmi088_cs_high(s_spi_accel);

    if (ok != 0U) {
        /* 在中断里把接收字节快照到 volatile 变量，任务侧的初始化状态机
         * 直接读它，避免依赖非 volatile 缓冲的跨上下文可见性 */
        s_last_rx = s_rx_buf[s_spi_off];
    }
    s_spi_ok = ok;
    s_spi_done = 1U;
    s_spi_busy = 0U;

    /* 初始化阶段由 IMU_GetData() 轮询 s_spi_done 推进脚本；
     * 初始化完成后由中断直接接力下一笔采样 */
    if (s_imu_ready != 0U) {
        imu_runtime_on_done();
    }
}

void HAL_SPI_TxCpltCallback(SPI_HandleTypeDef *hspi) {
    if (hspi->Instance != IMU_SPI->Instance) {
        return;
    }
    imu_spi_finish(1U);
}

void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi) {
    if (hspi->Instance != IMU_SPI->Instance) {
        return;
    }
    imu_spi_finish(1U);
}

void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi) {
    if (hspi->Instance != IMU_SPI->Instance) {
        return;
    }
    imu_spi_finish(0U);
}

/* SPI2 全局中断（startup 文件里是 weak 定义，这里给出强定义） */
void SPI2_IRQHandler(void) {
    HAL_SPI_IRQHandler(IMU_SPI);
}

/* ========================= 原始字节 -> int16 ========================= */
/* 低字节在前，一次把加速度计 + 陀螺仪的 6 个轴都解析出来 */
static void imu_raw_to_ints(const uint8_t *acc, const uint8_t *gyro, int16_t *out) {
    out[0] = (int16_t) (((uint16_t) acc[1] << 8) | (uint16_t) acc[0]);
    out[1] = (int16_t) (((uint16_t) acc[3] << 8) | (uint16_t) acc[2]);
    out[2] = (int16_t) (((uint16_t) acc[5] << 8) | (uint16_t) acc[4]);
    out[3] = (int16_t) (((uint16_t) gyro[1] << 8) | (uint16_t) gyro[0]);
    out[4] = (int16_t) (((uint16_t) gyro[3] << 8) | (uint16_t) gyro[2]);
    out[5] = (int16_t) (((uint16_t) gyro[5] << 8) | (uint16_t) gyro[4]);
}

/* ========================= 中断里的采样接力 ========================= */
static void imu_runtime_on_done(void) {
    uint8_t slot;

    if (s_run_state == (uint8_t) IMU_RUN_ACC) {
        if (s_spi_ok == 0U) {
            s_run_state = (uint8_t) IMU_RUN_IDLE;
            return;
        }

        memcpy(s_acc_raw, &s_rx_buf[s_spi_off], 6U);

        /* 加速度计读完立刻在中断里发起陀螺仪读，避免等到下一次任务调用才接力，
         * 这样 1kHz 调用下每个周期都能拿到一组完整六轴数据 */
        s_run_state = (uint8_t) IMU_RUN_GYRO;
        if (imu_spi_start_read(0U, BMI088_GYRO_X_L, 6U) != 0U) {
            s_run_state = (uint8_t) IMU_RUN_IDLE;
        }
    } else if (s_run_state == (uint8_t) IMU_RUN_GYRO) {
        if (s_spi_ok != 0U) {
            memcpy(s_gyro_raw, &s_rx_buf[s_spi_off], 6U);

            slot = (uint8_t) (s_raw_active ^ 1U);
            imu_raw_to_ints(s_acc_raw, s_gyro_raw, s_raw_buf[slot]);
            s_raw_active = slot;
            s_raw_valid = 1U;
        }
        s_run_state = (uint8_t) IMU_RUN_IDLE;
    } else {
        /* 初始化/调试写完成，无运行时动作 */
    }
}

/* ========================= 片选引脚 ========================= */
/* 达妙官方例程把两个 CS 都配成 VERY_HIGH 的推挽输出；这里再配一次，
 * 即使 CubeMX 里引脚速度被改成 LOW（6MHz SPI 下片选边沿会被拖慢）也能正常工作 */
static void imu_cs_gpio_init(void) {
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOC_CLK_ENABLE();

    /* 先给高电平（不选中），再切换到输出，避免初始化瞬间误选中芯片 */
    HAL_GPIO_WritePin(IMU_CS_ACC_PORT, IMU_CS_ACC_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(IMU_CS_GYRO_PORT, IMU_CS_GYRO_PIN, GPIO_PIN_SET);

    GPIO_InitStruct.Pin = IMU_CS_ACC_PIN | IMU_CS_GYRO_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    HAL_GPIO_Init(IMU_CS_ACC_PORT, &GPIO_InitStruct);
}

/* ========================= 非阻塞初始化状态机 ========================= */
/* 每调用一次只推进一步：检查 WAIT 是否到期，或启动/收尾一笔 SPI 传输。
 * 全程没有 HAL_Delay、没有 while 等待，最坏情况只花几微秒。 */
static void imu_init_service(void) {
    const imu_init_step_t *step;
    uint8_t value;

    if (s_imu_ready != 0U) {
        return;
    }
    if (s_init_index >= IMU_INIT_STEP_COUNT) {
        return;
    }

    step = &s_init_script[s_init_index];

    if (step->kind == (uint8_t) IMU_STEP_WAIT) {
        if ((uint32_t) (HAL_GetTick() - s_init_tick) >= (uint32_t) step->wait_ms) {
            s_init_index++;
            s_init_tick = HAL_GetTick();
        }
        return;
    }

    /* 当前步骤还没有发出传输：尝试启动（总线忙就下次再来） */
    if (s_init_pending == 0U) {
        if (step->kind == (uint8_t) IMU_STEP_WRITE) {
            if (imu_spi_start_write(step->accel, step->reg, step->val) == 0U) {
                s_init_pending = 1U;
            }
        } else {
            if (imu_spi_start_read(step->accel, step->reg, 1U) == 0U) {
                s_init_pending = 1U;
            }
        }
        return;
    }

    /* 传输还没完成：下次再来看，不等待 */
    if (s_spi_done == 0U) {
        return;
    }

    s_spi_done = 0U;
    s_init_pending = 0U;

    if (s_spi_ok == 0U) {
        s_cfg_err |= 0x03U;
    } else if (step->kind == (uint8_t) IMU_STEP_READ) {
        value = s_last_rx;

        if (step->accel != 0U) {
            if (step->reg == BMI088_ACC_CHIP_ID) {
                s_acc_id = value;
            }
        } else {
            if (step->reg == BMI088_GYRO_CHIP_ID) {
                s_gyro_id = value;
            }
        }

        if ((step->check != 0U) && (value != step->val)) {
            s_cfg_err |= (step->accel != 0U) ? 0x01U : 0x02U;
        }
    } else {
        /* 写寄存器完成，无需处理返回值 */
    }

    s_init_index++;
    s_init_tick = HAL_GetTick();

    if (s_init_index >= IMU_INIT_STEP_COUNT) {
        s_imu_ready = 1U;
        s_run_state = (uint8_t) IMU_RUN_IDLE;
    }
}

/* ========================= 初始化入口（立即返回） ========================= */
void IMU_Init(void) {
    s_imu_ready = 0U;
    s_init_index = 0U;
    s_init_pending = 0U;
    s_init_tick = HAL_GetTick();
    s_acc_id = 0U;
    s_gyro_id = 0U;
    s_cfg_err = 0U;

    s_run_state = (uint8_t) IMU_RUN_IDLE;
    s_raw_active = 0U;
    s_raw_valid = 0U;

    s_spi_busy = 0U;
    s_spi_done = 0U;
    s_spi_ok = 0U;

    memset(s_raw_buf, 0, sizeof(s_raw_buf));

    imu_cs_gpio_init();

    /* SPI2 之前没有开全局中断（CubeMX 里没勾），这里按 IT 模式打开。
     * 只开 NVIC，不启动任何传输；真正的配置由 IMU_GetData() 分步推进。 */
    HAL_NVIC_SetPriority(SPI2_IRQn, 5U, 0U);
    HAL_NVIC_EnableIRQ(SPI2_IRQn);

    /* 本函数不再等待 BMI088 上电/复位完成，返回后可以立刻启动调度器 */
}

uint8_t IMU_IsReady(void) {
    return s_imu_ready;
}

/* ========================= 读六轴数据（非阻塞） ========================= */
void IMU_GetData(IMU_Data_t *IMU_Data) {
    int16_t raw[6];
    uint32_t primask;

    if (IMU_Data == NULL) {
        return;
    }

    /* 1. 推进初始化脚本；完成后才开始采样 */
    imu_init_service();

    /* 2. 空闲时启动这一周期的加速度计读；陀螺仪在中断里自动接力 */
    if ((s_imu_ready != 0U) && (s_spi_busy == 0U) &&
        (s_run_state == (uint8_t) IMU_RUN_IDLE)) {
        s_run_state = (uint8_t) IMU_RUN_ACC;
        if (imu_spi_start_read(1U, BMI088_ACC_XOUT_L, 6U) != 0U) {
            s_run_state = (uint8_t) IMU_RUN_IDLE;
        }
    }

    /* 3. 拷贝最近一次已完成的样本；初始化/首帧还没完成时输出全 0，
     *    Attitude 标定会把全 0 当作无效帧丢弃，不会阻塞 */
    if (s_raw_valid == 0U) {
        IMU_Data->accel_x = 0.0f;
        IMU_Data->accel_y = 0.0f;
        IMU_Data->accel_z = 0.0f;
        IMU_Data->gyro_x = 0.0f;
        IMU_Data->gyro_y = 0.0f;
        IMU_Data->gyro_z = 0.0f;
        return;
    }

    /* 只关很短一段时间的中断把 6 个 int16 拷出来（几十个周期），
     * 避免中断在拷贝途中发布新样本；不做任何等待 */
    primask = __get_PRIMASK();
    __disable_irq();
    memcpy(raw, s_raw_buf[s_raw_active], sizeof(raw));
    __set_PRIMASK(primask);

    IMU_Data->accel_x = (float) raw[0] * IMU_ACCEL_SEN;
    IMU_Data->accel_y = (float) raw[1] * IMU_ACCEL_SEN;
    IMU_Data->accel_z = (float) raw[2] * IMU_ACCEL_SEN;
    IMU_Data->gyro_x = (float) raw[3] * IMU_GYRO_SEN;
    IMU_Data->gyro_y = (float) raw[4] * IMU_GYRO_SEN;
    IMU_Data->gyro_z = (float) raw[5] * IMU_GYRO_SEN;
}

/* ========================= 调试接口（都不阻塞） ========================= */
uint8_t IMU_ReadReg(uint8_t accel, uint8_t reg) {
    /* 非阻塞驱动不再做同步寄存器读；芯片 ID（0x00）返回初始化时缓存的值，
     * main() 里那行 ID 打印仍然可用。其他寄存器返回 0。 */
    if (reg == BMI088_ACC_CHIP_ID) {
        return (accel != 0U) ? s_acc_id : s_gyro_id;
    }
    return 0U;
}

void IMU_WriteReg(uint8_t accel, uint8_t reg, uint8_t data) {
    /* 总线忙/未初始化时直接丢弃，绝不等待 */
    if ((s_imu_ready == 0U) || (s_spi_busy != 0U) ||
        (s_run_state != (uint8_t) IMU_RUN_IDLE)) {
        return;
    }
    (void) imu_spi_start_write(accel, reg, data);
}

uint8_t IMU_CheckID(void) {
    uint8_t err = 0U;

    if ((s_acc_id != BMI088_ACC_CHIP_ID_VALUE) || ((s_cfg_err & 0x01U) != 0U)) {
        err |= 0x01U;
    }
    if ((s_gyro_id != BMI088_GYRO_CHIP_ID_VALUE) || ((s_cfg_err & 0x02U) != 0U)) {
        err |= 0x02U;
    }
    return err;
}

