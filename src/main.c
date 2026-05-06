/*
 * LR2021 AT 命令固件 - XIAO nRF54L15 开发板
 *
 * 使用硬件 SPI (spi00) 与 LR2021 通信
 * 支持 AT 命令控制 LoRa 收发
 * 引脚定义与 lr1121_AT 一致
 *
 * 接线说明：
 *   LR2021 SPI:
 *     SCK   = P2.01
 *     MISO  = P2.04
 *     MOSI  = P2.02
 *     CS    = P1.07
 *
 *   LR2021 GPIO:
 *     RESET = P1.06
 *     BUSY  = P1.05
 *     INT   = P1.04 (DIO9 IRQ, 上升沿触发)
 *
 *   状态 LED: P2.00 (亮 = 错误，灭 = 正常)
 */

#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/logging/log.h>
#include <string.h>

/* LR20xx 驱动头文件 */
#include "lr20xx_hal.h"
#include "lr20xx_system.h"
#include "lr20xx_radio_common.h"
#include "lr20xx_radio_lora.h"
#include "lr20xx_workarounds.h"
#include "at_cmd.h"

LOG_MODULE_REGISTER(lr2021_at, CONFIG_LOG_DEFAULT_LEVEL);

/* ========== SPI 配置 ========== */
#define SPI_DEV_NODE        DT_NODELABEL(spi00)
#define SPI_FREQ_HZ         8000000   /* 8MHz */

/* ========== GPIO 设备和引脚定义 ========== */
#define GPIO1_NODE          DT_NODELABEL(gpio1)
#define GPIO2_NODE          DT_NODELABEL(gpio2)

/* 控制引脚 */
#define CS_PIN              7       /* P1.07 */
#define RESET_PIN           6       /* P1.06 */
#define BUSY_PIN            5       /* P1.05 */
#define INT_PIN             4       /* P1.04 */

/* LED引脚 */
#define LED_PIN             0       /* P2.00 */

/* ========== LR2021 已知版本 ========== */
#define LR2021_VERSION_MAJOR 0x01
#define LR2021_VERSION_MINOR 0x18

/* ========== 全局变量 ========== */
static lr20xx_context_t lr20xx_ctx;
static struct spi_config spi_cfg;
static const struct device *gpio1_dev;
static const struct device *gpio2_dev;
static bool g_chip_ok = false;

/* IRQ 同步 */
struct k_sem g_irq_sem;
static struct gpio_callback irq_cb_data;

static void irq_handler(const struct device *dev, struct gpio_callback *cb, uint32_t pins)
{
    k_sem_give(&g_irq_sem);
}

/* ========== 硬件初始化 ========== */
static int lr20xx_init(void)
{
    int err;

    gpio1_dev = DEVICE_DT_GET(GPIO1_NODE);
    if (!device_is_ready(gpio1_dev)) {
        LOG_ERR("GPIO1 device not ready");
        return -1;
    }

    gpio2_dev = DEVICE_DT_GET(GPIO2_NODE);
    if (!device_is_ready(gpio2_dev)) {
        LOG_ERR("GPIO2 device not ready");
        return -1;
    }

    /* 初始化 SPI */
    lr20xx_ctx.spi_dev = DEVICE_DT_GET(SPI_DEV_NODE);
    if (!device_is_ready(lr20xx_ctx.spi_dev)) {
        LOG_ERR("SPI device not ready");
        return -1;
    }

    spi_cfg.frequency = SPI_FREQ_HZ;
    spi_cfg.operation = SPI_OP_MODE_MASTER | SPI_TRANSFER_MSB | SPI_WORD_SET(8);
    lr20xx_ctx.spi_cfg = &spi_cfg;

    /* 配置 CS 引脚 */
    err = gpio_pin_configure(gpio1_dev, CS_PIN, GPIO_OUTPUT_HIGH);
    if (err < 0) { LOG_ERR("CS config failed: %d", err); return -1; }
    lr20xx_ctx.cs_dev = gpio1_dev;
    lr20xx_ctx.cs_pin = CS_PIN;

    /* 配置 RESET 引脚 */
    err = gpio_pin_configure(gpio1_dev, RESET_PIN, GPIO_OUTPUT_HIGH);
    if (err < 0) { LOG_ERR("RESET config failed: %d", err); return -1; }
    lr20xx_ctx.reset_dev = gpio1_dev;
    lr20xx_ctx.reset_pin = RESET_PIN;

    /* 配置 BUSY 引脚 */
    err = gpio_pin_configure(gpio1_dev, BUSY_PIN, GPIO_INPUT);
    if (err < 0) { LOG_ERR("BUSY config failed: %d", err); return -1; }
    lr20xx_ctx.busy_dev = gpio1_dev;
    lr20xx_ctx.busy_pin = BUSY_PIN;

    /* 配置 INT 引脚 (DIO9 IRQ, 上升沿触发) */
    err = gpio_pin_configure(gpio1_dev, INT_PIN, GPIO_INPUT);
    if (err < 0) { LOG_ERR("INT config failed: %d", err); return -1; }

    k_sem_init(&g_irq_sem, 0, 1);
    gpio_init_callback(&irq_cb_data, irq_handler, BIT(INT_PIN));
    gpio_add_callback(gpio1_dev, &irq_cb_data);
    gpio_pin_interrupt_configure(gpio1_dev, INT_PIN, GPIO_INT_EDGE_TO_ACTIVE);

    LOG_INF("LR20xx hardware SPI initialized (spi00 @ %u Hz)", SPI_FREQ_HZ);
    return 0;
}

/* ========== 复位时序 ========== */
static int lr20xx_hard_reset(void)
{
    /* 注意: LR2021 复位时序与 LR1121 不同 */
    /* CS 未选中 */
    gpio_pin_set(gpio1_dev, CS_PIN, 1);

    /* BUSY 设为输出低 (参考 LR11xx bootloader 复位方式) */
    gpio_pin_configure(gpio1_dev, BUSY_PIN, GPIO_OUTPUT_LOW);

    /* RESET LOW → HIGH (100us low, 3.5ms high) */
    gpio_pin_set(gpio1_dev, RESET_PIN, 0);
    k_sleep(K_USEC(100));
    gpio_pin_set(gpio1_dev, RESET_PIN, 1);
    k_sleep(K_MSEC(5));  /* LR2021 需要稍长等待 */

    /* BUSY 恢复输入 */
    gpio_pin_configure(gpio1_dev, BUSY_PIN, GPIO_INPUT);
    k_sleep(K_MSEC(100));

    return 0;
}

/* ========== 检测 LR2021 ========== */
static int detect_lr2021(void)
{
    lr20xx_system_version_t version;
    lr20xx_status_t st;

    LOG_INF("Resetting LR2021...");
    if (lr20xx_hard_reset() != 0) {
        LOG_ERR("Reset failed");
        return -1;
    }

    k_sleep(K_MSEC(200));

    /* 读取芯片版本 (不需要 bootloader 步骤, LR2021 直接进入 transceiver 模式) */
    st = lr20xx_system_get_version(&lr20xx_ctx, &version);
    if (st != LR20XX_STATUS_OK) {
        LOG_ERR("Failed to get chip version");
        return -1;
    }

    /* 检查版本是否全零 (通信失败) */
    if (version.major == 0 && version.minor == 0) {
        LOG_ERR("Communication failed: all version fields are zero");
        return -1;
    }

    LOG_INF("LR2021 detected: major=0x%02X minor=0x%02X", version.major, version.minor);

    if (version.major == LR2021_VERSION_MAJOR && version.minor == LR2021_VERSION_MINOR) {
        LOG_INF("Chip version OK (LR2021)");
    } else {
        LOG_WRN("Unexpected version: expected 0x%02X.0x%02X",
                LR2021_VERSION_MAJOR, LR2021_VERSION_MINOR);
        /* 继续运行，不阻止使用 */
    }

    g_chip_ok = true;
    return 0;
}

/* ========== 收发器模式射频初始化 ========== */
static int radio_init(void)
{
    lr20xx_status_t st;
    lr20xx_system_errors_t errors;

    if (!g_chip_ok) {
        LOG_WRN("Skip radio init - chip not ready");
        return 0;
    }

    /* 设置稳压器为 DCDC */
    lr20xx_system_set_reg_mode(&lr20xx_ctx, LR20XX_SYSTEM_REG_MODE_DCDC);

    /* 配置外置 TCXO (32MHz, 3.3V) — LR2021 模组需要 VTXO 3.3V
     * start_delay: 500 RTC steps ≈ 15ms (TCXO 稳定时间) */
    lr20xx_system_set_standby_mode(&lr20xx_ctx, LR20XX_SYSTEM_STANDBY_MODE_RC);
    lr20xx_system_set_tcxo_mode(&lr20xx_ctx, LR20XX_SYSTEM_TCXO_CTRL_3_3V, 0x01F4);

    /* 配置 LF 时钟 (内部 RC) */
    lr20xx_system_cfg_lfclk(&lr20xx_ctx, LR20XX_SYSTEM_LFCLK_RC);

    /* 校准 (所有可用模块) */
    st = lr20xx_system_calibrate(&lr20xx_ctx,
        LR20XX_SYSTEM_CALIB_LF_RC_MASK |
        LR20XX_SYSTEM_CALIB_HF_RC_MASK |
        LR20XX_SYSTEM_CALIB_PLL_MASK |
        LR20XX_SYSTEM_CALIB_AAF_MASK |
        LR20XX_SYSTEM_CALIB_MU_MASK);
    if (st != LR20XX_STATUS_OK) {
        LOG_WRN("Calibration reported error");
    }
    k_sleep(K_MSEC(10));

    /* 清除校准可能产生的错误 */
    lr20xx_system_clear_errors(&lr20xx_ctx);

    /* 前端校准: Sub-GHz (868MHz) + 2.4GHz */
    {
        uint16_t fe_cal[2];
        fe_cal[0] = 0x0000 | (uint16_t)((868000000UL + 3999999UL) / 4000000UL);  /* LF: 868MHz */
        fe_cal[1] = 0x8000 | (uint16_t)((2450000000UL + 3999999UL) / 4000000UL); /* HF: 2.45GHz */
        lr20xx_radio_common_calibrate_front_end(&lr20xx_ctx, fe_cal, 2);
    }

    /* LR2021 模组无外部 RF 开关，射频直连 2.4G 和 Sub-G 引脚 */
    /* 设置 DIO9 为 IRQ 输出 */
    lr20xx_system_set_dio_function(&lr20xx_ctx, LR20XX_SYSTEM_DIO_9,
        LR20XX_SYSTEM_DIO_FUNC_IRQ, LR20XX_SYSTEM_DIO_DRIVE_NONE);

    /* 待机模式 XOSC (TCXO 已配置) */
    lr20xx_system_set_standby_mode(&lr20xx_ctx, LR20XX_SYSTEM_STANDBY_MODE_XOSC);
    k_sleep(K_MSEC(1));

    /* 清除所有 IRQ */
    lr20xx_system_clear_irq_status(&lr20xx_ctx, LR20XX_SYSTEM_IRQ_ALL_MASK);

    /* 检查是否有错误 */
    lr20xx_system_get_errors(&lr20xx_ctx, &errors);
    if (errors != 0) {
        LOG_WRN("Radio init completed with errors: 0x%04X", errors);
    } else {
        LOG_INF("Radio initialized successfully");
    }

    return 0;
}

/* ========== 复位 LR2021 并重新初始化射频 (AT+RESET) ========== */
int lr20xx_reset_chip(void)
{
    lr20xx_system_errors_t errors;

    if (lr20xx_hard_reset() != 0) {
        LOG_ERR("Reset failed");
        return -1;
    }

    k_sleep(K_MSEC(200));

    lr20xx_system_set_reg_mode(&lr20xx_ctx, LR20XX_SYSTEM_REG_MODE_DCDC);

    lr20xx_system_set_standby_mode(&lr20xx_ctx, LR20XX_SYSTEM_STANDBY_MODE_RC);
    lr20xx_system_set_tcxo_mode(&lr20xx_ctx, LR20XX_SYSTEM_TCXO_CTRL_3_3V, 0x01F4);
    lr20xx_system_cfg_lfclk(&lr20xx_ctx, LR20XX_SYSTEM_LFCLK_RC);

    lr20xx_system_calibrate(&lr20xx_ctx,
        LR20XX_SYSTEM_CALIB_LF_RC_MASK |
        LR20XX_SYSTEM_CALIB_HF_RC_MASK |
        LR20XX_SYSTEM_CALIB_PLL_MASK |
        LR20XX_SYSTEM_CALIB_AAF_MASK |
        LR20XX_SYSTEM_CALIB_MU_MASK);
    k_sleep(K_MSEC(10));
    lr20xx_system_clear_errors(&lr20xx_ctx);

    /* 前端校准: Sub-GHz (868MHz) + 2.4GHz */
    {
        uint16_t fe_cal[2];
        fe_cal[0] = 0x0000 | (uint16_t)((868000000UL + 3999999UL) / 4000000UL);  /* LF: 868MHz */
        fe_cal[1] = 0x8000 | (uint16_t)((2450000000UL + 3999999UL) / 4000000UL); /* HF: 2.45GHz */
        lr20xx_radio_common_calibrate_front_end(&lr20xx_ctx, fe_cal, 2);
    }

    /* LR2021 模组无外部 RF 开关，直连天线 */
    lr20xx_system_set_dio_function(&lr20xx_ctx, LR20XX_SYSTEM_DIO_9,
        LR20XX_SYSTEM_DIO_FUNC_IRQ, LR20XX_SYSTEM_DIO_DRIVE_NONE);

    lr20xx_system_set_standby_mode(&lr20xx_ctx, LR20XX_SYSTEM_STANDBY_MODE_XOSC);
    k_sleep(K_MSEC(1));

    lr20xx_system_clear_irq_status(&lr20xx_ctx, LR20XX_SYSTEM_IRQ_ALL_MASK);

    lr20xx_system_get_errors(&lr20xx_ctx, &errors);
    if (errors != 0) {
        LOG_WRN("Reset completed with errors: 0x%04X", errors);
    } else {
        LOG_INF("LR2021 reset done");
    }

    return 0;
}

/* ========== 芯片状态查询 ========== */
bool lr20xx_is_chip_ok(void)
{
    return g_chip_ok;
}

/* ========== 主函数 ========== */
int main(void)
{
    /* 初始化 LED (active-low: 0=亮, 1=灭) */
    gpio2_dev = DEVICE_DT_GET(GPIO2_NODE);
    if (!device_is_ready(gpio2_dev)) {
        LOG_ERR("GPIO2 not ready");
        return 0;
    }
    gpio_pin_set(gpio2_dev, LED_PIN, 1);  /* 初始灭 */

    /* 初始化 LR2021 硬件 SPI */
    if (lr20xx_init() != 0) {
        LOG_ERR("Hardware initialization failed");
        gpio_pin_set(gpio2_dev, LED_PIN, 0);
        return 0;
    }

    /* 检测 LR2021 */
    if (detect_lr2021() != 0) {
        LOG_ERR("LR2021 NOT DETECTED!");
        gpio_pin_set(gpio2_dev, LED_PIN, 0);
        return 0;
    }

    gpio_pin_set(gpio2_dev, LED_PIN, 1);  /* 成功灭灯 */

    /* 初始化收发器模式射频 */
    if (radio_init() != 0) {
        LOG_ERR("Radio init failed");
        gpio_pin_set(gpio2_dev, LED_PIN, 0);
        /* 不退出，仍进入 AT 循环 */
    }

    /* 初始化 AT 命令系统 */
    if (at_cmd_init(&lr20xx_ctx) != 0) {
        LOG_ERR("AT command init failed");
        gpio_pin_set(gpio2_dev, LED_PIN, 0);
        return 0;
    }

    /* 进入 AT 命令循环 (永不返回) */
    at_cmd_loop();

    return 0;
}
