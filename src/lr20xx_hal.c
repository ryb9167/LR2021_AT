/*
 * LR20xx 硬件抽象层 (HAL)
 *
 * XIAO nRF54L15 + LR2021
 * 硬件 SPI (spi00) + 手动 CS
 *
 * 引脚定义 (与 lr1121_AT 一致):
 *   SCK   = P2.01
 *   MISO  = P2.04
 *   MOSI  = P2.02
 *   CS    = P1.07
 *   RESET = P1.06
 *   BUSY  = P1.05
 *   INT   = P1.04
 */

#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/spi.h>
#include <string.h>

#include "lr20xx_hal.h"
#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(lr20xx_hal, CONFIG_LOG_DEFAULT_LEVEL);

/* 超时参数 */
#define SEMTECH_BUSY_POLL_US              10
#define SEMTECH_MAX_BUSY_LOOPS            40000   /* 400ms */
#define SEMTECH_BOOTLOADER_MAX_BUSY_LOOPS 400000  /* 4s */

#define GPIO_DEV(field) ((const struct device *)(ctx->field))

/* ========== BUSY 等待 ========== */

lr20xx_hal_status_t lr20xx_hal_wait_on_busy(const lr20xx_context_t *ctx, uint32_t max_loops)
{
    uint32_t cnt = 0;
    while (cnt++ < max_loops) {
        if (gpio_pin_get(GPIO_DEV(busy_dev), ctx->busy_pin) == 0) {
            return LR20XX_HAL_STATUS_OK;
        }
        k_sleep(K_USEC(SEMTECH_BUSY_POLL_US));
    }
    LOG_WRN("BUSY wait timeout (loops: %u)", max_loops);
    return LR20XX_HAL_STATUS_ERROR;
}

static uint32_t lr20xx_get_busy_timeout(const uint8_t *command)
{
    if (command != NULL && command[0] == 0x80) {
        return SEMTECH_BOOTLOADER_MAX_BUSY_LOOPS;
    }
    return SEMTECH_MAX_BUSY_LOOPS;
}

/* ========== SPI 接口 (硬SPI) ========== */

#define SPI_DEV(ctx) ((const struct device *)(ctx->spi_dev))
#define SPI_CFG(ctx) ((const struct spi_config *)(ctx->spi_cfg))

lr20xx_hal_status_t lr20xx_hal_write(const void *context, const uint8_t *command,
                                      const uint16_t command_length, const uint8_t *data,
                                      const uint16_t data_length)
{
    const lr20xx_context_t *ctx = (const lr20xx_context_t *)context;

    if (lr20xx_hal_wait_on_busy(ctx, lr20xx_get_busy_timeout(command)) != LR20XX_HAL_STATUS_OK) {
        return LR20XX_HAL_STATUS_ERROR;
    }

    uint16_t total_len = command_length + data_length;
    uint8_t tx_buf[520];
    if (total_len > sizeof(tx_buf)) {
        return LR20XX_HAL_STATUS_ERROR;
    }
    memcpy(tx_buf, command, command_length);
    if (data && data_length > 0) {
        memcpy(tx_buf + command_length, data, data_length);
    }

    const struct spi_buf buf = { .buf = tx_buf, .len = total_len };
    const struct spi_buf_set tx = { .buffers = &buf, .count = 1 };

    gpio_pin_set(GPIO_DEV(cs_dev), ctx->cs_pin, 0);
    int err = spi_write(SPI_DEV(ctx), SPI_CFG(ctx), &tx);
    gpio_pin_set(GPIO_DEV(cs_dev), ctx->cs_pin, 1);

    if (err < 0) {
        LOG_ERR("SPI write failed: %d", err);
        return LR20XX_HAL_STATUS_ERROR;
    }
    return LR20XX_HAL_STATUS_OK;
}

lr20xx_hal_status_t lr20xx_hal_read(const void *context, const uint8_t *command,
                                     const uint16_t command_length, uint8_t *data,
                                     const uint16_t data_length)
{
    const lr20xx_context_t *ctx = (const lr20xx_context_t *)context;

    if (lr20xx_hal_wait_on_busy(ctx, lr20xx_get_busy_timeout(command)) != LR20XX_HAL_STATUS_OK) {
        return LR20XX_HAL_STATUS_ERROR;
    }

    /* 阶段1: 发送命令 */
    uint8_t dummy_rx[8] = {0};
    uint16_t cmd_len = (command_length <= sizeof(dummy_rx)) ? command_length : sizeof(dummy_rx);
    const struct spi_buf tx_buf = { .buf = (void *)command, .len = cmd_len };
    const struct spi_buf rx_buf = { .buf = dummy_rx, .len = cmd_len };
    const struct spi_buf_set tx = { .buffers = &tx_buf, .count = 1 };
    const struct spi_buf_set rx = { .buffers = &rx_buf, .count = 1 };

    gpio_pin_set(GPIO_DEV(cs_dev), ctx->cs_pin, 0);
    int err = spi_transceive(SPI_DEV(ctx), SPI_CFG(ctx), &tx, &rx);
    gpio_pin_set(GPIO_DEV(cs_dev), ctx->cs_pin, 1);
    if (err < 0) {
        LOG_ERR("SPI cmd failed: %d", err);
        return LR20XX_HAL_STATUS_ERROR;
    }

    /* 阶段2: 等待芯片处理 */
    if (lr20xx_hal_wait_on_busy(ctx, lr20xx_get_busy_timeout(command)) != LR20XX_HAL_STATUS_OK) {
        return LR20XX_HAL_STATUS_ERROR;
    }

    /* 阶段3: NOP + 读数据 (LR20xx 需要2字节 dummy 前缀) */
    uint16_t total_len = 2 + data_length;
    uint8_t tx_dummy[520];
    uint8_t rx_buffer[520];
    if (total_len > sizeof(rx_buffer)) {
        return LR20XX_HAL_STATUS_ERROR;
    }
    memset(tx_dummy, LR20XX_NOP, total_len);
    memset(rx_buffer, 0, total_len);

    const struct spi_buf tx2 = { .buf = tx_dummy, .len = total_len };
    const struct spi_buf rx2 = { .buf = rx_buffer, .len = total_len };
    const struct spi_buf_set tx2s = { .buffers = &tx2, .count = 1 };
    const struct spi_buf_set rx2s = { .buffers = &rx2, .count = 1 };

    gpio_pin_set(GPIO_DEV(cs_dev), ctx->cs_pin, 0);
    err = spi_transceive(SPI_DEV(ctx), SPI_CFG(ctx), &tx2s, &rx2s);
    gpio_pin_set(GPIO_DEV(cs_dev), ctx->cs_pin, 1);
    if (err < 0) {
        LOG_ERR("SPI read failed: %d", err);
        return LR20XX_HAL_STATUS_ERROR;
    }

    if (data && data_length > 0) {
        /* LR20xx 返回: status(1) + irq(1) + data(N) */
        memcpy(data, rx_buffer + 2, data_length);
    }
    return LR20XX_HAL_STATUS_OK;
}

lr20xx_hal_status_t lr20xx_hal_direct_read(const void *context, uint8_t *data,
                                            const uint16_t data_length)
{
    const lr20xx_context_t *ctx = (const lr20xx_context_t *)context;

    if (lr20xx_hal_wait_on_busy(ctx, SEMTECH_MAX_BUSY_LOOPS) != LR20XX_HAL_STATUS_OK) {
        return LR20XX_HAL_STATUS_ERROR;
    }

    uint8_t tx_dummy[520];
    if (data_length > sizeof(tx_dummy)) {
        return LR20XX_HAL_STATUS_ERROR;
    }
    memset(tx_dummy, LR20XX_NOP, data_length);

    const struct spi_buf tx = { .buf = tx_dummy, .len = data_length };
    const struct spi_buf rx = { .buf = data, .len = data_length };
    const struct spi_buf_set txs = { .buffers = &tx, .count = 1 };
    const struct spi_buf_set rxs = { .buffers = &rx, .count = 1 };

    gpio_pin_set(GPIO_DEV(cs_dev), ctx->cs_pin, 0);
    int err = spi_transceive(SPI_DEV(ctx), SPI_CFG(ctx), &txs, &rxs);
    gpio_pin_set(GPIO_DEV(cs_dev), ctx->cs_pin, 1);
    if (err < 0) {
        LOG_ERR("SPI direct read failed: %d", err);
        return LR20XX_HAL_STATUS_ERROR;
    }
    return LR20XX_HAL_STATUS_OK;
}

lr20xx_hal_status_t lr20xx_hal_direct_read_fifo(const void *context, const uint8_t *command,
                                                 const uint16_t command_length, uint8_t *data,
                                                 const uint16_t data_length)
{
    const lr20xx_context_t *ctx = (const lr20xx_context_t *)context;

    if (lr20xx_hal_wait_on_busy(ctx, lr20xx_get_busy_timeout(command)) != LR20XX_HAL_STATUS_OK) {
        return LR20XX_HAL_STATUS_ERROR;
    }

    uint16_t total_len = command_length + data_length;
    uint8_t tx_buffer[520];
    uint8_t rx_buffer[520];
    if (total_len > sizeof(tx_buffer)) {
        return LR20XX_HAL_STATUS_ERROR;
    }
    memcpy(tx_buffer, command, command_length);
    memset(tx_buffer + command_length, 0, data_length);

    const struct spi_buf tx_b = { .buf = tx_buffer, .len = total_len };
    const struct spi_buf rx_b = { .buf = rx_buffer, .len = total_len };
    const struct spi_buf_set txs = { .buffers = &tx_b, .count = 1 };
    const struct spi_buf_set rxs = { .buffers = &rx_b, .count = 1 };

    gpio_pin_set(GPIO_DEV(cs_dev), ctx->cs_pin, 0);
    int err = spi_transceive(SPI_DEV(ctx), SPI_CFG(ctx), &txs, &rxs);
    gpio_pin_set(GPIO_DEV(cs_dev), ctx->cs_pin, 1);
    if (err < 0) {
        LOG_ERR("SPI FIFO read failed: %d", err);
        return LR20XX_HAL_STATUS_ERROR;
    }

    if (data && data_length > 0) {
        memcpy(data, rx_buffer + command_length, data_length);
    }
    return LR20XX_HAL_STATUS_OK;
}

/* ========== 通用操作 ========== */

lr20xx_hal_status_t lr20xx_hal_reset(const void *context)
{
    const lr20xx_context_t *ctx = (const lr20xx_context_t *)context;

    gpio_pin_set(GPIO_DEV(reset_dev), ctx->reset_pin, 0);
    k_sleep(K_MSEC(1));
    gpio_pin_set(GPIO_DEV(reset_dev), ctx->reset_pin, 1);

    return LR20XX_HAL_STATUS_OK;
}

lr20xx_hal_status_t lr20xx_hal_wakeup(const void *context)
{
    const lr20xx_context_t *ctx = (const lr20xx_context_t *)context;

    gpio_pin_set(GPIO_DEV(cs_dev), ctx->cs_pin, 0);
    k_sleep(K_MSEC(10));
    gpio_pin_set(GPIO_DEV(cs_dev), ctx->cs_pin, 1);

    return LR20XX_HAL_STATUS_OK;
}
