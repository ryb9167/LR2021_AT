/*
 * LR20XX Hardware Abstraction Layer (HAL)
 *
 * Custom platform-specific override for LR2021 on XIAO nRF54L15.
 * Provides the context structure and HAL function declarations
 * expected by the Semtech LR20xx driver.
 */

#ifndef LR20XX_HAL_H
#define LR20XX_HAL_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

#define LR20XX_NOP ( 0x00 )

typedef enum lr20xx_hal_status_e
{
    LR20XX_HAL_STATUS_OK    = 0,
    LR20XX_HAL_STATUS_ERROR = 3,
} lr20xx_hal_status_t;

/*!
 * @brief LR20XX context structure (platform-specific)
 *
 * Holds all SPI and GPIO handles for the nRF54L15 + LR2021 connection.
 */
typedef struct lr20xx_context_s
{
    const void* spi_dev;
    void*       spi_cfg;          /* writable for dynamic speed */

    const void* cs_dev;
    uint8_t     cs_pin;
    const void* reset_dev;
    uint8_t     reset_pin;
    const void* busy_dev;
    uint8_t     busy_pin;
    const void* irq_dev;
    uint8_t     irq_pin;
} lr20xx_context_t;

lr20xx_hal_status_t lr20xx_hal_wait_on_busy(const lr20xx_context_t* ctx, uint32_t max_loops);

lr20xx_hal_status_t lr20xx_hal_write( const void* context, const uint8_t* command, const uint16_t command_length,
                                      const uint8_t* data, const uint16_t data_length );

lr20xx_hal_status_t lr20xx_hal_read( const void* context, const uint8_t* command, const uint16_t command_length,
                                     uint8_t* data, const uint16_t data_length );

lr20xx_hal_status_t lr20xx_hal_direct_read( const void* context, uint8_t* data, const uint16_t data_length );

lr20xx_hal_status_t lr20xx_hal_reset( const void* context );

lr20xx_hal_status_t lr20xx_hal_wakeup( const void* context );

lr20xx_hal_status_t lr20xx_hal_direct_read_fifo( const void* context, const uint8_t* command,
                                                 const uint16_t command_length, uint8_t* data,
                                                 const uint16_t data_length );

#ifdef __cplusplus
}
#endif

#endif  // LR20XX_HAL_H
