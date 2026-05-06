#ifndef AT_CMD_H
#define AT_CMD_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

#define AT_CMD_MAX_LEN  128
#define AT_RSP_MAX_LEN  256

/*
 * PA selection for LR20xx:
 *   0 = LF (Low-Frequency PA, Sub-GHz)
 *   1 = HF (High-Frequency PA, 2.4GHz)
 */
typedef struct {
    uint32_t freq_hz;
    int8_t   power_dbm;
    uint8_t  sf;
    uint16_t bw_khz;
    uint8_t  cr;
    bool     rx_boost;
    uint8_t  pa_sel;          /* 0=LF, 1=HF */
    uint8_t  pa_lf_duty_cycle;
    uint8_t  pa_lf_slices;
    uint8_t  pa_hf_duty_cycle;
    bool     cw_mode;
    uint16_t nb_frame;
    int8_t   pa_real_power;
    uint8_t  trsw_mode;       /* 0=TX, 1=RX */
    bool     is_running;
} at_radio_state_t;

int at_cmd_init(const void *lr20xx_ctx);
void at_cmd_loop(void);
int lr20xx_reset_chip(void);
bool lr20xx_is_chip_ok(void);

#ifdef __cplusplus
}
#endif

#endif /* AT_CMD_H */
