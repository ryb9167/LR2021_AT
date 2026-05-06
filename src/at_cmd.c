/*
 * AT 命令处理器 - LR2021
 *
 * 支持的命令：
 *   AT                      - 测试通信
 *   AT+FREQ[=hz]            - 查询/设置射频频率 (Hz)
 *   AT+POWER[=dbm]          - 查询/设置发射功率 (dBm)
 *   AT+SF[=5..12]           - 查询/设置扩频因子
 *   AT+BW[=khz]             - 查询/设置带宽 (kHz)
 *   AT+CR[=0..7]            - 查询/设置编码率
 *   AT+TRSW[=0/1]           - TX/RX模式 (0=发射, 1=接收)
 *   AT+CWSW[=0/1]           - 连续波模式开关
 *   AT+NBFRAME[=n]          - 查询/设置帧数
 *   AT+RXBOOST[=0/1]        - 接收增益模式
 *   AT+PA_SEL[=0/1]         - PA选择 (0=LF Sub-GHz, 1=HF 2.4GHz)
 *   AT+PA_LF_DC[=0..7]      - LF PA占空比
 *   AT+PA_LF_SLICES[=0..7]  - LF PA切片数
 *   AT+PA_HF_DC[=0..31]     - HF PA占空比
 *   AT+DO5..11=0/1          - DIO GPIO输出
 *   AT+STATUS               - 查询芯片状态(模式/IRQ/电压/温度)
 *   AT+HELP                 - 显示帮助和状态
 *   AT+RESET                - 复位LR2021芯片
 *   AT+SLEEP=0/1            - 进入睡眠模式
 *   AT+START                - 应用配置并启动收发
 */

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#if AT_UART_SEL == 0
#include <zephyr/console/console.h>
#include <zephyr/sys/ring_buffer.h>
#else
#include <zephyr/drivers/uart.h>
#endif
#include <string.h>
#include <stdlib.h>
#include <ctype.h>

#include "at_cmd.h"
#include "lr20xx_hal.h"
#include "lr20xx_system.h"
#include "lr20xx_radio_common.h"
#include "lr20xx_radio_lora.h"
#include "lr20xx_radio_fifo.h"

LOG_MODULE_REGISTER(at_cmd, CONFIG_LOG_DEFAULT_LEVEL);

#ifndef AT_UART_SEL
#define AT_UART_SEL 0
#endif

/* 全局 LR2021 上下文和射频状态 */
static const void *g_ctx;
static at_radio_state_t g_state;
extern struct k_sem g_irq_sem;

#if AT_UART_SEL == 1
static const struct device *at_uart_dev;
#endif

#if AT_UART_SEL == 0
#define RX_RING_BUF_SIZE 128
static uint8_t rx_ring_data[RX_RING_BUF_SIZE];
static struct ring_buf rx_ring;

static K_THREAD_STACK_DEFINE(rx_thread_stack, 512);
static struct k_thread rx_thread;

static void rx_thread_fn(void *a, void *b, void *c)
{
    ARG_UNUSED(a); ARG_UNUSED(b); ARG_UNUSED(c);
    while (1) {
        int ch = console_getchar();
        if (ch >= 0) {
            uint8_t byte = (uint8_t)ch;
            ring_buf_put(&rx_ring, &byte, 1);
        }
    }
}
#endif

/* ========== 串口收发 ========== */

static void uart_tx_char(char c)
{
#if AT_UART_SEL == 0
    console_putchar(c);
#else
    uart_poll_out(at_uart_dev, c);
#endif
}

static void uart_tx_str(const char *s)
{
    while (*s) {
        uart_tx_char(*s++);
    }
}

static int uart_rx_char(void)
{
#if AT_UART_SEL == 0
    uint8_t c;
    int ret = ring_buf_get(&rx_ring, &c, 1);
    return (ret > 0) ? (int)c : -1;
#else
    unsigned char c;
    int ret = uart_poll_in(at_uart_dev, &c);
    return (ret == 0) ? (int)c : -1;
#endif
}

/* ========== 输出辅助函数 ========== */

static void at_ok(void)        { uart_tx_str("OK\r\n"); }
static void at_error(void)     { uart_tx_str("ERROR\r\n"); }

static void at_error_msg(const char *msg)
{
    uart_tx_str("+ERR:");
    uart_tx_str(msg);
    uart_tx_str("\r\n");
}

static void at_print_param(const char *name, int32_t value)
{
    char buf[64];
    snprintf(buf, sizeof(buf), "+%s:%d\r\n", name, value);
    uart_tx_str(buf);
}

static void at_print_param_u(const char *name, uint32_t value)
{
    char buf[64];
    snprintf(buf, sizeof(buf), "+%s:%u\r\n", name, value);
    uart_tx_str(buf);
}

static bool at_parse_int(const char *str, int32_t *out)
{
    if (str == NULL || *str == '\0') return false;
    char *end;
    long v = strtol(str, &end, 10);
    if (*end != '\0') return false;
    *out = (int32_t)v;
    return true;
}

static bool at_parse_uint(const char *str, uint32_t *out)
{
    if (str == NULL || *str == '\0') return false;
    if (*str == '-') return false;
    char *end;
    unsigned long v = strtoul(str, &end, 10);
    if (*end != '\0') return false;
    *out = (uint32_t)v;
    return true;
}

static int at_stricmp(const char *a, const char *b)
{
    while (*a && *b) {
        int d = tolower((unsigned char)*a) - tolower((unsigned char)*b);
        if (d) return d;
        a++; b++;
    }
    return tolower((unsigned char)*a) - tolower((unsigned char)*b);
}

/* ========== 将射频配置应用到 LR2021 ========== */

static int lr20xx_khz_to_bw_enum(uint16_t bw_khz)
{
    switch (bw_khz) {
    case 31:  return LR20XX_RADIO_LORA_BW_31;
    case 41:  return LR20XX_RADIO_LORA_BW_41;
    case 62:  return LR20XX_RADIO_LORA_BW_62;
    case 83:  return LR20XX_RADIO_LORA_BW_83;
    case 101: return LR20XX_RADIO_LORA_BW_101;
    case 125: return LR20XX_RADIO_LORA_BW_125;
    case 203: return LR20XX_RADIO_LORA_BW_203;
    case 250: return LR20XX_RADIO_LORA_BW_250;
    case 406: return LR20XX_RADIO_LORA_BW_406;
    case 500: return LR20XX_RADIO_LORA_BW_500;
    case 812: return LR20XX_RADIO_LORA_BW_812;
    case 1000: return LR20XX_RADIO_LORA_BW_1000;
    default:  return -1;
    }
}

static int apply_lora_config(void)
{
    lr20xx_status_t st;

    /* ===== 设置频率 ===== */
    st = lr20xx_radio_common_set_rf_freq(g_ctx, g_state.freq_hz);
    if (st != LR20XX_STATUS_OK) return -1;

    /* ===== 设置 PA 配置 =====
     * LR20xx PA: LF(Sub-GHz) / HF(2.4GHz)
     * LF: duty_cycle + slices; HF: only duty_cycle
     */
    lr20xx_radio_common_pa_cfg_t pa_cfg = {
        .pa_sel          = (lr20xx_radio_common_pa_selection_t)g_state.pa_sel,
        .pa_lf_mode      = LR20XX_RADIO_COMMON_PA_LF_MODE_FSM,
        .pa_lf_duty_cycle = g_state.pa_lf_duty_cycle,
        .pa_lf_slices    = g_state.pa_lf_slices,
        .pa_hf_duty_cycle = g_state.pa_hf_duty_cycle,
    };
    st = lr20xx_radio_common_set_pa_cfg(g_ctx, &pa_cfg);
    if (st != LR20XX_STATUS_OK) return -1;

    /* ===== 设置发射功率 (0.5dBm步进) ===== */
    int8_t power_half_dbm = g_state.power_dbm * 2;
    st = lr20xx_radio_common_set_tx_params(g_ctx, power_half_dbm, LR20XX_RADIO_COMMON_RAMP_48_US);
    if (st != LR20XX_STATUS_OK) return -1;

    /* ===== 设置包类型为 LoRa ===== */
    st = lr20xx_radio_common_set_pkt_type(g_ctx, LR20XX_RADIO_COMMON_PKT_TYPE_LORA);
    if (st != LR20XX_STATUS_OK) return -1;

    /* ===== 设置 LoRa 调制参数 ===== */
    int bw_enum = lr20xx_khz_to_bw_enum(g_state.bw_khz);
    if (bw_enum < 0) return -1;

    lr20xx_radio_lora_mod_params_t mod_params = {
        .sf  = (lr20xx_radio_lora_sf_t)g_state.sf,
        .bw  = (lr20xx_radio_lora_bw_t)bw_enum,
        .cr  = (lr20xx_radio_lora_cr_t)g_state.cr,
        .ppm = LR20XX_RADIO_LORA_NO_PPM,
    };
    st = lr20xx_radio_lora_set_modulation_params(g_ctx, &mod_params);
    if (st != LR20XX_STATUS_OK) return -1;

    /* ===== 设置 LoRa 包参数 ===== */
    lr20xx_radio_lora_pkt_params_t pkt_params = {
        .preamble_len_in_symb = 8,
        .pkt_mode   = LR20XX_RADIO_LORA_PKT_EXPLICIT,
        .pld_len_in_bytes = 32,
        .crc        = LR20XX_RADIO_LORA_CRC_ENABLED,
        .iq         = LR20XX_RADIO_LORA_IQ_STANDARD,
    };
    st = lr20xx_radio_lora_set_packet_params(g_ctx, &pkt_params);
    if (st != LR20XX_STATUS_OK) return -1;

    /* ===== 接收路径配置 (boost mode, 根据 PA_SEL 选择 LF/HF) ===== */
    lr20xx_radio_common_set_rx_path(g_ctx,
        g_state.pa_sel == 0 ? LR20XX_RADIO_COMMON_RX_PATH_LF : LR20XX_RADIO_COMMON_RX_PATH_HF,
        g_state.rx_boost ? LR20XX_RADIO_COMMON_RX_PATH_BOOST_MODE_1
                         : LR20XX_RADIO_COMMON_RX_PATH_BOOST_MODE_NONE);

    /* ===== 设置 Syncword (私有网络 0x12) ===== */
    lr20xx_radio_lora_set_syncword(g_ctx, LR20XX_RADIO_LORA_SYNCWORD_LORAWAN_PRIVATE_NETWORK);

    /* ===== TX/RX 完成后回退到 STBY_RC ===== */
    lr20xx_radio_common_set_rx_tx_fallback_mode(g_ctx, LR20XX_RADIO_FALLBACK_STDBY_RC);

    return 0;
}

/* ========== 前向声明 ========== */
static void at_print_help(void);
static void at_print_status(void);

/* ========== AT 命令分发 ========== */
static void at_dispatch(char *line)
{
    if (strlen(line) < 2 || line[0] != 'A' || line[1] != 'T') {
        at_error();
        return;
    }
    line += 2;

    if (*line == '\0') { at_ok(); return; }
    if (*line != '+')  { at_error(); return; }
    line++;

    char *eq = strchr(line, '=');
    char *qmark = strchr(line, '?');
    bool is_query = (qmark != NULL && eq == NULL);
    bool is_set   = (eq != NULL);

    char cmd[32] = {0};
    int name_len = 0;
    if (is_set)      name_len = eq - line;
    else if (is_query) name_len = qmark - line;
    else                name_len = strlen(line);
    if (name_len >= (int)sizeof(cmd)) name_len = sizeof(cmd) - 1;
    memcpy(cmd, line, name_len);

    /* 运行状态锁: START 后只允许 HELP 和 RESET */
    if (g_state.is_running) {
        if (at_stricmp(cmd, "HELP") != 0 && at_stricmp(cmd, "RESET") != 0) {
            at_error_msg("running, only AT+HELP / AT+RESET allowed");
            return;
        }
    }

    char *val_str = is_set ? (eq + 1) : NULL;
    int32_t val = 0;
    if (is_set) {
        if (!at_parse_int(val_str, &val)) {
            at_error_msg("invalid number");
            return;
        }
    }

    /* ===== FREQ ===== */
    if (at_stricmp(cmd, "FREQ") == 0) {
        if (is_query) {
            at_print_param_u("FREQ", g_state.freq_hz);
            at_ok();
        } else if (is_set) {
            uint32_t freq;
            if (!at_parse_uint(val_str, &freq) || freq < 100000000 || freq > 2500000000UL) {
                at_error_msg("FREQ: 100000000~2500000000 Hz");
                return;
            }
            g_state.freq_hz = freq;
            if (lr20xx_radio_common_set_rf_freq(g_ctx, g_state.freq_hz) == LR20XX_STATUS_OK) {
                at_print_param_u("FREQ", g_state.freq_hz);
                at_ok();
            } else at_error();
        } else at_error();
        return;
    }

    /* ===== POWER ===== */
    if (at_stricmp(cmd, "POWER") == 0) {
        if (is_query) {
            at_print_param("POWER", g_state.power_dbm);
            at_ok();
        } else if (is_set) {
            if (val < -17 || val > 22) {
                at_error_msg("POWER: -17~22 dBm");
                return;
            }
            g_state.power_dbm = (int8_t)val;
            int8_t half_dbm = g_state.power_dbm * 2;
            if (lr20xx_radio_common_set_tx_params(g_ctx, half_dbm, LR20XX_RADIO_COMMON_RAMP_48_US) == LR20XX_STATUS_OK) {
                at_print_param("POWER", g_state.power_dbm);
                at_ok();
            } else at_error();
        } else at_error();
        return;
    }

    /* ===== SF ===== */
    if (at_stricmp(cmd, "SF") == 0) {
        if (is_query) {
            at_print_param("SF", g_state.sf);
            at_ok();
        } else if (is_set) {
            if (val < 5 || val > 12) {
                at_error_msg("SF: 5~12");
                return;
            }
            g_state.sf = (uint8_t)val;
            if (apply_lora_config() == 0) {
                at_print_param("SF", g_state.sf);
                at_ok();
            } else at_error();
        } else at_error();
        return;
    }

    /* ===== BW ===== */
    if (at_stricmp(cmd, "BW") == 0) {
        if (is_query) {
            at_print_param("BW", g_state.bw_khz);
            at_ok();
        } else if (is_set) {
            switch (val) {
            case 31: case 41: case 62: case 83: case 101:
            case 125: case 203: case 250: case 406: case 500: case 812: case 1000:
                break;
            default:
                at_error_msg("BW: 31,41,62,83,101,125,203,250,406,500,812,1000 kHz");
                return;
            }
            g_state.bw_khz = (uint16_t)val;
            if (apply_lora_config() == 0) {
                at_print_param("BW", g_state.bw_khz);
                at_ok();
            } else at_error();
        } else at_error();
        return;
    }

    /* ===== CR ===== */
    if (at_stricmp(cmd, "CR") == 0) {
        if (is_query) {
            at_print_param("CR", g_state.cr);
            at_ok();
        } else if (is_set) {
            if (val < 0 || val > 7) {
                at_error_msg("CR: 0~7 (0=NoCR,1=4/5,2=4/6,3=4/7,4=4/8,5=LI4/5,6=LI4/6,7=LI4/8)");
                return;
            }
            g_state.cr = (uint8_t)val;
            if (apply_lora_config() == 0) {
                at_print_param("CR", g_state.cr);
                at_ok();
            } else at_error();
        } else at_error();
        return;
    }

    /* ===== DO<n> ===== */
    if (cmd[0] == 'D' && (cmd[1] == 'O' || cmd[1] == 'o') && strlen(cmd) > 2) {
        /* 提取 DIO 编号 */
        int dio_num;
        if (!at_parse_int(cmd + 2, &dio_num) || dio_num < 5 || dio_num > 11) {
            at_error_msg("DO: DIO5~11");
            return;
        }
        lr20xx_system_dio_t dio = (lr20xx_system_dio_t)dio_num;

        if (is_query) {
            /* AT+DO<n> 查询 — 暂不保存状态, 直接输出 ok */
            at_print_param(cmd, -1);
            at_ok();
        } else if (is_set) {
            if (val != 0 && val != 1) {
                at_error_msg("DO: 0=low, 1=high");
                return;
            }
            lr20xx_system_dio_func_t func = (val == 1)
                ? LR20XX_SYSTEM_DIO_FUNC_GPIO_HIGH
                : LR20XX_SYSTEM_DIO_FUNC_GPIO_LOW;
            lr20xx_system_set_dio_function(g_ctx, dio, func, LR20XX_SYSTEM_DIO_DRIVE_NONE);
            uart_tx_str("+");
            uart_tx_str(cmd);
            uart_tx_str(":");
            uart_tx_str(val == 1 ? "HIGH" : "LOW");
            uart_tx_str("\r\n");
            at_ok();
        } else at_error();
        return;
    }

    /* ===== TRSW ===== */
    if (at_stricmp(cmd, "TRSW") == 0) {
        if (is_query) {
            at_print_param("TRSW", g_state.trsw_mode);
            at_ok();
        } else if (is_set) {
            if (val != 0 && val != 1) {
                at_error_msg("TRSW: 0=TX, 1=RX");
                return;
            }
            g_state.trsw_mode = (uint8_t)val;
            at_print_param("TRSW", g_state.trsw_mode);
            at_ok();
        } else at_error_msg("use AT+TRSW=0 (TX) or AT+TRSW=1 (RX)");
        return;
    }

    /* ===== CWSW ===== */
    if (at_stricmp(cmd, "CWSW") == 0) {
        if (is_query) {
            at_print_param("CWSW", g_state.cw_mode ? 1 : 0);
            at_ok();
        } else if (is_set) {
            if (val != 0 && val != 1) {
                at_error_msg("CWSW: 0=off, 1=on");
                return;
            }
            g_state.cw_mode = (val != 0);
            at_print_param("CWSW", g_state.cw_mode ? 1 : 0);
            at_ok();
        } else at_error_msg("use AT+CWSW=0 (off) or AT+CWSW=1 (on)");
        return;
    }

    /* ===== NBFRAME ===== */
    if (at_stricmp(cmd, "NBFRAME") == 0) {
        if (is_query) {
            at_print_param("NBFRAME", g_state.nb_frame);
            at_ok();
        } else if (is_set) {
            if (val < 1 || val > 65535) {
                at_error_msg("NBFRAME: 1~65535");
                return;
            }
            g_state.nb_frame = (uint16_t)val;
            at_print_param("NBFRAME", g_state.nb_frame);
            at_ok();
        } else at_error();
        return;
    }

    /* ===== RXBOOST ===== */
    if (at_stricmp(cmd, "RXBOOST") == 0) {
        if (is_query) {
            at_print_param("RXBOOST", g_state.rx_boost ? 1 : 0);
            at_ok();
        } else if (is_set) {
            if (val != 0 && val != 1) {
                at_error_msg("RXBOOST: 0=off, 1=on");
                return;
            }
            g_state.rx_boost = (val != 0);
            lr20xx_radio_common_set_rx_path(g_ctx,
                g_state.pa_sel == 0 ? LR20XX_RADIO_COMMON_RX_PATH_LF : LR20XX_RADIO_COMMON_RX_PATH_HF,
                g_state.rx_boost ? LR20XX_RADIO_COMMON_RX_PATH_BOOST_MODE_1
                                 : LR20XX_RADIO_COMMON_RX_PATH_BOOST_MODE_NONE);
            at_print_param("RXBOOST", g_state.rx_boost ? 1 : 0);
            at_ok();
        } else at_error();
        return;
    }

    /* ===== PA_SEL (0=LF, 1=HF) ===== */
    if (at_stricmp(cmd, "PA_SEL") == 0) {
        if (is_query) {
            at_print_param("PA_SEL", g_state.pa_sel);
            at_ok();
        } else if (is_set) {
            if (val < 0 || val > 1) {
                at_error_msg("PA_SEL: 0=LF(Sub-GHz), 1=HF(2.4GHz)");
                return;
            }
            g_state.pa_sel = (uint8_t)val;
            if (apply_lora_config() == 0) {
                at_print_param("PA_SEL", g_state.pa_sel);
                at_ok();
            } else at_error();
        } else at_error();
        return;
    }

    /* ===== PA_LF_DC (LF PA 占空比) ===== */
    if (at_stricmp(cmd, "PA_LF_DC") == 0) {
        if (is_query) {
            at_print_param("PA_LF_DC", g_state.pa_lf_duty_cycle);
            at_ok();
        } else if (is_set) {
            if (val < 0 || val > 7) {
                at_error_msg("PA_LF_DC: 0~7");
                return;
            }
            g_state.pa_lf_duty_cycle = (uint8_t)val;
            if (apply_lora_config() == 0) {
                at_print_param("PA_LF_DC", g_state.pa_lf_duty_cycle);
                at_ok();
            } else at_error();
        } else at_error();
        return;
    }

    /* ===== PA_LF_SLICES (LF PA 切片数) ===== */
    if (at_stricmp(cmd, "PA_LF_SLICES") == 0) {
        if (is_query) {
            at_print_param("PA_LF_SLICES", g_state.pa_lf_slices);
            at_ok();
        } else if (is_set) {
            if (val < 0 || val > 7) {
                at_error_msg("PA_LF_SLICES: 0~7");
                return;
            }
            g_state.pa_lf_slices = (uint8_t)val;
            if (apply_lora_config() == 0) {
                at_print_param("PA_LF_SLICES", g_state.pa_lf_slices);
                at_ok();
            } else at_error();
        } else at_error();
        return;
    }

    /* ===== PA_HF_DC (HF PA 占空比) ===== */
    if (at_stricmp(cmd, "PA_HF_DC") == 0) {
        if (is_query) {
            at_print_param("PA_HF_DC", g_state.pa_hf_duty_cycle);
            at_ok();
        } else if (is_set) {
            if (val < 0 || val > 31) {
                at_error_msg("PA_HF_DC: 0~31");
                return;
            }
            g_state.pa_hf_duty_cycle = (uint8_t)val;
            if (apply_lora_config() == 0) {
                at_print_param("PA_HF_DC", g_state.pa_hf_duty_cycle);
                at_ok();
            } else at_error();
        } else at_error();
        return;
    }

    /* ===== STATUS ===== */
    if (at_stricmp(cmd, "STATUS") == 0) {
        lr20xx_system_stat1_t stat1;
        lr20xx_system_stat2_t stat2;
        lr20xx_system_irq_mask_t irq;
        lr20xx_system_errors_t errors;
        uint16_t vbat;
        uint16_t temp;

        uart_tx_str("\r\n[LR2021 Status]\r\n");

        if (lr20xx_system_get_status(g_ctx, &stat1, &stat2, &irq) == LR20XX_STATUS_OK) {
            static const char *mode_str[] = {
                "SLEEP", "STBY_RC", "STBY_XOSC", "FS", "RX", "TX"
            };
            static const char *cmd_str[] = { "FAIL", "PERR", "OK", "DATA" };

            char buf[64];
            snprintf(buf, sizeof(buf), "  Mode:      %s\r\n",
                     stat2.chip_mode <= 5 ? mode_str[stat2.chip_mode] : "UNKNOWN");
            uart_tx_str(buf);
            snprintf(buf, sizeof(buf), "  CmdStatus: %s\r\n",
                     stat1.command_status <= 3 ? cmd_str[stat1.command_status] : "UNKNOWN");
            uart_tx_str(buf);
            snprintf(buf, sizeof(buf), "  IRQ:       0x%08lX\r\n", (unsigned long)irq);
            uart_tx_str(buf);
        }

        if (lr20xx_system_get_errors(g_ctx, &errors) == LR20XX_STATUS_OK) {
            char buf[32];
            snprintf(buf, sizeof(buf), "  Errors:    0x%04X\r\n", errors);
            uart_tx_str(buf);
        }

        if (lr20xx_system_get_vbat(g_ctx, LR20XX_SYSTEM_VALUE_FORMAT_UNIT,
                                    LR20XX_SYSTEM_MEAS_RES_8_BITS, &vbat) == LR20XX_STATUS_OK) {
            char buf[32];
            snprintf(buf, sizeof(buf), "  VBAT:      %u mV\r\n", vbat);
            uart_tx_str(buf);
        }

        if (lr20xx_system_get_temp(g_ctx, LR20XX_SYSTEM_VALUE_FORMAT_UNIT,
                                    LR20XX_SYSTEM_MEAS_RES_8_BITS,
                                    LR20XX_SYSTEM_TEMP_SRC_VBE, &temp) == LR20XX_STATUS_OK) {
            int8_t temp_c = (int8_t)(temp >> 8);
            char buf[32];
            snprintf(buf, sizeof(buf), "  Temp:      %d C\r\n", temp_c);
            uart_tx_str(buf);
        }

        uart_tx_str("\r\n");
        at_ok();
        return;
    }

    /* ===== HELP ===== */
    if (at_stricmp(cmd, "HELP") == 0) {
        at_print_status();
        at_print_help();
        at_ok();
        return;
    }

    /* ===== RESET ===== */
    if (at_stricmp(cmd, "RESET") == 0) {
        g_state.is_running = false;
        uart_tx_str("+RESET:resetting LR2021...\r\n");
        at_ok();
        if (lr20xx_reset_chip() == 0) {
            uart_tx_str("+RESET:done\r\n");
        } else {
            uart_tx_str("+RESET:failed\r\n");
        }
        return;
    }

    /* ===== SLEEP ===== */
    if (at_stricmp(cmd, "SLEEP") == 0) {
        if (is_set) {
            if (val != 0 && val != 1) {
                at_error_msg("SLEEP: 0 or 1");
                return;
            }
            lr20xx_system_sleep_cfg_t sleep_cfg = {
                .is_clk_32k_enabled      = (val == 1),
                .is_ram_retention_enabled = (val == 1),
            };
            lr20xx_system_set_sleep_mode(g_ctx, &sleep_cfg, 0);
            g_state.is_running = false;
            uart_tx_str(val == 1
                ? "+SLEEP:warm start, GPIO/RESET to wake\r\n"
                : "+SLEEP:cold start, RESET to wake, re-init needed\r\n");
            at_ok();
        } else at_error_msg("use AT+SLEEP=0 (cold) or AT+SLEEP=1 (warm)");
        return;
    }

    /* ===== START ===== */
    if (at_stricmp(cmd, "START") == 0) {
        if (apply_lora_config() != 0) {
            at_error();
            return;
        }

        g_state.is_running = true;
        at_ok();

        char log[80];
        lr20xx_status_t st;
        lr20xx_system_irq_mask_t irq;
        lr20xx_radio_lora_packet_status_t pkt_st;
        char rx_line[AT_CMD_MAX_LEN];
        int rx_pos = 0;

        uart_tx_str("\r\n--- RF Parameters ---\r\n");
        snprintf(log, sizeof(log), "  FREQ: %u Hz\r\n", g_state.freq_hz);
        uart_tx_str(log);
        snprintf(log, sizeof(log), "  POWER: %d dBm (PA:%s)\r\n", g_state.power_dbm,
                 g_state.pa_sel == 0 ? "LF" : "HF");
        uart_tx_str(log);
        snprintf(log, sizeof(log), "  SF: %u, BW: %u kHz, CR: %u\r\n", g_state.sf, g_state.bw_khz, g_state.cr);
        uart_tx_str(log);
        uart_tx_str("----------------------\r\n\r\n");

        if (g_state.cw_mode) {
            /* 连续波模式 */
            st = lr20xx_radio_common_set_tx_test_mode(g_ctx,
                LR20XX_RADIO_COMMON_TX_TEST_MODE_CONTINUOUS_WAVE);
            if (st != LR20XX_STATUS_OK) {
                uart_tx_str("+START:CW failed\r\n");
                g_state.is_running = false;
                return;
            }
            uart_tx_str("+START:CW running, AT+RESET to stop\r\n");

            while (g_state.is_running) {
                int c = uart_rx_char();
                if (c >= 0) {
                    if (c == '\r' || c == '\n') {
                        if (rx_pos > 0) {
                            rx_line[rx_pos] = '\0';
                            at_dispatch(rx_line);
                            rx_pos = 0;
                        }
                    } else if ((c == '\b' || c == 0x7F) && rx_pos > 0) rx_pos--;
                    else if (rx_pos < AT_CMD_MAX_LEN - 1) rx_line[rx_pos++] = (char)c;
                }
                k_sleep(K_MSEC(50));
            }

        } else if (g_state.trsw_mode == 0) {
            /* TX 模式 - 无限循环发送 */
            uint8_t payload[32];
            uint32_t pkt_cnt = 0;
            uint8_t fill_val = 0;

            lr20xx_radio_lora_pkt_params_t pkt_params = {
                .preamble_len_in_symb = 8,
                .pkt_mode   = LR20XX_RADIO_LORA_PKT_EXPLICIT,
                .pld_len_in_bytes = sizeof(payload),
                .crc        = LR20XX_RADIO_LORA_CRC_ENABLED,
                .iq         = LR20XX_RADIO_LORA_IQ_STANDARD,
            };
            lr20xx_radio_lora_set_packet_params(g_ctx, &pkt_params);

            /* 配置 TX_DONE IRQ 到 DIO9 */
            lr20xx_system_set_dio_irq_cfg(g_ctx, LR20XX_SYSTEM_DIO_9,
                LR20XX_SYSTEM_IRQ_TX_DONE);

            /* 清空 TX FIFO */
            lr20xx_radio_fifo_clear_tx(g_ctx);

            uart_tx_str("--- TX Mode ---\r\n");
            snprintf(log, sizeof(log), "  Payload: %u bytes, CRC: ON\r\n", sizeof(payload));
            uart_tx_str(log);
            snprintf(log, sizeof(log), "  Mode: continuous (AT+RESET to stop)\r\n");
            uart_tx_str(log);
            uart_tx_str("---------------\r\n\r\n");
            uart_tx_str("+TX:starting...\r\n");

            while (g_state.is_running) {
                pkt_cnt++;

                payload[0] = (uint8_t)(pkt_cnt >> 24);
                payload[1] = (uint8_t)(pkt_cnt >> 16);
                payload[2] = (uint8_t)(pkt_cnt >> 8);
                payload[3] = (uint8_t)(pkt_cnt);
                for (int i = 4; i < sizeof(payload); i++) payload[i] = fill_val++;

                lr20xx_system_clear_irq_status(g_ctx, LR20XX_SYSTEM_IRQ_ALL_MASK);

                /* 写入 TX FIFO */
                st = lr20xx_radio_fifo_write_tx(g_ctx, payload, sizeof(payload));
                if (st != LR20XX_STATUS_OK) {
                    uart_tx_str("+ERR:write fifo fail\r\n");
                    break;
                }

                st = lr20xx_radio_common_set_tx(g_ctx, 0);
                if (st != LR20XX_STATUS_OK) {
                    uart_tx_str("+ERR:set_tx fail\r\n");
                    break;
                }

                /* 等待 TX_DONE IRQ (中断驱动, 1s 超时) */
                bool tx_ok = false;
                uint32_t tx_start = k_uptime_get();
                while (k_uptime_get() - tx_start < 1000 && g_state.is_running) {
                    int c = uart_rx_char();
                    if (c >= 0) {
                        if (c == '\r' || c == '\n') {
                            if (rx_pos > 0) {
                                rx_line[rx_pos] = '\0';
                                at_dispatch(rx_line);
                                rx_pos = 0;
                            }
                        } else if ((c == '\b' || c == 0x7F) && rx_pos > 0) rx_pos--;
                        else if (rx_pos < AT_CMD_MAX_LEN - 1) rx_line[rx_pos++] = (char)c;
                    }

                    if (k_sem_take(&g_irq_sem, K_MSEC(20)) == 0) {
                        st = lr20xx_system_get_and_clear_irq_status(g_ctx, &irq);
                        if (st == LR20XX_STATUS_OK && (irq & LR20XX_SYSTEM_IRQ_TX_DONE)) {
                            tx_ok = true;
                            break;
                        }
                    }
                }

                if (!g_state.is_running) break;

                if (tx_ok) {
                    snprintf(log, sizeof(log), "+TX:%lu OK, %ddBm\r\n",
                             (unsigned long)pkt_cnt, g_state.power_dbm);
                } else {
                    snprintf(log, sizeof(log), "+TX:%lu timeout\r\n", (unsigned long)pkt_cnt);
                }
                uart_tx_str(log);
            }

            if (g_state.is_running) uart_tx_str("+START:TX stopped\r\n");
            lr20xx_system_set_standby_mode(g_ctx, LR20XX_SYSTEM_STANDBY_MODE_RC);

        } else {
            /* RX 模式 */
            lr20xx_radio_lora_pkt_params_t rx_pkt = {
                .preamble_len_in_symb = 8,
                .pkt_mode   = LR20XX_RADIO_LORA_PKT_EXPLICIT,
                .pld_len_in_bytes = 255,
                .crc        = LR20XX_RADIO_LORA_CRC_ENABLED,
                .iq         = LR20XX_RADIO_LORA_IQ_STANDARD,
            };
            lr20xx_radio_lora_set_packet_params(g_ctx, &rx_pkt);

            lr20xx_system_set_dio_irq_cfg(g_ctx, LR20XX_SYSTEM_DIO_9,
                LR20XX_SYSTEM_IRQ_RX_DONE | LR20XX_SYSTEM_IRQ_TIMEOUT |
                LR20XX_SYSTEM_IRQ_LORA_HEADER_ERROR | LR20XX_SYSTEM_IRQ_CRC_ERROR);

            lr20xx_system_clear_irq_status(g_ctx, LR20XX_SYSTEM_IRQ_ALL_MASK);
            lr20xx_radio_fifo_clear_rx(g_ctx);

            st = lr20xx_radio_common_set_rx(g_ctx, 0);
            if (st != LR20XX_STATUS_OK) {
                uart_tx_str("+START:RX set_rx failed\r\n");
                g_state.is_running = false;
                return;
            }
            uart_tx_str("--- RX Mode ---\r\n");
            snprintf(log, sizeof(log), "  RX Boost: %s\r\n", g_state.rx_boost ? "ON" : "OFF");
            uart_tx_str(log);
            snprintf(log, sizeof(log), "  Timeout: continuous\r\n");
            uart_tx_str(log);
            uart_tx_str("---------------\r\n\r\n");
            uart_tx_str("+START:RX running, AT+RESET to stop\r\n");

            uint32_t pkt_cnt = 0;

            while (g_state.is_running) {
                int c = uart_rx_char();
                if (c >= 0) {
                    if (c == '\r' || c == '\n') {
                        if (rx_pos > 0) {
                            rx_line[rx_pos] = '\0';
                            at_dispatch(rx_line);
                            rx_pos = 0;
                        }
                    } else if ((c == '\b' || c == 0x7F) && rx_pos > 0) rx_pos--;
                    else if (rx_pos < AT_CMD_MAX_LEN - 1) rx_line[rx_pos++] = (char)c;
                }

                /* 等待 IRQ (中断驱动, 20ms 轮询 UART) */
                if (k_sem_take(&g_irq_sem, K_MSEC(20)) != 0) continue;
                if (lr20xx_system_get_and_clear_irq_status(g_ctx, &irq) != LR20XX_STATUS_OK) continue;

                if (irq & LR20XX_SYSTEM_IRQ_RX_DONE) {
                    pkt_cnt++;
                    if (lr20xx_radio_lora_get_packet_status(g_ctx, &pkt_st) == LR20XX_STATUS_OK) {
                        int snr_db = pkt_st.snr_pkt_raw / 4;
                        snprintf(log, sizeof(log), "+RX:%lu RSSI:%d SNR:%d",
                                 (unsigned long)pkt_cnt,
                                 pkt_st.rssi_pkt_in_dbm, snr_db);
                        uart_tx_str(log);
                    }

                    uint8_t rx_data[255];
                    uint16_t rx_level = 0;
                    lr20xx_radio_fifo_get_rx_level(g_ctx, &rx_level);
                    if (rx_level > 0) {
                        uint16_t read_len = (rx_level < sizeof(rx_data)) ? rx_level : sizeof(rx_data);
                        lr20xx_radio_fifo_read_rx(g_ctx, rx_data, read_len);
                        uint32_t rx_seq = ((uint32_t)rx_data[0] << 24) |
                                          ((uint32_t)rx_data[1] << 16) |
                                          ((uint32_t)rx_data[2] << 8) | rx_data[3];
                        snprintf(log, sizeof(log), " SEQ:%lu LEN:%u", (unsigned long)rx_seq, read_len);
                        uart_tx_str(log);
                    }
                    uart_tx_str("\r\n");

                    lr20xx_radio_fifo_clear_rx(g_ctx);
                    lr20xx_radio_common_set_rx(g_ctx, 0);

                } else if (irq & LR20XX_SYSTEM_IRQ_CRC_ERROR) {
                    pkt_cnt++;
                    snprintf(log, sizeof(log), "+RX:%lu CRC error\r\n", (unsigned long)pkt_cnt);
                    uart_tx_str(log);
                    lr20xx_radio_common_set_rx(g_ctx, 0);

                } else if (irq & LR20XX_SYSTEM_IRQ_TIMEOUT) {
                    lr20xx_radio_common_set_rx(g_ctx, 0);
                }
            }

            lr20xx_system_set_standby_mode(g_ctx, LR20XX_SYSTEM_STANDBY_MODE_RC);
        }
        return;
    }

    at_error();
}

/* ========== 打印帮助信息 ========== */

static void at_print_help(void)
{
    uart_tx_str("\r\n");
    uart_tx_str("========================================\r\n");
    uart_tx_str("  LR2021 AT Command Interface\r\n");
    uart_tx_str("========================================\r\n");
    uart_tx_str("AT                      Test (e.g. AT)\r\n");
    uart_tx_str("AT+FREQ[=hz]            RF freq (e.g. AT+FREQ? / AT+FREQ=868000000)\r\n");
    uart_tx_str("AT+POWER[=dbm]          TX power (e.g. AT+POWER? / AT+POWER=14)\r\n");
    uart_tx_str("AT+SF[=5..12]           SF (e.g. AT+SF? / AT+SF=10)\r\n");
    uart_tx_str("AT+BW[=khz]             BW kHz (e.g. AT+BW? / AT+BW=125)\r\n");
    uart_tx_str("AT+CR[=0..7]            CR 0~7 (e.g. AT+CR? / AT+CR=1)\r\n");
    uart_tx_str("AT+TRSW[=0/1]           TX/RX mode (e.g. AT+TRSW? / AT+TRSW=0)\r\n");
    uart_tx_str("AT+CWSW[=0/1]           CW mode (e.g. AT+CWSW? / AT+CWSW=1)\r\n");
    uart_tx_str("AT+NBFRAME[=n]          Frame cnt (e.g. AT+NBFRAME? / AT+NBFRAME=20)\r\n");
    uart_tx_str("AT+RXBOOST[=0/1]        RX boost (e.g. AT+RXBOOST? / AT+RXBOOST=1)\r\n");
    uart_tx_str("AT+PA_SEL[=0/1]         0=LF(Sub-GHz) 1=HF(2.4GHz)\r\n");
    uart_tx_str("AT+PA_LF_DC[=0..7]      LF PA duty cycle\r\n");
    uart_tx_str("AT+PA_LF_SLICES[=0..7]  LF PA slices\r\n");
    uart_tx_str("AT+PA_HF_DC[=0..31]     HF PA duty cycle\r\n");
    uart_tx_str("AT+DO5..11=0/1          DIO GPIO output (e.g. AT+DO6=1 / AT+DO11=0)\r\n");
    uart_tx_str("AT+STATUS               Show chip status (mode/irq/vbat/temp)\r\n");
    uart_tx_str("AT+HELP                 Show help & status\r\n");
    uart_tx_str("AT+RESET                Reset LR2021 chip\r\n");
    uart_tx_str("AT+SLEEP=0/1            Sleep mode\r\n");
    uart_tx_str("AT+START                Start TX/RX (lock until RESET)\r\n");
    uart_tx_str("========================================\r\n");
    uart_tx_str("\r\n");
}

/* ========== 打印射频状态 ========== */

static void at_print_status(void)
{
    char buf[80];

    uart_tx_str("\r\n");
    uart_tx_str("[Radio Config]\r\n");

    snprintf(buf, sizeof(buf), "  FREQ:          %u Hz\r\n", g_state.freq_hz);
    uart_tx_str(buf);
    snprintf(buf, sizeof(buf), "  POWER:         %d dBm\r\n", g_state.power_dbm);
    uart_tx_str(buf);
    snprintf(buf, sizeof(buf), "  SF:            %u\r\n", g_state.sf);
    uart_tx_str(buf);
    snprintf(buf, sizeof(buf), "  BW:            %u kHz\r\n", g_state.bw_khz);
    uart_tx_str(buf);
    snprintf(buf, sizeof(buf), "  CR:            %u\r\n", g_state.cr);
    uart_tx_str(buf);
    snprintf(buf, sizeof(buf), "  PA:            %s\r\n", g_state.pa_sel == 0 ? "LF" : "HF");
    uart_tx_str(buf);
    snprintf(buf, sizeof(buf), "  PA_LF_DC:      %u\r\n", g_state.pa_lf_duty_cycle);
    uart_tx_str(buf);
    snprintf(buf, sizeof(buf), "  PA_LF_SLICES:  %u\r\n", g_state.pa_lf_slices);
    uart_tx_str(buf);
    snprintf(buf, sizeof(buf), "  PA_HF_DC:      %u\r\n", g_state.pa_hf_duty_cycle);
    uart_tx_str(buf);
    snprintf(buf, sizeof(buf), "  RX_BOOST:      %s\r\n", g_state.rx_boost ? "ON" : "OFF");
    uart_tx_str(buf);
    snprintf(buf, sizeof(buf), "  NBFRAME:       %u\r\n", g_state.nb_frame);
    uart_tx_str(buf);
    snprintf(buf, sizeof(buf), "  TRSW:          %s\r\n", g_state.trsw_mode == 0 ? "TX" : "RX");
    uart_tx_str(buf);
    snprintf(buf, sizeof(buf), "  CWSW:          %s\r\n", g_state.cw_mode ? "ON" : "OFF");
    uart_tx_str(buf);
    uart_tx_str("\r\n");
    snprintf(buf, sizeof(buf), "  Chip:          %s\r\n", lr20xx_is_chip_ok() ? "OK" : "NOT DETECTED");
    uart_tx_str(buf);
    uart_tx_str("\r\n");
}

/* ========== 公共 API ========== */

int at_cmd_init(const void *lr20xx_ctx)
{
    g_ctx = lr20xx_ctx;

#if AT_UART_SEL == 0
    console_init();
    ring_buf_init(&rx_ring, RX_RING_BUF_SIZE, rx_ring_data);
    k_thread_create(&rx_thread, rx_thread_stack, K_THREAD_STACK_SIZEOF(rx_thread_stack),
                    rx_thread_fn, NULL, NULL, NULL,
                    K_PRIO_PREEMPT(5), 0, K_NO_WAIT);
#else
    at_uart_dev = DEVICE_DT_GET(DT_NODELABEL(uart21));
    if (!device_is_ready(at_uart_dev)) {
        LOG_ERR("AT UART (uart21) not ready");
        return -1;
    }
#endif

    /* 默认射频参数 (适配 LR2021 Sub-GHz) */
    g_state.freq_hz        = 868000000;
    g_state.power_dbm      = 14;
    g_state.sf             = 7;
    g_state.bw_khz         = 125;
    g_state.cr             = 1;
    g_state.rx_boost       = true;
    g_state.pa_sel         = 0;          /* LF PA */
    g_state.pa_lf_duty_cycle = 6;
    g_state.pa_lf_slices   = 7;
    g_state.pa_hf_duty_cycle = 16;
    g_state.cw_mode        = true;
    g_state.nb_frame       = 20;
    g_state.pa_real_power  = 14;
    g_state.trsw_mode      = 1;          /* 默认 RX */
    g_state.is_running     = false;

    return 0;
}

void at_cmd_loop(void)
{
    char line[AT_CMD_MAX_LEN];
    int pos = 0;

    while (1) {
        int c = uart_rx_char();
        if (c < 0) {
            k_sleep(K_MSEC(10));
            continue;
        }

        if (c == '\r' || c == '\n') {
            if (pos > 0) {
                line[pos] = '\0';
                at_dispatch(line);
                pos = 0;
            }
            continue;
        }

        if ((c == '\b' || c == 0x7F) && pos > 0) { pos--; continue; }
        if (pos >= AT_CMD_MAX_LEN - 1) { pos = 0; continue; }
        line[pos++] = (char)c;
    }
}
