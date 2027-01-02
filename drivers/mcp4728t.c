/**
 * @file mcp4728t.c
 * @brief Hardware driver for the MCP4728 / MCP4728T quad 12-bit I2C0 DAC.
 *
 * @par Traceability
 * - User Needs: UN-03, UN-05
 * - Requirements: SRS-RT-02, SRS-IF-03, SRS-IF-04, SRS-IF-05
 * - Architecture: ARCH-11
 */

////////////////////////////////////////////////////////////////////////////////
// INCLUDES
////////////////////////////////////////////////////////////////////////////////

#include "mcp4728t.h"

#include <stdbool.h>
#include <stddef.h>
#include "bme463_hw.h"
#include "hardware/gpio.h"
#include "hardware/i2c.h"
#include "hardware/sync.h"
#include "hardware/timer.h"

////////////////////////////////////////////////////////////////////////////////
// MACROS
////////////////////////////////////////////////////////////////////////////////

/* Number of payload bytes in an MCP4728 4-channel Fast-Write transaction. */
#define MCP4728T_FAST_WRITE_BYTES (MCP4728T_NUM_CHANNELS * 2U)

/* Volatile Write-Vref command: C2..C0 = 100b, VREF_A..D = 0000b (Vdd). */
#define MCP4728T_CMD_VREF_VDD     0x80U

/* Volatile Write-Gain command: C2..C0 = 110b, GX_A..D = 0000b (1x gain). */
#define MCP4728T_CMD_GAIN_1X      0xC0U

/* Upper-byte mask for Fast-Write (C2:C1 = 00b, PD1:PD0 = 00b, D11:D8). */
#define MCP4728T_FAST_HI_MASK     0x0FU

/* Active-low LDACn pulse width in us (1,000 ns >= 100 ns t_LDAC minimum). */
#define MCP4728T_LDAC_PULSE_US    1U

/* Bounded per-transfer I2C0 timeout in us (~210 us nominal @ 400 kHz). */
#define MCP4728T_I2C_TIMEOUT_US   600U

_Static_assert(MCP4728T_NUM_CHANNELS == 4U,
               "MCP4728T_NUM_CHANNELS must be 4 (Channels A..D)");
_Static_assert(MCP4728T_FAST_WRITE_BYTES == 8U,
               "MCP4728T Fast-Write payload must be 8 bytes");
_Static_assert(MCP4728T_MAX_CODE == 0x0FFFU,
               "MCP4728T_MAX_CODE must be 12-bit full scale (4095)");

////////////////////////////////////////////////////////////////////////////////
// STATIC VARIABLES
////////////////////////////////////////////////////////////////////////////////

/* Tracks whether volatile Vref=Vdd and Gain=1x were ACKed by the DAC. */
static volatile u8 mcp_vref_configured = 0U;

////////////////////////////////////////////////////////////////////////////////
// STATIC FUNCTIONS
////////////////////////////////////////////////////////////////////////////////

/**
 * @brief Configures MCP4728 volatile registers to Vref = Vdd (3.3 V) and
 *        Gain = 1x across all four channels without writing DAC EEPROM.
 * @return 1U if the DAC ACKed both configuration commands, 0U on bus fault.
 */
static u8 mcp4728t_configure_vdd(void) {
    const u8 vref_cmd = MCP4728T_CMD_VREF_VDD;
    const u8 gain_cmd = MCP4728T_CMD_GAIN_1X;

    int wr_vref = i2c_write_timeout_us(i2c0,
                                       (uint8_t)HW_DAC_I2C_ADDR,
                                       &vref_cmd,
                                       1U,
                                       false,
                                       MCP4728T_I2C_TIMEOUT_US);
    if (wr_vref != 1) {
        mcp_vref_configured = 0U;
        return 0U;
    }

    int wr_gain = i2c_write_timeout_us(i2c0,
                                       (uint8_t)HW_DAC_I2C_ADDR,
                                       &gain_cmd,
                                       1U,
                                       false,
                                       MCP4728T_I2C_TIMEOUT_US);
    if (wr_gain != 1) {
        mcp_vref_configured = 0U;
        return 0U;
    }

    mcp_vref_configured = 1U;
    return 1U;
}

////////////////////////////////////////////////////////////////////////////////
// PUBLIC FUNCTIONS
////////////////////////////////////////////////////////////////////////////////

/**
 * @brief Initializes the MCP4728T I2C0 interface (400 kHz) and GP10 LDACn pin,
 *        selects volatile Vref = Vdd (1x), and parks Channels A..D at 2048.
 */
void mcp4728t_init(void) {
    const u16 mid_codes[MCP4728T_NUM_CHANNELS] = {
        MCP4728T_MID_CODE,
        MCP4728T_MID_CODE,
        MCP4728T_MID_CODE,
        MCP4728T_MID_CODE
    };

    /* Arm GP10 (LDACn) HIGH before enabling output buffer to avoid glitch. */
    gpio_init(HW_PIN_DAC_LDAC_N);
    gpio_put(HW_PIN_DAC_LDAC_N, true);
    gpio_set_dir(HW_PIN_DAC_LDAC_N, GPIO_OUT);

    /* Configure I2C0 at 400 kHz Fast Mode on GP16 (SDA) and GP17 (SCL). */
    (void)i2c_init(i2c0, HW_DAC_I2C_BAUD_HZ);
    gpio_set_function(HW_PIN_DAC_SDA, GPIO_FUNC_I2C);
    gpio_set_function(HW_PIN_DAC_SCL, GPIO_FUNC_I2C);
    gpio_pull_up(HW_PIN_DAC_SDA);
    gpio_pull_up(HW_PIN_DAC_SCL);

    mcp_vref_configured = 0U;
    if (mcp4728t_configure_vdd() != 0U) {
        mcp4728t_write_frame(mid_codes);
    }
    __dmb();
}

/**
 * @brief Pre-loads 4x 12-bit codes into MCP4728T input registers over I2C0
 *        with LDACn held HIGH so analog outputs stay frozen until latch.
 * @param codes Array of 4 unsigned 12-bit DAC codes in [0, 4095].
 */
void mcp4728t_preload_frame(const u16 codes[MCP4728T_NUM_CHANNELS]) {
    u8 buf[MCP4728T_FAST_WRITE_BYTES];

    if (codes == NULL) {
        return;
    }

    /* Hold LDACn HIGH so input registers stage without updating VOUTA..D. */
    gpio_put(HW_PIN_DAC_LDAC_N, true);

    /* Self-heal volatile Vref=Vdd/Gain=1x if DAC powered up after MCU boot. */
    if (mcp_vref_configured == 0U) {
        if (mcp4728t_configure_vdd() == 0U) {
            return;
        }
    }

    for (u8 ch = 0U; ch < MCP4728T_NUM_CHANNELS; ch++) {
        u16 clamped = (codes[ch] > MCP4728T_MAX_CODE)
                      ? MCP4728T_MAX_CODE : codes[ch];
        u8 idx = (u8)(ch * 2U);
        buf[idx]      = (u8)(((clamped >> 8U) & MCP4728T_FAST_HI_MASK));
        buf[idx + 1U] = (u8)(clamped & 0xFFU);
    }

    int wr = i2c_write_timeout_us(i2c0,
                                  (uint8_t)HW_DAC_I2C_ADDR,
                                  buf,
                                  sizeof(buf),
                                  false,
                                  MCP4728T_I2C_TIMEOUT_US);
    if (wr != (int)sizeof(buf)) {
        /* Mark unconfigured so Vref=Vdd is restored once bus recovers. */
        mcp_vref_configured = 0U;
    }
}

/**
 * @brief Pulses LDACn (GP10) LOW immediately after SPI0 packet completion.
 */
void mcp4728t_latch(void) {
    gpio_put(HW_PIN_DAC_LDAC_N, false);
    busy_wait_us_32(MCP4728T_LDAC_PULSE_US);
    gpio_put(HW_PIN_DAC_LDAC_N, true);
}

/**
 * @brief Pre-loads 4 channels and immediately latches LDACn (idle/stop park).
 * @param codes Array of 4 unsigned 12-bit DAC codes in [0, 4095].
 */
void mcp4728t_write_frame(const u16 codes[MCP4728T_NUM_CHANNELS]) {
    mcp4728t_preload_frame(codes);
    mcp4728t_latch();
}

/**
 * @brief Non-destructively probes the MCP4728T on I2C0 (0x60) while idle.
 * @return 1U if the DAC acknowledged its I2C0 address, 0U on NACK/timeout.
 */
u8 mcp4728t_ping(void) {
    u8 status_byte = 0U;
    int rd = i2c_read_timeout_us(i2c0,
                                 (uint8_t)HW_DAC_I2C_ADDR,
                                 &status_byte,
                                 1U,
                                 false,
                                 MCP4728T_I2C_TIMEOUT_US);
    return (rd == 1) ? 1U : 0U;
}
