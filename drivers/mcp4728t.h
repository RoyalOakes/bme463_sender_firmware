/**
 * @file mcp4728t.h
 * @brief Driver interface for the MCP4728T quad 12-bit I2C DAC (3.3 V Vdd).
 *
 * @par Traceability
 * - User Needs: UN-03, UN-05
 * - Requirements: SRS-RT-02, SRS-IF-03, SRS-IF-04, SRS-IF-05
 * - Architecture: ARCH-11
 */

#ifndef BME463_MCP4728T_H
#define BME463_MCP4728T_H

////////////////////////////////////////////////////////////////////////////////
// INCLUDES
////////////////////////////////////////////////////////////////////////////////

#include "cust_types.h"

////////////////////////////////////////////////////////////////////////////////
// MACROS
////////////////////////////////////////////////////////////////////////////////

/* Number of analog output channels on the MCP4728T (A, B, C, D). */
#define MCP4728T_NUM_CHANNELS 4U

/* Mid-scale (1.65 V) and full-scale (3.30 V) 12-bit DAC codes (0 .. 4095). */
#define MCP4728T_MID_CODE     2048U
#define MCP4728T_MAX_CODE     4095U

////////////////////////////////////////////////////////////////////////////////
// PROTOTYPES
////////////////////////////////////////////////////////////////////////////////

/**
 * @brief Initializes the MCP4728T I2C0 interface (400 kHz) and GP10 LDACn pin.
 */
void mcp4728t_init(void);

/**
 * @brief Pre-loads 4x 12-bit codes into MCP4728T input registers over I2C0
 *        while holding LDACn HIGH so analog outputs do not update yet.
 * @param codes Array of 4 unsigned 12-bit DAC codes in [0, 4095].
 */
void mcp4728t_preload_frame(const u16 codes[MCP4728T_NUM_CHANNELS]);

/**
 * @brief Pulses LDACn (GP10) LOW immediately after SPI0 packet completion so
 *        SPI-to-DAC output synchronization skew stays < 5 us (<= 100 us spec).
 */
void mcp4728t_latch(void);

/**
 * @brief Convenience helper that pre-loads 4 channels and immediately latches
 *        LDACn (used when centering outputs to 2048 on stop/idle).
 * @param codes Array of 4 unsigned 12-bit DAC codes in [0, 4095].
 */
void mcp4728t_write_frame(const u16 codes[MCP4728T_NUM_CHANNELS]);

/**
 * @brief Non-destructively probes the MCP4728T on I2C0 (0x60) while idle.
 * @return 1U if the DAC acknowledged its I2C0 address, 0U on NACK/timeout.
 */
u8 mcp4728t_ping(void);

#endif /* BME463_MCP4728T_H */
