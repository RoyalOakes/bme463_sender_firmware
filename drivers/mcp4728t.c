/**
 * @file mcp4728t.c
 * @brief Driver (hardware stub) for the MCP4728T quad 12-bit I2C0 DAC.
 */

////////////////////////////////////////////////////////////////////////////////
// INCLUDES
////////////////////////////////////////////////////////////////////////////////

#include "mcp4728t.h"

#include "bme463_hw.h"

////////////////////////////////////////////////////////////////////////////////
// PUBLIC FUNCTIONS
////////////////////////////////////////////////////////////////////////////////

void mcp4728t_init(void) {
    /* Reserved pins (HW_PIN_DAC_SDA=GP16, HW_PIN_DAC_SCL=GP17,
     * HW_PIN_DAC_LDAC_N=GP10) will be initialized here when populated. */
}

void mcp4728t_preload_frame(const u16 codes[MCP4728T_NUM_CHANNELS]) {
    /* 9-byte I2C0 Fast-Write (Vref=Vdd 3.3 V, Gain=1x) with LDACn held HIGH
     * (~208 us @ 400 kHz) will be executed here prior to SPI0 burst. */
    (void)codes;
}

void mcp4728t_latch(void) {
    /* Active-low GP10 LDACn pulse (>= 100 ns) synchronous with SPI0 end. */
}

void mcp4728t_write_frame(const u16 codes[MCP4728T_NUM_CHANNELS]) {
    mcp4728t_preload_frame(codes);
    mcp4728t_latch();
}
