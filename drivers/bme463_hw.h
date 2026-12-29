/**
 * @file bme463_hw.h
 * @brief Board-level RP2350 pins, watchdog, and stack/memory safety guards.
 *
 * @par Traceability
 * - User Needs: UN-01, UN-03, UN-05
 * - Requirements: SRS-IF-02, SRS-SYS-02, SRS-SAF-01, SRS-SAF-02, SRS-SAF-03
 * - Architecture: ARCH-01, ARCH-02
 */

#ifndef BME463_HW_H
#define BME463_HW_H

////////////////////////////////////////////////////////////////////////////////
// INCLUDES
////////////////////////////////////////////////////////////////////////////////

#include "cust_types.h"

////////////////////////////////////////////////////////////////////////////////
// IMPLEMENTED PINS
////////////////////////////////////////////////////////////////////////////////

/* microSD Card SPI1 Interface */
#define HW_PIN_SD_MISO        12U /* GP12 -> SPI1 RX  -> SD card DAT0/MISO */
#define HW_PIN_SD_CS          13U /* GP13 -> SPI1 CSn -> SD card DAT3/CS   */
#define HW_PIN_SD_SCK         14U /* GP14 -> SPI1 SCK -> SD card CLK/SCLK  */
#define HW_PIN_SD_MOSI        15U /* GP15 -> SPI1 TX  -> SD card CMD/MOSI  */

/* MCP4728T Quad 12-Bit DAC (I2C0) */
#define HW_PIN_DAC_LDAC_N     10U /* GP10 -> Active-low latch for MCP4728T */
#define HW_PIN_DAC_SDA        16U /* GP16 -> MCP4728 I2C SDA               */
#define HW_PIN_DAC_SCL        17U /* GP17 -> MCP4728 I2C SCL               */

/* On-Board Status Indicator */
#define HW_PIN_LED_ONBOARD    25U /* GP25 -> Pico 2 on-board LED           */

////////////////////////////////////////////////////////////////////////////////
// RESERVED PINS (FUTURE)
////////////////////////////////////////////////////////////////////////////////

/* External Discrete Status LEDs */
#define HW_PIN_LED_ERR_N      0U  /* GP0  -> Active-low red error LED      */
#define HW_PIN_LED_STAT0      2U  /* GP2  -> Active-high green status LED0 */
#define HW_PIN_LED_STAT1      4U  /* GP4  -> Active-high green status LED1 */

/* CAT24C256 External EEPROM (I2C1) */
#define HW_PIN_EEPROM_WP      5U  /* GP5  -> CAT24C256 write protect       */
#define HW_PIN_EEPROM_SDA     6U  /* GP6  -> CAT24C256 I2C SDA             */
#define HW_PIN_EEPROM_SCL     7U  /* GP7  -> CAT24C256 I2C SCL             */

/* microSD Card Detect (reserved, not yet wired/enabled) */
#define HW_PIN_SD_CD          11U /* GP11 -> SD card CD card detect        */

/* Inter-Processor Link to Slave Pico (SPI0 / PIO) */
#define HW_PIN_SLAVE_SCK      18U /* GP18 -> To slave Pico, SPI SCK        */
#define HW_PIN_SLAVE_TX       19U /* GP19 -> To slave Pico, SPI TX         */
#define HW_PIN_SLAVE_RX       20U /* GP20 -> To slave Pico, SPI RX         */
#define HW_PIN_SLAVE_CS       21U /* GP18..21 -> To slave Pico, SPI CS     */

////////////////////////////////////////////////////////////////////////////////
// PERIPHERAL & SAFETY PARAMETERS
////////////////////////////////////////////////////////////////////////////////

/* microSD SPI1 bus configuration (12.5 MHz). */
#define HW_SD_SPI_BAUD_HZ     (12500U * 1000U)
#define HW_SD_DRIVE_NAME      "0:"

/* Slave Pico SPI0 interconnect configuration (4 MHz, Master Mode 0). */
#define HW_SLAVE_SPI_BAUD_HZ  (4000U * 1000U)

/* MCP4728T I2C0 bus speed (400 kHz Fast Mode) and default 7-bit address. */
#define HW_DAC_I2C_BAUD_HZ    (400U * 1000U)
#define HW_DAC_I2C_ADDR       0x60U

/* CAT24C256 I2C1 bus speed (400 kHz Fast Mode) and default 7-bit address. */
#define HW_EEPROM_I2C_BAUD_HZ (400U * 1000U)
#define HW_EEPROM_I2C_ADDR    0x50U

/* Hardware watchdog timeout in ms (RP2350 hardware max is 16,777 ms). */
#define HW_WATCHDOG_TIMEOUT_MS 10000U

/* Pico 2 (RP2350) external QSPI Flash (4 MB) and main SRAM (512 KB) sizes. */
#define HW_FLASH_TOTAL_BYTES  (4UL * 1024UL * 1024UL)
#define HW_SRAM_MAIN_BYTES    (512UL * 1024UL)

_Static_assert(HW_WATCHDOG_TIMEOUT_MS <= 16777U,
               "HW_WATCHDOG_TIMEOUT_MS exceeds RP2350 24-bit us limit");

////////////////////////////////////////////////////////////////////////////////
// TYPES
////////////////////////////////////////////////////////////////////////////////

typedef struct {
    u32 flash_used_bytes;
    u32 flash_total_bytes;
    u32 sram_static_bytes;
    u32 sram_main_bytes;
    u32 core0_stack_peak;
    u32 core0_stack_total;
    u8  core0_msplim_on;
    u32 core1_stack_peak;
    u32 core1_stack_total;
    u8  core1_msplim_on;
} hw_mem_stats_t;

////////////////////////////////////////////////////////////////////////////////
// PROTOTYPES
////////////////////////////////////////////////////////////////////////////////

/**
 * @brief Paints Core 0 unused stack words and arms Core 0 Cortex-M33 MSPLIM.
 */
void bme463_hw_guard_core0_stack(void);

/**
 * @brief Paints Core 1 unused stack words and arms Core 1 Cortex-M33 MSPLIM.
 */
void bme463_hw_guard_core1_stack(void);

/**
 * @brief Initializes board-level hardware peripheral drivers.
 */
void bme463_hw_init(void);

/**
 * @brief Checks if the chip just rebooted due to a hardware watchdog timeout.
 * @return 1U if the watchdog intervened, 0U on normal power-on/flash boot.
 */
u8 bme463_hw_watchdog_intervened(void);

/**
 * @brief Enables the 10-second hardware watchdog (paused during SWD debug).
 */
void bme463_hw_watchdog_start(void);

/**
 * @brief Feeds/reloads the hardware watchdog timer from the main superloop.
 */
void bme463_hw_watchdog_kick(void);

/**
 * @brief Populates flash, static SRAM, stack high-water, and MSPLIM stats.
 * @param out_stats Destination telemetry struct.
 */
void bme463_hw_get_mem_stats(hw_mem_stats_t *out_stats);

#endif /* BME463_HW_H */
