/**
 * @file cat24c256.h
 * @brief Driver interface for the CAT24C256 256-Kbit (32 KB) I2C EEPROM.
 *
 * @par Traceability
 * - User Needs: UN-04, UN-05
 * - Requirements: SRS-MEM-01, SRS-MEM-02, SRS-MEM-03, SRS-MEM-04
 * - Architecture: ARCH-03
 */

#ifndef BME463_CAT24C256_H
#define BME463_CAT24C256_H

////////////////////////////////////////////////////////////////////////////////
// INCLUDES
////////////////////////////////////////////////////////////////////////////////

#include "cust_types.h"

////////////////////////////////////////////////////////////////////////////////
// MACROS
////////////////////////////////////////////////////////////////////////////////

/* Page geometry of the CAT24C256 (512 pages x 64 bytes = 32,768 bytes). */
#define CAT24C256_PAGE_SIZE      64U
#define CAT24C256_NUM_PAGES      512U
#define CAT24C256_TOTAL_BYTES    (CAT24C256_PAGE_SIZE * CAT24C256_NUM_PAGES)

/* Rated endurance: 1,000,000 program/erase cycles per 64-byte page. */
#define CAT24C256_PAGE_ENDURANCE  1000000ULL
#define CAT24C256_CYCLE_BUDGET    \
    ((u64)CAT24C256_NUM_PAGES * CAT24C256_PAGE_ENDURANCE)

/* Health warning (< 10.0%) and corrupt-page fault (> 16 pages) thresholds. */
#define CAT24C256_HEALTH_WARN_PCT 10.0
#define CAT24C256_CRC_FAULT_LIMIT 16U

////////////////////////////////////////////////////////////////////////////////
// PROTOTYPES
////////////////////////////////////////////////////////////////////////////////

/**
 * @brief Initializes the CAT24C256 I2C1 interface and WP pin (stub).
 */
void cat24c256_init(void);

/**
 * @brief Reads all 32,768 bytes from the CAT24C256 into dst_buf.
 *        Mocked to fill dst_buf with 0xFF until EEPROM hardware is populated.
 * @param dst_buf Destination byte buffer of size CAT24C256_TOTAL_BYTES.
 * @param buf_len Size of dst_buf in bytes (must equal CAT24C256_TOTAL_BYTES).
 * @return 1U on success, 0U on invalid arguments.
 */
u8 cat24c256_read_all(u8 *dst_buf, u32 buf_len);

/**
 * @brief Writes a single 64-byte page to the CAT24C256 (mocked until I2C1
 *        hardware is populated).
 * @param page_idx  Page index in [0 .. CAT24C256_NUM_PAGES - 1].
 * @param page_data Non-NULL 64-byte buffer to program into page_idx.
 * @return 1U on success, 0U on out-of-range arguments or I2C1 error.
 */
u8 cat24c256_write_page(u16 page_idx,
                        const u8 page_data[CAT24C256_PAGE_SIZE]);

/**
 * @brief Probes the CAT24C256 on I2C1 (0x50) to verify hardware presence.
 * @return 1U if the EEPROM acknowledged 0x50, 0U while stubbed or missing.
 */
u8 cat24c256_ping(void);

#endif /* BME463_CAT24C256_H */
