/**
 * @file cat24c256.c
 * @brief Driver (with mock startup reader) for the CAT24C256 32 KB I2C EEPROM.
 *
 * @par Traceability
 * - User Needs: UN-04, UN-05
 * - Requirements: SRS-MEM-01, SRS-MEM-02, SRS-MEM-03, SRS-MEM-04
 * - Architecture: ARCH-03
 */

////////////////////////////////////////////////////////////////////////////////
// INCLUDES
////////////////////////////////////////////////////////////////////////////////

#include "cat24c256.h"

#include <stddef.h>
#include <string.h>
#include "bme463_hw.h"

////////////////////////////////////////////////////////////////////////////////
// PUBLIC FUNCTIONS
////////////////////////////////////////////////////////////////////////////////

/**
 * @brief Initializes the CAT24C256 I2C1 interface and WP pin (stub).
 */
void cat24c256_init(void) {
    /* Reserved pins (HW_PIN_EEPROM_SDA, HW_PIN_EEPROM_SCL, HW_PIN_EEPROM_WP)
     * will be configured here when the CAT24C256 hardware is populated. */
}

/**
 * @brief Reads all 32,768 bytes from the CAT24C256 into dst_buf (mocked 0xFF).
 * @param dst_buf Destination byte buffer of size CAT24C256_TOTAL_BYTES.
 * @param buf_len Size of dst_buf in bytes (must equal CAT24C256_TOTAL_BYTES).
 * @return 1U on success, 0U on invalid arguments.
 */
u8 cat24c256_read_all(u8 *dst_buf, u32 buf_len) {
    if ((dst_buf == NULL) || (buf_len != CAT24C256_TOTAL_BYTES)) {
        return 0U;
    }

    /* Mock blank factory EEPROM contents (0xFF) until I2C read is wired. */
    memset(dst_buf, 0xFF, (size_t)buf_len);
    return 1U;
}
