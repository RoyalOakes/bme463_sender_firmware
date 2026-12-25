/**
 * @file cat24c256.c
 * @brief Driver (with mock startup reader) for the CAT24C256 32 KB I2C EEPROM.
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

void cat24c256_init(void) {
    /* Reserved pins (HW_PIN_EEPROM_SDA, HW_PIN_EEPROM_SCL, HW_PIN_EEPROM_WP)
     * will be configured here when the CAT24C256 hardware is populated. */
}

u8 cat24c256_read_all(u8 *dst_buf, u32 buf_len) {
    if ((dst_buf == NULL) || (buf_len != CAT24C256_TOTAL_BYTES)) {
        return 0U;
    }

    /* Mock blank factory EEPROM contents (0xFF) until I2C read is wired. */
    memset(dst_buf, 0xFF, (size_t)buf_len);
    return 1U;
}
