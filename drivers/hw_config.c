/**
 * @file hw_config.c
 * @brief FatFs third-party driver glue for the board's single microSD socket.
 *
 * @par Traceability
 * - User Needs: UN-01, UN-02, UN-05
 * - Requirements: SRS-SIG-01, SRS-CLI-02, SRS-SYS-01
 * - Architecture: ARCH-02
 */

////////////////////////////////////////////////////////////////////////////////
// INCLUDES
////////////////////////////////////////////////////////////////////////////////

#include <stddef.h>
#include "pico/stdlib.h"
#include "bme463_hw.h"
#include "hw_config.h"
#include "ff.h"
#include "diskio.h"

////////////////////////////////////////////////////////////////////////////////
// MACROS
////////////////////////////////////////////////////////////////////////////////

/* Fallback FAT timestamp (2026-01-01 00:00:00) since RP2350 has no RTC. */
#define HW_FAT_YEAR_OFFSET (2026UL - 1980UL)
#define HW_FAT_MONTH       1UL
#define HW_FAT_DAY         1UL

////////////////////////////////////////////////////////////////////////////////
// STATIC VARIABLES
////////////////////////////////////////////////////////////////////////////////

/* Hardware configuration of the single SPI1 controller for microSD. */
static spi_t hw_sd_spi = {
    .hw_inst = spi1,
    .miso_gpio = HW_PIN_SD_MISO,
    .mosi_gpio = HW_PIN_SD_MOSI,
    .sck_gpio = HW_PIN_SD_SCK,
    .baud_rate = HW_SD_SPI_BAUD_HZ,
};

/* Hardware configuration of the single microSD card socket on the board. */
static sd_card_t hw_sd_card = {
    .pcName = HW_SD_DRIVE_NAME,
    .spi = &hw_sd_spi,
    .ss_gpio = HW_PIN_SD_CS,
    .use_card_detect = false,
    .card_detect_gpio = HW_PIN_SD_CD,
    .card_detected_true = 0U,
};

////////////////////////////////////////////////////////////////////////////////
// PUBLIC FUNCTIONS
////////////////////////////////////////////////////////////////////////////////

/**
 * @brief Returns the number of microSD card sockets present on the board.
 * @return Always 1U (single microSD socket).
 */
size_t sd_get_num(void) {
    return 1U;
}

/**
 * @brief Retrieves the FatFs SD card descriptor for logical socket index num.
 * @param num Zero-based SD socket index (only 0U is valid).
 * @return Pointer to hw_sd_card if num == 0U, or NULL otherwise.
 */
sd_card_t *sd_get_by_num(size_t num) {
    if (num == 0U) {
        return &hw_sd_card;
    }
    return NULL;
}

/**
 * @brief Returns the number of SPI controllers dedicated to FatFs SD storage.
 * @return Always 1U (SPI1 controller).
 */
size_t spi_get_num(void) {
    return 1U;
}

/**
 * @brief Retrieves the FatFs SPI bus descriptor for controller index num.
 * @param num Zero-based SPI bus index (only 0U is valid).
 * @return Pointer to hw_sd_spi if num == 0U, or NULL otherwise.
 */
spi_t *spi_get_by_num(size_t num) {
    if (num == 0U) {
        return &hw_sd_spi;
    }
    return NULL;
}

/**
 * @brief Supplies a deterministic packed FAT timestamp (2026-01-01 00:00:00).
 * @return 32-bit packed FAT date/time bitfield required by FatFs.
 */
DWORD get_fattime(void) {
    return (DWORD)((HW_FAT_YEAR_OFFSET << 25U) |
                   (HW_FAT_MONTH << 21U) |
                   (HW_FAT_DAY << 16U));
}

/**
 * @brief Linker `--wrap=my_printf` sink suppressing raw FatFs `DBG_PRINTF`
 *        messages without modifying third-party `fatfs/` sources.
 * @param fmt Ignored format string.
 */
void __wrap_my_printf(const char *fmt, ...) {
    (void)fmt;
}

/**
 * @brief Compile-time sink suppressing raw `TRACE_PRINTF` calls in third-party
 *        `sd_spi.c` and `sd_card.c` without modifying `fatfs/` sources.
 * @param fmt Ignored format string.
 * @return Always 0.
 */
int bme463_fatfs_silent_printf(const char *fmt, ...) {
    (void)fmt;
    return 0;
}
