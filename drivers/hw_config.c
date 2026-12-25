/**
 * @file hw_config.c
 * @brief FatFs third-party driver glue for the board's single microSD socket.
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

size_t sd_get_num(void) {
    return 1U;
}

sd_card_t *sd_get_by_num(size_t num) {
    if (num == 0U) {
        return &hw_sd_card;
    }
    return NULL;
}

size_t spi_get_num(void) {
    return 1U;
}

spi_t *spi_get_by_num(size_t num) {
    if (num == 0U) {
        return &hw_sd_spi;
    }
    return NULL;
}

DWORD get_fattime(void) {
    return (DWORD)((HW_FAT_YEAR_OFFSET << 25U) |
                   (HW_FAT_MONTH << 21U) |
                   (HW_FAT_DAY << 16U));
}
