/**
 * @file status_leds.h
 * @brief Driver interface for discrete status LEDs (GP0 red, GP2/GP4 green).
 *
 * @par Traceability
 * - User Needs: UN-03, UN-05
 * - Requirements: SRS-SYS-01
 * - Architecture: ARCH-12
 */

#ifndef BME463_STATUS_LEDS_H
#define BME463_STATUS_LEDS_H

////////////////////////////////////////////////////////////////////////////////
// INCLUDES
////////////////////////////////////////////////////////////////////////////////

#include "cust_types.h"

////////////////////////////////////////////////////////////////////////////////
// MACROS
////////////////////////////////////////////////////////////////////////////////

/* GP2 (STAT0) playback blink half-period: 1000 ms ON / 1000 ms OFF. */
#define STATUS_LED_PLAY_HALF_MS  1000ULL

/* GP0 (ERR_N) CLI-disconnect blink half-period: 250 ms ON / 250 ms OFF. */
#define STATUS_LED_DISC_HALF_MS  250ULL

////////////////////////////////////////////////////////////////////////////////
// PROTOTYPES
////////////////////////////////////////////////////////////////////////////////

/**
 * @brief Initializes external discrete status LEDs (GP0, GP2, GP4).
 *        Note: GP25 on-board LED is owned by FatFs for SPI1 disk activity.
 */
void status_leds_init(void);

/**
 * @brief Latches a fatal non-CLI hardware/boot fault (drives GP0 solid red).
 */
void status_leds_set_fatal_fault(void);

/**
 * @brief Non-blocking Core 0 service hook updating discrete LED states:
 *        - GP2 (STAT0 green): blinks at 0.5 Hz while playing, OFF otherwise.
 *        - GP4 (STAT1 green): reserved (always OFF).
 *        - GP0 (ERR_N red, active-low): solid red on fatal fault, blinking
 *          red while USB CLI is disconnected, OFF while CLI is connected.
 * @param usb_connected Non-zero when USB CDC terminal DTR is active.
 * @param is_playing    Non-zero when Core 1 stream playback is active.
 */
void status_leds_service(u8 usb_connected, u8 is_playing);

#endif /* BME463_STATUS_LEDS_H */
