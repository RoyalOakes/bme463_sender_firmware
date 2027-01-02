/**
 * @file status_leds.c
 * @brief Non-blocking state machine (GPIO-stubbed) for discrete status LEDs.
 *
 * @par Traceability
 * - User Needs: UN-03, UN-05
 * - Requirements: SRS-SYS-01
 * - Architecture: ARCH-12
 */

////////////////////////////////////////////////////////////////////////////////
// INCLUDES
////////////////////////////////////////////////////////////////////////////////

#include "status_leds.h"

#include "bme463_hw.h"
#include "hardware/timer.h"

////////////////////////////////////////////////////////////////////////////////
// STATIC VARIABLES
////////////////////////////////////////////////////////////////////////////////

/* Non-zero if a fatal boot/hardware error unable to reach CLI occurred. */
static u8 leds_fatal_fault    = 0U;

/* Latches to 1U after the initial USB terminal connection is established. */
static u8 leds_ever_connected = 0U;

/* Computed logical active states (1 = lit, 0 = dark) for GP2, GP4, and GP0. */
static u8 led_stat0_lit = 0U;
static u8 led_stat1_lit = 0U;
static u8 led_err_lit   = 0U;

////////////////////////////////////////////////////////////////////////////////
// PUBLIC FUNCTIONS
////////////////////////////////////////////////////////////////////////////////

/**
 * @brief Initializes external discrete status LEDs (GP0, GP2, GP4).
 */
void status_leds_init(void) {
    leds_fatal_fault    = 0U;
    leds_ever_connected = 0U;
    led_stat0_lit       = 0U;
    led_stat1_lit       = 0U;
    led_err_lit         = 0U;
    /* Note: HW_PIN_LED_ONBOARD (GP25) is managed by FatFs SD SPI activity.
     * Reserved pins GP0 (active-low red), GP2 (STAT0 green), and GP4
     * (STAT1 reserved OFF) will be muxed to SIO outputs when populated. */
}

/**
 * @brief Latches a fatal non-CLI hardware/boot fault (drives GP0 solid red).
 */
void status_leds_set_fatal_fault(void) {
    leds_fatal_fault = 1U;
    led_err_lit      = 1U;
}

/**
 * @brief Non-blocking Core 0 service hook updating discrete LED states.
 * @param usb_connected Non-zero when USB CDC terminal DTR is active.
 * @param is_playing    Non-zero when Core 1 stream playback is active.
 */
void status_leds_service(u8 usb_connected, u8 is_playing) {
    u64 now_ms = time_us_64() / 1000ULL;

    /* GP2 (STAT0): 0.5 Hz blink during active playback, OFF when stopped. */
    if (is_playing != 0U) {
        led_stat0_lit = (u8)((now_ms / STATUS_LED_PLAY_HALF_MS) & 1ULL);
    } else {
        led_stat0_lit = 0U;
    }

    if (usb_connected != 0U) {
        leds_ever_connected = 1U;
    }

    /* GP4 (STAT1): reserved (always OFF). */
    led_stat1_lit = 0U;

    /* GP0 (ERR_N, active-low): solid on fatal fault; 2 Hz blink only if USB
     * disconnects AFTER an initial terminal connection has been made. */
    if (leds_fatal_fault != 0U) {
        led_err_lit = 1U;
    } else if ((leds_ever_connected != 0U) && (usb_connected == 0U)) {
        led_err_lit = (u8)((now_ms / STATUS_LED_DISC_HALF_MS) & 1ULL);
    } else {
        led_err_lit = 0U;
    }

    /* GPIO output writes (gpio_put) will be enabled here when populated:
     *   gpio_put(HW_PIN_LED_STAT0, led_stat0_lit != 0U);
     *   gpio_put(HW_PIN_LED_STAT1, led_stat1_lit != 0U);
     *   gpio_put(HW_PIN_LED_ERR_N, led_err_lit == 0U); (active-low) */
    (void)led_stat0_lit;
    (void)led_stat1_lit;
    (void)led_err_lit;
}
