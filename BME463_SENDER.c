/**
 * @file BME463_SENDER.c
 * @brief Main application entry point for BME463_SENDER on RP2350.
 *
 * @par Traceability
 * - User Needs: UN-01, UN-03, UN-04, UN-05
 * - Requirements: SRS-RT-04, SRS-SYS-01, SRS-SAF-01, SRS-SAF-02, SRS-SAF-03
 * - Architecture: ARCH-01, ARCH-02, ARCH-03, ARCH-08, ARCH-09, ARCH-12
 */

////////////////////////////////////////////////////////////////////////////////
// INCLUDES
////////////////////////////////////////////////////////////////////////////////

#include <stdbool.h>
#include "pico/stdlib.h"
#include "cust_types.h"
#include "bme463_hw.h"
#include "bme463_cli.h"
#include "bme463_cmd.h"
#include "bme463_patchbay.h"
#include "bme463_stream.h"
#include "status_leds.h"

_Static_assert(CMD_LINE_BUF_SIZE >= CLI_BUF_SIZE,
               "CMD_LINE_BUF_SIZE must accommodate CLI_BUF_SIZE");
_Static_assert(CLI_PREFIX_SIZE >= CMD_CWD_SIZE,
               "CLI_PREFIX_SIZE must accommodate CMD_CWD_SIZE");
_Static_assert(PATCHBAY_NUM_BOXES == STREAM_NUM_CHANNELS,
               "PATCHBAY_NUM_BOXES must match STREAM_NUM_CHANNELS");

////////////////////////////////////////////////////////////////////////////////
// MAIN
////////////////////////////////////////////////////////////////////////////////

/**
 * @brief Initializes Core 0/1 hardware guards, drivers, stream worker,
 *        patchbay, CLI, and 10 s watchdog, then runs the Core 0 superloop.
 * @return Never returns under normal operation.
 */
int main(void) {
    char cmd_buf[CLI_BUF_SIZE] = {0};

    bme463_hw_guard_core0_stack();
    u8 wdt_reset = bme463_hw_watchdog_intervened();

    stdio_init_all();
    bme463_hw_init();
    stream_init();
    patchbay_init();
    cli_init(wdt_reset);
    bme463_hw_watchdog_start();

    while (true) {
        bme463_hw_watchdog_kick();
        if (cli_poll(cmd_buf, (u8)sizeof(cmd_buf)) != 0U) {
            cmd_process(cmd_buf);
            cli_set_prompt_prefix(cmd_get_cwd());
            cli_print_prompt();
        }
        patchbay_service();
        cmd_service_async_events();
        status_leds_service(stdio_usb_connected() ? 1U : 0U,
                            patchbay_is_playing());
    }
}
