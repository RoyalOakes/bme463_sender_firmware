/**
 * @file bme463_cli.h
 * @brief Command-line interface (CLI) and command history over USB CDC serial.
 *
 * @par Traceability
 * - User Needs: UN-01, UN-04, UN-05
 * - Requirements: SRS-RT-04, SRS-CLI-01, SRS-MEM-01..04, SRS-SAF-02
 * - Architecture: ARCH-03
 */

#ifndef BME463_CLI_H
#define BME463_CLI_H

////////////////////////////////////////////////////////////////////////////////
// INCLUDES
////////////////////////////////////////////////////////////////////////////////

#include "cust_types.h"

////////////////////////////////////////////////////////////////////////////////
// MACROS
////////////////////////////////////////////////////////////////////////////////

/* Maximum characters allowed in a command (excluding null terminator). */
#define CLI_MAX_CMD_LEN    57U

/* Total size of the command buffer in bytes (57 chars + 1 '\0'). */
#define CLI_BUF_SIZE       (CLI_MAX_CMD_LEN + 1U)

/* Number of 64-byte history pages in the circular history table. */
#define CLI_HIST_PAGES     512U

/* Exact byte size of one history slot (matches one 64-byte EEPROM page). */
#define CLI_HIST_SLOT_SIZE 64U

/* Buffer size for the optional prompt prefix (e.g., "0:/mitbih"). */
#define CLI_PREFIX_SIZE    256U

/* Prompt suffix displayed after any active directory prefix. */
#define CLI_PROMPT         "> "

////////////////////////////////////////////////////////////////////////////////
// TYPES
////////////////////////////////////////////////////////////////////////////////

typedef struct __attribute__((packed)) {
    u32  seq;               /* 4 bytes: increments by 1 (1, 2, 3...) */
    char cmd[CLI_BUF_SIZE]; /* 58 bytes: up to 57 chars + null terminator */
    u16  crc;               /* 2 bytes: CRC-16 over seq + cmd */
} HistorySlot;

typedef struct {
    u16 valid_pages;   /* Pages with valid seq, '\0', and matching CRC-16. */
    u16 empty_pages;   /* Unprogrammed 0xFF (or zeroed 0x00) pages.        */
    u16 corrupt_pages; /* Non-empty pages failing CRC-16 or format check.  */
    u16 total_pages;   /* Total history slots (CLI_HIST_PAGES = 512).      */
    u32 max_seq;       /* Highest valid sequence number (write count).     */
    f64 health_pct;    /* Estimated CAT24C256 remaining endurance (%).     */
} cli_cache_stats_t;

_Static_assert(sizeof(HistorySlot) == CLI_HIST_SLOT_SIZE,
               "HistorySlot must be exactly 64 bytes");

////////////////////////////////////////////////////////////////////////////////
// PROTOTYPES
////////////////////////////////////////////////////////////////////////////////

/**
 * @brief Loads EEPROM history cache, waits for USB serial, reports any prior
 *        watchdog intervention, and prints the initial prompt.
 * @param wdt_reset Non-zero if the system just recovered from watchdog reset.
 */
void cli_init(u8 wdt_reset);

/**
 * @brief Sets the prefix printed immediately before "> " (e.g., "0:").
 * @param prefix Null-terminated prefix string, or NULL/"" for none.
 */
void cli_set_prompt_prefix(const char *prefix);

/**
 * @brief Prints the CLI prompt string to the terminal.
 */
void cli_print_prompt(void);

/**
 * @brief Clears the active terminal line and reprints the current prompt,
 *        current live cli_buf contents, and exact cursor position.
 */
void cli_redraw_prompt_and_buf(void);

/**
 * @brief Scrubs all occupied command strings in the 512-page history cache
 *        while incrementing seq per scrubbed page to preserve wear tracking.
 * @return Number of occupied history pages scrubbed.
 */
u16 cli_clear_history(void);

/**
 * @brief Non-blocking poll for incoming CLI characters over USB serial.
 * @param out_cmd  Destination buffer copied when Enter is pressed.
 * @param out_size Size of out_cmd in bytes (must be >= CLI_BUF_SIZE).
 * @return 1U if Enter was pressed and out_cmd holds a completed line,
 *         0U otherwise.
 */
u8 cli_poll(char *out_cmd, u8 out_size);

/**
 * @brief Scans all 512 history cache slots to compute CRC & health statistics.
 * @param out_stats Destination cache statistics struct.
 */
void cli_get_cache_stats(cli_cache_stats_t *out_stats);

#endif /* BME463_CLI_H */
