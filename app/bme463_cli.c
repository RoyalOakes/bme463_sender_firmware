/**
 * @file bme463_cli.c
 * @brief Command-line interface (CLI), cursor editing, and circular history.
 *
 * @par Traceability
 * - **User Needs:** UN-01, UN-04, UN-05
 * - **SRS:** SRS-RT-04, SRS-CLI-01, SRS-MEM-01, SRS-MEM-02, SRS-MEM-03,
 *            SRS-MEM-04, SRS-SAF-02
 * - **Architecture:** ARCH-03
 */

////////////////////////////////////////////////////////////////////////////////
// INCLUDES
////////////////////////////////////////////////////////////////////////////////

#include "bme463_cli.h"

#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "ansi_terminal.h"
#include "bme463_cmd.h"
#include "bme463_hw.h"
#include "bme463_version.h"
#include "cat24c256.h"

////////////////////////////////////////////////////////////////////////////////
// MACROS
////////////////////////////////////////////////////////////////////////////////

/* Maximum characters processed per non-blocking cli_poll() invocation. */
#define CLI_POLL_BATCH_MAX   8U

/* Timeout (us) to separate a standalone ESC press from an escape sequence. */
#define CLI_ESC_TIMEOUT_US   10000ULL

/* Short settle delay (ms / us) after USB CDC connects before prompt print. */
#define CLI_USB_SETTLE_MS    50U
#define CLI_RECONN_SETTLE_US 50000ULL
#define CLI_DRAIN_BATCH_MAX  64U
#define CLI_WDT_SCRUB_MASK   31U

/* Per-line scroll delay (ms) and inner width for the 79-col startup banner. */
#define CLI_BANNER_DELAY_MS  35U
#define CLI_BANNER_INNER_W   77U

/* ASCII control codes and printable character bounds. */
#define CLI_ASCII_BS         0x08
#define CLI_ASCII_ESC        0x1B
#define CLI_ASCII_DEL        0x7F
#define CLI_ASCII_PRINT_MIN  0x20
#define CLI_ASCII_PRINT_MAX  0x7E

/* ANSI CSI/SS3 sequence byte ranges and navigation final bytes (ECMA-48). */
#define CLI_CSI_PARAM_MIN    0x20
#define CLI_CSI_PARAM_MAX    0x3F
#define CLI_CSI_FINAL_MIN    0x40
#define CLI_CSI_FINAL_MAX    0x7E
#define CLI_CSI_PARAM_LIMIT  1000U

#define CLI_ANSI_ARROW_UP    'A'
#define CLI_ANSI_ARROW_DOWN  'B'
#define CLI_ANSI_ARROW_RIGHT 'C'
#define CLI_ANSI_ARROW_LEFT  'D'
#define CLI_ANSI_END         'F'
#define CLI_ANSI_HOME        'H'
#define CLI_ANSI_TILDE       '~'
#define CLI_ANSI_RXVT_END    'w'

/* VT/PuTTY numeric tilde keycodes (ESC [ <code > ~). */
#define CLI_VT_KEY_HOME_1    1U
#define CLI_VT_KEY_DELETE    3U
#define CLI_VT_KEY_END_4     4U
#define CLI_VT_KEY_HOME_7    7U
#define CLI_VT_KEY_END_8     8U

/* CRC-16/CCITT-FALSE parameters over seq + cmd (62 bytes). */
#define CLI_CRC16_POLY       0x1021U
#define CLI_CRC16_SEED       0xFFFFU
#define CLI_CRC16_DATA_LEN   ((u32)offsetof(HistorySlot, crc))

_Static_assert(CLI_HIST_PAGES == CAT24C256_NUM_PAGES,
               "CLI_HIST_PAGES must match CAT24C256_NUM_PAGES");
_Static_assert(CLI_HIST_SLOT_SIZE == CAT24C256_PAGE_SIZE,
               "CLI_HIST_SLOT_SIZE must match CAT24C256_PAGE_SIZE");
_Static_assert(CLI_CRC16_DATA_LEN == 62U,
               "HistorySlot CRC offset must be 62 bytes");

////////////////////////////////////////////////////////////////////////////////
// TYPES
////////////////////////////////////////////////////////////////////////////////

typedef enum {
    CLI_ESC_NONE = 0,
    CLI_ESC_SEEN,
    CLI_ESC_CSI,
    CLI_ESC_SS3
} cli_esc_state_t;

////////////////////////////////////////////////////////////////////////////////
// STATIC VARIABLES
////////////////////////////////////////////////////////////////////////////////

/* Fixed 58-byte command buffer (57 characters + 1 null terminator). */
static char cli_buf[CLI_BUF_SIZE] = {0};

/* Shadow buffer preserving in-progress typing while browsing history. */
static char cli_shadow_buf[CLI_BUF_SIZE] = {0};

/* Prefix printed before CLI_PROMPT ("" when unmounted, cwd when mounted). */
static char cli_prompt_prefix[CLI_PREFIX_SIZE] = {0};

/* Total number of characters currently in cli_buf (0 .. CLI_MAX_CMD_LEN). */
static u8 cli_len = 0U;

/* Active cursor position within cli_buf (0 .. cli_len). */
static u8 cli_cursor = 0U;

/* Circular history table (512 slots x 64 bytes = 32 KB). */
static _Alignas(4) HistorySlot cli_hist[CLI_HIST_PAGES];

/* Index in cli_hist where the next command will be written (0 .. 511). */
static u16 cli_hist_head = 0U;

/* Number of valid entries currently stored in cli_hist (0 .. 512). */
static u16 cli_hist_count = 0U;

/* Current history browse depth (0 = live input, 1 = newest, ...). */
static u16 cli_hist_offset = 0U;

/* Monotonically increasing sequence number for stored commands (1, 2, ...). */
static u32 cli_hist_next_seq = 1U;

/* Tracks a preceding '\r' so CRLF pairs only trigger Enter once. */
static u8 cli_prev_cr = 0U;

/* Current state of non-blocking ANSI escape sequence parsing. */
static cli_esc_state_t cli_esc_state = CLI_ESC_NONE;

/* Numeric parameter parsed in CSI sequence (e.g., 3 in "ESC [ 3 ~"). */
static u16 cli_csi_param = 0U;

/* Non-zero if digits appeared in the active CSI parameter. */
static u8 cli_csi_has_digit = 0U;

/* Non-zero if multi-parameter/modifier bytes (e.g., ';') appeared in CSI. */
static u8 cli_csi_complex = 0U;

/* Timestamp (us) of the most recent escape sequence byte. */
static u64 cli_esc_time_us = 0ULL;

/* Tracks USB CDC terminal link state to handle disconnect/reconnect edges. */
static u8  cli_was_connected  = 0U;
static u8  cli_reconn_pending = 0U;
static u64 cli_reconn_t0_us   = 0ULL;

////////////////////////////////////////////////////////////////////////////////
// STATIC FUNCTIONS
////////////////////////////////////////////////////////////////////////////////

/**
 * @brief Emits TERM_BEEP and flushes stdout.
 */
static void cli_beep(void) {
    printf("%s", TERM_BEEP);
    fflush(stdout);
}

/**
 * @brief Moves the terminal cursor left by count columns using '\b'.
 * @param count Number of columns to move left.
 */
static void cli_term_move_left(u8 count) {
    for (u8 i = 0U; i < count; i++) {
        putchar('\b');
    }
}

/**
 * @brief Resets CSI parameter tracking state.
 */
static void cli_reset_csi_params(void) {
    cli_csi_param = 0U;
    cli_csi_has_digit = 0U;
    cli_csi_complex = 0U;
}

/**
 * @brief Computes CRC-16/CCITT-FALSE (poly 0x1021, seed 0xFFFF).
 * @param data Pointer to input byte buffer.
 * @param len  Number of bytes to include in the CRC.
 * @return Computed 16-bit CRC value.
 */
static u16 cli_crc16(const u8 *data, u32 len) {
    u16 crc = CLI_CRC16_SEED;

    if (data == NULL) {
        return 0U;
    }

    for (u32 i = 0U; i < len; i++) {
        crc ^= (u16)((u16)data[i] << 8U);
        for (u8 bit = 0U; bit < 8U; bit++) {
            if ((crc & 0x8000U) != 0U) {
                crc = (u16)((crc << 1U) ^ CLI_CRC16_POLY);
            } else {
                crc = (u16)(crc << 1U);
            }
        }
    }

    return crc;
}

/**
 * @brief Checks if a 64-byte history slot is blank (all 0xFF or all 0x00).
 * @param slot Pointer to the HistorySlot to inspect.
 * @return 1U if unprogrammed/blank, 0U if it holds programmed bytes.
 */
static u8 cli_hist_slot_is_empty(const HistorySlot *slot) {
    if (slot == NULL) {
        return 1U;
    }

    const u8 *raw = (const u8 *)slot;
    u8 all_ff = 1U;
    u8 all_00 = 1U;

    for (u8 i = 0U; i < CLI_HIST_SLOT_SIZE; i++) {
        if (raw[i] != 0xFFU) {
            all_ff = 0U;
        }
        if (raw[i] != 0x00U) {
            all_00 = 0U;
        }
    }

    return ((all_ff != 0U) || (all_00 != 0U)) ? 1U : 0U;
}

/**
 * @brief Validates a history slot's sequence number, null byte, and CRC-16.
 * @param slot Pointer to the HistorySlot to check.
 * @return 1U if valid, 0U otherwise.
 */
static u8 cli_hist_slot_valid(const HistorySlot *slot) {
    if ((slot == NULL) || (slot->seq == 0U) || (slot->seq == 0xFFFFFFFFUL)) {
        return 0U;
    }

    if (memchr(slot->cmd, '\0', CLI_BUF_SIZE) == NULL) {
        return 0U;
    }

    if (cli_crc16((const u8 *)slot, CLI_CRC16_DATA_LEN) != slot->crc) {
        return 0U;
    }

    return 1U;
}

/**
 * @brief Checks if a valid history slot holds a non-empty command string
 *        (slots scrubbed by `clearhistory` have cmd[0] == '\0').
 * @param slot Pointer to the HistorySlot to check.
 * @return 1U if valid and cmd[0] != '\0', 0U otherwise.
 */
static u8 cli_hist_slot_has_cmd(const HistorySlot *slot) {
    if (cli_hist_slot_valid(slot) == 0U) {
        return 0U;
    }
    return (slot->cmd[0] != '\0') ? 1U : 0U;
}

/**
 * @brief Reconstructs circular head, count, and next_seq from loaded EEPROM
 *        pages in cli_hist (stopping recall at blank or scrubbed slots).
 */
static void cli_rebuild_hist_from_cache(void) {
    u32 max_seq    = 0U;
    u16 newest_idx = 0U;

    for (u16 i = 0U; i < CLI_HIST_PAGES; i++) {
        if ((cli_hist_slot_is_empty(&cli_hist[i]) == 0U) &&
            (cli_hist_slot_valid(&cli_hist[i]) != 0U)) {
            if (cli_hist[i].seq > max_seq) {
                max_seq    = cli_hist[i].seq;
                newest_idx = i;
            }
        }
    }

    if (max_seq == 0U) {
        cli_hist_head     = 0U;
        cli_hist_count    = 0U;
        cli_hist_next_seq = 1U;
        return;
    }

    cli_hist_head     = (u16)((newest_idx + 1U) % CLI_HIST_PAGES);
    cli_hist_next_seq = (max_seq < 0xFFFFFFFFUL) ? (max_seq + 1U) : max_seq;

    u16 valid_chain = 0U;
    for (u16 off = 1U; off <= CLI_HIST_PAGES; off++) {
        u16 idx = (u16)((cli_hist_head + CLI_HIST_PAGES - off) %
                        CLI_HIST_PAGES);
        if ((cli_hist_slot_is_empty(&cli_hist[idx]) != 0U) ||
            (cli_hist_slot_has_cmd(&cli_hist[idx]) == 0U)) {
            break;
        }
        valid_chain++;
    }
    cli_hist_count = valid_chain;
}

/**
 * @brief Checks whether a command string is empty or whitespace-only.
 * @param str Null-terminated string to inspect.
 * @return 1U if empty or spaces/tabs only, 0U otherwise.
 */
static u8 cli_is_blank(const char *str) {
    if (str == NULL) {
        return 1U;
    }

    for (u8 i = 0U; (i < CLI_MAX_CMD_LEN) && (str[i] != '\0'); i++) {
        if ((str[i] != ' ') && (str[i] != '\t')) {
            return 0U;
        }
    }

    return 1U;
}

/**
 * @brief Clears the CLI input buffer and resets length and cursor indices.
 */
static void cli_reset_buffer(void) {
    memset(cli_buf, 0, sizeof(cli_buf));
    cli_len = 0U;
    cli_cursor = 0U;
}

/**
 * @brief Safely copies a string into cli_buf and places cursor at the end.
 * @param src Source string (at most CLI_MAX_CMD_LEN characters copied).
 */
static void cli_load_buf_from_str(const char *src) {
    cli_reset_buffer();
    if (src == NULL) {
        return;
    }

    while ((cli_len < CLI_MAX_CMD_LEN) && (src[cli_len] != '\0')) {
        cli_buf[cli_len] = src[cli_len];
        cli_len++;
    }
    cli_buf[cli_len] = '\0';
    cli_cursor = cli_len;
}

/**
 * @brief Clears the active terminal line, reprints prompt + cli_buf, and
 *        positions the terminal cursor at cli_cursor.
 */
static void cli_redraw_line(void) {
    printf("%s%s%s%s", TERM_CLRL, cli_prompt_prefix, CLI_PROMPT, cli_buf);
    if (cli_cursor < cli_len) {
        cli_term_move_left((u8)(cli_len - cli_cursor));
    }
    fflush(stdout);
}

/**
 * @brief Maps a 1-based history offset (1 = newest) to a cli_hist index.
 * @param offset History depth in [1, cli_hist_count].
 * @return Slot index in [0, CLI_HIST_PAGES - 1].
 */
static u16 cli_hist_index_from_offset(u16 offset) {
    return (u16)((cli_hist_head + CLI_HIST_PAGES - offset) % CLI_HIST_PAGES);
}

/**
 * @brief Stores cli_buf into the circular history table if non-blank,
 *        permitted in history, and not identical to the most recent entry.
 */
static void cli_hist_push(void) {
    if ((cli_is_blank(cli_buf) != 0U) ||
        (cmd_should_save_history(cli_buf) == 0U)) {
        return;
    }

    if (cli_hist_count > 0U) {
        u16 newest_idx = cli_hist_index_from_offset(1U);
        if (strncmp(cli_buf, cli_hist[newest_idx].cmd, CLI_BUF_SIZE) == 0) {
            return;
        }
    }

    u16 write_idx = cli_hist_head;
    HistorySlot *slot = &cli_hist[write_idx];
    slot->seq = cli_hist_next_seq;
    if (cli_hist_next_seq < 0xFFFFFFFFUL) {
        cli_hist_next_seq++;
    }

    memset(slot->cmd, 0, CLI_BUF_SIZE);
    memcpy(slot->cmd, cli_buf, cli_len);
    slot->cmd[CLI_MAX_CMD_LEN] = '\0';

    slot->crc = cli_crc16((const u8 *)slot, CLI_CRC16_DATA_LEN);
    (void)cat24c256_write_page(write_idx, (const u8 *)slot);

    cli_hist_head = (u16)((write_idx + 1U) % CLI_HIST_PAGES);
    if (cli_hist_count < CLI_HIST_PAGES) {
        cli_hist_count++;
    }
}

/**
 * @brief Recalls the next older command on Up Arrow, saving live input to the
 *        shadow buffer on initial entry into the history table.
 */
static void cli_handle_up_arrow(void) {
    if ((cli_hist_count == 0U) || (cli_hist_offset >= cli_hist_count)) {
        cli_beep();
        return;
    }

    u16 target_offset = (u16)(cli_hist_offset + 1U);
    u16 slot_idx = cli_hist_index_from_offset(target_offset);
    if (cli_hist_slot_has_cmd(&cli_hist[slot_idx]) == 0U) {
        cli_beep();
        return;
    }

    if (cli_hist_offset == 0U) {
        memcpy(cli_shadow_buf, cli_buf, CLI_BUF_SIZE);
        cli_shadow_buf[CLI_MAX_CMD_LEN] = '\0';
    }

    cli_hist_offset = target_offset;
    cli_load_buf_from_str(cli_hist[slot_idx].cmd);
    cli_redraw_line();
}

/**
 * @brief Recalls the next newer command on Down Arrow, or restores the shadow
 *        buffer when escaping past the newest history entry.
 */
static void cli_handle_down_arrow(void) {
    if (cli_hist_offset == 0U) {
        cli_beep();
        return;
    }

    if (cli_hist_offset == 1U) {
        cli_hist_offset = 0U;
        cli_load_buf_from_str(cli_shadow_buf);
        cli_redraw_line();
        return;
    }

    u16 target_offset = (u16)(cli_hist_offset - 1U);
    u16 slot_idx = cli_hist_index_from_offset(target_offset);
    if (cli_hist_slot_has_cmd(&cli_hist[slot_idx]) == 0U) {
        cli_beep();
        return;
    }

    cli_hist_offset = target_offset;
    cli_load_buf_from_str(cli_hist[slot_idx].cmd);
    cli_redraw_line();
}

/**
 * @brief Moves the cursor one character left, or beeps at index 0.
 */
static void cli_handle_left_arrow(void) {
    if (cli_cursor == 0U) {
        cli_beep();
        return;
    }

    cli_cursor--;
    putchar('\b');
    fflush(stdout);
}

/**
 * @brief Moves the cursor one character right, or beeps at end of line/buffer.
 */
static void cli_handle_right_arrow(void) {
    if ((cli_cursor >= cli_len) || (cli_cursor >= CLI_MAX_CMD_LEN)) {
        cli_beep();
        return;
    }

    putchar((int)cli_buf[cli_cursor]);
    cli_cursor++;
    fflush(stdout);
}

/**
 * @brief Moves the cursor to index 0 (start of command buffer), or beeps.
 */
static void cli_handle_home(void) {
    if (cli_cursor == 0U) {
        cli_beep();
        return;
    }

    cli_term_move_left(cli_cursor);
    cli_cursor = 0U;
    fflush(stdout);
}

/**
 * @brief Moves the cursor to cli_len (end of current line), or beeps.
 */
static void cli_handle_end(void) {
    if (cli_cursor >= cli_len) {
        cli_beep();
        return;
    }

    printf("%s", &cli_buf[cli_cursor]);
    cli_cursor = cli_len;
    fflush(stdout);
}

/**
 * @brief Deletes the character under the cursor (Forward Delete), or beeps if
 *        nothing is at/to the right of the cursor.
 */
static void cli_handle_delete(void) {
    if (cli_cursor >= cli_len) {
        cli_beep();
        return;
    }

    u8 after_len = (u8)(cli_len - cli_cursor - 1U);
    if (after_len > 0U) {
        memmove(&cli_buf[cli_cursor],
                &cli_buf[cli_cursor + 1U],
                (size_t)after_len);
    }

    cli_len--;
    cli_buf[cli_len] = '\0';

    printf("%s ", &cli_buf[cli_cursor]);
    cli_term_move_left((u8)(after_len + 1U));
    fflush(stdout);
}

/**
 * @brief Escapes from the history table (restoring shadow buffer with cursor
 *        at end of line) or restores a mid-line cursor to the end of line.
 */
static void cli_handle_esc_key(void) {
    if (cli_hist_offset > 0U) {
        cli_hist_offset = 0U;
        cli_load_buf_from_str(cli_shadow_buf);
        cli_redraw_line();
        return;
    }

    if (cli_cursor < cli_len) {
        printf("%s", &cli_buf[cli_cursor]);
        cli_cursor = cli_len;
        fflush(stdout);
        return;
    }

    cli_beep();
}

/**
 * @brief Dispatches a completed CSI escape sequence final byte.
 * @param final_ch Final CSI byte in [0x40, 0x7E].
 */
static void cli_dispatch_csi(i32 final_ch) {
    if (cli_csi_complex != 0U) {
        return;
    }

    if (cli_csi_has_digit == 0U) {
        switch (final_ch) {
            case CLI_ANSI_ARROW_UP:
                cli_handle_up_arrow();
                break;
            case CLI_ANSI_ARROW_DOWN:
                cli_handle_down_arrow();
                break;
            case CLI_ANSI_ARROW_RIGHT:
                cli_handle_right_arrow();
                break;
            case CLI_ANSI_ARROW_LEFT:
                cli_handle_left_arrow();
                break;
            case CLI_ANSI_HOME:
                cli_handle_home();
                break;
            case CLI_ANSI_END:
                cli_handle_end();
                break;
            default:
                break;
        }
        return;
    }

    if (final_ch == CLI_ANSI_TILDE) {
        switch (cli_csi_param) {
            case CLI_VT_KEY_HOME_1:
            case CLI_VT_KEY_HOME_7:
                cli_handle_home();
                break;
            case CLI_VT_KEY_DELETE:
                cli_handle_delete();
                break;
            case CLI_VT_KEY_END_4:
            case CLI_VT_KEY_END_8:
                cli_handle_end();
                break;
            default:
                break;
        }
    }
}

/**
 * @brief Dispatches a completed SS3 escape sequence final byte (ESC O <ch>).
 * @param final_ch Final SS3 byte.
 */
static void cli_dispatch_ss3(i32 final_ch) {
    switch (final_ch) {
        case CLI_ANSI_ARROW_UP:
            cli_handle_up_arrow();
            break;
        case CLI_ANSI_ARROW_DOWN:
            cli_handle_down_arrow();
            break;
        case CLI_ANSI_ARROW_RIGHT:
            cli_handle_right_arrow();
            break;
        case CLI_ANSI_ARROW_LEFT:
            cli_handle_left_arrow();
            break;
        case CLI_ANSI_HOME:
            cli_handle_home();
            break;
        case CLI_ANSI_END:
        case CLI_ANSI_RXVT_END:
            cli_handle_end();
            break;
        default:
            break;
    }
}

/**
 * @brief Checks if a pending ESC state has timed out with no follow-up bytes.
 */
static void cli_check_esc_timeout(void) {
    if (cli_esc_state == CLI_ESC_NONE) {
        return;
    }

    if ((time_us_64() - cli_esc_time_us) > CLI_ESC_TIMEOUT_US) {
        cli_esc_state_t expired = cli_esc_state;
        cli_esc_state = CLI_ESC_NONE;
        cli_reset_csi_params();
        if (expired == CLI_ESC_SEEN) {
            cli_handle_esc_key();
        }
    }
}

/**
 * @brief Processes or discards bytes belonging to an ANSI escape sequence.
 * @param ch Incoming character code from stdio.
 * @return 1U if consumed as part of an escape sequence, 0U otherwise.
 */
static u8 cli_consume_escape(i32 ch) {
    if (cli_esc_state == CLI_ESC_NONE) {
        return 0U;
    }

    if ((time_us_64() - cli_esc_time_us) > CLI_ESC_TIMEOUT_US) {
        cli_esc_state_t expired = cli_esc_state;
        cli_esc_state = CLI_ESC_NONE;
        cli_reset_csi_params();
        if (expired == CLI_ESC_SEEN) {
            cli_handle_esc_key();
        }
        return 0U;
    }

    if (ch == CLI_ASCII_ESC) {
        cli_esc_state = CLI_ESC_SEEN;
        cli_reset_csi_params();
        cli_esc_time_us = time_us_64();
        return 1U;
    }

    if (cli_esc_state == CLI_ESC_SEEN) {
        cli_esc_time_us = time_us_64();
        cli_reset_csi_params();
        if (ch == '[') {
            cli_esc_state = CLI_ESC_CSI;
        } else if (ch == 'O') {
            cli_esc_state = CLI_ESC_SS3;
        } else {
            cli_esc_state = CLI_ESC_NONE;
        }
        return 1U;
    }

    if (cli_esc_state == CLI_ESC_CSI) {
        cli_esc_time_us = time_us_64();
        if ((ch >= '0') && (ch <= '9')) {
            cli_csi_has_digit = 1U;
            if (cli_csi_param < CLI_CSI_PARAM_LIMIT) {
                cli_csi_param = (u16)((cli_csi_param * 10U) +
                                      (u16)(ch - '0'));
            }
        } else if ((ch >= CLI_CSI_PARAM_MIN) && (ch <= CLI_CSI_PARAM_MAX)) {
            cli_csi_complex = 1U;
        } else if ((ch >= CLI_CSI_FINAL_MIN) && (ch <= CLI_CSI_FINAL_MAX)) {
            cli_esc_state = CLI_ESC_NONE;
            cli_dispatch_csi(ch);
        } else {
            cli_esc_state = CLI_ESC_NONE;
        }
        return 1U;
    }

    /* CLI_ESC_SS3 consumes a single final byte (e.g., ESC O A..D/H/F). */
    cli_esc_state = CLI_ESC_NONE;
    cli_dispatch_ss3(ch);
    return 1U;
}

/**
 * @brief Handles Enter/Return by advancing to a new line, copying the full
 *        cli_buf to out_cmd, recording history, and clearing input state.
 * @param out_cmd  Destination buffer for the submitted command string.
 * @param out_size Capacity of out_cmd in bytes (>= CLI_BUF_SIZE).
 */
static void cli_handle_enter(char *out_cmd, u8 out_size) {
    cli_buf[CLI_MAX_CMD_LEN] = '\0';
    if (cli_len <= CLI_MAX_CMD_LEN) {
        cli_buf[cli_len] = '\0';
    }

    printf("\r\n");
    fflush(stdout);

    memset(out_cmd, 0, out_size);
    memcpy(out_cmd, cli_buf, CLI_BUF_SIZE);
    out_cmd[out_size - 1U] = '\0';

    cli_hist_push();
    cli_hist_offset = 0U;
    memset(cli_shadow_buf, 0, sizeof(cli_shadow_buf));
    cli_reset_buffer();
}

/**
 * @brief Handles Backspace by removing the character preceding cli_cursor.
 */
static void cli_handle_backspace(void) {
    if (cli_cursor == 0U) {
        cli_beep();
        return;
    }

    if (cli_cursor == cli_len) {
        cli_len--;
        cli_cursor = cli_len;
        cli_buf[cli_len] = '\0';
        printf("%s", TERM_BKSP);
        fflush(stdout);
        return;
    }

    u8 tail_len = (u8)(cli_len - cli_cursor);
    memmove(&cli_buf[cli_cursor - 1U],
            &cli_buf[cli_cursor],
            (size_t)tail_len);
    cli_len--;
    cli_buf[cli_len] = '\0';
    cli_cursor--;

    putchar('\b');
    printf("%s ", &cli_buf[cli_cursor]);
    cli_term_move_left((u8)(tail_len + 1U));
    fflush(stdout);
}

/**
 * @brief Inserts a printable ASCII character at cli_cursor and updates line.
 * @param c Printable ASCII character in range [0x20, 0x7E].
 */
static void cli_handle_printable(char c) {
    if (cli_len >= CLI_MAX_CMD_LEN) {
        cli_buf[CLI_MAX_CMD_LEN] = '\0';
        cli_beep();
        return;
    }

    if (cli_cursor == cli_len) {
        cli_buf[cli_len] = c;
        cli_len++;
        cli_cursor = cli_len;
        cli_buf[cli_len] = '\0';
        putchar((int)c);
        fflush(stdout);
        return;
    }

    u8 tail_len = (u8)(cli_len - cli_cursor);
    memmove(&cli_buf[cli_cursor + 1U],
            &cli_buf[cli_cursor],
            (size_t)tail_len);
    cli_buf[cli_cursor] = c;
    cli_len++;
    cli_buf[cli_len] = '\0';

    printf("%s", &cli_buf[cli_cursor]);
    cli_cursor++;
    cli_term_move_left(tail_len);
    fflush(stdout);
}

////////////////////////////////////////////////////////////////////////////////
// PUBLIC FUNCTIONS
////////////////////////////////////////////////////////////////////////////////

/**
 * @brief Sets the prefix printed immediately before the "> " CLI prompt.
 * @param prefix Null-terminated prefix string (e.g., "0:/mitbih"), or
 *               NULL/"" to clear the prefix when unmounted.
 */
void cli_set_prompt_prefix(const char *prefix) {
    memset(cli_prompt_prefix, 0, sizeof(cli_prompt_prefix));
    if (prefix == NULL) {
        return;
    }

    u16 i = 0U;
    while ((i < (CLI_PREFIX_SIZE - 1U)) && (prefix[i] != '\0')) {
        cli_prompt_prefix[i] = prefix[i];
        i++;
    }
    cli_prompt_prefix[i] = '\0';
}

/**
 * @brief Scrolls the 79-column BME463 ASCII/UTF-8 welcome banner and current
 *        firmware version upon initial USB terminal connection.
 */
static void cli_print_welcome_banner(void) {
    static const char *const top_art[] = {
        "****************************************"
        "***************************************",
        "*  ███████████  ██████   ██████ ████████"
        "██ █████ █████   ████████   ████████  *",
        "* ░░███░░░░░███░░██████ ██████ ░░███░░░░"
        "░█░░███ ░░███   ███░░░░███ ███░░░░███ *",
        "*  ░███    ░███ ░███░█████░███  ░███  █ "
        "░  ░███  ░███ █░███   ░░░ ░░░    ░███ *",
        "*  ░██████████  ░███░░███ ░███  ░██████ "
        "   ░███████████░█████████    ██████░  *",
        "*  ░███░░░░░███ ░███ ░░░  ░███  ░███░░█ "
        "   ░░░░░░░███░█░███░░░░███  ░░░░░░███ *",
        "*  ░███    ░███ ░███      ░███  ░███ ░  "
        " █       ░███░ ░███   ░███ ███   ░███ *",
        "*  ███████████  █████     █████ ████████"
        "██       █████ ░░████████ ░░████████  *",
        "* ░░░░░░░░░░░  ░░░░░     ░░░░░ ░░░░░░░░░"
        "░       ░░░░░   ░░░░░░░░   ░░░░░░░░   *",
        "*                        ~~~ Computers i"
        "n Medicine ~~~                        *",
        "*                               SENDER F"
        "irmware                               *"
    };
    static const char *const bot_border =
        "****************************************"
        "***************************************";

    char ver_str[40] = {0};
    (void)snprintf(ver_str, sizeof(ver_str), "Version: %s",
                   BME463_FW_VERSION_STR);
    u16 vlen = (u16)strlen(ver_str);
    if (vlen > CLI_BANNER_INNER_W) {
        vlen = CLI_BANNER_INNER_W;
    }
    u16 left_pad  = (CLI_BANNER_INNER_W - vlen) / 2U;
    u16 right_pad = CLI_BANNER_INNER_W - vlen - left_pad;

    printf("\r\n");
    for (u8 i = 0U; i < (u8)(sizeof(top_art) / sizeof(top_art[0])); i++) {
        printf("%s\r\n", top_art[i]);
        fflush(stdout);
        sleep_ms(CLI_BANNER_DELAY_MS);
    }

    printf("*%*s%.*s%*s*\r\n",
           (int)left_pad, "",
           (int)vlen, ver_str,
           (int)right_pad, "");
    fflush(stdout);
    sleep_ms(CLI_BANNER_DELAY_MS);

    printf("%s\r\n"
           "Type 'help' for a list of commands.\r\n\n",
           bot_border);
    fflush(stdout);
}

/**
 * @brief Prints the prompt prefix and "> " CLI prompt, then flushes stdout.
 */
void cli_print_prompt(void) {
    printf("%s%s", cli_prompt_prefix, CLI_PROMPT);
    fflush(stdout);
}

/**
 * @brief Clears the active terminal line and reprints the current prompt,
 *        current live cli_buf contents, and exact cursor position.
 */
void cli_redraw_prompt_and_buf(void) {
    cli_redraw_line();
}

/**
 * @brief Scrubs all occupied command strings in the 512-page history cache
 *        while incrementing seq per scrubbed page to preserve wear tracking.
 * @return Number of occupied history pages scrubbed.
 */
u16 cli_clear_history(void) {
    u16 start_head   = cli_hist_head;
    u16 last_written = 0U;
    u16 scrubbed     = 0U;

    for (u16 step = 0U; step < CLI_HIST_PAGES; step++) {
        if ((step & CLI_WDT_SCRUB_MASK) == 0U) {
            bme463_hw_watchdog_kick();
        }

        u16 idx = (u16)((start_head + step) % CLI_HIST_PAGES);
        HistorySlot *slot = &cli_hist[idx];

        if ((cli_hist_slot_is_empty(slot) == 0U) &&
            (cli_hist_slot_has_cmd(slot) != 0U)) {
            slot->seq = cli_hist_next_seq;
            if (cli_hist_next_seq < 0xFFFFFFFFUL) {
                cli_hist_next_seq++;
            }
            memset(slot->cmd, 0, CLI_BUF_SIZE);
            slot->crc = cli_crc16((const u8 *)slot, CLI_CRC16_DATA_LEN);
            (void)cat24c256_write_page(idx, (const u8 *)slot);

            last_written = idx;
            scrubbed++;
        }
    }

    if (scrubbed > 0U) {
        cli_hist_head = (u16)((last_written + 1U) % CLI_HIST_PAGES);
    }
    cli_hist_count  = 0U;
    cli_hist_offset = 0U;
    memset(cli_shadow_buf, 0, sizeof(cli_shadow_buf));
    return scrubbed;
}

/**
 * @brief Initializes the CLI, loads the EEPROM history cache, waits for USB
 *        terminal connection, and prints the initial prompt.
 * @param wdt_reset Non-zero if the system rebooted due to a watchdog timeout.
 */
void cli_init(u8 wdt_reset) {
    _Static_assert(sizeof(cli_hist) == CAT24C256_TOTAL_BYTES,
                   "cli_hist size must equal CAT24C256_TOTAL_BYTES");

    cli_reset_buffer();
    memset(cli_shadow_buf, 0, sizeof(cli_shadow_buf));
    memset(cli_prompt_prefix, 0, sizeof(cli_prompt_prefix));
    cli_hist_offset = 0U;
    cli_prev_cr = 0U;
    cli_esc_state = CLI_ESC_NONE;
    cli_reset_csi_params();
    cli_esc_time_us = 0ULL;

    if (cat24c256_read_all((u8 *)cli_hist, (u32)sizeof(cli_hist)) == 0U) {
        memset(cli_hist, 0xFF, sizeof(cli_hist));
    }
    cli_rebuild_hist_from_cache();

    while (!stdio_usb_connected()) {
        tight_loop_contents();
    }

    sleep_ms(CLI_USB_SETTLE_MS);
    cli_was_connected  = 1U;
    cli_reconn_pending = 0U;
    cli_print_welcome_banner();
    if (wdt_reset != 0U) {
        PRINT_WAR("Watchdog intervened: system reset after command hang "
                  "or fault.");
    }
    cli_print_prompt();
}

/**
 * @brief Scans all 512 RAM history cache slots and computes CRC/wear health.
 * @param out_stats Non-NULL pointer populated with cache health metrics.
 */
void cli_get_cache_stats(cli_cache_stats_t *out_stats) {
    if (out_stats == NULL) {
        return;
    }

    u16 valid_cnt   = 0U;
    u16 empty_cnt   = 0U;
    u16 corrupt_cnt = 0U;
    u32 max_seq     = 0U;

    for (u16 i = 0U; i < CLI_HIST_PAGES; i++) {
        if (cli_hist_slot_is_empty(&cli_hist[i]) != 0U) {
            empty_cnt++;
        } else if (cli_hist_slot_valid(&cli_hist[i]) != 0U) {
            if (cli_hist[i].seq > max_seq) {
                max_seq = cli_hist[i].seq;
            }
            if (cli_hist[i].cmd[0] != '\0') {
                valid_cnt++;
            } else {
                empty_cnt++;
            }
        } else {
            corrupt_cnt++;
        }
    }

    f64 wear_pct = ((f64)max_seq * 100.0) / (f64)CAT24C256_CYCLE_BUDGET;
    f64 health   = 100.0 - wear_pct;
    if (health < 0.0) {
        health = 0.0;
    } else if (health > 100.0) {
        health = 100.0;
    }

    out_stats->valid_pages   = valid_cnt;
    out_stats->empty_pages   = empty_cnt;
    out_stats->corrupt_pages = corrupt_cnt;
    out_stats->total_pages   = CLI_HIST_PAGES;
    out_stats->max_seq       = max_seq;
    out_stats->health_pct    = health;
}

/**
 * @brief Non-blocking poll of USB serial input for the CLI.
 * @param out_cmd  Destination buffer receiving a completed command line.
 * @param out_size Capacity of out_cmd in bytes (must be >= CLI_BUF_SIZE).
 * @return 1U if Enter was pressed and out_cmd holds a null-terminated line,
 *         0U otherwise.
 */
u8 cli_poll(char *out_cmd, u8 out_size) {
    if ((out_cmd == NULL) || (out_size < CLI_BUF_SIZE)) {
        return 0U;
    }

    u8 connected = stdio_usb_connected() ? 1U : 0U;
    if (connected == 0U) {
        if (cli_was_connected != 0U) {
            cli_reset_buffer();
            memset(cli_shadow_buf, 0, sizeof(cli_shadow_buf));
            cli_hist_offset    = 0U;
            cli_prev_cr        = 0U;
            cli_esc_state      = CLI_ESC_NONE;
            cli_reset_csi_params();
            cli_esc_time_us    = 0ULL;
            cli_was_connected  = 0U;
            cli_reconn_pending = 0U;
        }
        return 0U;
    }

    if (cli_was_connected == 0U) {
        for (u8 d = 0U; d < CLI_DRAIN_BATCH_MAX; d++) {
            if (getchar_timeout_us(0U) == PICO_ERROR_TIMEOUT) {
                break;
            }
        }
        cli_reset_buffer();
        cli_was_connected  = 1U;
        cli_reconn_pending = 1U;
        cli_reconn_t0_us   = time_us_64();
        return 0U;
    }

    if (cli_reconn_pending != 0U) {
        for (u8 d = 0U; d < CLI_POLL_BATCH_MAX; d++) {
            if (getchar_timeout_us(0U) == PICO_ERROR_TIMEOUT) {
                break;
            }
        }
        if ((time_us_64() - cli_reconn_t0_us) >= CLI_RECONN_SETTLE_US) {
            cli_reconn_pending = 0U;
            cli_reset_buffer();
            cli_set_prompt_prefix(cmd_get_cwd());
            printf("\r\n");
            cli_print_prompt();
        }
        return 0U;
    }

    for (u8 step = 0U; step < CLI_POLL_BATCH_MAX; step++) {
        i32 ch = (i32)getchar_timeout_us(0U);
        if (ch == PICO_ERROR_TIMEOUT) {
            cli_check_esc_timeout();
            return 0U;
        }

        if (cli_consume_escape(ch) != 0U) {
            continue;
        }

        if ((ch == '\n') && (cli_prev_cr != 0U)) {
            cli_prev_cr = 0U;
            continue;
        }
        cli_prev_cr = 0U;

        if (ch == CLI_ASCII_ESC) {
            cli_esc_state = CLI_ESC_SEEN;
            cli_reset_csi_params();
            cli_esc_time_us = time_us_64();
            continue;
        }

        if ((ch == '\r') || (ch == '\n')) {
            if (ch == '\r') {
                cli_prev_cr = 1U;
            }
            cli_handle_enter(out_cmd, out_size);
            return 1U;
        }

        if ((ch == CLI_ASCII_BS) || (ch == CLI_ASCII_DEL)) {
            cli_handle_backspace();
            continue;
        }

        if ((ch >= CLI_ASCII_PRINT_MIN) && (ch <= CLI_ASCII_PRINT_MAX)) {
            cli_handle_printable((char)ch);
        }
    }

    return 0U;
}
