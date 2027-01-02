/**
 * @file bme463_cmd.h
 * @brief Command tokenization, table lookup, and handlers for BME463 CLI.
 *
 * @par Traceability
 * - User Needs: UN-01, UN-02, UN-03, UN-04, UN-05
 * - Requirements: SRS-RT-01, SRS-RT-04, SRS-SIG-01, SRS-SIG-05, SRS-SIG-06,
 *                 SRS-CLI-02, SRS-CLI-03, SRS-MEM-03, SRS-MEM-04, SRS-SYS-02
 * - Architecture: ARCH-04
 */

#ifndef BME463_CMD_H
#define BME463_CMD_H

////////////////////////////////////////////////////////////////////////////////
// INCLUDES
////////////////////////////////////////////////////////////////////////////////

#include "cust_types.h"

////////////////////////////////////////////////////////////////////////////////
// MACROS
////////////////////////////////////////////////////////////////////////////////

/* Maximum command line buffer size (57 chars + 1 null terminator). */
#define CMD_LINE_BUF_SIZE         58U

/* Maximum number of whitespace-delimited tokens in one command line. */
#define CMD_MAX_ARGS              30U

/* Buffer size for the mounted SD working directory path (e.g., "0:/dir"). */
#define CMD_CWD_SIZE              256U

/* Maximum entries printed by standard "ls" or "ls -d". */
#define CMD_LS_MAX_ENTRIES        64U

/* Maximum total directories printed by "ls -R". */
#define CMD_LS_MAX_RECURSIVE_DIRS 40U

/* Maximum directory depth traversed by iterative "ls -R". */
#define CMD_LS_MAX_DEPTH          5U

/* Maximum playable records printed by "reclist". */
#define CMD_RECLIST_MAX_ENTRIES   64U

/* Maximum sample frames printed by "recinfo -n <num>". */
#define CMD_RECINFO_MAX_SAMPLES   64U

////////////////////////////////////////////////////////////////////////////////
// TYPES
////////////////////////////////////////////////////////////////////////////////

typedef void (*cmd_handler_t)(u8 argc, char *argv[]);

typedef struct {
    const char   *name;       /* Command key string (NULL sentinel).       */
    cmd_handler_t handler;    /* Handler invoked when name == argv[0].     */
    u8            hidden;     /* 1U to omit from `help` command listing.   */
    u8            no_history; /* 1U to omit from CLI/EEPROM history cache. */
} cmd_entry_t;

////////////////////////////////////////////////////////////////////////////////
// PROTOTYPES
////////////////////////////////////////////////////////////////////////////////

/**
 * @brief Tokenizes a null-terminated command line and dispatches the handler.
 * @param line Null-terminated input command string.
 */
void cmd_process(const char *line);

/**
 * @brief Checks whether a submitted command line may be stored in history.
 * @param line Raw null-terminated input command string.
 * @return 1U if allowed in history, 0U if suppressed (`no_history` command).
 */
u8 cmd_should_save_history(const char *line);

/**
 * @brief Returns the active SD working directory ("" when unmounted).
 * @return Null-terminated path such as "" (unmounted) or "0:" / "0:/mitbih".
 */
const char *cmd_get_cwd(void);

/**
 * @brief Services asynchronous background fault notifications (such as a
 *        mid-playback microSD read failure), printing diagnostics and
 *        restoring the live CLI prompt and input buffer.
 */
void cmd_service_async_events(void);

#endif /* BME463_CMD_H */
