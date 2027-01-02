/**
 * @file bme463_cmd.c
 * @brief Command tokenization, lookup table, and built-in command handlers.
 *
 * @par Traceability
 * - **User Needs:** UN-01, UN-02, UN-03, UN-04, UN-05
 * - **SRS:** SRS-RT-01, SRS-RT-04, SRS-SIG-01, SRS-SIG-05, SRS-SIG-06,
 *            SRS-CLI-02, SRS-CLI-03, SRS-MEM-03, SRS-MEM-04, SRS-SYS-02
 * - **Architecture:** ARCH-04
 */

////////////////////////////////////////////////////////////////////////////////
// INCLUDES
////////////////////////////////////////////////////////////////////////////////

#include "bme463_cmd.h"

#include <inttypes.h>
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "ansi_terminal.h"
#include "bme463_cli.h"
#include "bme463_hw.h"
#include "bme463_noise.h"
#include "bme463_patchbay.h"
#include "bme463_stream.h"
#include "bme463_version.h"
#include "bme463_wavegen.h"
#include "bme463_wfdb.h"
#include "cat24c256.h"
#include "ff.h"
#include "diskio.h"
#include "f_util.h"
#include "hardware/spi.h"
#include "hw_config.h"
#include "mcp4728t.h"
#include "pico/stdlib.h"
#include "sd_card.h"
#include "slave_spi.h"

////////////////////////////////////////////////////////////////////////////////
// MACROS
////////////////////////////////////////////////////////////////////////////////

/* Hard iteration cap for the non-recursive "ls -R" loop. */
#define CMD_LS_MAX_ITER_STEPS 4096U

/* Compile-time upper bound on cmd_table[] entries for multi-column help. */
#define CMD_MAX_TABLE_ENTRIES 64U
#define CMD_HELP_MIN_COL_W    16U
#define CMD_HELP_COL_PAD      4U

/* Third-party sd_card_t.card_type codes assigned during SPI SD init. */
#define CMD_SD_TYPE_V1        1
#define CMD_SD_TYPE_V2        2
#define CMD_SD_TYPE_V2HC      3

/* Pattern buffer size allowing an appended ".hea" suffix for reclist. */
#define CMD_PAT_BUF_SIZE      (CMD_LINE_BUF_SIZE + 5U)

/* Formatting constants for 80-column recinfo tables. */
#define CMD_TERM_MAX_COLS     79U
#define CMD_TABLE_INDENT      4U
#define CMD_TABLE_COL_GAP     2U
#define CMD_SIG_LABEL_MAX     18U
#define CMD_COL_MIN_W_STD     7U
#define CMD_COL_MIN_W_WIDE    11U

_Static_assert(CMD_RECINFO_MAX_SAMPLES <= WFDB_MAX_PREVIEW_N,
               "CMD_RECINFO_MAX_SAMPLES exceeds WFDB_MAX_PREVIEW_N");
_Static_assert(CMD_CWD_SIZE == WFDB_PATH_SIZE,
               "CMD_CWD_SIZE must match WFDB_PATH_SIZE");

////////////////////////////////////////////////////////////////////////////////
// STATIC PROTOTYPES
////////////////////////////////////////////////////////////////////////////////

static void cmd_handle_anninfo(u8 argc, char *argv[]);
static void cmd_handle_cd(u8 argc, char *argv[]);
static void cmd_handle_clearall(u8 argc, char *argv[]);
static void cmd_handle_clearhistory(u8 argc, char *argv[]);
static void cmd_handle_clearnoise(u8 argc, char *argv[]);
static void cmd_handle_clearsig(u8 argc, char *argv[]);
static void cmd_handle_cls(u8 argc, char *argv[]);
static void cmd_handle_ecgsim(u8 argc, char *argv[]);
static void cmd_handle_help(u8 argc, char *argv[]);
static void cmd_handle_ls(u8 argc, char *argv[]);
static void cmd_handle_mount(u8 argc, char *argv[]);
static void cmd_handle_noise(u8 argc, char *argv[]);
static void cmd_handle_ping(u8 argc, char *argv[]);
static void cmd_handle_play(u8 argc, char *argv[]);
static void cmd_handle_recinfo(u8 argc, char *argv[]);
static void cmd_handle_reclist(u8 argc, char *argv[]);
static void cmd_handle_recload(u8 argc, char *argv[]);
static void cmd_handle_sparkles(u8 argc, char *argv[]);
static void cmd_handle_status(u8 argc, char *argv[]);
static void cmd_handle_stop(u8 argc, char *argv[]);
static void cmd_handle_unmount(u8 argc, char *argv[]);
static void cmd_handle_version(u8 argc, char *argv[]);
static void cmd_handle_wavegen(u8 argc, char *argv[]);

////////////////////////////////////////////////////////////////////////////////
// COMMAND TABLE
////////////////////////////////////////////////////////////////////////////////

/* NULL-terminated table of supported CLI commands. */
static const cmd_entry_t cmd_table[] = {
    {"anninfo",      cmd_handle_anninfo,      0U, 0U},
    {"cd",           cmd_handle_cd,           0U, 0U},
    {"clearall",     cmd_handle_clearall,     0U, 0U},
    {"clearhistory", cmd_handle_clearhistory, 0U, 1U},
    {"clearnoise",   cmd_handle_clearnoise,   0U, 0U},
    {"clearsig",     cmd_handle_clearsig,     0U, 0U},
    {"cls",          cmd_handle_cls,          0U, 1U},
    {"ecgsim",       cmd_handle_ecgsim,       0U, 0U},
    {"help",         cmd_handle_help,         0U, 0U},
    {"ls",           cmd_handle_ls,           0U, 0U},
    {"mount",        cmd_handle_mount,        0U, 0U},
    {"noise",        cmd_handle_noise,        0U, 0U},
    {"ping",         cmd_handle_ping,         0U, 0U},
    {"play",         cmd_handle_play,         0U, 0U},
    {"recinfo",      cmd_handle_recinfo,      0U, 0U},
    {"reclist",      cmd_handle_reclist,      0U, 0U},
    {"recload",      cmd_handle_recload,      0U, 0U},
    {"sparkles",     cmd_handle_sparkles,     1U, 1U},
    {"status",       cmd_handle_status,       0U, 0U},
    {"stop",         cmd_handle_stop,         0U, 0U},
    {"unmount",      cmd_handle_unmount,      0U, 0U},
    {"version",      cmd_handle_version,      0U, 0U},
    {"wavegen",      cmd_handle_wavegen,      0U, 0U},
    {NULL,           NULL,                    0U, 0U}
};

_Static_assert((sizeof(cmd_table) / sizeof(cmd_table[0])) <=
               CMD_MAX_TABLE_ENTRIES,
               "cmd_table exceeds CMD_MAX_TABLE_ENTRIES");

////////////////////////////////////////////////////////////////////////////////
// STATIC VARIABLES
////////////////////////////////////////////////////////////////////////////////

/* Active working directory string ("" when unmounted, "0:" at root). */
static char cmd_cwd[CMD_CWD_SIZE] = {0};

/* Cached ANNOTATORS extensions for the most recently listed directory. */
static wfdb_ann_cache_t cmd_ann_cache;

/* Shared FatFs FILINFO reused across ls/reclist to save stack space. */
static FILINFO cmd_shared_fno;

/* Explicit DIR stack for iterative directory traversal (zero recursion). */
static DIR cmd_ls_dir_stack[CMD_LS_MAX_DEPTH];

/* Static buffers for recinfo, anninfo, and SD ping to save stack space. */
static wfdb_rec_info_t    cmd_rec_info;
static wfdb_rec_ann_t     cmd_rec_anns[WFDB_MAX_ANN_EXTS];
static i32
    cmd_rec_samples[CMD_RECINFO_MAX_SAMPLES][WFDB_MAX_NSIG];
static wfdb_ann_summary_t cmd_ann_sum;
static wfdb_ann_item_t    cmd_ann_items[WFDB_MAX_PREVIEW_N];
static u8                 cmd_ping_sec_buf[512];

////////////////////////////////////////////////////////////////////////////////
// STATIC FUNCTIONS
////////////////////////////////////////////////////////////////////////////////

/**
 * @brief Sets cmd_cwd to a bounded copy of path (or clears if NULL).
 * @param path Null-terminated directory string.
 */
static void cmd_set_cwd(const char *path) {
    memset(cmd_cwd, 0, sizeof(cmd_cwd));
    if (path == NULL) {
        return;
    }

    u16 i = 0U;
    while ((i < (CMD_CWD_SIZE - 1U)) && (path[i] != '\0')) {
        cmd_cwd[i] = path[i];
        i++;
    }
    cmd_cwd[i] = '\0';
}

/**
 * @brief Converts a canonical path ("0:" or "0:/dir") to a FatFs root-safe
 *        path ("0:/" or "0:/dir").
 * @param canonical_path Null-terminated canonical path starting with "0:".
 * @return Pointer to FatFs path string.
 */
static const char *cmd_to_fatfs_path(const char *canonical_path) {
    if ((canonical_path == NULL) || (strcmp(canonical_path, "0:") == 0)) {
        return "0:/";
    }
    return canonical_path;
}

/**
 * @brief Checks whether the single SD card is currently mounted.
 * @return Pointer to mounted sd_card_t, or NULL if unmounted/unavailable.
 */
static sd_card_t *cmd_require_mounted(void) {
    sd_card_t *p_sd = sd_get_by_num(0U);
    if ((p_sd == NULL) || (!p_sd->mounted)) {
        PRINT_ERR("SD card is not mounted (run 'mount' first)");
        return NULL;
    }
    return p_sd;
}

/**
 * @brief Checks whether "-h" was passed as a standalone or combined flag.
 * @param argc Number of tokens in argv.
 * @param argv Array of token pointers.
 * @return 1U if "-h" is present in argv[1..argc-1], 0U otherwise.
 */
static u8 cmd_has_help_flag(u8 argc, char *argv[]) {
    if (argv == NULL) {
        return 0U;
    }

    for (u8 i = 1U; i < argc; i++) {
        if ((argv[i] != NULL) &&
            (argv[i][0] == '-') &&
            (argv[i][1] != '\0')) {
            for (u8 j = 1U; argv[i][j] != '\0'; j++) {
                if (argv[i][j] == 'h') {
                    return 1U;
                }
            }
        }
    }

    return 0U;
}

/**
 * @brief Checks if a string contains '*' or '?' wildcard characters.
 * @param str Null-terminated string to inspect.
 * @return 1U if a wildcard character is present, 0U otherwise.
 */
static u8 cmd_has_wildcard(const char *str) {
    if (str == NULL) {
        return 0U;
    }

    for (u16 i = 0U; str[i] != '\0'; i++) {
        if ((str[i] == '*') || (str[i] == '?')) {
            return 1U;
        }
    }

    return 0U;
}

/**
 * @brief Returns 1U if a FatFs entry is hidden, system, or dot-named.
 * @param fno Pointer to populated FILINFO structure.
 * @return 1U if entry should be hidden from output, 0U otherwise.
 */
static u8 cmd_is_hidden_entry(const FILINFO *fno) {
    if ((fno == NULL) || (fno->fname[0] == '\0')) {
        return 1U;
    }

    if (fno->fname[0] == '.') {
        return 1U;
    }

    if ((fno->fattrib & (AM_HID | AM_SYS)) != 0U) {
        return 1U;
    }

    return 0U;
}

/**
 * @brief Resolves a relative or absolute ("0:...") path into canonical form
 *        ("0:" for root, "0:/sub/dir" for subdirectories). Beeps and aborts
 *        immediately if ".." attempts to traverse above root "0:".
 * @param cmd_name Calling command name for error messages.
 * @param raw_path Input path string to resolve.
 * @param out_path Output buffer of size CMD_CWD_SIZE.
 * @return 1U on success, 0U on error (error already printed).
 */
static u8 cmd_resolve_path(const char *cmd_name,
                           const char *raw_path,
                           char *out_path) {
    if ((cmd_name == NULL) || (raw_path == NULL) || (out_path == NULL)) {
        return 0U;
    }

    memset(out_path, 0, CMD_CWD_SIZE);
    u16 idx = 0U;

    if ((raw_path[0] == '0') && (raw_path[1] == ':')) {
        out_path[0] = '0';
        out_path[1] = ':';
        out_path[2] = '\0';
        idx = 2U;
    } else if (strchr(raw_path, ':') != NULL) {
        PRINT_ERR("%s: invalid drive in [%s] (expected 0:)",
                  cmd_name, raw_path);
        return 0U;
    } else if (raw_path[0] == '/') {
        out_path[0] = '0';
        out_path[1] = ':';
        out_path[2] = '\0';
        idx = 1U;
    } else {
        const char *base = (cmd_cwd[0] != '\0') ? cmd_cwd : "0:";
        u16 k = 0U;
        while ((k < (CMD_CWD_SIZE - 1U)) && (base[k] != '\0')) {
            out_path[k] = base[k];
            k++;
        }
        out_path[k] = '\0';
        idx = 0U;
    }

    u16 out_len = (u16)strlen(out_path);

    while (raw_path[idx] != '\0') {
        while (raw_path[idx] == '/') {
            idx++;
        }
        if (raw_path[idx] == '\0') {
            break;
        }

        u16 seg_start = idx;
        while ((raw_path[idx] != '\0') && (raw_path[idx] != '/')) {
            idx++;
        }
        u16 seg_len = (u16)(idx - seg_start);

        if ((seg_len == 1U) && (raw_path[seg_start] == '.')) {
            continue;
        }

        if ((seg_len == 2U) &&
            (raw_path[seg_start] == '.') &&
            (raw_path[seg_start + 1U] == '.')) {
            if (out_len <= 2U) {
                printf("%s", TERM_BEEP);
                PRINT_ERR("%s: cannot move above root directory 0:",
                          cmd_name);
                return 0U;
            }

            while ((out_len > 2U) && (out_path[out_len - 1U] != '/')) {
                out_len--;
            }
            if ((out_len > 2U) && (out_path[out_len - 1U] == '/')) {
                out_len--;
            }
            out_path[out_len] = '\0';
            continue;
        }

        if ((out_len + 1U + seg_len) >= CMD_CWD_SIZE) {
            PRINT_ERR("%s: path exceeds maximum length (%u)",
                      cmd_name, (u16)(CMD_CWD_SIZE - 1U));
            return 0U;
        }

        out_path[out_len] = '/';
        memcpy(&out_path[out_len + 1U], &raw_path[seg_start], seg_len);
        out_len = (u16)(out_len + 1U + seg_len);
        out_path[out_len] = '\0';
    }

    return 1U;
}

/**
 * @brief Resolves an optional "[path|pattern]" argument into a canonical
 *        directory path and filename/record pattern.
 * @param cmd_name   Command name for error messages ("ls" or "reclist").
 * @param target     User target string (or NULL for active working directory).
 * @param out_dir    Output canonical directory buffer (CMD_CWD_SIZE bytes).
 * @param out_pat    Output pattern buffer (CMD_LINE_BUF_SIZE bytes).
 * @param out_is_dir Set to 1U if target resolved to an existing directory.
 * @return 1U on success, 0U on error (error already printed).
 */
static u8 cmd_split_dir_and_pattern(const char *cmd_name,
                                    const char *target,
                                    char *out_dir,
                                    char *out_pat,
                                    u8 *out_is_dir) {
    if ((cmd_name == NULL) || (out_dir == NULL) ||
        (out_pat == NULL) || (out_is_dir == NULL)) {
        return 0U;
    }

    memset(out_dir, 0, CMD_CWD_SIZE);
    memset(out_pat, 0, CMD_LINE_BUF_SIZE);
    const char *base_cwd = (cmd_cwd[0] != '\0') ? cmd_cwd : "0:";

    if (target == NULL) {
        strncpy(out_dir, base_cwd, CMD_CWD_SIZE - 1U);
        out_pat[0] = '*';
        *out_is_dir = 1U;
        return 1U;
    }

    if (cmd_has_wildcard(target) != 0U) {
        *out_is_dir = 0U;
        const char *last_slash = strrchr(target, '/');
        if (last_slash != NULL) {
            u16 dir_len = (u16)(last_slash - target);
            char dir_part[CMD_LINE_BUF_SIZE] = {0};
            if (dir_len == 0U) {
                dir_part[0] = '/';
            } else if ((dir_len == 2U) &&
                       (target[0] == '0') &&
                       (target[1] == ':')) {
                memcpy(dir_part, "0:/", 3U);
            } else {
                memcpy(dir_part, target, dir_len);
                dir_part[dir_len] = '\0';
            }

            if (cmd_has_wildcard(dir_part) != 0U) {
                PRINT_ERR("%s: wildcards only supported in final pattern",
                          cmd_name);
                return 0U;
            }
            if (cmd_resolve_path(cmd_name, dir_part, out_dir) == 0U) {
                return 0U;
            }
            strncpy(out_pat, last_slash + 1, CMD_LINE_BUF_SIZE - 1U);
        } else if ((target[0] == '0') && (target[1] == ':')) {
            memcpy(out_dir, "0:", 3U);
            strncpy(out_pat, &target[2], CMD_LINE_BUF_SIZE - 1U);
        } else {
            strncpy(out_dir, base_cwd, CMD_CWD_SIZE - 1U);
            strncpy(out_pat, target, CMD_LINE_BUF_SIZE - 1U);
        }

        if (out_pat[0] == '\0') {
            PRINT_ERR("%s: invalid pattern [%s]", cmd_name, target);
            return 0U;
        }
        return 1U;
    }

    if (cmd_resolve_path(cmd_name, target, out_dir) == 0U) {
        return 0U;
    }

    if (f_opendir(&cmd_ls_dir_stack[0],
                  cmd_to_fatfs_path(out_dir)) == FR_OK) {
        (void)f_closedir(&cmd_ls_dir_stack[0]);
        out_pat[0] = '*';
        *out_is_dir = 1U;
        return 1U;
    }

    *out_is_dir = 0U;
    char *split_slash = strrchr(out_dir, '/');
    if (split_slash == NULL) {
        PRINT_ERR("%s: cannot access [%s]: No such file or directory",
                  cmd_name, target);
        return 0U;
    }

    strncpy(out_pat, split_slash + 1, CMD_LINE_BUF_SIZE - 1U);
    if (split_slash == &out_dir[2]) {
        out_dir[2] = '\0';
    } else {
        *split_slash = '\0';
    }

    return 1U;
}

/**
 * @brief Prints one directory or file entry using WFDB header/annotator rules.
 * @param dir_path Canonical directory path containing fno.
 * @param fno      Pointer to populated FILINFO structure.
 */
static void cmd_ls_print_entry(const char *dir_path, const FILINFO *fno) {
    if ((dir_path == NULL) || (fno == NULL)) {
        return;
    }

    if ((fno->fattrib & AM_DIR) != 0U) {
        printf("%s/\r\n", fno->fname);
        return;
    }

    wfdb_file_role_t role = wfdb_classify_file(dir_path,
                                               fno->fname,
                                               &cmd_ann_cache);
    if (role == WFDB_ROLE_DATA) {
        PRINT_REC("%s", fno->fname);
    } else if (role == WFDB_ROLE_ANNOT) {
        PRINT_ANN("%s", fno->fname);
    } else {
        printf("%s\r\n", fno->fname);
    }
}

/**
 * @brief Lists entries in a single directory with optional wildcard and -d.
 * @param dir_path   Canonical directory path ("0:" or "0:/dir").
 * @param pattern    Wildcard/name pattern ("*" for all).
 * @param dirs_only  Non-zero when "-d" is set (subdirectories only).
 * @param exact_mode Non-zero when target was a specific non-wildcard name.
 * @param raw_target Original user target argument for error reporting.
 */
static void cmd_ls_single(const char *dir_path,
                          const char *pattern,
                          u8 dirs_only,
                          u8 exact_mode,
                          const char *raw_target) {
    const char *open_path = cmd_to_fatfs_path(dir_path);
    const char *pat = ((pattern != NULL) && (pattern[0] != '\0'))
                      ? pattern : "*";

    if (dirs_only == 0U) {
        wfdb_refresh_annotators(dir_path, &cmd_ann_cache);
    }

    FRESULT fr = f_findfirst(&cmd_ls_dir_stack[0], &cmd_shared_fno,
                             open_path, pat);
    if (fr != FR_OK) {
        PRINT_ERR("ls: cannot open [%s]: %s", dir_path, FRESULT_str(fr));
        return;
    }

    u16 printed = 0U;
    while ((fr == FR_OK) && (cmd_shared_fno.fname[0] != '\0')) {
        if (cmd_is_hidden_entry(&cmd_shared_fno) == 0U) {
            u8 is_dir = ((cmd_shared_fno.fattrib & AM_DIR) != 0U) ? 1U : 0U;
            if ((dirs_only == 0U) || (is_dir != 0U)) {
                if (printed >= CMD_LS_MAX_ENTRIES) {
                    PRINT_WAR("Too many entries (limit %u; "
                              "try 'ls <pattern>' to filter)",
                              (u16)CMD_LS_MAX_ENTRIES);
                    break;
                }
                cmd_ls_print_entry(dir_path, &cmd_shared_fno);
                printed++;
            }
        }
        fr = f_findnext(&cmd_ls_dir_stack[0], &cmd_shared_fno);
    }

    (void)f_closedir(&cmd_ls_dir_stack[0]);

    if (fr != FR_OK) {
        PRINT_ERR("ls: error reading [%s]: %s", dir_path, FRESULT_str(fr));
        return;
    }

    if (printed == 0U) {
        if ((exact_mode != 0U) && (raw_target != NULL)) {
            PRINT_ERR("ls: cannot access [%s]: No such file or directory",
                      raw_target);
        } else if ((cmd_has_wildcard(pat) != 0U) && (strcmp(pat, "*") != 0)) {
            PRINT_WAR("No matching entries for [%s]", pat);
        }
    }
}

/**
 * @brief Iteratively walks and prints valid subdirectories up to
 *        CMD_LS_MAX_DEPTH and CMD_LS_MAX_RECURSIVE_DIRS without recursion.
 * @param start_dir Canonical starting directory ("0:" or "0:/dir").
 */
static void cmd_ls_recursive(const char *start_dir) {
    static char cur_path[CMD_CWD_SIZE];
    memset(cur_path, 0, sizeof(cur_path));
    u16 saved_len[CMD_LS_MAX_DEPTH] = {0};

    u16 k = 0U;
    while ((k < (CMD_CWD_SIZE - 1U)) && (start_dir[k] != '\0')) {
        cur_path[k] = start_dir[k];
        k++;
    }
    cur_path[k] = '\0';

    FRESULT fr = f_opendir(&cmd_ls_dir_stack[0], cmd_to_fatfs_path(cur_path));
    if (fr != FR_OK) {
        PRINT_ERR("ls: cannot open [%s]: %s", cur_path, FRESULT_str(fr));
        return;
    }

    u8 depth = 0U;
    u8 active = 1U;
    u16 dir_count = 0U;

    for (u32 step = 0U;
         (step < CMD_LS_MAX_ITER_STEPS) && (active != 0U);
         step++) {
        fr = f_readdir(&cmd_ls_dir_stack[depth], &cmd_shared_fno);
        if ((fr != FR_OK) || (cmd_shared_fno.fname[0] == '\0')) {
            (void)f_closedir(&cmd_ls_dir_stack[depth]);
            if (depth == 0U) {
                active = 0U;
            } else {
                depth--;
                cur_path[saved_len[depth]] = '\0';
            }
            continue;
        }

        if (cmd_is_hidden_entry(&cmd_shared_fno) != 0U) {
            continue;
        }

        if ((cmd_shared_fno.fattrib & AM_DIR) == 0U) {
            continue;
        }

        if (dir_count >= CMD_LS_MAX_RECURSIVE_DIRS) {
            PRINT_WAR("Too many directories (showing first %u)",
                      (u16)CMD_LS_MAX_RECURSIVE_DIRS);
            break;
        }

        for (u8 indent = 0U; indent < depth; indent++) {
            printf("  ");
        }
        printf("%s/\r\n", cmd_shared_fno.fname);
        dir_count++;

        if ((depth + 1U) < CMD_LS_MAX_DEPTH) {
            u16 cur_len = (u16)strlen(cur_path);
            u16 name_len = (u16)strlen(cmd_shared_fno.fname);
            if ((cur_len + 1U + name_len) < CMD_CWD_SIZE) {
                saved_len[depth] = cur_len;
                cur_path[cur_len] = '/';
                memcpy(&cur_path[cur_len + 1U],
                       cmd_shared_fno.fname,
                       name_len + 1U);

                if (f_opendir(&cmd_ls_dir_stack[depth + 1U],
                              cur_path) == FR_OK) {
                    depth++;
                } else {
                    cur_path[cur_len] = '\0';
                }
            }
        }
    }

    if (active != 0U) {
        while (true) {
            (void)f_closedir(&cmd_ls_dir_stack[depth]);
            if (depth == 0U) {
                break;
            }
            depth--;
        }
    }
}

/**
 * @brief Splits a mutable command buffer in-place on spaces and tabs.
 * @param buf      Mutable, null-terminated command buffer.
 * @param argv     Output array of token pointers (size >= max_args + 1).
 * @param max_args Maximum tokens to extract.
 * @return Number of tokens placed in argv (0 if line is empty/blank).
 */
static u8 cmd_tokenize(char *buf, char *argv[], u8 max_args) {
    u8 argc = 0U;
    u8 i = 0U;

    if ((buf == NULL) || (argv == NULL) || (max_args == 0U)) {
        return 0U;
    }

    while ((buf[i] != '\0') && (i < (CMD_LINE_BUF_SIZE - 1U))) {
        while (((buf[i] == ' ') || (buf[i] == '\t')) &&
               (i < (CMD_LINE_BUF_SIZE - 1U))) {
            i++;
        }

        if ((buf[i] == '\0') || (argc >= max_args)) {
            break;
        }

        argv[argc] = &buf[i];
        argc++;

        while ((buf[i] != '\0') &&
               (buf[i] != ' ') &&
               (buf[i] != '\t') &&
               (i < (CMD_LINE_BUF_SIZE - 1U))) {
            i++;
        }

        if (buf[i] != '\0') {
            buf[i] = '\0';
            i++;
        }
    }

    argv[argc] = NULL;
    return argc;
}

/**
 * @brief Changes the active working directory on the 0: drive.
 * @param argc Token count.
 * @param argv Token array.
 */
static void cmd_handle_cd(u8 argc, char *argv[]) {
    if (cmd_has_help_flag(argc, argv) != 0U) {
        printf("Usage: cd [-h] [path]\r\n"
               "  Changes the working directory on the 0: drive.\r\n"
               "  With no path, returns to the root directory (0:).\r\n"
               "  -h  Display this help message.\r\n");
        return;
    }

    for (u8 i = 1U; i < argc; i++) {
        if ((argv[i][0] == '-') && (argv[i][1] != '\0')) {
            PRINT_ERR("cd: unsupported option [%s] (use 'cd -h')", argv[i]);
            return;
        }
    }

    if (argc > 2U) {
        PRINT_ERR("cd: too many arguments (use 'cd -h')");
        return;
    }

    if (cmd_require_mounted() == NULL) {
        return;
    }

    if (argc == 1U) {
        (void)f_chdir("0:/");
        cmd_set_cwd("0:");
        return;
    }

    static char resolved[CMD_CWD_SIZE];
    if (cmd_resolve_path("cd", argv[1], resolved) == 0U) {
        return;
    }

    const char *fat_path = cmd_to_fatfs_path(resolved);
    FRESULT fr = f_opendir(&cmd_ls_dir_stack[0], fat_path);
    if (fr != FR_OK) {
        PRINT_ERR("cd: cannot access [%s]: %s", argv[1], FRESULT_str(fr));
        return;
    }
    (void)f_closedir(&cmd_ls_dir_stack[0]);

    (void)f_chdir(fat_path);
    cmd_set_cwd(resolved);
}

/**
 * @brief Lists all visible commands in cmd_table in a compact multi-column
 *        grid (< 80 cols) followed by a '-h' usage tip.
 * @param argc Token count (unused).
 * @param argv Token array (unused).
 */
static void cmd_handle_help(u8 argc, char *argv[]) {
    u8 vis_idx[CMD_MAX_TABLE_ENTRIES];
    u8 vis_cnt = 0U;
    u8 max_len = 0U;

    (void)argc;
    (void)argv;

    for (u8 i = 0U;
         (i < CMD_MAX_TABLE_ENTRIES) && (cmd_table[i].name != NULL);
         i++) {
        if (cmd_table[i].hidden == 0U) {
            u8 nlen = (u8)strlen(cmd_table[i].name);
            if (nlen > max_len) {
                max_len = nlen;
            }
            vis_idx[vis_cnt] = i;
            vis_cnt++;
        }
    }

    u8 col_w = (u8)(max_len + CMD_HELP_COL_PAD);
    if (col_w < CMD_HELP_MIN_COL_W) {
        col_w = CMD_HELP_MIN_COL_W;
    }

    u8 avail_w  = (u8)(CMD_TERM_MAX_COLS - 2U);
    u8 num_cols = (col_w <= avail_w) ? (u8)(avail_w / col_w) : 1U;
    if (num_cols == 0U) {
        num_cols = 1U;
    }
    u8 num_rows = (u8)((vis_cnt + num_cols - 1U) / num_cols);

    printf("Available commands:\r\n");
    for (u8 r = 0U; r < num_rows; r++) {
        printf("  ");
        for (u8 c = 0U; c < num_cols; c++) {
            u16 slot = (u16)c * (u16)num_rows + (u16)r;
            if (slot < (u16)vis_cnt) {
                const char *name = cmd_table[vis_idx[slot]].name;
                u16 next_slot = slot + (u16)num_rows;
                if (((c + 1U) < num_cols) && (next_slot < (u16)vis_cnt)) {
                    printf("%-*s", (int)col_w, name);
                } else {
                    printf("%s", name);
                }
            }
        }
        printf("\r\n");
    }
    printf("\r\nUse '-h' with any command to get a help message.\r\n\r\n");
}

/**
 * @brief Clears the terminal display and homes the cursor (omitted from
 *        command history).
 * @param argc Token count.
 * @param argv Token array.
 */
static void cmd_handle_cls(u8 argc, char *argv[]) {
    if (cmd_has_help_flag(argc, argv) != 0U) {
        printf("Usage: cls [-h]\r\n"
               "  Clears the terminal screen (not saved in history).\r\n"
               "  -h  Display this help message.\r\n");
        return;
    }

    if (argc > 1U) {
        PRINT_ERR("cls: unexpected argument [%s] (use 'cls -h')", argv[1]);
        return;
    }

    printf("%s", TERM_CLRS);
}

/**
 * @brief Lists directory entries with support for -h, -d, -R, and wildcards.
 * @param argc Token count.
 * @param argv Token array.
 */
static void cmd_handle_ls(u8 argc, char *argv[]) {
    if (cmd_has_help_flag(argc, argv) != 0U) {
        printf("Usage: ls [-h] [-d] [-R] [path|pattern]\r\n"
               "  Lists files and directories on the 0: drive.\r\n"
               "  Supports '*' and '?' wildcards (e.g., ls 10*, ls *.hea).\r\n"
               "  -h  Display this help message.\r\n"
               "  -d  List subdirectories only in the target directory.\r\n"
               "  -R  Recursively list directory tree (max depth %u).\r\n",
               (u16)CMD_LS_MAX_DEPTH);
        return;
    }

    u8 flag_dirs_only = 0U;
    u8 flag_recursive = 0U;
    const char *target = NULL;

    for (u8 i = 1U; i < argc; i++) {
        if ((argv[i][0] == '-') && (argv[i][1] != '\0')) {
            for (u8 j = 1U; argv[i][j] != '\0'; j++) {
                if (argv[i][j] == 'd') {
                    flag_dirs_only = 1U;
                } else if (argv[i][j] == 'R') {
                    flag_recursive = 1U;
                } else {
                    PRINT_ERR("ls: unsupported option [-%c] (use 'ls -h')",
                              argv[i][j]);
                    return;
                }
            }
        } else if (target == NULL) {
            target = argv[i];
        } else {
            PRINT_ERR("ls: too many arguments (use 'ls -h')");
            return;
        }
    }

    if (cmd_require_mounted() == NULL) {
        return;
    }

    if ((flag_recursive != 0U) && (cmd_has_wildcard(target) != 0U)) {
        PRINT_ERR("ls: wildcards cannot be combined with -R");
        return;
    }

    static char resolved_dir[CMD_CWD_SIZE];
    char pattern_buf[CMD_LINE_BUF_SIZE] = {0};
    u8 is_dir = 0U;
    if (cmd_split_dir_and_pattern("ls", target, resolved_dir,
                                  pattern_buf, &is_dir) == 0U) {
        return;
    }

    if (flag_recursive != 0U) {
        if (is_dir == 0U) {
            PRINT_ERR("ls: cannot open directory [%s]", target);
            return;
        }
        cmd_ls_recursive(resolved_dir);
        return;
    }

    u8 exact_mode = ((target != NULL) &&
                     (is_dir == 0U) &&
                     (cmd_has_wildcard(target) == 0U)) ? 1U : 0U;
    cmd_ls_single(resolved_dir, pattern_buf, flag_dirs_only,
                  exact_mode, target);
}

/**
 * @brief Parses a strict base-10 non-negative integer string into *out_val.
 * @param str     Null-terminated string containing digits only.
 * @param out_val Destination u32 value.
 * @return 1U if str is non-empty digits without u32 overflow, 0U otherwise.
 */
static u8 cmd_parse_u32_strict(const char *str, u32 *out_val) {
    if ((str == NULL) || (str[0] == '\0') || (out_val == NULL)) {
        return 0U;
    }

    u32 val = 0U;
    for (u16 i = 0U; str[i] != '\0'; i++) {
        if ((str[i] < '0') || (str[i] > '9')) {
            return 0U;
        }
        u32 digit = (u32)(str[i] - '0');
        if (val > ((0xFFFFFFFFUL - digit) / 10UL)) {
            return 0U;
        }
        val = (val * 10UL) + digit;
    }

    *out_val = val;
    return 1U;
}

/**
 * @brief Prints formatted WFDB record info, annotators, and sample columns
 *        wrapped cleanly within 80 terminal columns.
 * @param info        Loaded WFDB record metadata.
 * @param anns        Discovered annotator entries for this record.
 * @param ann_count   Number of valid entries in anns.
 * @param frames_read Number of decoded sample frames in cmd_rec_samples.
 */
static void cmd_print_recinfo(const wfdb_rec_info_t *info,
                              const wfdb_rec_ann_t *anns,
                              u8 ann_count,
                              u8 frames_read) {
    u8 bits = wfdb_fmt_bit_width(info->fmt);
    u32 fs_int = (u32)info->fs;

    if ((f32)fs_int == info->fs) {
        printf(TERM_REC "%s" TERM_RST
               " ~~~ Bit = %u ~~~ Fs = %" PRIu32 " Hz ~~~ Len = %" PRIu32
               "\r\n",
               info->data_fname,
               (u16)bits,
               fs_int,
               info->nsamp);
    } else {
        printf(TERM_REC "%s" TERM_RST
               " ~~~ Bit = %u ~~~ Fs = %.2f Hz ~~~ Len = %" PRIu32 "\r\n",
               info->data_fname,
               (u16)bits,
               (double)info->fs,
               info->nsamp);
    }

    printf("Annotators found: %u\r\n", (u16)ann_count);
    for (u8 a = 0U; a < ann_count; a++) {
        u16 fn_len = (u16)strlen(anns[a].fname);
        u16 prefix_cols = (u16)(CMD_TABLE_INDENT + fn_len + 3U);
        u16 max_desc = (prefix_cols < CMD_TERM_MAX_COLS)
                       ? (u16)(CMD_TERM_MAX_COLS - prefix_cols) : 0U;
        printf("    " TERM_ANN "%s" TERM_RST " - %.*s\r\n",
               anns[a].fname,
               (int)max_desc,
               anns[a].desc);
    }

    printf("Signals found: %u\r\n", (u16)info->nsig);

    u8 min_w = (bits > 16U) ? CMD_COL_MIN_W_WIDE : CMD_COL_MIN_W_STD;
    u8 col_w[WFDB_MAX_NSIG] = {0};
    u8 lbl_len[WFDB_MAX_NSIG] = {0};
    u8 pfx_len[WFDB_MAX_NSIG] = {0};

    for (u8 s = 0U; s < info->nsig; s++) {
        u8 sig_num = (u8)(s + 1U);
        pfx_len[s] = (sig_num >= 10U) ? 5U : 4U; /* "[1] " vs "[10] " */

        size_t dlen = strlen(info->sigs[s].desc);
        if (dlen > CMD_SIG_LABEL_MAX) {
            dlen = CMD_SIG_LABEL_MAX;
        }
        lbl_len[s] = (u8)dlen;

        u8 vis_w = (u8)(pfx_len[s] + lbl_len[s]);
        col_w[s] = (vis_w > min_w) ? vis_w : min_w;
    }

    u8 start_sig = 0U;
    while (start_sig < info->nsig) {
        u16 used_cols = CMD_TABLE_INDENT;
        u8 end_sig = start_sig;

        while (end_sig < info->nsig) {
            u16 gap = (end_sig > start_sig) ? CMD_TABLE_COL_GAP : 0U;
            if ((end_sig > start_sig) &&
                ((used_cols + gap + col_w[end_sig]) > CMD_TERM_MAX_COLS)) {
                break;
            }
            used_cols = (u16)(used_cols + gap + col_w[end_sig]);
            end_sig++;
        }

        if ((start_sig > 0U) && (frames_read > 0U)) {
            printf("\r\n");
        }

        /* Print "[N] " + cyan signal label row for this column group. */
        printf("    ");
        for (u8 s = start_sig; s < end_sig; s++) {
            if (s > start_sig) {
                printf("  ");
            }
            u8 vis_w = (u8)(pfx_len[s] + lbl_len[s]);
            u8 pad = (u8)(col_w[s] - vis_w);
            for (u8 p = 0U; p < pad; p++) {
                putchar(' ');
            }
            printf("[%u] " TERM_DES "%.*s" TERM_RST,
                   (u16)(s + 1U),
                   (int)lbl_len[s],
                   info->sigs[s].desc);
        }
        printf("\r\n");

        /* Print sample value rows aligned beneath signal labels. */
        for (u8 f = 0U; f < frames_read; f++) {
            printf("    ");
            for (u8 s = start_sig; s < end_sig; s++) {
                if (s > start_sig) {
                    printf("  ");
                }
                printf("%*" PRId32, (int)col_w[s], cmd_rec_samples[f][s]);
            }
            printf("\r\n");
        }

        start_sig = end_sig;
    }
}

/**
 * @brief Displays WFDB record metadata, associated annotators, and optional
 *        initial sample frames.
 * @param argc Token count.
 * @param argv Token array.
 */
static void cmd_handle_recinfo(u8 argc, char *argv[]) {
    if (cmd_has_help_flag(argc, argv) != 0U) {
        printf("Usage: recinfo [-h] [-n <num>] <record>\r\n"
               "  Displays WFDB record metadata, annotators, and samples.\r\n"
               "  Accepts a record path with or without .hea/.dat/.mat.\r\n"
               "  -h        Display this help message.\r\n"
               "  -n <num>  Print first <num> sample frames (0..%u).\r\n",
               (u16)CMD_RECINFO_MAX_SAMPLES);
        return;
    }

    const char *target = NULL;
    u8 num_frames = 0U;
    u8 seen_n_flag = 0U;

    for (u8 i = 1U; i < argc; i++) {
        if (strcmp(argv[i], "-n") == 0) {
            if (seen_n_flag != 0U) {
                PRINT_ERR("recinfo: duplicate [-n] option");
                return;
            }
            seen_n_flag = 1U;
            if ((i + 1U) >= argc) {
                PRINT_ERR("recinfo: option [-n] requires a count (0..%u)",
                          (u16)CMD_RECINFO_MAX_SAMPLES);
                return;
            }
            i++;
            u32 parsed_n = 0U;
            if (cmd_parse_u32_strict(argv[i], &parsed_n) == 0U) {
                PRINT_ERR("recinfo: invalid sample count [%s]", argv[i]);
                return;
            }
            if (parsed_n > CMD_RECINFO_MAX_SAMPLES) {
                PRINT_ERR("recinfo: sample count %" PRIu32
                          " exceeds maximum (%u)",
                          parsed_n,
                          (u16)CMD_RECINFO_MAX_SAMPLES);
                return;
            }
            num_frames = (u8)parsed_n;
        } else if ((argv[i][0] == '-') && (argv[i][1] != '\0')) {
            PRINT_ERR("recinfo: unsupported option [%s] (use 'recinfo -h')",
                      argv[i]);
            return;
        } else if (target == NULL) {
            target = argv[i];
        } else {
            PRINT_ERR("recinfo: too many arguments (use 'recinfo -h')");
            return;
        }
    }

    if (target == NULL) {
        PRINT_ERR("recinfo: missing record path (use 'recinfo -h')");
        return;
    }

    static char full_path[CMD_CWD_SIZE];
    if (cmd_has_wildcard(target) != 0U) {
        PRINT_ERR("recinfo: wildcards are not supported");
        return;
    }

    if (cmd_require_mounted() == NULL) {
        return;
    }

    if (cmd_resolve_path("recinfo", target, full_path) == 0U) {
        return;
    }

    if (f_opendir(&cmd_ls_dir_stack[0],
                  cmd_to_fatfs_path(full_path)) == FR_OK) {
        (void)f_closedir(&cmd_ls_dir_stack[0]);
        PRINT_ERR("recinfo: [%s] is a directory (expected a record)", target);
        return;
    }

    char *split_slash = strrchr(full_path, '/');
    if ((split_slash == NULL) || (split_slash[1] == '\0')) {
        PRINT_ERR("recinfo: invalid record path [%s]", target);
        return;
    }

    char leaf_name[WFDB_MAX_NAME_SIZE] = {0};
    if (strlen(split_slash + 1) >= sizeof(leaf_name)) {
        PRINT_ERR("recinfo: record name too long [%s]", target);
        return;
    }
    strncpy(leaf_name, split_slash + 1, sizeof(leaf_name) - 1U);

    if (split_slash == &full_path[2]) {
        full_path[2] = '\0';
    } else {
        *split_slash = '\0';
    }

    wfdb_err_t err = wfdb_load_record(full_path, leaf_name, &cmd_rec_info);
    if (err != WFDB_OK) {
        PRINT_ERR("recinfo: [%s] %s", target, wfdb_err_str(err));
        return;
    }

    u8 ann_count = wfdb_find_record_annotators(full_path,
                                               cmd_rec_info.rec_stem,
                                               cmd_rec_info.data_fname,
                                               cmd_rec_anns,
                                               WFDB_MAX_ANN_EXTS);

    u8 frames_read = 0U;
    if (num_frames > 0U) {
        err = wfdb_read_samples(full_path,
                                &cmd_rec_info,
                                num_frames,
                                cmd_rec_samples,
                                &frames_read);
        if (err != WFDB_OK) {
            PRINT_ERR("recinfo: [%s] %s",
                      cmd_rec_info.data_fname,
                      wfdb_err_str(err));
            return;
        }
    }

    cmd_print_recinfo(&cmd_rec_info, cmd_rec_anns, ann_count, frames_read);
}

/**
 * @brief Lists playable WFDB record names (without extensions) in a directory.
 * @param argc Token count.
 * @param argv Token array.
 */
static void cmd_handle_reclist(u8 argc, char *argv[]) {
    if (cmd_has_help_flag(argc, argv) != 0U) {
        printf("Usage: reclist [-h] [path|pattern]\r\n"
               "  Lists playable WFDB records (without extensions) on 0:.\r\n"
               "  Supports '*' and '?' wildcards (e.g., reclist 10*).\r\n"
               "  -h  Display this help message.\r\n");
        return;
    }

    const char *target = NULL;
    for (u8 i = 1U; i < argc; i++) {
        if ((argv[i][0] == '-') && (argv[i][1] != '\0')) {
            PRINT_ERR("reclist: unsupported option [%s] (use 'reclist -h')",
                      argv[i]);
            return;
        }
        if (target == NULL) {
            target = argv[i];
        } else {
            PRINT_ERR("reclist: too many arguments (use 'reclist -h')");
            return;
        }
    }

    if (cmd_require_mounted() == NULL) {
        return;
    }

    static char resolved_dir[CMD_CWD_SIZE];
    char rec_pat[CMD_LINE_BUF_SIZE] = {0};
    u8 is_dir = 0U;
    if (cmd_split_dir_and_pattern("reclist", target, resolved_dir,
                                  rec_pat, &is_dir) == 0U) {
        return;
    }

    char hea_pat[CMD_PAT_BUF_SIZE] = {0};
    char dummy_stem[WFDB_MAX_NAME_SIZE] = {0};
    if (wfdb_extract_hea_stem(rec_pat, dummy_stem,
                              (u8)sizeof(dummy_stem)) != 0U) {
        strncpy(hea_pat, rec_pat, sizeof(hea_pat) - 1U);
    } else {
        (void)snprintf(hea_pat, sizeof(hea_pat), "%s.hea", rec_pat);
    }

    FRESULT fr = f_findfirst(&cmd_ls_dir_stack[0],
                             &cmd_shared_fno,
                             cmd_to_fatfs_path(resolved_dir),
                             hea_pat);
    if (fr != FR_OK) {
        PRINT_ERR("reclist: cannot open [%s]: %s",
                  resolved_dir, FRESULT_str(fr));
        return;
    }

    u16 printed = 0U;
    while ((fr == FR_OK) && (cmd_shared_fno.fname[0] != '\0')) {
        if ((cmd_is_hidden_entry(&cmd_shared_fno) == 0U) &&
            ((cmd_shared_fno.fattrib & AM_DIR) == 0U)) {
            char stem[WFDB_MAX_NAME_SIZE] = {0};
            if (wfdb_extract_hea_stem(cmd_shared_fno.fname,
                                      stem,
                                      (u8)sizeof(stem)) != 0U) {
                if (wfdb_check_record_playable(resolved_dir,
                                               stem,
                                               NULL) != 0U) {
                    if (printed >= CMD_RECLIST_MAX_ENTRIES) {
                        PRINT_WAR("Too many playable records (limit %u; "
                                  "try 'reclist <pattern>')",
                                  (u16)CMD_RECLIST_MAX_ENTRIES);
                        break;
                    }
                    PRINT_REC("%s", stem);
                    printed++;
                }
            }
        }
        fr = f_findnext(&cmd_ls_dir_stack[0], &cmd_shared_fno);
    }

    (void)f_closedir(&cmd_ls_dir_stack[0]);

    if (fr != FR_OK) {
        PRINT_ERR("reclist: error reading [%s]: %s",
                  resolved_dir, FRESULT_str(fr));
        return;
    }

    if (printed == 0U) {
        if (strcmp(rec_pat, "*") == 0) {
            PRINT_WAR("No playable records found in %s", resolved_dir);
        } else {
            PRINT_WAR("No playable records matching [%s]", rec_pat);
        }
    }
}

/**
 * @brief Prints a yellow warning if a patchbay edit halted active playback
 *        or changed the active source mode.
 * @param was_playing Non-zero if Core 1 was streaming prior to the edit.
 * @param old_mode    Patchbay source mode prior to the edit.
 */
static void cmd_report_mode_or_halt(u8 was_playing,
                                    patchbay_mode_t old_mode) {
    if ((was_playing == 0U) || (patchbay_is_playing() != 0U)) {
        return;
    }

    patchbay_mode_t new_mode = patchbay_get_mode();
    if (old_mode != new_mode) {
        PRINT_WAR("Mode: [%s] -> [%s]. Playback halted.",
                  patchbay_mode_name(old_mode),
                  patchbay_mode_name(new_mode));
    } else {
        PRINT_WAR("Playback halted.");
    }
}

/**
 * @brief Mounts the microSD card filesystem via FatFs.
 * @param argc Token count.
 * @param argv Token array.
 */
static void cmd_handle_mount(u8 argc, char *argv[]) {
    if (cmd_has_help_flag(argc, argv) != 0U) {
        printf("Usage: mount [-h]\r\n"
               "  Mounts the microSD card filesystem to the 0: drive.\r\n"
               "  -h  Display this help message.\r\n");
        return;
    }

    if (argc > 1U) {
        PRINT_ERR("mount: unexpected argument [%s] (use 'mount -h')",
                  argv[1]);
        return;
    }

    if (!sd_init_driver()) {
        PRINT_ERR("Failed to initialize SD card driver");
        return;
    }

    sd_card_t *p_sd = sd_get_by_num(0U);
    if ((p_sd == NULL) || (p_sd->pcName == NULL)) {
        PRINT_ERR("SD card configuration not found");
        return;
    }

    if (p_sd->mounted) {
        PRINT_WAR("SD card is already mounted at %s", p_sd->pcName);
        return;
    }

    p_sd->m_Status |= STA_NOINIT;
    p_sd->sectors   = 0ULL;
    p_sd->card_type = 0;
    wfdb_clear_ann_cache(&cmd_ann_cache);
    FRESULT fr = f_mount(&p_sd->fatfs, p_sd->pcName, 1U);
    if (fr != FR_OK) {
        p_sd->mounted = false;
        cmd_set_cwd(NULL);
        if ((fr == FR_NOT_READY) ||
            ((p_sd->m_Status & (STA_NOINIT | STA_NODISK)) != 0)) {
            PRINT_ERR("mount: unable to detect SD card "
                      "(check that card is seated).");
        } else if (fr == FR_NO_FILESYSTEM) {
            PRINT_ERR("mount: missing or incompatible filesystem "
                      "(use FAT32 or exFAT).");
        } else if ((fr == FR_DISK_ERR) || (fr == FR_INT_ERR)) {
            PRINT_ERR("mount: SD card communication error "
                      "(card may be damaged).");
        } else {
            PRINT_ERR("mount: failed to mount SD card (%s).",
                      FRESULT_str(fr));
        }
        return;
    }

    (void)f_chdir("0:/");
    p_sd->mounted = true;
    cmd_set_cwd(p_sd->pcName);
    printf("SD card mounted at %s\r\n", p_sd->pcName);
}

/**
 * @brief Unmounts the microSD card filesystem via FatFs, halting any active
 *        PhysioNet playback first.
 * @param argc Token count.
 * @param argv Token array.
 */
static void cmd_handle_unmount(u8 argc, char *argv[]) {
    if (cmd_has_help_flag(argc, argv) != 0U) {
        printf("Usage: unmount [-h]\r\n"
               "  Unmounts the microSD card filesystem "
               "from the 0: drive.\r\n"
               "  -h  Display this help message.\r\n");
        return;
    }

    if (argc > 1U) {
        PRINT_ERR("unmount: unexpected argument [%s] (use 'unmount -h')",
                  argv[1]);
        return;
    }

    sd_card_t *p_sd = sd_get_by_num(0U);
    if ((p_sd == NULL) || (p_sd->pcName == NULL)) {
        PRINT_ERR("SD card configuration not found");
        return;
    }

    if (!p_sd->mounted) {
        PRINT_WAR("SD card is not mounted");
        return;
    }

    u8 was_playing = patchbay_is_playing();
    patchbay_mode_t old_mode = patchbay_get_mode();
    patchbay_unload_record();

    FRESULT fr = f_unmount(p_sd->pcName);
    if (fr != FR_OK) {
        PRINT_ERR("unmount: failed to unmount SD card (%s).",
                  FRESULT_str(fr));
        cmd_report_mode_or_halt(was_playing, old_mode);
        return;
    }

    p_sd->mounted = false;
    p_sd->m_Status |= STA_NOINIT;
    cmd_set_cwd(NULL);
    wfdb_clear_ann_cache(&cmd_ann_cache);
    printf("SD card unmounted from %s\r\n", p_sd->pcName);
    cmd_report_mode_or_halt(was_playing, old_mode);
}

/**
 * @brief Case-insensitive ASCII string comparison.
 * @param a First null-terminated string.
 * @param b Second null-terminated string.
 * @return 1U if equal ignoring ASCII case, 0U otherwise.
 */
static u8 cmd_str_eq_ci(const char *a, const char *b) {
    if ((a == NULL) || (b == NULL)) {
        return 0U;
    }

    while ((*a != '\0') && (*b != '\0')) {
        char ca = *a;
        char cb = *b;
        if ((ca >= 'A') && (ca <= 'Z')) {
            ca = (char)(ca + ('a' - 'A'));
        }
        if ((cb >= 'A') && (cb <= 'Z')) {
            cb = (char)(cb + ('a' - 'A'));
        }
        if (ca != cb) {
            return 0U;
        }
        a++;
        b++;
    }

    return ((*a == '\0') && (*b == '\0')) ? 1U : 0U;
}

/**
 * @brief Parses a strict finite floating-point string into *out_val.
 * @param str     Null-terminated numeric string.
 * @param out_val Destination f32 value.
 * @return 1U if parsed cleanly with no trailing junk or NaN/Inf, 0U otherwise.
 */
static u8 cmd_parse_f32_strict(const char *str, f32 *out_val) {
    if ((str == NULL) || (str[0] == '\0') || (out_val == NULL)) {
        return 0U;
    }

    char *endp = NULL;
    f32 val = strtof(str, &endp);
    if ((endp == str) || (*endp != '\0') || isnan(val) || isinf(val)) {
        return 0U;
    }

    *out_val = val;
    return 1U;
}

/**
 * @brief Parses a comma-separated box list (e.g., "A", "a,b,d") into a 4-bit
 *        mask (bit 0 = A .. bit 3 = D).
 * @param str      Null-terminated box specification string.
 * @param out_mask Destination 4-bit mask.
 * @return 1U on valid non-empty list, 0U on syntax error.
 */
static u8 cmd_parse_box_mask(const char *str, u8 *out_mask) {
    if ((str == NULL) || (str[0] == '\0') || (out_mask == NULL)) {
        return 0U;
    }

    u8 mask = 0U;
    u16 i = 0U;
    while (str[i] != '\0') {
        char c = str[i];
        u8 bit = 0U;
        if ((c == 'a') || (c == 'A')) {
            bit = 0x01U;
        } else if ((c == 'b') || (c == 'B')) {
            bit = 0x02U;
        } else if ((c == 'c') || (c == 'C')) {
            bit = 0x04U;
        } else if ((c == 'd') || (c == 'D')) {
            bit = 0x08U;
        } else {
            return 0U;
        }

        mask = (u8)(mask | bit);
        i++;

        if (str[i] == ',') {
            i++;
            if (str[i] == '\0') {
                return 0U;
            }
        } else if (str[i] != '\0') {
            return 0U;
        }
    }

    if (mask == 0U) {
        return 0U;
    }

    *out_mask = mask;
    return 1U;
}

/**
 * @brief Formats a 4-bit box mask into "[A], [B]" bracketed notation.
 * @param box_mask 4-bit mask of boxes A..D (bits 0..3).
 * @param out_buf  Destination character buffer (>= 20 bytes).
 * @param out_sz   Capacity of out_buf in bytes.
 */
static void cmd_format_box_mask(u8 box_mask, char *out_buf, size_t out_sz) {
    if ((out_buf == NULL) || (out_sz == 0U)) {
        return;
    }

    out_buf[0] = '\0';
    size_t pos = 0U;
    for (u8 b = 0U; b < PATCHBAY_NUM_BOXES; b++) {
        if ((box_mask & (u8)(1U << b)) != 0U) {
            int n = snprintf(&out_buf[pos],
                             out_sz - pos,
                             "%s[%c]",
                             (pos > 0U) ? ", " : "",
                             (char)('A' + b));
            if ((n <= 0) || ((pos + (size_t)n) >= out_sz)) {
                break;
            }
            pos += (size_t)n;
        }
    }
}

/**
 * @brief Resolves and validates a WFDB record path on the mounted 0: drive.
 * @param cmd_name Calling command name for error messages.
 * @param target   User record argument (e.g., "100" or "mitbih/100.hea").
 * @param out_dir  Destination canonical directory buffer (CMD_CWD_SIZE).
 * @param out_rec  Destination parsed WFDB record metadata.
 * @return 1U on success, 0U on error (error already printed).
 */
static u8 cmd_load_target_record(const char *cmd_name,
                                 const char *target,
                                 char *out_dir,
                                 wfdb_rec_info_t *out_rec) {
    if ((cmd_name == NULL) || (target == NULL) ||
        (out_dir == NULL) || (out_rec == NULL)) {
        return 0U;
    }

    if (cmd_has_wildcard(target) != 0U) {
        PRINT_ERR("%s: wildcards are not supported", cmd_name);
        return 0U;
    }

    if (cmd_require_mounted() == NULL) {
        return 0U;
    }

    if (cmd_resolve_path(cmd_name, target, out_dir) == 0U) {
        return 0U;
    }

    if (f_opendir(&cmd_ls_dir_stack[0],
                  cmd_to_fatfs_path(out_dir)) == FR_OK) {
        (void)f_closedir(&cmd_ls_dir_stack[0]);
        PRINT_ERR("%s: [%s] is a directory (expected a record)",
                  cmd_name, target);
        return 0U;
    }

    char *split_slash = strrchr(out_dir, '/');
    if ((split_slash == NULL) || (split_slash[1] == '\0')) {
        PRINT_ERR("%s: invalid record path [%s]", cmd_name, target);
        return 0U;
    }

    char leaf_name[WFDB_MAX_NAME_SIZE] = {0};
    if (strlen(split_slash + 1) >= sizeof(leaf_name)) {
        PRINT_ERR("%s: record name too long [%s]", cmd_name, target);
        return 0U;
    }
    strncpy(leaf_name, split_slash + 1, sizeof(leaf_name) - 1U);

    if (split_slash == &out_dir[2]) {
        out_dir[2] = '\0';
    } else {
        *split_slash = '\0';
    }

    wfdb_err_t err = wfdb_load_record(out_dir, leaf_name, out_rec);
    if (err != WFDB_OK) {
        PRINT_ERR("%s: [%s] %s", cmd_name, target, wfdb_err_str(err));
        return 0U;
    }

    return 1U;
}

/**
 * @brief Parses "<s0>,<s1>" into two unsigned 32-bit sample indices.
 * @param str    Null-terminated comma-separated integer pair.
 * @param out_s0 Destination start sample.
 * @param out_s1 Destination end sample.
 * @return 1U on valid syntax, 0U otherwise.
 */
static u8 cmd_parse_sample_pair(const char *str, u32 *out_s0, u32 *out_s1) {
    if ((str == NULL) || (out_s0 == NULL) || (out_s1 == NULL)) {
        return 0U;
    }

    const char *comma = strchr(str, ',');
    if ((comma == NULL) || (comma == str) || (comma[1] == '\0')) {
        return 0U;
    }

    size_t left_len = (size_t)(comma - str);
    char left_buf[20] = {0};
    if (left_len >= sizeof(left_buf)) {
        return 0U;
    }
    memcpy(left_buf, str, left_len);
    left_buf[left_len] = '\0';

    if ((cmd_parse_u32_strict(left_buf, out_s0) == 0U) ||
        (cmd_parse_u32_strict(comma + 1, out_s1) == 0U)) {
        return 0U;
    }

    return 1U;
}

/**
 * @brief Parses a time token "MM:SS" or "HH:MM:SS" into seconds.
 * @param str     Null-terminated time token.
 * @param out_sec Destination time in seconds.
 * @return 1U on valid syntax, 0U otherwise.
 */
static u8 cmd_parse_time_token(const char *str, f64 *out_sec) {
    if ((str == NULL) || (str[0] == '\0') || (out_sec == NULL)) {
        return 0U;
    }

    const char *c1 = strchr(str, ':');
    if ((c1 == NULL) || (c1 == str) || (c1[1] == '\0')) {
        return 0U;
    }

    const char *c2 = strchr(c1 + 1, ':');
    char p0_s[16] = {0};
    char p1_s[16] = {0};

    size_t len0 = (size_t)(c1 - str);
    if (len0 >= sizeof(p0_s)) {
        return 0U;
    }
    memcpy(p0_s, str, len0);

    u32 v0 = 0U;
    if (cmd_parse_u32_strict(p0_s, &v0) == 0U) {
        return 0U;
    }

    if (c2 == NULL) {
        f32 secs = 0.0f;
        if ((cmd_parse_f32_strict(c1 + 1, &secs) == 0U) ||
            (secs < 0.0f) || (secs >= 60.0f)) {
            return 0U;
        }
        *out_sec = ((f64)v0 * 60.0) + (f64)secs;
        return 1U;
    }

    if ((c2 == (c1 + 1)) || (c2[1] == '\0')) {
        return 0U;
    }

    size_t len1 = (size_t)(c2 - (c1 + 1));
    if (len1 >= sizeof(p1_s)) {
        return 0U;
    }
    memcpy(p1_s, c1 + 1, len1);

    u32 v1 = 0U;
    f32 secs = 0.0f;
    if ((cmd_parse_u32_strict(p1_s, &v1) == 0U) || (v1 >= 60U) ||
        (cmd_parse_f32_strict(c2 + 1, &secs) == 0U) ||
        (secs < 0.0f) || (secs >= 60.0f)) {
        return 0U;
    }

    *out_sec = ((f64)v0 * 3600.0) + ((f64)v1 * 60.0) + (f64)secs;
    return 1U;
}

/**
 * @brief Parses "<t0>,<t1>" where each side is MM:SS or HH:MM:SS.
 * @param str    Null-terminated comma-separated time range.
 * @param out_t0 Destination start time in seconds.
 * @param out_t1 Destination end time in seconds.
 * @return 1U on valid syntax, 0U otherwise.
 */
static u8 cmd_parse_time_pair(const char *str, f64 *out_t0, f64 *out_t1) {
    if ((str == NULL) || (out_t0 == NULL) || (out_t1 == NULL)) {
        return 0U;
    }

    const char *comma = strchr(str, ',');
    if ((comma == NULL) || (comma == str) || (comma[1] == '\0')) {
        return 0U;
    }

    size_t left_len = (size_t)(comma - str);
    char left_buf[24] = {0};
    if (left_len >= sizeof(left_buf)) {
        return 0U;
    }
    memcpy(left_buf, str, left_len);

    if ((cmd_parse_time_token(left_buf, out_t0) == 0U) ||
        (cmd_parse_time_token(comma + 1, out_t1) == 0U)) {
        return 0U;
    }

    return 1U;
}

/**
 * @brief Loads a PhysioNet WFDB record into the 4-box patchbay.
 * @param argc Token count.
 * @param argv Token array.
 */
static void cmd_handle_recload(u8 argc, char *argv[]) {
    if (cmd_has_help_flag(argc, argv) != 0U) {
        printf("Usage: recload [-h] [-a <sig>] [-b <sig>] [-c <sig>] "
               "[-d <sig>] <record>\r\n"
               "  Loads a <=16-bit PhysioNet WFDB record into patchbay "
               "box(es).\r\n"
               "  -h          Display this help message.\r\n"
               "  -a <sig>    Route signal 1..16 to box A "
               "(default: auto 1..4).\r\n"
               "  -b <sig>    Route signal 1..16 to box B.\r\n"
               "  -c <sig>    Route signal 1..16 to box C.\r\n"
               "  -d <sig>    Route signal 1..16 to box D.\r\n");
        return;
    }

    u8 box_sigs[PATCHBAY_NUM_BOXES] = {0U, 0U, 0U, 0U};
    u8 box_seen[PATCHBAY_NUM_BOXES] = {0U, 0U, 0U, 0U};
    u8 any_box_flag = 0U;
    const char *target = NULL;

    for (u8 i = 1U; i < argc; i++) {
        if ((argv[i][0] == '-') && (argv[i][1] != '\0') &&
            (argv[i][2] == '\0')) {
            char opt = argv[i][1];
            i8 b_idx = -1;
            if ((opt == 'a') || (opt == 'A')) {
                b_idx = 0;
            } else if ((opt == 'b') || (opt == 'B')) {
                b_idx = 1;
            } else if ((opt == 'c') || (opt == 'C')) {
                b_idx = 2;
            } else if ((opt == 'd') || (opt == 'D')) {
                b_idx = 3;
            } else {
                PRINT_ERR("recload: unsupported option [%s] "
                          "(use 'recload -h')", argv[i]);
                return;
            }

            if (box_seen[b_idx] != 0U) {
                PRINT_ERR("recload: duplicate [-%c] option", opt);
                return;
            }
            if ((i + 1U) >= argc) {
                PRINT_ERR("recload: option [-%c] requires a signal number",
                          opt);
                return;
            }
            i++;
            u32 sig_val = 0U;
            if ((cmd_parse_u32_strict(argv[i], &sig_val) == 0U) ||
                (sig_val < 1U) || (sig_val > WFDB_MAX_NSIG)) {
                PRINT_ERR("recload: invalid signal number [%s] (expected "
                          "1..%u)", argv[i], (u16)WFDB_MAX_NSIG);
                return;
            }
            box_sigs[b_idx] = (u8)sig_val;
            box_seen[b_idx] = 1U;
            any_box_flag = 1U;
        } else if ((argv[i][0] == '-') && (argv[i][1] != '\0')) {
            PRINT_ERR("recload: unsupported option [%s] (use 'recload -h')",
                      argv[i]);
            return;
        } else if (target == NULL) {
            target = argv[i];
        } else {
            PRINT_ERR("recload: too many arguments (use 'recload -h')");
            return;
        }
    }

    if (target == NULL) {
        PRINT_ERR("recload: missing record path (use 'recload -h')");
        return;
    }

    static char rec_dir[CMD_CWD_SIZE];
    if (cmd_load_target_record("recload", target,
                               rec_dir, &cmd_rec_info) == 0U) {
        return;
    }

    if (any_box_flag == 0U) {
        u8 limit = (cmd_rec_info.nsig < PATCHBAY_NUM_BOXES)
                   ? cmd_rec_info.nsig : PATCHBAY_NUM_BOXES;
        for (u8 b = 0U; b < limit; b++) {
            box_sigs[b] = (u8)(b + 1U);
        }
    } else {
        for (u8 b = 0U; b < PATCHBAY_NUM_BOXES; b++) {
            if (box_sigs[b] > cmd_rec_info.nsig) {
                PRINT_ERR("recload: box %c requests signal %u, but [%s] "
                          "only has %u signal(s)",
                          (char)('A' + b),
                          (u16)box_sigs[b],
                          cmd_rec_info.data_fname,
                          (u16)cmd_rec_info.nsig);
                return;
            }
        }
    }

    u8 was_playing = patchbay_is_playing();
    patchbay_mode_t old_mode = patchbay_get_mode();
    patchbay_load_record(rec_dir, &cmd_rec_info, box_sigs);

    u8 loaded_mask = 0U;
    for (u8 b = 0U; b < PATCHBAY_NUM_BOXES; b++) {
        if (box_sigs[b] != 0U) {
            loaded_mask = (u8)(loaded_mask | (u8)(1U << b));
        }
    }
    char boxes_s[24] = {0};
    cmd_format_box_mask(loaded_mask, boxes_s, sizeof(boxes_s));
    printf("Record " TERM_REC "%s" TERM_RST " added to %s.\r\n",
           cmd_rec_info.data_fname,
           boxes_s);
    cmd_report_mode_or_halt(was_playing, old_mode);
}

/**
 * @brief Configures the synthetic 12-bit ECG simulator in one or more boxes.
 * @param argc Token count.
 * @param argv Token array.
 */
static void cmd_handle_ecgsim(u8 argc, char *argv[]) {
    if (cmd_has_help_flag(argc, argv) != 0U) {
        printf("Usage: ecgsim [-h] [-b <boxes>] [-R <bpm>] [-A <pct>] "
               "[-P <num>] [-S <num>]\r\n"
               "  Loads the 12-bit simulated ECG into selected patchbay "
               "box(es).\r\n"
               "  -h          Display this help message.\r\n"
               "  -b <boxes>  Target boxes, e.g. A or A,B (default: A).\r\n"
               "  -R <bpm>    Heart rate in BPM, 20..240 (default: 60).\r\n"
               "  -A <pct>    Peak-to-peak amplitude %%, 0..100 "
               "(default: 30).\r\n"
               "  -P <num>    PVC every <num> normal beats, 0..1000 "
               "(0 = all).\r\n"
               "  -S <num>    Skip every <num> normal beats, 0..1000 "
               "(0 = all).\r\n");
        return;
    }

    ecgsim_cfg_t cfg;
    ecgsim_cfg_set_defaults(&cfg);
    u8 box_mask = 0x01U;

    for (u8 i = 1U; i < argc; i++) {
        if ((argv[i][0] != '-') || (argv[i][1] == '\0') ||
            (argv[i][2] != '\0')) {
            PRINT_ERR("ecgsim: unexpected argument [%s] (use 'ecgsim -h')",
                      argv[i]);
            return;
        }

        char opt = argv[i][1];
        if ((i + 1U) >= argc) {
            PRINT_ERR("ecgsim: option [-%c] requires a value", opt);
            return;
        }
        i++;

        if ((opt == 'b') || (opt == 'B')) {
            if (cmd_parse_box_mask(argv[i], &box_mask) == 0U) {
                PRINT_ERR("ecgsim: invalid box list [%s] (use A..D, e.g. A,B)",
                          argv[i]);
                return;
            }
        } else if ((opt == 'R') || (opt == 'r')) {
            u32 bpm = 0U;
            if ((cmd_parse_u32_strict(argv[i], &bpm) == 0U) ||
                (bpm < ECGSIM_MIN_BPM) || (bpm > ECGSIM_MAX_BPM)) {
                PRINT_ERR("ecgsim: BPM [%s] out of range (%u..%u)",
                          argv[i], (u16)ECGSIM_MIN_BPM, (u16)ECGSIM_MAX_BPM);
                return;
            }
            cfg.bpm = (u16)bpm;
        } else if ((opt == 'A') || (opt == 'a')) {
            f32 amp = 0.0f;
            if ((cmd_parse_f32_strict(argv[i], &amp) == 0U) ||
                (amp < 0.0f) || (amp > 100.0f)) {
                PRINT_ERR("ecgsim: amplitude [%s] must be in 0..100", argv[i]);
                return;
            }
            cfg.amp_pct = amp;
        } else if ((opt == 'P') || (opt == 'p')) {
            u32 pvc = 0U;
            if ((cmd_parse_u32_strict(argv[i], &pvc) == 0U) ||
                (pvc > 1000U)) {
                PRINT_ERR("ecgsim: PVC interval [%s] must be in 0..1000",
                          argv[i]);
                return;
            }
            cfg.pvc_enabled = 1U;
            cfg.pvc_period  = (u16)pvc;
        } else if ((opt == 'S') || (opt == 's')) {
            u32 skp = 0U;
            if ((cmd_parse_u32_strict(argv[i], &skp) == 0U) ||
                (skp > 1000U)) {
                PRINT_ERR("ecgsim: skip interval [%s] must be in 0..1000",
                          argv[i]);
                return;
            }
            cfg.skip_enabled = 1U;
            cfg.skip_period  = (u16)skp;
        } else {
            PRINT_ERR("ecgsim: unsupported option [-%c] (use 'ecgsim -h')",
                      opt);
            return;
        }
    }

    u8 was_playing = patchbay_is_playing();
    patchbay_mode_t old_mode = patchbay_get_mode();
    patchbay_set_ecgsim(box_mask, &cfg);

    char boxes_s[24] = {0};
    cmd_format_box_mask(box_mask, boxes_s, sizeof(boxes_s));
    printf(TERM_DES "ECG" TERM_RST " (%u BPM) added to %s.\r\n",
           (u16)cfg.bpm,
           boxes_s);
    cmd_report_mode_or_halt(was_playing, old_mode);
}

/**
 * @brief Configures the 12-bit DDS waveform generator in one or more boxes.
 * @param argc Token count.
 * @param argv Token array.
 */
static void cmd_handle_wavegen(u8 argc, char *argv[]) {
    if (cmd_has_help_flag(argc, argv) != 0U) {
        printf("Usage: wavegen [-h] [-b <boxes>] [-A <pct>] [-F <Hz>] "
               "[-O <pct>]\r\n"
               "               [-P <deg>] [-D <pct>] "
               "<sine|square|triangle>\r\n"
               "  Loads a 12-bit waveform into selected patchbay box(es).\r\n"
               "  -h          Display this help message.\r\n"
               "  -b <boxes>  Target boxes, e.g. A or A,B (default: A).\r\n"
               "  -A <pct>    Peak-to-peak amplitude %%, 0..100 "
               "(default: 100).\r\n"
               "  -F <Hz>     Frequency in Hz, >0..10000 (default: 1.0).\r\n"
               "  -O <pct>    DC center offset %%, 0..100 (default: 50).\r\n"
               "  -P <deg>    Initial phase in deg, 0..360 (default: 0).\r\n"
               "  -D <pct>    Square duty cycle %%, 1..99 (default: 50).\r\n");
        return;
    }

    wavegen_cfg_t cfg;
    wavegen_cfg_set_defaults(&cfg, WAVEGEN_SHAPE_NONE);
    u8 box_mask = 0x01U;
    u8 seen_duty = 0U;
    const char *type_tok = NULL;

    for (u8 i = 1U; i < argc; i++) {
        if ((argv[i][0] == '-') && (argv[i][1] != '\0')) {
            if (argv[i][2] != '\0') {
                PRINT_ERR("wavegen: unsupported option [%s] "
                          "(use 'wavegen -h')", argv[i]);
                return;
            }
            char opt = argv[i][1];
            if ((i + 1U) >= argc) {
                PRINT_ERR("wavegen: option [-%c] requires a value", opt);
                return;
            }
            i++;

            if ((opt == 'b') || (opt == 'B')) {
                if (cmd_parse_box_mask(argv[i], &box_mask) == 0U) {
                    PRINT_ERR("wavegen: invalid box list [%s]", argv[i]);
                    return;
                }
            } else if ((opt == 'A') || (opt == 'a')) {
                f32 amp = 0.0f;
                if ((cmd_parse_f32_strict(argv[i], &amp) == 0U) ||
                    (amp < 0.0f) || (amp > 100.0f)) {
                    PRINT_ERR("wavegen: amplitude [%s] must be in 0..100",
                              argv[i]);
                    return;
                }
                cfg.amp_pct = amp;
            } else if ((opt == 'F') || (opt == 'f')) {
                f32 freq = 0.0f;
                if ((cmd_parse_f32_strict(argv[i], &freq) == 0U) ||
                    (freq <= 0.0f) || (freq > 10000.0f)) {
                    PRINT_ERR("wavegen: frequency [%s] must be in >0..10000",
                              argv[i]);
                    return;
                }
                cfg.freq_hz = freq;
            } else if ((opt == 'O') || (opt == 'o')) {
                f32 ofs = 0.0f;
                if ((cmd_parse_f32_strict(argv[i], &ofs) == 0U) ||
                    (ofs < 0.0f) || (ofs > 100.0f)) {
                    PRINT_ERR("wavegen: offset [%s] must be in 0..100",
                              argv[i]);
                    return;
                }
                cfg.offset_pct = ofs;
            } else if ((opt == 'P') || (opt == 'p')) {
                f32 phs = 0.0f;
                if ((cmd_parse_f32_strict(argv[i], &phs) == 0U) ||
                    (phs < 0.0f) || (phs > 360.0f)) {
                    PRINT_ERR("wavegen: phase [%s] must be in 0..360",
                              argv[i]);
                    return;
                }
                cfg.phase_deg = phs;
            } else if ((opt == 'D') || (opt == 'd')) {
                f32 duty = 0.0f;
                if ((cmd_parse_f32_strict(argv[i], &duty) == 0U) ||
                    (duty < 1.0f) || (duty > 99.0f)) {
                    PRINT_ERR("wavegen: duty [%s] must be in 1..99", argv[i]);
                    return;
                }
                cfg.duty_pct = duty;
                seen_duty = 1U;
            } else {
                PRINT_ERR("wavegen: unsupported option [-%c] "
                          "(use 'wavegen -h')", opt);
                return;
            }
        } else if (type_tok == NULL) {
            type_tok = argv[i];
        } else {
            PRINT_ERR("wavegen: too many arguments (use 'wavegen -h')");
            return;
        }
    }

    if (type_tok == NULL) {
        PRINT_ERR("wavegen: missing waveform type (sine, square, triangle)");
        return;
    }

    if ((cmd_str_eq_ci(type_tok, "sine") != 0U) ||
        (cmd_str_eq_ci(type_tok, "sin") != 0U)) {
        cfg.shape = WAVEGEN_SHAPE_SINE;
    } else if ((cmd_str_eq_ci(type_tok, "square") != 0U) ||
               (cmd_str_eq_ci(type_tok, "sq") != 0U)) {
        cfg.shape = WAVEGEN_SHAPE_SQUARE;
    } else if ((cmd_str_eq_ci(type_tok, "triangle") != 0U) ||
               (cmd_str_eq_ci(type_tok, "tri") != 0U)) {
        cfg.shape = WAVEGEN_SHAPE_TRIANGLE;
    } else {
        PRINT_ERR("wavegen: unknown type [%s] (expected sine|square|triangle)",
                  type_tok);
        return;
    }

    if ((seen_duty != 0U) && (cfg.shape != WAVEGEN_SHAPE_SQUARE)) {
        PRINT_ERR("wavegen: option [-D] is only valid for square waves");
        return;
    }

    u8 was_playing = patchbay_is_playing();
    patchbay_mode_t old_mode = patchbay_get_mode();
    patchbay_set_wavegen(box_mask, &cfg);

    char boxes_s[24] = {0};
    cmd_format_box_mask(box_mask, boxes_s, sizeof(boxes_s));
    printf("Waveform " TERM_DES "%s" TERM_RST " added to %s.\r\n",
           wavegen_shape_name(cfg.shape),
           boxes_s);
    cmd_report_mode_or_halt(was_playing, old_mode);

    f32 nyquist = 0.5f * patchbay_get_fs_out();
    if (cfg.freq_hz >= nyquist) {
        PRINT_WAR("wavegen: F=%.2f Hz >= Nyquist (%.2f Hz); output will alias",
                  (double)cfg.freq_hz, (double)nyquist);
    }
}

/**
 * @brief Configures persistent per-box additive noise (live-safe).
 * @param argc Token count.
 * @param argv Token array.
 */
static void cmd_handle_noise(u8 argc, char *argv[]) {
    if (cmd_has_help_flag(argc, argv) != 0U) {
        printf("Usage: noise [-h] [-b <boxes>] [options] <type>\r\n"
               "  Assigns additive noise to selected patchbay box(es).\r\n"
               "  -h          Display this help message.\r\n"
               "  -b <boxes>  Target boxes, e.g. A or A,B (default: A).\r\n");
        printf("  Types & contextual options (-A is peak-to-peak %% FS):\r\n"
               "    sixty (60hz)      : 60 Hz AC powerline interference.\r\n"
               "      -A <pct>  Peak-to-peak amplitude %%, 0..100 "
               "(default: 10).\r\n"
               "    white (emg)       : Muscle (EMG) & broadband thermal "
               "noise.\r\n"
               "      -A <pct>  Peak-to-peak amplitude %%, 0..100 "
               "(default: 10).\r\n");
        printf("    perlin (baseline) : Baseline wander, respiration, "
               "slow motion.\r\n"
               "      -A <pct>  Peak-to-peak amplitude %%, 0..100 "
               "(default: 20).\r\n"
               "      -F <Hz>   Base frequency in Hz, >0..1000 "
               "(default: 0.25).\r\n"
               "      -N <num>  Number of octaves, 1..6 (default: 3).\r\n"
               "      -L <num>  Lacunarity freq multiplier, >0..16 "
               "(default: 2.0).\r\n"
               "      -P <num>  Octave amp persistence, 0..1 "
               "(default: 0.5).\r\n");
        printf("    pink              : 1/f^E electrode & contact flicker "
               "noise.\r\n"
               "      -A <pct>  Peak-to-peak amplitude %%, 0..100 "
               "(default: 10).\r\n"
               "      -N <num>  Number of octaves, 1..8 (default: 5).\r\n"
               "      -E <num>  Spectral exponent E, 0..2 "
               "(default: 1.0).\r\n"
               "    impulse           : Salt-and-pepper electrode spike "
               "noise.\r\n"
               "      -A <pct>  Peak-to-peak amplitude %%, 0..100 "
               "(default: 50).\r\n"
               "      -F <Hz>   Mean event rate in Hz, >0..1000 "
               "(default: 1.0).\r\n"
               "      -W <num>  Pulse width in samples, 1..100 "
               "(default: 1).\r\n");
        return;
    }

    /* Pass 1: locate the single positional <type> token. */
    const char *type_tok = NULL;
    for (u8 i = 1U; i < argc; i++) {
        if ((argv[i][0] == '-') && (argv[i][1] != '\0')) {
            if ((argv[i][2] != '\0') || ((i + 1U) >= argc)) {
                PRINT_ERR("noise: invalid or incomplete option [%s] "
                          "(use 'noise -h')", argv[i]);
                return;
            }
            i++;
        } else if (type_tok == NULL) {
            type_tok = argv[i];
        } else {
            PRINT_ERR("noise: too many arguments (use 'noise -h')");
            return;
        }
    }

    if (type_tok == NULL) {
        PRINT_ERR("noise: missing noise type (use 'noise -h')");
        return;
    }

    noise_type_t ntype = NOISE_TYPE_NONE;
    if ((cmd_str_eq_ci(type_tok, "sixty") != 0U) ||
        (cmd_str_eq_ci(type_tok, "60hz") != 0U)) {
        ntype = NOISE_TYPE_SIXTY;
    } else if ((cmd_str_eq_ci(type_tok, "white") != 0U) ||
               (cmd_str_eq_ci(type_tok, "emg") != 0U)) {
        ntype = NOISE_TYPE_WHITE;
    } else if ((cmd_str_eq_ci(type_tok, "perlin") != 0U) ||
               (cmd_str_eq_ci(type_tok, "baseline") != 0U)) {
        ntype = NOISE_TYPE_PERLIN;
    } else if (cmd_str_eq_ci(type_tok, "pink") != 0U) {
        ntype = NOISE_TYPE_PINK;
    } else if (cmd_str_eq_ci(type_tok, "impulse") != 0U) {
        ntype = NOISE_TYPE_IMPULSE;
    } else {
        PRINT_ERR("noise: unknown noise type [%s] (use 'noise -h')", type_tok);
        return;
    }

    noise_cfg_t cfg;
    noise_cfg_set_defaults(&cfg, ntype);
    u8 box_mask = 0x01U;

    /* Pass 2: parse and validate contextual options for ntype. */
    for (u8 i = 1U; i < argc; i++) {
        if ((argv[i][0] != '-') || (argv[i][1] == '\0')) {
            continue;
        }
        char opt = argv[i][1];
        i++;

        if ((opt == 'b') || (opt == 'B')) {
            if (cmd_parse_box_mask(argv[i], &box_mask) == 0U) {
                PRINT_ERR("noise: invalid box list [%s]", argv[i]);
                return;
            }
        } else if ((opt == 'A') || (opt == 'a')) {
            f32 amp = 0.0f;
            if ((cmd_parse_f32_strict(argv[i], &amp) == 0U) ||
                (amp < 0.0f) || (amp > 100.0f)) {
                PRINT_ERR("noise: amplitude [%s] must be in 0..100", argv[i]);
                return;
            }
            cfg.amp_pct = amp;
        } else if ((opt == 'F') || (opt == 'f')) {
            if ((ntype != NOISE_TYPE_PERLIN) &&
                (ntype != NOISE_TYPE_IMPULSE)) {
                PRINT_ERR("noise: [-F] is not valid for %s noise",
                          noise_type_name(ntype));
                return;
            }
            f32 freq = 0.0f;
            if ((cmd_parse_f32_strict(argv[i], &freq) == 0U) ||
                (freq <= 0.0f) || (freq > 1000.0f)) {
                PRINT_ERR("noise: frequency [%s] must be in >0..1000",
                          argv[i]);
                return;
            }
            cfg.freq_hz = freq;
        } else if ((opt == 'N') || (opt == 'n')) {
            u8 max_oct = 0U;
            if (ntype == NOISE_TYPE_PERLIN) {
                max_oct = NOISE_MAX_PERLIN_OCTAVES;
            } else if (ntype == NOISE_TYPE_PINK) {
                max_oct = NOISE_MAX_PINK_OCTAVES;
            } else {
                PRINT_ERR("noise: [-N] is not valid for %s noise",
                          noise_type_name(ntype));
                return;
            }
            u32 oct = 0U;
            if ((cmd_parse_u32_strict(argv[i], &oct) == 0U) ||
                (oct < 1U) || (oct > max_oct)) {
                PRINT_ERR("noise: octaves [%s] must be in 1..%u",
                          argv[i], (u16)max_oct);
                return;
            }
            cfg.octaves = (u8)oct;
        } else if ((opt == 'L') || (opt == 'l')) {
            if (ntype != NOISE_TYPE_PERLIN) {
                PRINT_ERR("noise: [-L] is only valid for perlin noise");
                return;
            }
            f32 lac = 0.0f;
            if ((cmd_parse_f32_strict(argv[i], &lac) == 0U) ||
                (lac <= 0.0f) || (lac > 16.0f)) {
                PRINT_ERR("noise: lacunarity [%s] must be in >0..16", argv[i]);
                return;
            }
            cfg.lacunarity = lac;
        } else if ((opt == 'P') || (opt == 'p')) {
            if (ntype != NOISE_TYPE_PERLIN) {
                PRINT_ERR("noise: [-P] is only valid for perlin noise");
                return;
            }
            f32 pers = 0.0f;
            if ((cmd_parse_f32_strict(argv[i], &pers) == 0U) ||
                (pers < 0.0f) || (pers > 1.0f)) {
                PRINT_ERR("noise: persistence [%s] must be in 0..1", argv[i]);
                return;
            }
            cfg.persistence = pers;
        } else if ((opt == 'E') || (opt == 'e')) {
            if (ntype != NOISE_TYPE_PINK) {
                PRINT_ERR("noise: [-E] is only valid for pink noise");
                return;
            }
            f32 exp_v = 0.0f;
            if ((cmd_parse_f32_strict(argv[i], &exp_v) == 0U) ||
                (exp_v < 0.0f) || (exp_v > 2.0f)) {
                PRINT_ERR("noise: exponent [%s] must be in 0..2", argv[i]);
                return;
            }
            cfg.exponent = exp_v;
        } else if ((opt == 'W') || (opt == 'w')) {
            if (ntype != NOISE_TYPE_IMPULSE) {
                PRINT_ERR("noise: [-W] is only valid for impulse noise");
                return;
            }
            u32 width = 0U;
            if ((cmd_parse_u32_strict(argv[i], &width) == 0U) ||
                (width < 1U) || (width > NOISE_MAX_IMPULSE_WIDTH)) {
                PRINT_ERR("noise: pulse width [%s] must be in 1..%u",
                          argv[i], (u16)NOISE_MAX_IMPULSE_WIDTH);
                return;
            }
            cfg.pulse_width = (u8)width;
        } else {
            PRINT_ERR("noise: unsupported option [-%c] (use 'noise -h')", opt);
            return;
        }
    }

    patchbay_set_noise(box_mask, &cfg);

    char boxes_s[24] = {0};
    cmd_format_box_mask(box_mask, boxes_s, sizeof(boxes_s));
    printf("Noise %s added to %s.\r\n",
           noise_type_name(cfg.type),
           boxes_s);
}

/**
 * @brief Clears signal assignments from selected (or all) patchbay boxes.
 * @param argc Token count.
 * @param argv Token array.
 */
static void cmd_handle_clearsig(u8 argc, char *argv[]) {
    if ((argc == 1U) || (cmd_has_help_flag(argc, argv) != 0U)) {
        printf("Usage: clearsig [-h] [-a] [-b <boxes>]\r\n"
               "  Clears signal slots without altering noise settings.\r\n"
               "  -h          Display this help message.\r\n"
               "  -a          Clear signals in all 4 boxes (A..D).\r\n"
               "  -b <boxes>  Clear signals in listed boxes (e.g. A,B).\r\n");
        return;
    }

    u8 mask = 0U;
    for (u8 i = 1U; i < argc; i++) {
        if ((strcmp(argv[i], "-a") == 0) || (strcmp(argv[i], "-A") == 0)) {
            mask = (u8)(mask | PATCHBAY_ALL_BOX_MASK);
        } else if ((strcmp(argv[i], "-b") == 0) ||
                   (strcmp(argv[i], "-B") == 0)) {
            if ((i + 1U) >= argc) {
                PRINT_ERR("clearsig: option [-b] requires a box list");
                return;
            }
            i++;
            u8 parsed = 0U;
            if (cmd_parse_box_mask(argv[i], &parsed) == 0U) {
                PRINT_ERR("clearsig: invalid box list [%s]", argv[i]);
                return;
            }
            mask = (u8)(mask | parsed);
        } else {
            PRINT_ERR("clearsig: unsupported argument [%s] "
                      "(use 'clearsig -h')", argv[i]);
            return;
        }
    }

    u8 was_playing = patchbay_is_playing();
    patchbay_mode_t old_mode = patchbay_get_mode();
    patchbay_clear_signals(mask);

    char boxes_s[24] = {0};
    cmd_format_box_mask(mask, boxes_s, sizeof(boxes_s));
    printf("Cleared signals in %s.\r\n", boxes_s);
    cmd_report_mode_or_halt(was_playing, old_mode);
}

/**
 * @brief Clears additive noise from selected (or all) patchbay boxes.
 * @param argc Token count.
 * @param argv Token array.
 */
static void cmd_handle_clearnoise(u8 argc, char *argv[]) {
    if ((argc == 1U) || (cmd_has_help_flag(argc, argv) != 0U)) {
        printf("Usage: clearnoise [-h] [-a] [-b <boxes>]\r\n"
               "  Clears additive noise slots without altering signals.\r\n"
               "  -h          Display this help message.\r\n"
               "  -a          Clear noise in all 4 boxes (A..D).\r\n"
               "  -b <boxes>  Clear noise in listed boxes (e.g. A,B).\r\n");
        return;
    }

    u8 mask = 0U;
    for (u8 i = 1U; i < argc; i++) {
        if ((strcmp(argv[i], "-a") == 0) || (strcmp(argv[i], "-A") == 0)) {
            mask = (u8)(mask | PATCHBAY_ALL_BOX_MASK);
        } else if ((strcmp(argv[i], "-b") == 0) ||
                   (strcmp(argv[i], "-B") == 0)) {
            if ((i + 1U) >= argc) {
                PRINT_ERR("clearnoise: option [-b] requires a box list");
                return;
            }
            i++;
            u8 parsed = 0U;
            if (cmd_parse_box_mask(argv[i], &parsed) == 0U) {
                PRINT_ERR("clearnoise: invalid box list [%s]", argv[i]);
                return;
            }
            mask = (u8)(mask | parsed);
        } else {
            PRINT_ERR("clearnoise: unsupported argument [%s] "
                      "(use 'clearnoise -h')", argv[i]);
            return;
        }
    }

    u8 was_playing = patchbay_is_playing();
    patchbay_mode_t old_mode = patchbay_get_mode();
    patchbay_clear_noise(mask);

    char boxes_s[24] = {0};
    cmd_format_box_mask(mask, boxes_s, sizeof(boxes_s));
    printf("Cleared noise in %s.\r\n", boxes_s);
    cmd_report_mode_or_halt(was_playing, old_mode);
}

/**
 * @brief Stops playback and resets the entire 4-box patchbay.
 * @param argc Token count.
 * @param argv Token array.
 */
static void cmd_handle_clearall(u8 argc, char *argv[]) {
    if (cmd_has_help_flag(argc, argv) != 0U) {
        printf("Usage: clearall [-h]\r\n"
               "  Stops playback and clears all signals, noise, "
               "and settings.\r\n"
               "  -h  Display this help message.\r\n");
        return;
    }

    if (argc > 1U) {
        PRINT_ERR("clearall: unexpected argument [%s] (use 'clearall -h')",
                  argv[1]);
        return;
    }

    u8 was_playing = patchbay_is_playing();
    patchbay_mode_t old_mode = patchbay_get_mode();
    patchbay_clear_all();

    char boxes_s[24] = {0};
    cmd_format_box_mask(PATCHBAY_ALL_BOX_MASK, boxes_s, sizeof(boxes_s));
    printf("Cleared %s (all signals and noise).\r\n", boxes_s);
    cmd_report_mode_or_halt(was_playing, old_mode);
}

/**
 * @brief Scrubs stored command strings from the 512-page history cache while
 *        advancing seq per scrubbed page to preserve EEPROM wear tracking.
 * @param argc Token count.
 * @param argv Token array.
 */
static void cmd_handle_clearhistory(u8 argc, char *argv[]) {
    if (cmd_has_help_flag(argc, argv) != 0U) {
        printf("Usage: clearhistory [-h]\r\n"
               "  Scrubs stored commands from history while preserving "
               "EEPROM wear count.\r\n"
               "  -h  Display this help message.\r\n");
        return;
    }

    if (argc > 1U) {
        PRINT_ERR("clearhistory: unexpected argument [%s] "
                  "(use 'clearhistory -h')", argv[1]);
        return;
    }

    u16 scrubbed = cli_clear_history();
    printf("Cleared command history (%u page%s scrubbed).\r\n",
           (u16)scrubbed,
           (scrubbed == 1U) ? "" : "s");
}

/**
 * @brief Non-destructively probes the microSD card over SPI1 while idle.
 * @param out_detail Buffer receiving a short status note (e.g. mount state).
 * @param detail_sz  Capacity of out_detail in bytes.
 * @return 1U if a microSD card responded over SPI1, 0U otherwise.
 */
static u8 cmd_ping_sd_card(char *out_detail, size_t detail_sz) {
    if ((out_detail != NULL) && (detail_sz > 0U)) {
        out_detail[0] = '\0';
    }

    sd_card_t *p_sd = sd_get_by_num(0U);
    if (p_sd == NULL) {
        return 0U;
    }

    if (p_sd->mounted) {
        if (disk_read(0U, cmd_ping_sec_buf, 0U, 1U) == RES_OK) {
            if (out_detail != NULL) {
                (void)snprintf(out_detail, detail_sz, " (Mounted at 0:)");
            }
            return 1U;
        }
        return 0U;
    }

    if (!sd_init_driver()) {
        return 0U;
    }

    p_sd->m_Status |= STA_NOINIT;
    DSTATUS st = disk_initialize(0U);
    p_sd->m_Status |= STA_NOINIT;

    if ((st & (STA_NOINIT | STA_NODISK)) == 0U) {
        if (out_detail != NULL) {
            (void)snprintf(out_detail, detail_sz, " (Unmounted)");
        }
        return 1U;
    }
    return 0U;
}

/**
 * @brief Pings selected external peripherals (-d, -c, -o, -i, -a) when idle.
 *        Forbidden during active playback to prevent bus contention.
 * @param argc Token count.
 * @param argv Token array.
 */
static void cmd_handle_ping(u8 argc, char *argv[]) {
    if ((argc == 1U) || (cmd_has_help_flag(argc, argv) != 0U)) {
        printf("Usage: ping [-h] [-d] [-c] [-o] [-i] [-a]\r\n"
               "  Probes external peripherals to verify bus presence "
               "(flags combine).\r\n"
               "  Forbidden while playback is active (run 'stop' first).\r\n"
               "  -h  Display this help message.\r\n"
               "  -d  Ping microSD card on SPI1 (GP12..15).\r\n"
               "  -c  Ping CAT24C256 EEPROM cache on I2C1 (0x50).\r\n"
               "  -o  Ping MCP4728T analog DAC output on I2C0 (0x60).\r\n"
               "  -i  Ping RECEIVER Pico 2 interconnect on PIO (GP18..21).\r\n"
               "  -a  Ping all peripherals (-dcoi).\r\n");
        return;
    }

    u8 ping_disk  = 0U;
    u8 ping_cache = 0U;
    u8 ping_dac   = 0U;
    u8 ping_inter = 0U;

    for (u8 i = 1U; i < argc; i++) {
        if ((argv[i][0] == '-') && (argv[i][1] != '\0')) {
            for (u8 j = 1U; argv[i][j] != '\0'; j++) {
                char opt = argv[i][j];
                if ((opt == 'd') || (opt == 'D')) {
                    ping_disk = 1U;
                } else if ((opt == 'c') || (opt == 'C')) {
                    ping_cache = 1U;
                } else if ((opt == 'o') || (opt == 'O')) {
                    ping_dac = 1U;
                } else if ((opt == 'i') || (opt == 'I')) {
                    ping_inter = 1U;
                } else if ((opt == 'a') || (opt == 'A')) {
                    ping_disk  = 1U;
                    ping_cache = 1U;
                    ping_dac   = 1U;
                    ping_inter = 1U;
                } else {
                    PRINT_ERR("ping: unsupported option [-%c] "
                              "(use 'ping -h')", opt);
                    return;
                }
            }
        } else {
            PRINT_ERR("ping: unexpected argument [%s] (use 'ping -h')",
                      argv[i]);
            return;
        }
    }

    if (patchbay_is_playing() != 0U) {
        PRINT_ERR("ping: forbidden during active playback "
                  "(run 'stop' first).");
        return;
    }

    printf("Peripheral Bus Ping\r\n"
           "--------------------------------------------------------"
           "----------------\r\n");

    if (ping_disk != 0U) {
        char sd_note[24] = {0};
        u8 ok = cmd_ping_sd_card(sd_note, sizeof(sd_note));
        printf("MicroSD Card    (SPI1 GP12-15) : [%s]%s\r\n",
               (ok != 0U) ? (TERM_REC "OK" TERM_RST)
                          : (TERM_ERR "NO RESPONSE" TERM_RST),
               sd_note);
    }
    if (ping_cache != 0U) {
        u8 ok = cat24c256_ping();
        printf("CAT24C256 Cache (I2C1 @ 0x50)  : [%s]\r\n",
               (ok != 0U) ? (TERM_REC "OK" TERM_RST)
                          : (TERM_ERR "NO RESPONSE" TERM_RST));
    }
    if (ping_dac != 0U) {
        u8 ok = mcp4728t_ping();
        printf("MCP4728T DAC    (I2C0 @ 0x60)  : [%s]\r\n",
               (ok != 0U) ? (TERM_REC "OK" TERM_RST)
                          : (TERM_ERR "NO RESPONSE" TERM_RST));
    }
    if (ping_inter != 0U) {
        u8 ok = slave_spi_ping();
        printf("RECEIVER Pico 2 (PIO  GP18-21) : [%s]\r\n",
               (ok != 0U) ? (TERM_REC "OK" TERM_RST)
                          : (TERM_ERR "NO RESPONSE" TERM_RST));
    }
}

/**
 * @brief Prints Flash, SRAM, dual-core painted stack peaks, MSPLIM state,
 *        and SPSC stream FIFO telemetry (< 80 cols, 7-bit ASCII).
 */
static void cmd_print_mem_status(void) {
    hw_mem_stats_t ms;
    memset(&ms, 0, sizeof(ms));
    bme463_hw_get_mem_stats(&ms);

    f64 flash_pct = (ms.flash_total_bytes > 0U)
                    ? (((f64)ms.flash_used_bytes * 100.0) /
                       (f64)ms.flash_total_bytes)
                    : 0.0;
    f64 sram_pct  = (ms.sram_main_bytes > 0U)
                    ? (((f64)ms.sram_static_bytes * 100.0) /
                       (f64)ms.sram_main_bytes)
                    : 0.0;
    f64 c0_pct    = (ms.core0_stack_total > 0U)
                    ? (((f64)ms.core0_stack_peak * 100.0) /
                       (f64)ms.core0_stack_total)
                    : 0.0;
    f64 c1_pct    = (ms.core1_stack_total > 0U)
                    ? (((f64)ms.core1_stack_peak * 100.0) /
                       (f64)ms.core1_stack_total)
                    : 0.0;

    u32 sram_free = (ms.sram_main_bytes > ms.sram_static_bytes)
                    ? (ms.sram_main_bytes - ms.sram_static_bytes) : 0U;
    u32 fifo_q    = stream_queued_frames();
    u32 fifo_cap  = STREAM_FIFO_FRAMES - 1U;
    u32 underruns = stream_get_underruns();

    printf("Memory & Stack Status\r\n"
           "--------------------------------------------------------"
           "----------------\r\n");
    printf("Flash Used  : %8" PRIu32 " / %8" PRIu32 " B (%5.1f%%)\r\n",
           ms.flash_used_bytes, ms.flash_total_bytes, flash_pct);
    printf("Static SRAM : %8" PRIu32 " / %8" PRIu32 " B (%5.1f%%)  "
           "[Free: %" PRIu32 " B]\r\n",
           ms.sram_static_bytes, ms.sram_main_bytes, sram_pct, sram_free);
    printf("Core0 Stack : %8" PRIu32 " / %8" PRIu32 " B (%5.1f%%)  "
           "[MSPLIM: %s]\r\n",
           ms.core0_stack_peak,
           ms.core0_stack_total,
           c0_pct,
           (ms.core0_msplim_on != 0U)
               ? (TERM_REC "ON" TERM_RST) : (TERM_WAR "OFF" TERM_RST));
    printf("Core1 Stack : %8" PRIu32 " / %8" PRIu32 " B (%5.1f%%)  "
           "[MSPLIM: %s]\r\n",
           ms.core1_stack_peak,
           ms.core1_stack_total,
           c1_pct,
           (ms.core1_msplim_on != 0U)
               ? (TERM_REC "ON" TERM_RST) : (TERM_WAR "OFF" TERM_RST));
    printf("Stream FIFO : %8" PRIu32 " / %8" PRIu32 " frames    "
           "[Underruns: %" PRIu32 "]\r\n",
           fifo_q, fifo_cap, underruns);
}

/**
 * @brief Prints command history cache usage, CRC integrity, and 4-decimal
 *        f64 CAT24C256 endurance health (< 80 cols, 7-bit ASCII).
 */
static void cmd_print_cache_status(void) {
    cli_cache_stats_t cs;
    memset(&cs, 0, sizeof(cs));
    cli_get_cache_stats(&cs);

    f64 used_pct = (cs.total_pages > 0U)
                   ? (((f64)cs.valid_pages * 100.0) / (f64)cs.total_pages)
                   : 0.0;

    printf("History Cache Status (CAT24C256)\r\n"
           "--------------------------------------------------------"
           "----------------\r\n");
    printf("Cached Pages  : %3u / %3u (%5.1f%%)  [Empty: %u]\r\n",
           (u16)cs.valid_pages,
           (u16)cs.total_pages,
           used_pct,
           (u16)cs.empty_pages);
    printf("Total Writes  : %" PRIu32 " (max seq)\r\n", cs.max_seq);
    if (cs.corrupt_pages > CAT24C256_CRC_FAULT_LIMIT) {
        printf("Corrupt Pages : " TERM_ERR "%u [FAULT > %u]" TERM_RST
               " (CRC-16 failures)\r\n",
               (u16)cs.corrupt_pages,
               (u16)CAT24C256_CRC_FAULT_LIMIT);
    } else if (cs.corrupt_pages > 0U) {
        printf("Corrupt Pages : " TERM_WAR "%u" TERM_RST
               " (CRC-16 failures)\r\n",
               (u16)cs.corrupt_pages);
    } else {
        printf("Corrupt Pages : 0 (CRC-16 failures)\r\n");
    }

    if (cs.health_pct <= 0.0) {
        printf("EEPROM Health : " TERM_ERR "%.4f%% [EXHAUSTED]" TERM_RST
               "\r\n", cs.health_pct);
    } else if (cs.health_pct < CAT24C256_HEALTH_WARN_PCT) {
        printf("EEPROM Health : " TERM_WAR "%.4f%% [LOW]" TERM_RST "\r\n",
               cs.health_pct);
    } else {
        printf("EEPROM Health : %.4f%%\r\n", cs.health_pct);
    }
}

/**
 * @brief Prints microSD card hardware and mounted FatFs volume properties
 *        (`status -d`, < 80 cols, 7-bit ASCII).
 */
static void cmd_print_disk_status(void) {
    sd_card_t *p_sd = sd_get_by_num(0U);

    printf("SD Card Status (Drive 0:)\r\n"
           "--------------------------------------------------------"
           "----------------\r\n");

    if ((p_sd == NULL) || (!p_sd->mounted)) {
        printf("State       : [" TERM_WAR "UNMOUNTED" TERM_RST
               "]  (run 'mount' to inspect card)\r\n");
        return;
    }

    const char *type_str = "Unknown";
    if (p_sd->card_type == CMD_SD_TYPE_V2HC) {
        type_str = "SDHC / SDXC (High Capacity)";
    } else if (p_sd->card_type == CMD_SD_TYPE_V2) {
        type_str = "SDSC (v2.x Standard Capacity)";
    } else if (p_sd->card_type == CMD_SD_TYPE_V1) {
        type_str = "SDSC (v1.x Standard Capacity)";
    }

    const char *fs_str = "Unknown";
    switch (p_sd->fatfs.fs_type) {
        case FS_FAT12:
            fs_str = "FAT12";
            break;
        case FS_FAT16:
            fs_str = "FAT16";
            break;
        case FS_FAT32:
            fs_str = "FAT32";
            break;
        case FS_EXFAT:
            fs_str = "exFAT";
            break;
        default:
            break;
    }

    u64 sectors  = (u64)p_sd->sectors;
    u64 cap_mb   = sectors / 2048ULL;
    f64 cap_gb   = (f64)sectors / (2048.0 * 1024.0);
    f64 clst_kb  = ((f64)p_sd->fatfs.csize * 512.0) / 1024.0;
    u32 spi_hz   = ((p_sd->spi != NULL) && (p_sd->spi->hw_inst != NULL))
                   ? (u32)spi_get_baudrate(p_sd->spi->hw_inst)
                   : HW_SD_SPI_BAUD_HZ;
    f64 spi_mhz  = (f64)spi_hz / 1000000.0;
    const char *cwd = cmd_get_cwd();

    printf("State       : [" TERM_REC "MOUNTED" TERM_RST "]  (CWD: %s)\r\n",
           (cwd[0] != '\0') ? cwd : "0:");
    printf("Card Type   : %s\r\n", type_str);
    printf("Filesystem  : %s  (Cluster: %.1f KB)\r\n", fs_str, clst_kb);
    printf("Capacity    : %" PRIu64 " MB (%.2f GB)  [%" PRIu64
           " sectors]\r\n",
           cap_mb, cap_gb, sectors);
    printf("SPI1 Clock  : %.2f MHz\r\n", spi_mhz);
}

/**
 * @brief Prints firmware subsystem status summaries (-p, -m, -c, -d, -a).
 * @param argc Token count.
 * @param argv Token array.
 */
static void cmd_handle_status(u8 argc, char *argv[]) {
    if ((argc == 1U) || (cmd_has_help_flag(argc, argv) != 0U)) {
        printf("Usage: status [-h] [-p] [-m] [-c] [-d] [-a]\r\n"
               "  Displays BME463 Sender firmware status (flags combine).\r\n"
               "  -h  Display this help message.\r\n"
               "  -p  Display 4-box patchbay routing, noise, "
               "and playback.\r\n"
               "  -m  Display Flash, SRAM, core stacks, MSPLIM, "
               "and FIFO.\r\n"
               "  -c  Display command history cache & CAT24C256 health.\r\n"
               "  -d  Display microSD card & filesystem properties (0:).\r\n"
               "  -a  Display all status sections (-pmcd).\r\n");
        return;
    }

    u8 show_patchbay = 0U;
    u8 show_memory   = 0U;
    u8 show_cache    = 0U;
    u8 show_disk     = 0U;

    for (u8 i = 1U; i < argc; i++) {
        if ((argv[i][0] == '-') && (argv[i][1] != '\0')) {
            for (u8 j = 1U; argv[i][j] != '\0'; j++) {
                char opt = argv[i][j];
                if ((opt == 'p') || (opt == 'P')) {
                    show_patchbay = 1U;
                } else if ((opt == 'm') || (opt == 'M')) {
                    show_memory = 1U;
                } else if ((opt == 'c') || (opt == 'C')) {
                    show_cache = 1U;
                } else if ((opt == 'd') || (opt == 'D')) {
                    show_disk = 1U;
                } else if ((opt == 'a') || (opt == 'A')) {
                    show_patchbay = 1U;
                    show_memory   = 1U;
                    show_cache    = 1U;
                    show_disk     = 1U;
                } else {
                    PRINT_ERR("status: unsupported option [-%c] "
                              "(use 'status -h')", opt);
                    return;
                }
            }
        } else {
            PRINT_ERR("status: unexpected argument [%s] (use 'status -h')",
                      argv[i]);
            return;
        }
    }

    u8 printed_any = 0U;
    if (show_patchbay != 0U) {
        patchbay_print_status();
        printed_any = 1U;
    }
    if (show_memory != 0U) {
        if (printed_any != 0U) {
            printf("\r\n");
        }
        cmd_print_mem_status();
        printed_any = 1U;
    }
    if (show_cache != 0U) {
        if (printed_any != 0U) {
            printf("\r\n");
        }
        cmd_print_cache_status();
        printed_any = 1U;
    }
    if (show_disk != 0U) {
        if (printed_any != 0U) {
            printf("\r\n");
        }
        cmd_print_disk_status();
    }
}

/**
 * @brief Starts (or restarts) background dual-core playback.
 * @param argc Token count.
 * @param argv Token array.
 */
static void cmd_handle_play(u8 argc, char *argv[]) {
    if (cmd_has_help_flag(argc, argv) != 0U) {
        printf("Usage: play [-h] [-F <Hz>] [-i <zoh|lin>] "
               "[-t <s0,s1>]\r\n"
               "            [-T <MM:SS,MM:SS>] [record]\r\n"
               "  Starts non-blocking background playback of the patchbay.\r\n"
               "  -h               Display this help message.\r\n"
               "  -F <1..1000>     Output sample rate in Hz (SPS).\r\n"
               "  -i <zoh|lin>     Resampler interpolation (zoh or "
               "lin/linear).\r\n"
               "  -t <s0,s1>       PhysioNet loop bounds in samples.\r\n"
               "  -T <t0,t1>       PhysioNet loop bounds (MM:SS / "
               "HH:MM:SS).\r\n");
        return;
    }

    u8 set_fs     = 0U;
    f32 fs_val    = 0.0f;
    u8 set_interp = 0U;
    patchbay_interp_t interp_val = PATCHBAY_INTERP_ZOH;
    u8 seen_t     = 0U;
    u8 seen_T     = 0U;
    const char *t_arg = NULL;
    const char *T_arg = NULL;
    const char *rec_target = NULL;

    for (u8 i = 1U; i < argc; i++) {
        if ((strcmp(argv[i], "-F") == 0) || (strcmp(argv[i], "-f") == 0)) {
            if ((i + 1U) >= argc) {
                PRINT_ERR("play: option [%s] requires a rate in Hz", argv[i]);
                return;
            }
            i++;
            if ((cmd_parse_f32_strict(argv[i], &fs_val) == 0U) ||
                (fs_val < STREAM_MIN_FS_HZ) ||
                (fs_val > STREAM_MAX_FS_HZ)) {
                PRINT_ERR("play: rate [%s] must be in %.0f..%.0f Hz",
                          argv[i],
                          (double)STREAM_MIN_FS_HZ,
                          (double)STREAM_MAX_FS_HZ);
                return;
            }
            set_fs = 1U;
        } else if (strcmp(argv[i], "-i") == 0) {
            if ((i + 1U) >= argc) {
                PRINT_ERR("play: option [-i] requires zoh or linear");
                return;
            }
            i++;
            if (cmd_str_eq_ci(argv[i], "zoh") != 0U) {
                interp_val = PATCHBAY_INTERP_ZOH;
            } else if ((cmd_str_eq_ci(argv[i], "linear") != 0U) ||
                       (cmd_str_eq_ci(argv[i], "lin") != 0U)) {
                interp_val = PATCHBAY_INTERP_LINEAR;
            } else {
                PRINT_ERR("play: unknown interpolation [%s] "
                          "(expected zoh|linear)", argv[i]);
                return;
            }
            set_interp = 1U;
        } else if (strcmp(argv[i], "-t") == 0) {
            if ((i + 1U) >= argc) {
                PRINT_ERR("play: option [-t] requires <s0,s1>");
                return;
            }
            i++;
            seen_t = 1U;
            t_arg  = argv[i];
        } else if (strcmp(argv[i], "-T") == 0) {
            if ((i + 1U) >= argc) {
                PRINT_ERR("play: option [-T] requires <MM:SS,MM:SS>");
                return;
            }
            i++;
            seen_T = 1U;
            T_arg  = argv[i];
        } else if ((argv[i][0] == '-') && (argv[i][1] != '\0')) {
            PRINT_ERR("play: unsupported option [%s] (use 'play -h')",
                      argv[i]);
            return;
        } else if (rec_target == NULL) {
            rec_target = argv[i];
        } else {
            PRINT_ERR("play: too many arguments (use 'play -h')");
            return;
        }
    }

    if ((seen_t != 0U) && (seen_T != 0U)) {
        PRINT_ERR("play: cannot combine [-t] and [-T]");
        return;
    }

    if (rec_target != NULL) {
        static char rec_dir[CMD_CWD_SIZE];
        if (cmd_load_target_record("play", rec_target,
                                   rec_dir, &cmd_rec_info) == 0U) {
            return;
        }
        u8 auto_sigs[PATCHBAY_NUM_BOXES] = {0U, 0U, 0U, 0U};
        u8 limit = (cmd_rec_info.nsig < PATCHBAY_NUM_BOXES)
                   ? cmd_rec_info.nsig : PATCHBAY_NUM_BOXES;
        for (u8 b = 0U; b < limit; b++) {
            auto_sigs[b] = (u8)(b + 1U);
        }
        patchbay_load_record(rec_dir, &cmd_rec_info, auto_sigs);
    }

    u8 set_bounds = 0U;
    u32 s0 = 0U;
    u32 s1 = 0U;

    if ((seen_t != 0U) || (seen_T != 0U)) {
        const wfdb_rec_info_t *rec = patchbay_get_rec_info();
        if (rec == NULL) {
            PRINT_ERR("play: [-t]/[-T] bounds are only valid in "
                      "PhysioNet mode");
            return;
        }

        if (seen_t != 0U) {
            if (cmd_parse_sample_pair(t_arg, &s0, &s1) == 0U) {
                PRINT_ERR("play: invalid sample range [%s] (expected s0,s1)",
                          t_arg);
                return;
            }
        } else {
            f64 t0 = 0.0;
            f64 t1 = 0.0;
            if ((cmd_parse_time_pair(T_arg, &t0, &t1) == 0U) ||
                (t1 <= t0)) {
                PRINT_ERR("play: invalid time range [%s] "
                          "(expected MM:SS,MM:SS)", T_arg);
                return;
            }
            s0 = (u32)((t0 * (f64)rec->fs) + 0.5);
            s1 = (u32)((t1 * (f64)rec->fs) + 0.5);
        }

        if ((s0 >= s1) || (s1 > rec->nsamp)) {
            PRINT_ERR("play: bounds [%" PRIu32 "..%" PRIu32 "] exceed record "
                      "length (%" PRIu32 " samples)",
                      s0, s1, rec->nsamp);
            return;
        }
        set_bounds = 1U;
    }

    patchbay_configure_play(set_fs, fs_val,
                            set_interp, interp_val,
                            set_bounds, s0, s1);

    if (patchbay_play() != 0U) {
        printf("Playback started at %.2f Hz (use 'stop' to halt).\r\n",
               (double)patchbay_get_fs_out());
        patchbay_warn_nyquist();
    }
}

/**
 * @brief Stops active background playback.
 * @param argc Token count.
 * @param argv Token array.
 */
static void cmd_handle_stop(u8 argc, char *argv[]) {
    if (cmd_has_help_flag(argc, argv) != 0U) {
        printf("Usage: stop [-h]\r\n"
               "  Stops active background playback.\r\n"
               "  -h  Display this help message.\r\n");
        return;
    }

    if (argc > 1U) {
        PRINT_ERR("stop: unexpected argument [%s] (use 'stop -h')", argv[1]);
        return;
    }

    if (patchbay_is_playing() == 0U) {
        PRINT_WAR("Playback is already stopped");
        return;
    }

    patchbay_stop();
    printf("Playback stopped.\r\n");
}

/**
 * @brief Prints the current BME463 SENDER firmware release version.
 * @param argc Token count.
 * @param argv Token array.
 */
static void cmd_handle_version(u8 argc, char *argv[]) {
    if (cmd_has_help_flag(argc, argv) != 0U) {
        printf("Usage: version [-h]\r\n"
               "  Displays the BME463 SENDER firmware version.\r\n"
               "  -h  Display this help message.\r\n");
        return;
    }

    if (argc > 1U) {
        PRINT_ERR("version: unexpected argument [%s] (use 'version -h')",
                  argv[1]);
        return;
    }

    printf("BME463 SENDER Firmware, %s.\r\n", BME463_FW_VERSION_STR);
}

/**
 * @brief Undocumented repository Easter-egg command that prints celebratory
 *        sparkles without recording into the command history cache.
 * @param argc Token count (unused).
 * @param argv Token array (unused).
 */
static void cmd_handle_sparkles(u8 argc, char *argv[]) {
    (void)argc;
    (void)argv;

    printf("         .  *  +  \xc2\xb0  .\r\n"
           "      *  .  o  *  +  .  *\r\n"
           "   \\(^o^)/ * . + \xc2\xb0 * . + You found me!\r\n");
}

/**
 * @brief Prints decoded summary, type histogram, and optional preview rows
 *        for a single WFDB annotator file (< 80 cols, 7-bit ASCII).
 * @param ann_fname Annotator filename (e.g., "100.atr").
 * @param ann_desc  Human-readable annotator description string.
 * @param fs_hz     Record sample frequency in Hz for timestamp formatting.
 * @param win_s0    Inclusive filter window start sample index.
 * @param win_s1    Exclusive filter window end sample index (0 = full span).
 * @param sum       Decoded summary and per-code event histogram.
 * @param items     Optional array of preview annotation items.
 * @param item_cnt  Number of populated preview items in @p items.
 */
static void cmd_print_one_anninfo(const char *ann_fname,
                                  const char *ann_desc,
                                  f32 fs_hz,
                                  u32 win_s0,
                                  u32 win_s1,
                                  const wfdb_ann_summary_t *sum,
                                  const wfdb_ann_item_t *items,
                                  u8 item_cnt) {
    const char *route_str = (sum->has_explicit_chn != 0U)
                            ? "Per-channel (CHN)" : "Broadcast";
    printf(TERM_ANN "%s" TERM_RST " ~~~ %.38s\r\n",
           ann_fname,
           ((ann_desc != NULL) && (ann_desc[0] != '\0'))
               ? ann_desc : "WFDB binary annotator");

    if (win_s1 > 0U) {
        printf("Window: %" PRIu32 "..%" PRIu32 " ~~~ Events: %" PRIu32
               " ~~~ Routing: %s\r\n",
               win_s0, win_s1, sum->total_events, route_str);
    } else if (sum->total_events > 0U) {
        printf("Span: %" PRIu32 "..%" PRIu32 " ~~~ Events: %" PRIu32
               " ~~~ Routing: %s\r\n",
               sum->first_sample,
               sum->last_sample,
               sum->total_events,
               route_str);
    } else {
        printf("Events: 0 ~~~ Routing: %s\r\n", route_str);
    }

    if (sum->total_events == 0U) {
        return;
    }

    printf("  Code  Sym  Type      Mask          Count\r\n");
    for (u8 c = 0U; c <= WFDB_MAX_ANN_CODE; c++) {
        if (sum->code_counts[c] > 0U) {
            printf("  %4u   %-2s  %-8s  0x%08" PRIX32 "  %7" PRIu32 "\r\n",
                   (u16)c,
                   wfdb_ann_code_sym(c),
                   wfdb_ann_code_name(c),
                   sum->code_masks[c],
                   sum->code_counts[c]);
        }
    }

    if (item_cnt > 0U) {
        f64 safe_fs = (fs_hz > 0.0f) ? (f64)fs_hz : 250.0;
        printf("\r\n    Sample       Time  Ch  Sym  Mask        Aux\r\n");
        for (u8 i = 0U; i < item_cnt; i++) {
            f64 t_sec = (f64)items[i].sample / safe_fs;
            u32 mins  = (u32)(t_sec / 60.0);
            f64 secs  = t_sec - ((f64)mins * 60.0);
            if (secs < 0.0) {
                secs = 0.0;
            }
            printf("  %8" PRIu32 "  %3" PRIu32 ":%05.2f  %2u   %-2s  "
                   "0x%08" PRIX32 "  %.22s\r\n",
                   items[i].sample,
                   mins,
                   secs,
                   (u16)items[i].chan,
                   wfdb_ann_code_sym(items[i].code),
                   items[i].mask,
                   items[i].aux);
        }
    }
}

/**
 * @brief Inspects WFDB binary annotation file(s) for a record or explicit
 *        annotator path, showing event counts, mapped bitmasks, and previews.
 * @param argc Token count.
 * @param argv Token array.
 */
static void cmd_handle_anninfo(u8 argc, char *argv[]) {
    if (cmd_has_help_flag(argc, argv) != 0U) {
        printf("Usage: anninfo [-h] [-n <num>] [-t <s0,s1>] "
               "[-T <MM:SS,MM:SS>] <record[.ext]>\r\n"
               "  Displays WFDB annotation types, bitmasks, and counts.\r\n"
               "  Accepts a record stem (all annotators) or <rec>.<ext>.\r\n"
               "  -h             Display this help message.\r\n"
               "  -n <0..%u>     Print first <num> events in window.\r\n"
               "  -t <s0,s1>     Filter window by sample indices.\r\n"
               "  -T <t0,t1>     Filter window by time (MM:SS / "
               "HH:MM:SS).\r\n",
               (u16)WFDB_MAX_PREVIEW_N);
        return;
    }

    const char *target = NULL;
    u8 num_preview = 0U;
    u8 seen_n = 0U;
    u8 seen_t = 0U;
    u8 seen_T = 0U;
    const char *t_arg = NULL;
    const char *T_arg = NULL;

    for (u8 i = 1U; i < argc; i++) {
        if (strcmp(argv[i], "-n") == 0) {
            if ((seen_n != 0U) || ((i + 1U) >= argc)) {
                PRINT_ERR("anninfo: invalid or duplicate [-n] option");
                return;
            }
            seen_n = 1U;
            i++;
            u32 val_n = 0U;
            if ((cmd_parse_u32_strict(argv[i], &val_n) == 0U) ||
                (val_n > WFDB_MAX_PREVIEW_N)) {
                PRINT_ERR("anninfo: [-n] count [%s] must be in 0..%u",
                          argv[i], (u16)WFDB_MAX_PREVIEW_N);
                return;
            }
            num_preview = (u8)val_n;
        } else if (strcmp(argv[i], "-t") == 0) {
            if ((seen_t != 0U) || ((i + 1U) >= argc)) {
                PRINT_ERR("anninfo: invalid or duplicate [-t] option");
                return;
            }
            seen_t = 1U;
            i++;
            t_arg = argv[i];
        } else if (strcmp(argv[i], "-T") == 0) {
            if ((seen_T != 0U) || ((i + 1U) >= argc)) {
                PRINT_ERR("anninfo: invalid or duplicate [-T] option");
                return;
            }
            seen_T = 1U;
            i++;
            T_arg = argv[i];
        } else if ((argv[i][0] == '-') && (argv[i][1] != '\0')) {
            PRINT_ERR("anninfo: unsupported option [%s] (use 'anninfo -h')",
                      argv[i]);
            return;
        } else if (target == NULL) {
            target = argv[i];
        } else {
            PRINT_ERR("anninfo: too many arguments (use 'anninfo -h')");
            return;
        }
    }

    if (target == NULL) {
        PRINT_ERR("anninfo: missing record/annotator path (use 'anninfo -h')");
        return;
    }
    if ((seen_t != 0U) && (seen_T != 0U)) {
        PRINT_ERR("anninfo: cannot combine [-t] and [-T]");
        return;
    }
    if (cmd_has_wildcard(target) != 0U) {
        PRINT_ERR("anninfo: wildcards are not supported");
        return;
    }
    if (cmd_require_mounted() == NULL) {
        return;
    }

    static char dir_buf[CMD_CWD_SIZE];
    if (cmd_resolve_path("anninfo", target, dir_buf) == 0U) {
        return;
    }
    if (f_opendir(&cmd_ls_dir_stack[0],
                  cmd_to_fatfs_path(dir_buf)) == FR_OK) {
        (void)f_closedir(&cmd_ls_dir_stack[0]);
        PRINT_ERR("anninfo: [%s] is a directory", target);
        return;
    }

    char *split_slash = strrchr(dir_buf, '/');
    if ((split_slash == NULL) || (split_slash[1] == '\0')) {
        PRINT_ERR("anninfo: invalid path [%s]", target);
        return;
    }

    char leaf_name[WFDB_MAX_NAME_SIZE] = {0};
    if (strlen(split_slash + 1) >= sizeof(leaf_name)) {
        PRINT_ERR("anninfo: filename too long [%s]", target);
        return;
    }
    strncpy(leaf_name, split_slash + 1, sizeof(leaf_name) - 1U);
    if (split_slash == &dir_buf[2]) {
        dir_buf[2] = '\0';
    } else {
        *split_slash = '\0';
    }

    f32 rec_fs = 250.0f;
    u32 rec_nsamp = 0U;
    u8  ann_cnt = 0U;

    wfdb_err_t r_err = wfdb_load_record(dir_buf, leaf_name, &cmd_rec_info);
    if (r_err == WFDB_OK) {
        rec_fs    = cmd_rec_info.fs;
        rec_nsamp = cmd_rec_info.nsamp;
        ann_cnt   = wfdb_find_record_annotators(dir_buf,
                                                cmd_rec_info.rec_stem,
                                                cmd_rec_info.data_fname,
                                                cmd_rec_anns,
                                                WFDB_MAX_ANN_EXTS);
        if (ann_cnt == 0U) {
            PRINT_WAR("No annotator files found for record [%s]",
                      cmd_rec_info.rec_stem);
            return;
        }
    } else {
        /* Try treating leaf_name as an explicit "<stem>.<ann_ext>" file. */
        const char *dot = strrchr(leaf_name, '.');
        if ((dot == NULL) || (dot == leaf_name) || (dot[1] == '\0') ||
            (cmd_str_eq_ci(dot + 1, "hea") != 0U)) {
            PRINT_ERR("anninfo: [%s] %s", target, wfdb_err_str(r_err));
            return;
        }
        char stem[WFDB_MAX_NAME_SIZE] = {0};
        size_t slen = (size_t)(dot - leaf_name);
        memcpy(stem, leaf_name, slen);
        stem[slen] = '\0';

        if (wfdb_load_record(dir_buf, stem, &cmd_rec_info) == WFDB_OK) {
            rec_fs    = cmd_rec_info.fs;
            rec_nsamp = cmd_rec_info.nsamp;
            if (cmd_str_eq_ci(leaf_name, cmd_rec_info.data_fname) != 0U) {
                PRINT_ERR("anninfo: [%s] is a signal data file, "
                          "not an annotator", leaf_name);
                return;
            }
        }

        u8 disc = wfdb_find_record_annotators(dir_buf,
                                              stem,
                                              cmd_rec_info.data_fname,
                                              cmd_rec_anns,
                                              WFDB_MAX_ANN_EXTS);
        const char *matched_desc = "Explicit WFDB annotator file";
        static char saved_desc[WFDB_ANN_DESC_SIZE];
        saved_desc[0] = '\0';
        for (u8 d = 0U; d < disc; d++) {
            if (cmd_str_eq_ci(cmd_rec_anns[d].fname, leaf_name) != 0U) {
                strncpy(saved_desc,
                        cmd_rec_anns[d].desc,
                        sizeof(saved_desc) - 1U);
                matched_desc = saved_desc;
                break;
            }
        }

        memset(&cmd_rec_anns[0], 0, sizeof(cmd_rec_anns[0]));
        strncpy(cmd_rec_anns[0].fname, leaf_name, WFDB_MAX_NAME_SIZE - 1U);
        strncpy(cmd_rec_anns[0].desc, matched_desc, WFDB_ANN_DESC_SIZE - 1U);
        ann_cnt = 1U;
    }

    u32 s0 = 0U;
    u32 s1 = 0U;
    if (seen_t != 0U) {
        if ((cmd_parse_sample_pair(t_arg, &s0, &s1) == 0U) || (s0 >= s1)) {
            PRINT_ERR("anninfo: invalid sample range [%s] (expected s0,s1)",
                      t_arg);
            return;
        }
    } else if (seen_T != 0U) {
        f64 t0 = 0.0;
        f64 t1 = 0.0;
        if ((cmd_parse_time_pair(T_arg, &t0, &t1) == 0U) || (t1 <= t0)) {
            PRINT_ERR("anninfo: invalid time range [%s] "
                      "(expected MM:SS,MM:SS)", T_arg);
            return;
        }
        s0 = (u32)((t0 * (f64)rec_fs) + 0.5);
        s1 = (u32)((t1 * (f64)rec_fs) + 0.5);
        if (s0 >= s1) {
            PRINT_ERR("anninfo: time window resolves to 0 samples");
            return;
        }
    }

    if ((s1 > 0U) && (rec_nsamp > 0U) && (s1 > rec_nsamp)) {
        PRINT_ERR("anninfo: bounds [%" PRIu32 "..%" PRIu32 "] exceed record "
                  "length (%" PRIu32 " samples)",
                  s0, s1, rec_nsamp);
        return;
    }

    for (u8 a = 0U; a < ann_cnt; a++) {
        u8 item_cnt = 0U;
        wfdb_err_t a_err = wfdb_inspect_annotator(dir_buf,
                                                  cmd_rec_anns[a].fname,
                                                  s0,
                                                  s1,
                                                  &cmd_ann_sum,
                                                  cmd_ann_items,
                                                  num_preview,
                                                  &item_cnt);
        if (a_err != WFDB_OK) {
            PRINT_ERR("anninfo: [%s] %s",
                      cmd_rec_anns[a].fname,
                      wfdb_err_str(a_err));
            return;
        }

        if (a > 0U) {
            printf("\r\n");
        }
        cmd_print_one_anninfo(cmd_rec_anns[a].fname,
                              cmd_rec_anns[a].desc,
                              rec_fs,
                              s0,
                              s1,
                              &cmd_ann_sum,
                              cmd_ann_items,
                              item_cnt);
    }
}

////////////////////////////////////////////////////////////////////////////////
// PUBLIC FUNCTIONS
////////////////////////////////////////////////////////////////////////////////

/**
 * @brief Returns the current working directory string when the SD card is
 *        mounted (e.g., "0:" or "0:/mitbih"), or "" when unmounted.
 * @return Null-terminated current working directory string.
 */
const char *cmd_get_cwd(void) {
    sd_card_t *p_sd = sd_get_by_num(0U);
    if ((p_sd == NULL) || (!p_sd->mounted)) {
        cmd_cwd[0] = '\0';
        return "";
    }

    if (cmd_cwd[0] == '\0') {
        cmd_set_cwd(p_sd->pcName);
    }

    return cmd_cwd;
}

/**
 * @brief Services asynchronous background fault notifications (such as a
 *        mid-playback microSD read failure), printing diagnostics and
 *        restoring the live CLI prompt and input buffer.
 */
void cmd_service_async_events(void) {
    if (patchbay_consume_sd_fault() == 0U) {
        return;
    }

    sd_card_t *p_sd = sd_get_by_num(0U);
    if ((p_sd != NULL) && p_sd->mounted) {
        (void)f_unmount(p_sd->pcName);
        p_sd->mounted = false;
        p_sd->m_Status |= STA_NOINIT;
    }
    cmd_set_cwd(NULL);
    wfdb_clear_ann_cache(&cmd_ann_cache);
    cli_set_prompt_prefix("");

    if (stdio_usb_connected()) {
        printf("%s", TERM_CLRL);
        PRINT_ERR("MicroSD card read error [0:]. Playback halted.");
        PRINT_ERR("If you ejected the card, please use 'unmount' before "
                  "ejecting the microSD card in the future!");
        cli_redraw_prompt_and_buf();
    }
}

/**
 * @brief Checks whether a submitted command line may be stored in history.
 * @param line Raw null-terminated input command string.
 * @return 1U if allowed in history, 0U if suppressed (`no_history` command).
 */
u8 cmd_should_save_history(const char *line) {
    char name_buf[CMD_LINE_BUF_SIZE] = {0};
    u8 idx = 0U;
    u8 tok_len = 0U;

    if (line == NULL) {
        return 0U;
    }

    while ((idx < (CMD_LINE_BUF_SIZE - 1U)) &&
           ((line[idx] == ' ') || (line[idx] == '\t'))) {
        idx++;
    }

    while ((idx < (CMD_LINE_BUF_SIZE - 1U)) &&
           (line[idx] != '\0') &&
           (line[idx] != ' ') &&
           (line[idx] != '\t')) {
        name_buf[tok_len] = line[idx];
        tok_len++;
        idx++;
    }
    name_buf[tok_len] = '\0';

    if (tok_len == 0U) {
        return 0U;
    }

    for (u16 i = 0U; cmd_table[i].name != NULL; i++) {
        if (strcmp(cmd_table[i].name, name_buf) == 0) {
            return (cmd_table[i].no_history == 0U) ? 1U : 0U;
        }
    }

    return 1U;
}

/**
 * @brief Parses and executes a null-terminated command line string.
 * @param line Raw null-terminated command string submitted by the CLI.
 */
void cmd_process(const char *line) {
    char work_buf[CMD_LINE_BUF_SIZE] = {0};
    char *argv[CMD_MAX_ARGS + 1U] = {NULL};
    u8 len = 0U;

    if (line == NULL) {
        return;
    }

    while ((len < CMD_LINE_BUF_SIZE) && (line[len] != '\0')) {
        len++;
    }

    if (len >= CMD_LINE_BUF_SIZE) {
        PRINT_ERR("Command exceeds maximum length (%u)",
                  (u16)(CMD_LINE_BUF_SIZE - 1U));
        fflush(stdout);
        return;
    }

    memcpy(work_buf, line, len);
    work_buf[len] = '\0';

    u8 argc = cmd_tokenize(work_buf, argv, CMD_MAX_ARGS);
    if ((argc == 0U) || (argv[0] == NULL)) {
        return;
    }

    for (u16 i = 0U; cmd_table[i].name != NULL; i++) {
        if (strcmp(cmd_table[i].name, argv[0]) == 0) {
            if (cmd_table[i].handler != NULL) {
                cmd_table[i].handler(argc, argv);
            }
            fflush(stdout);
            return;
        }
    }

    PRINT_ERR("Unrecognized command: [%s]", argv[0]);
    fflush(stdout);
}
