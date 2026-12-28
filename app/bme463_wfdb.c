/**
 * @file bme463_wfdb.c
 * @brief PhysioNet WFDB header parser, sample decoder, and ANNOTATORS helpers.
 *
 * @par Traceability
 * - **User Needs:** UN-01, UN-02
 * - **SRS:** SRS-SIG-01, SRS-SIG-05, SRS-SIG-06, SRS-SIG-07, SRS-SAF-01,
 *            SRS-SAF-03
 * - **Architecture:** ARCH-05
 */

////////////////////////////////////////////////////////////////////////////////
// INCLUDES
////////////////////////////////////////////////////////////////////////////////

#include "bme463_wfdb.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "bme463_hw.h"
#include "ff.h"

////////////////////////////////////////////////////////////////////////////////
// MACROS
////////////////////////////////////////////////////////////////////////////////

/* Default WFDB header field values per HEADER(5). */
#define WFDB_DEFAULT_FS      250.0f
#define WFDB_MAX_FS          10000.0f
#define WFDB_DEFAULT_GAIN    200.0f
#define WFDB_DEFAULT_ADC_RES 12U

/* Maximum lines scanned in an ANNOTATORS or .hea file for safety. */
#define WFDB_MAX_FILE_LINES  256U

/* Chunk buffer size for binary sample/annotation file reading. */
#define WFDB_IO_BUF_SIZE     128U

/* Deterministic loop caps for binary annotation stream decoding. */
#define WFDB_MAX_ANN_EVENTS  262144UL
#define WFDB_MAX_SKIP_CHAIN  64U
#define WFDB_MAX_MODIFIERS   16U
#define WFDB_MAX_COALESCE    64U
#define WFDB_WDT_EVENT_STEP  4096UL

/* Special WFDB binary annotation escape codes (annot(5)). */
#define WFDB_AC_NOTQRS       0U
#define WFDB_AC_NOTE         22U
#define WFDB_AC_RHYTHM       28U
#define WFDB_AC_SKIP         59U
#define WFDB_AC_NUM          60U
#define WFDB_AC_SUB          61U
#define WFDB_AC_CHN          62U
#define WFDB_AC_AUX          63U

////////////////////////////////////////////////////////////////////////////////
// TYPES
////////////////////////////////////////////////////////////////////////////////

/* Single-record lookup memo to avoid re-parsing <stem>.hea for sibling files
 * (e.g., 100.atr, 100.dat, 100.xws) during a single directory listing. */
typedef struct {
    char dir_path[WFDB_PATH_SIZE];
    char stem[WFDB_MAX_NAME_SIZE];
    char data_fname[WFDB_MAX_NAME_SIZE];
    u8   playable;
    u8   valid;
} wfdb_last_rec_t;

/* Buffered binary reader state for WFDB signal sample decoding. */
typedef struct {
    u8  buf[WFDB_IO_BUF_SIZE];
    u16 pos;
    u16 len;
    u8  pack_count;
    i32 pack_data;
    i32 pack_datb;
    i32 accum[WFDB_MAX_NSIG];
    u8  eof_hit;
    u8  io_err;
} wfdb_stream_t;

/* Extension-driven interpretation role for specialized databases. */
typedef enum {
    WFDB_ANN_ROLE_STD = 0,
    WFDB_ANN_ROLE_PWAVE,  /* but-pdb .pwave (P-waves stored as code 1) */
    WFDB_ANN_ROLE_BREATH, /* bidmc .breath  (breaths stored as NOTE)   */
    WFDB_ANN_ROLE_SLEEP   /* slpdb .st      (30-s sleep/apnea epochs)  */
} wfdb_ann_role_t;

/* Buffered word/byte reader with exact file-offset tracking for O(1) seek. */
typedef struct {
    u8      buf[WFDB_IO_BUF_SIZE];
    u16     pos;
    u16     len;
    FSIZE_t buf_ofs;
    u8      eof_hit;
    u8      io_err;
} wfdb_ann_io_t;

/* Stateful binary WFDB annotation event decoder. */
typedef struct {
    wfdb_ann_io_t io;
    i64           cur_t;
    u8            sticky_chan;
    u8            sticky_num;
    u8            saw_chn;
} wfdb_ann_dec_t;

/* Single decoded binary WFDB annotation event plus pre-event cursor. */
typedef struct {
    FSIZE_t pre_ofs;
    i64     pre_t;
    u8      pre_chan;
    u8      pre_num;
    u32     sample;
    u8      code;
    u8      chan;
    u8      num;
    u8      subtyp;
    char    aux[WFDB_ANN_AUX_SIZE];
} wfdb_ann_ev_t;

/* O(1) loop-rewind checkpoint captured at start_samp during wfdb_bg_open. */
typedef struct {
    FSIZE_t file_ofs;
    i64     cur_t;
    u8      sticky_chan;
    u8      sticky_num;
    u32     state_mask[WFDB_MAX_NSIG];
} wfdb_ann_ckpt_t;

/* One active background annotator stream merged during playback. */
typedef struct {
    FIL             fil;
    wfdb_ann_dec_t  dec;
    wfdb_ann_ev_t   next_ev;
    wfdb_ann_ckpt_t ckpt;
    u32             state_mask[WFDB_MAX_NSIG];
    wfdb_ann_role_t role;
    u8              has_explicit_chn;
    u8              has_next_ev;
    u8              is_open;
} wfdb_bg_ann_t;

////////////////////////////////////////////////////////////////////////////////
// STATIC VARIABLES
////////////////////////////////////////////////////////////////////////////////

/* Dedicated FatFs objects so WFDB checks never clobber active DIR scans. */
static FIL     wfdb_fil;
static FILINFO wfdb_fno;

/* Memoized result of the most recently checked record stem. */
static wfdb_last_rec_t wfdb_last_rec = {0};

/* Dedicated background playback file and stream state (isolated from CLI). */
static FIL           wfdb_bg_fil;
static wfdb_stream_t wfdb_bg_st;
static u8            wfdb_bg_is_open = 0U;
static u32           wfdb_bg_start_samp = 0U;
static u32           wfdb_bg_end_samp = 0U;
static u32           wfdb_bg_cur_samp = 0U;
static FSIZE_t       wfdb_bg_seek_byte = 0U;
static u8            wfdb_bg_seek_rem = 0U;
static i32           wfdb_bg_start_accum[WFDB_MAX_NSIG] = {0};

/* Up to WFDB_MAX_BG_ANNS simultaneous background annotator streams. */
static wfdb_bg_ann_t  wfdb_bg_anns[WFDB_MAX_BG_ANNS];
static u8             wfdb_bg_ann_cnt = 0U;
static wfdb_rec_ann_t wfdb_bg_ann_list[WFDB_MAX_ANN_EXTS];

/* Static foreground decoder objects for anninfo to keep stack tiny. */
static FIL            wfdb_fg_ann_fil;
static wfdb_ann_dec_t wfdb_fg_ann_dec;
static wfdb_ann_ev_t  wfdb_fg_ann_ev;

////////////////////////////////////////////////////////////////////////////////
// STATIC FUNCTIONS
////////////////////////////////////////////////////////////////////////////////

/**
 * @brief Converts an ASCII uppercase character to lowercase.
 * @param c Input character.
 * @return Lowercase character.
 */
static char wfdb_tolower(char c) {
    if ((c >= 'A') && (c <= 'Z')) {
        return (char)(c + ('a' - 'A'));
    }
    return c;
}

/**
 * @brief Case-insensitive equality check for null-terminated ASCII strings.
 * @param a First string.
 * @param b Second string.
 * @return 1U if equal (ignoring ASCII case), 0U otherwise.
 */
static u8 wfdb_str_eq_ci(const char *a, const char *b) {
    if ((a == NULL) || (b == NULL)) {
        return 0U;
    }

    size_t i = 0U;
    while ((a[i] != '\0') && (b[i] != '\0')) {
        if (wfdb_tolower(a[i]) != wfdb_tolower(b[i])) {
            return 0U;
        }
        i++;
    }

    return ((a[i] == '\0') && (b[i] == '\0')) ? 1U : 0U;
}

/**
 * @brief Strips trailing spaces and tabs from a mutable string in place.
 * @param str Null-terminated string to trim.
 */
static void wfdb_rtrim(char *str) {
    if (str == NULL) {
        return;
    }

    size_t len = strlen(str);
    while ((len > 0U) &&
           ((str[len - 1U] == ' ') || (str[len - 1U] == '\t'))) {
        len--;
        str[len] = '\0';
    }
}

/**
 * @brief Builds "<dir>/<name>" safely into out_path (handling root "0:").
 * @param dir_path Canonical directory ("0:" or "0:/sub").
 * @param fname    File name within dir_path.
 * @param out_path Output buffer of size WFDB_PATH_SIZE.
 * @return 1U if path fits in out_path, 0U on overflow or invalid input.
 */
static u8 wfdb_join_path(const char *dir_path,
                         const char *fname,
                         char *out_path) {
    if ((dir_path == NULL) || (fname == NULL) || (out_path == NULL)) {
        return 0U;
    }

    size_t dlen = strlen(dir_path);
    size_t flen = strlen(fname);
    if ((dlen == 0U) || (flen == 0U) ||
        ((dlen + 1U + flen) >= WFDB_PATH_SIZE)) {
        return 0U;
    }

    memcpy(out_path, dir_path, dlen);
    out_path[dlen] = '/';
    memcpy(&out_path[dlen + 1U], fname, flen + 1U);
    return 1U;
}

/**
 * @brief Locates an ANNOTATORS file starting at dir_path and walking up to
 *        "0:". Writes the full path to out_path if found.
 * @param dir_path Starting canonical directory ("0:" or "0:/dir").
 * @param out_path Output buffer of size WFDB_PATH_SIZE.
 * @return 1U if an ANNOTATORS file exists, 0U otherwise.
 */
static u8 wfdb_find_annotators_path(const char *dir_path, char *out_path) {
    if ((dir_path == NULL) || (out_path == NULL)) {
        return 0U;
    }

    static char search_dir[WFDB_PATH_SIZE];
    memset(search_dir, 0, sizeof(search_dir));
    strncpy(search_dir, dir_path, WFDB_PATH_SIZE - 1U);

    while (true) {
        if (wfdb_join_path(search_dir, "ANNOTATORS", out_path) != 0U) {
            if ((f_stat(out_path, &wfdb_fno) == FR_OK) &&
                ((wfdb_fno.fattrib & AM_DIR) == 0U)) {
                return 1U;
            }
        }

        size_t slen = strlen(search_dir);
        if (slen <= 2U) {
            break;
        }

        char *slash = strrchr(search_dir, '/');
        if (slash == NULL) {
            break;
        }
        *slash = '\0';
    }

    return 0U;
}

/**
 * @brief Reads one LF/CRLF-delimited line from an open FatFs file.
 * @param fp       Open FatFs file handle.
 * @param buf      Destination line buffer.
 * @param buf_size Capacity of buf in bytes (>= 2).
 * @return 1U if at least one byte was read before EOF, 0U on EOF or error.
 */
static u8 wfdb_read_line(FIL *fp, char *buf, u16 buf_size) {
    if ((fp == NULL) || (buf == NULL) || (buf_size < 2U)) {
        return 0U;
    }

    u16 idx = 0U;
    u8 got_any = 0U;

    while (true) {
        char ch = '\0';
        UINT br = 0U;
        FRESULT fr = f_read(fp, &ch, 1U, &br);
        if ((fr != FR_OK) || (br == 0U)) {
            break;
        }

        got_any = 1U;
        if (ch == '\n') {
            break;
        }

        if ((ch != '\r') && (idx < (buf_size - 1U))) {
            buf[idx] = ch;
            idx++;
        }
    }

    buf[idx] = '\0';
    return got_any;
}

/**
 * @brief Reads the next non-empty, non-'#' comment line from an open file.
 * @param fp       Open FatFs file handle.
 * @param buf      Destination line buffer.
 * @param buf_size Capacity of buf in bytes.
 * @return Pointer to first non-whitespace character, or NULL on EOF.
 */
static char *wfdb_next_content_line(FIL *fp, char *buf, u16 buf_size) {
    for (u16 line_num = 0U; line_num < WFDB_MAX_FILE_LINES; line_num++) {
        if (wfdb_read_line(fp, buf, buf_size) == 0U) {
            return NULL;
        }

        char *p = buf;
        while ((*p == ' ') || (*p == '\t')) {
            p++;
        }

        if ((*p != '\0') && (*p != '#')) {
            return p;
        }
    }

    return NULL;
}

/**
 * @brief Extracts the next whitespace-delimited token in-place (reentrant).
 * @param cursor Pointer to mutable cursor pointer.
 * @return Pointer to null-terminated token, or NULL if none remain.
 */
static char *wfdb_next_token(char **cursor) {
    if ((cursor == NULL) || (*cursor == NULL)) {
        return NULL;
    }

    char *p = *cursor;
    while ((*p == ' ') || (*p == '\t')) {
        p++;
    }

    if (*p == '\0') {
        *cursor = p;
        return NULL;
    }

    char *start = p;
    while ((*p != '\0') && (*p != ' ') && (*p != '\t')) {
        p++;
    }

    if (*p != '\0') {
        *p = '\0';
        p++;
    }

    *cursor = p;
    return start;
}

/**
 * @brief Parses a base-10 unsigned 32-bit integer from *cursor.
 * @param cursor  Pointer to character pointer; advanced past parsed digits.
 * @param out_val Output parsed u32 value.
 * @return 1U if at least one digit was parsed without overflow, 0U otherwise.
 */
static u8 wfdb_parse_u32_prefix(const char **cursor, u32 *out_val) {
    if ((cursor == NULL) || (*cursor == NULL) || (out_val == NULL)) {
        return 0U;
    }

    const char *p = *cursor;
    if ((*p < '0') || (*p > '9')) {
        return 0U;
    }

    u32 val = 0U;
    while ((*p >= '0') && (*p <= '9')) {
        u32 digit = (u32)(*p - '0');
        if (val > ((0xFFFFFFFFUL - digit) / 10UL)) {
            return 0U;
        }
        val = (val * 10UL) + digit;
        p++;
    }

    *cursor = p;
    *out_val = val;
    return 1U;
}

/**
 * @brief Parses a WFDB signal format token "<fmt>[x<spf>][:<skew>][+<ofs>]".
 * @param tok        Null-terminated format token (e.g., "212" or "16+24").
 * @param out_fmt    Output format code.
 * @param out_spf    Output samples per frame (default 1).
 * @param out_skew   Output skew in samples (default 0).
 * @param out_offset Output preamble byte offset (default 0).
 * @return 1U if well-formed, 0U on syntax error.
 */
static u8 wfdb_parse_fmt_token(const char *tok,
                               u16 *out_fmt,
                               u16 *out_spf,
                               u16 *out_skew,
                               u32 *out_offset) {
    if ((tok == NULL) || (out_fmt == NULL) || (out_spf == NULL) ||
        (out_skew == NULL) || (out_offset == NULL)) {
        return 0U;
    }

    const char *cur = tok;
    u32 val = 0U;
    if ((wfdb_parse_u32_prefix(&cur, &val) == 0U) || (val > 0xFFFFUL)) {
        return 0U;
    }

    u16 fmt = (u16)val;
    u16 spf = 1U;
    u16 skew = 0U;
    u32 offset = 0U;

    while (*cur != '\0') {
        char mod = *cur;
        cur++;
        if (wfdb_parse_u32_prefix(&cur, &val) == 0U) {
            return 0U;
        }

        if (mod == 'x') {
            if ((val == 0U) || (val > 0xFFFFUL)) {
                return 0U;
            }
            spf = (u16)val;
        } else if (mod == ':') {
            if (val > 0xFFFFUL) {
                return 0U;
            }
            skew = (u16)val;
        } else if (mod == '+') {
            offset = val;
        } else {
            return 0U;
        }
    }

    *out_fmt = fmt;
    *out_spf = spf;
    *out_skew = skew;
    *out_offset = offset;
    return 1U;
}

/**
 * @brief Parses optional calibration/description tokens on a signal line.
 * @param cursor   Mutable cursor positioned after the format token.
 * @param fmt      Signal format code (for default ADC resolution).
 * @param sig_info Destination signal metadata struct.
 */
static void wfdb_parse_sig_optional(char **cursor,
                                    u16 fmt,
                                    wfdb_sig_info_t *sig_info) {
    if (sig_info == NULL) {
        return;
    }

    memset(sig_info, 0, sizeof(*sig_info));
    sig_info->gain = WFDB_DEFAULT_GAIN;
    u8 fmt_bits = wfdb_fmt_bit_width(fmt);
    sig_info->adc_res = (fmt_bits != 0U) ? fmt_bits : WFDB_DEFAULT_ADC_RES;

    /* Token 3: gain[(baseline)][/units] */
    char *tok = wfdb_next_token(cursor);
    if (tok == NULL) {
        return;
    }

    char *endp = NULL;
    f32 parsed_gain = strtof(tok, &endp);
    if ((endp != tok) && (parsed_gain > 0.0f)) {
        sig_info->gain = parsed_gain;
    }

    const char *lparen = strchr(tok, '(');
    if (lparen != NULL) {
        sig_info->baseline = (i32)strtol(lparen + 1, NULL, 10);
    }

    /* Token 4: ADC resolution */
    tok = wfdb_next_token(cursor);
    if (tok == NULL) {
        return;
    }
    i32 res = (i32)strtol(tok, NULL, 10);
    if ((res > 0) && (res <= 32)) {
        sig_info->adc_res = (u8)res;
    }

    /* Token 5: ADC zero */
    tok = wfdb_next_token(cursor);
    if (tok == NULL) {
        return;
    }
    sig_info->adc_zero = (i32)strtol(tok, NULL, 10);
    if (lparen == NULL) {
        sig_info->baseline = sig_info->adc_zero;
    }

    /* Token 6: initial value */
    tok = wfdb_next_token(cursor);
    if (tok == NULL) {
        sig_info->init_val = sig_info->adc_zero;
        return;
    }
    sig_info->init_val = (i32)strtol(tok, NULL, 10);

    /* Token 7: checksum (skip) */
    if (wfdb_next_token(cursor) == NULL) {
        return;
    }

    /* Token 8: block size (skip) */
    if (wfdb_next_token(cursor) == NULL) {
        return;
    }

    /* Remainder of line: signal description (may contain spaces). */
    char *desc = *cursor;
    while ((*desc == ' ') || (*desc == '\t')) {
        desc++;
    }
    strncpy(sig_info->desc, desc, WFDB_MAX_DESC_SIZE - 1U);
    sig_info->desc[WFDB_MAX_DESC_SIZE - 1U] = '\0';
    wfdb_rtrim(sig_info->desc);
}

/**
 * @brief Estimates frame count from data file byte size when nsamp == 0.
 * @param fsize       Data file size in bytes from f_stat().
 * @param byte_offset Preamble offset in bytes.
 * @param fmt         WFDB signal format code.
 * @param nsig        Number of interleaved signals (>= 1).
 * @return Estimated sample frames per signal.
 */
static u32 wfdb_estimate_nsamp(FSIZE_t fsize,
                               u32 byte_offset,
                               u16 fmt,
                               u8 nsig) {
    if ((nsig == 0U) || (fsize <= (FSIZE_t)byte_offset)) {
        return 0U;
    }

    u64 payload = (u64)(fsize - (FSIZE_t)byte_offset);
    u64 total_samps = 0ULL;

    switch (fmt) {
        case 8U:
        case 80U:
            total_samps = payload;
            break;
        case 16U:
        case 61U:
        case 160U:
            total_samps = payload / 2ULL;
            break;
        case 212U:
            total_samps = (payload * 2ULL) / 3ULL;
            break;
        case 310U:
        case 311U:
            total_samps = (payload * 3ULL) / 4ULL;
            break;
        default:
            return 0U;
    }

    u64 frames = total_samps / (u64)nsig;
    if (frames > 0xFFFFFFFFULL) {
        return 0xFFFFFFFFUL;
    }
    return (u32)frames;
}

/**
 * @brief Parses an open .hea file and checks single-file playability rules.
 * @param fp       Open FatFs file handle positioned at byte 0.
 * @param out_info Destination record info struct.
 * @return WFDB_OK if valid, or specific wfdb_err_t error code.
 */
static wfdb_err_t wfdb_parse_open_header(FIL *fp, wfdb_rec_info_t *out_info) {
    if ((fp == NULL) || (out_info == NULL)) {
        return WFDB_ERR_BAD_HEADER;
    }

    memset(out_info, 0, sizeof(*out_info));
    out_info->fs = WFDB_DEFAULT_FS;

    static char line[WFDB_LINE_SIZE];
    memset(line, 0, sizeof(line));
    char *cursor = wfdb_next_content_line(fp, line, sizeof(line));
    if (cursor == NULL) {
        return WFDB_ERR_BAD_HEADER;
    }

    /* Record line token 1: record_name (reject multi-segment "name/nseg"). */
    char *rec_tok = wfdb_next_token(&cursor);
    if ((rec_tok == NULL) || (strlen(rec_tok) >= WFDB_MAX_NAME_SIZE)) {
        return WFDB_ERR_BAD_HEADER;
    }
    if (strchr(rec_tok, '/') != NULL) {
        return WFDB_ERR_MULTI_SEG;
    }
    strncpy(out_info->rec_name, rec_tok, WFDB_MAX_NAME_SIZE - 1U);

    /* Record line token 2: number of signals (1 .. WFDB_MAX_NSIG). */
    char *nsig_tok = wfdb_next_token(&cursor);
    if (nsig_tok == NULL) {
        return WFDB_ERR_BAD_HEADER;
    }
    const char *nsig_cur = nsig_tok;
    u32 nsig_val = 0U;
    if ((wfdb_parse_u32_prefix(&nsig_cur, &nsig_val) == 0U) ||
        (*nsig_cur != '\0') ||
        (nsig_val < 1U)) {
        return WFDB_ERR_BAD_HEADER;
    }
    if (nsig_val > WFDB_MAX_NSIG) {
        return WFDB_ERR_TOO_MANY_SIGS;
    }
    out_info->nsig = (u8)nsig_val;

    /* Record line token 3 (optional): sampling frequency[/counter_freq]. */
    char *fs_tok = wfdb_next_token(&cursor);
    if (fs_tok != NULL) {
        char *endp = NULL;
        f32 fs = strtof(fs_tok, &endp);
        if ((endp == fs_tok) ||
            ((*endp != '\0') && (*endp != '/')) ||
            (fs <= 0.0f) ||
            (fs > WFDB_MAX_FS)) {
            return WFDB_ERR_BAD_HEADER;
        }
        out_info->fs = fs;

        /* Record line token 4 (optional): number of samples per signal. */
        char *nsamp_tok = wfdb_next_token(&cursor);
        if (nsamp_tok != NULL) {
            const char *nsamp_cur = nsamp_tok;
            u32 nsamp_val = 0U;
            if ((wfdb_parse_u32_prefix(&nsamp_cur, &nsamp_val) != 0U) &&
                (*nsamp_cur == '\0')) {
                out_info->nsamp = nsamp_val;
            }
        }
    }

    /* Parse each signal specification line. */
    for (u8 s = 0U; s < out_info->nsig; s++) {
        cursor = wfdb_next_content_line(fp, line, sizeof(line));
        if (cursor == NULL) {
            return WFDB_ERR_BAD_HEADER;
        }

        char *fname_tok = wfdb_next_token(&cursor);
        if ((fname_tok == NULL) ||
            (strcmp(fname_tok, "-") == 0) ||
            (strlen(fname_tok) >= WFDB_MAX_NAME_SIZE)) {
            return WFDB_ERR_BAD_FMT;
        }

        if (s == 0U) {
            strncpy(out_info->data_fname, fname_tok, WFDB_MAX_NAME_SIZE - 1U);
        } else if (wfdb_str_eq_ci(fname_tok, out_info->data_fname) == 0U) {
            return WFDB_ERR_BAD_FMT;
        }

        char *fmt_tok = wfdb_next_token(&cursor);
        u16 fmt = 0U;
        u16 spf = 1U;
        u16 skew = 0U;
        u32 offset = 0U;
        if (wfdb_parse_fmt_token(fmt_tok, &fmt, &spf, &skew, &offset) == 0U) {
            return WFDB_ERR_BAD_HEADER;
        }

        if ((wfdb_fmt_bit_width(fmt) == 0U) ||
            (spf != 1U) ||
            (skew != 0U)) {
            return WFDB_ERR_BAD_FMT;
        }

        if (s == 0U) {
            out_info->fmt = fmt;
            out_info->spf = spf;
            out_info->skew = skew;
            out_info->byte_offset = offset;
        } else if ((fmt != out_info->fmt) ||
                   (spf != out_info->spf) ||
                   (skew != out_info->skew) ||
                   (offset != out_info->byte_offset)) {
            return WFDB_ERR_BAD_FMT;
        }

        wfdb_parse_sig_optional(&cursor, fmt, &out_info->sigs[s]);
        if (out_info->sigs[s].desc[0] == '\0') {
            (void)snprintf(out_info->sigs[s].desc,
                           WFDB_MAX_DESC_SIZE,
                           "Sig%u",
                           (u16)(s + 1U));
        }
    }

    return WFDB_OK;
}

/**
 * @brief Loads and validates <dir_path>/<rec_stem>.hea and its data file.
 * @param dir_path Canonical directory path ("0:" or "0:/dir").
 * @param rec_stem Record stem without extension (e.g., "100").
 * @param out_info Destination record info struct.
 * @return WFDB_OK on success, or specific wfdb_err_t reason.
 */
static wfdb_err_t wfdb_load_by_stem(const char *dir_path,
                                    const char *rec_stem,
                                    wfdb_rec_info_t *out_info) {
    if ((dir_path == NULL) || (rec_stem == NULL) ||
        (rec_stem[0] == '\0') || (out_info == NULL)) {
        return WFDB_ERR_NOT_FOUND;
    }

    char hea_name[WFDB_MAX_NAME_SIZE] = {0};
    i32 written = (i32)snprintf(hea_name, sizeof(hea_name), "%s.hea",
                                rec_stem);
    if ((written <= 0) || ((size_t)written >= sizeof(hea_name))) {
        return WFDB_ERR_NOT_FOUND;
    }

    static char hea_path[WFDB_PATH_SIZE];
    if (wfdb_join_path(dir_path, hea_name, hea_path) == 0U) {
        return WFDB_ERR_NOT_FOUND;
    }

    FRESULT fr = f_open(&wfdb_fil, hea_path, FA_READ | FA_OPEN_EXISTING);
    if ((fr == FR_NO_FILE) || (fr == FR_NO_PATH)) {
        return WFDB_ERR_NOT_FOUND;
    }
    if (fr != FR_OK) {
        return WFDB_ERR_OPEN_HEA;
    }

    wfdb_err_t err = wfdb_parse_open_header(&wfdb_fil, out_info);
    (void)f_close(&wfdb_fil);

    if (err != WFDB_OK) {
        return err;
    }

    strncpy(out_info->rec_stem, rec_stem, WFDB_MAX_NAME_SIZE - 1U);
    out_info->rec_stem[WFDB_MAX_NAME_SIZE - 1U] = '\0';

    static char data_path[WFDB_PATH_SIZE];
    if (wfdb_join_path(dir_path, out_info->data_fname, data_path) == 0U) {
        return WFDB_ERR_NO_DATA_FILE;
    }

    if ((f_stat(data_path, &wfdb_fno) != FR_OK) ||
        ((wfdb_fno.fattrib & AM_DIR) != 0U)) {
        return WFDB_ERR_NO_DATA_FILE;
    }

    if (out_info->nsamp == 0U) {
        out_info->nsamp = wfdb_estimate_nsamp(wfdb_fno.fsize,
                                              out_info->byte_offset,
                                              out_info->fmt,
                                              out_info->nsig);
    }

    return WFDB_OK;
}

/**
 * @brief Appends an annotator extension to cache if valid and not a duplicate.
 * @param cache Destination annotator cache.
 * @param ext   Raw extension token from ANNOTATORS file.
 */
static void wfdb_add_ann_ext(wfdb_ann_cache_t *cache, const char *ext) {
    if ((cache == NULL) || (ext == NULL)) {
        return;
    }

    while (*ext == '.') {
        ext++;
    }

    size_t len = strlen(ext);
    if ((len == 0U) || (len >= WFDB_MAX_EXT_SIZE)) {
        return;
    }

    if (wfdb_str_eq_ci(ext, "hea") != 0U) {
        return;
    }

    for (u8 i = 0U; i < cache->count; i++) {
        if (wfdb_str_eq_ci(cache->exts[i], ext) != 0U) {
            return;
        }
    }

    if (cache->count < WFDB_MAX_ANN_EXTS) {
        memcpy(cache->exts[cache->count], ext, len + 1U);
        cache->count++;
    }
}

/**
 * @brief Reads one raw byte (0..255) from the buffered signal stream.
 * @param fp Open FatFs signal file handle.
 * @param st Buffered stream state.
 * @return Unsigned byte in [0, 255], or 0 on EOF/error (sets flags in st).
 */
static u8 wfdb_stream_u8(FIL *fp, wfdb_stream_t *st) {
    if ((st->eof_hit != 0U) || (st->io_err != 0U)) {
        return 0U;
    }

    if (st->pos >= st->len) {
        UINT br = 0U;
        FRESULT fr = f_read(fp, st->buf, WFDB_IO_BUF_SIZE, &br);
        if (fr != FR_OK) {
            st->io_err = 1U;
            return 0U;
        }
        if (br == 0U) {
            st->eof_hit = 1U;
            return 0U;
        }
        st->pos = 0U;
        st->len = (u16)br;
    }

    u8 val = st->buf[st->pos];
    st->pos++;
    return val;
}

/**
 * @brief Reads a signed 8-bit integer from the buffered stream.
 * @param fp Open FatFs signal file handle.
 * @param st Buffered decoder state.
 * @return Signed 8-bit delta widened to i32.
 */
static i32 wfdb_r8_signed(FIL *fp, wfdb_stream_t *st) {
    u8 b = wfdb_stream_u8(fp, st);
    return (i32)((i8)b);
}

/**
 * @brief Reads a 16-bit little-endian two's-complement sample.
 * @param fp Open FatFs signal file handle.
 * @param st Buffered decoder state.
 * @return Signed 16-bit sample widened to i32.
 */
static i32 wfdb_r16(FIL *fp, wfdb_stream_t *st) {
    u16 lo = (u16)wfdb_stream_u8(fp, st);
    u16 hi = (u16)wfdb_stream_u8(fp, st);
    u16 raw = (u16)((hi << 8U) | lo);
    return (i32)((i16)raw);
}

/**
 * @brief Reads a 16-bit big-endian (format 61) two's-complement sample.
 * @param fp Open FatFs signal file handle.
 * @param st Buffered decoder state.
 * @return Signed 16-bit sample widened to i32.
 */
static i32 wfdb_r61(FIL *fp, wfdb_stream_t *st) {
    u16 hi = (u16)wfdb_stream_u8(fp, st);
    u16 lo = (u16)wfdb_stream_u8(fp, st);
    u16 raw = (u16)((hi << 8U) | lo);
    return (i32)((i16)raw);
}

/**
 * @brief Reads one 12-bit packed sample (format 212: 2 samples in 3 bytes).
 * @param fp Open FatFs signal file handle.
 * @param st Buffered decoder state.
 * @return Sign-extended 12-bit sample widened to i32.
 */
static i32 wfdb_r212(FIL *fp, wfdb_stream_t *st) {
    u32 v = 0U;
    if (st->pack_count == 0U) {
        st->pack_count = 1U;
        st->pack_data = wfdb_r16(fp, st);
        v = (u32)st->pack_data & 0x0FFFUL;
    } else {
        st->pack_count = 0U;
        u32 hi = (((u32)st->pack_data) >> 4U) & 0x0F00UL;
        u32 lo = (u32)wfdb_stream_u8(fp, st);
        v = hi | lo;
    }

    if ((v & 0x0800UL) != 0UL) {
        v |= 0xFFFFF000UL;
    }
    return (i32)v;
}

/**
 * @brief Reads one 10-bit packed sample (format 310: 3 samples in 4 bytes).
 * @param fp Open FatFs signal file handle.
 * @param st Buffered decoder state.
 * @return Sign-extended 10-bit sample widened to i32.
 */
static i32 wfdb_r310(FIL *fp, wfdb_stream_t *st) {
    u32 v = 0U;
    if (st->pack_count == 0U) {
        st->pack_count = 1U;
        st->pack_data = wfdb_r16(fp, st);
        v = (((u32)st->pack_data) >> 1U) & 0x03FFUL;
    } else if (st->pack_count == 1U) {
        st->pack_count = 2U;
        st->pack_datb = wfdb_r16(fp, st);
        v = (((u32)st->pack_datb) >> 1U) & 0x03FFUL;
    } else {
        st->pack_count = 0U;
        u32 lo = (((u32)st->pack_data & 0xF800UL) >> 11U);
        u32 hi = (((u32)st->pack_datb & 0xF800UL) >> 6U);
        v = (hi | lo) & 0x03FFUL;
    }

    if ((v & 0x0200UL) != 0UL) {
        v |= 0xFFFFFC00UL;
    }
    return (i32)v;
}

/**
 * @brief Reads one 10-bit packed sample (format 311: 3 samples in 4 bytes).
 * @param fp Open FatFs signal file handle.
 * @param st Buffered decoder state.
 * @return Sign-extended 10-bit sample widened to i32.
 */
static i32 wfdb_r311(FIL *fp, wfdb_stream_t *st) {
    u32 v = 0U;
    if (st->pack_count == 0U) {
        st->pack_count = 1U;
        st->pack_data = wfdb_r16(fp, st);
        v = (u32)st->pack_data & 0x03FFUL;
    } else if (st->pack_count == 1U) {
        st->pack_count = 2U;
        st->pack_datb = (i32)wfdb_stream_u8(fp, st);
        u32 lo = (((u32)st->pack_data & 0xFC00UL) >> 10U);
        u32 hi = (((u32)st->pack_datb & 0x000FUL) << 6U);
        v = (hi | lo) & 0x03FFUL;
    } else {
        st->pack_count = 0U;
        u32 hi_byte = (u32)wfdb_stream_u8(fp, st);
        u32 merged = ((u32)st->pack_datb & 0xFFUL) | (hi_byte << 8U);
        v = (merged >> 4U) & 0x03FFUL;
    }

    if ((v & 0x0200UL) != 0UL) {
        v |= 0xFFFFFC00UL;
    }
    return (i32)v;
}

/**
 * @brief Decodes one full frame across all nsig signals.
 * @param fp        Open FatFs signal file handle.
 * @param info      Record header metadata.
 * @param st        Buffered decoder state.
 * @param out_frame Output array of size >= info->nsig.
 * @return 1U if complete frame was read, 0U on EOF or I/O error.
 */
static u8 wfdb_decode_frame(FIL *fp,
                            const wfdb_rec_info_t *info,
                            wfdb_stream_t *st,
                            i32 *out_frame) {
    for (u8 s = 0U; s < info->nsig; s++) {
        i32 val = 0;
        switch (info->fmt) {
            case 8U:
                st->accum[s] += wfdb_r8_signed(fp, st);
                val = st->accum[s];
                break;
            case 16U:
                val = wfdb_r16(fp, st);
                break;
            case 61U:
                val = wfdb_r61(fp, st);
                break;
            case 80U:
                val = (i32)wfdb_stream_u8(fp, st) - 128;
                break;
            case 160U: {
                u32 raw = (u32)((u16)wfdb_r16(fp, st));
                val = (i32)raw - 32768;
                break;
            }
            case 212U:
                val = wfdb_r212(fp, st);
                break;
            case 310U:
                val = wfdb_r310(fp, st);
                break;
            case 311U:
                val = wfdb_r311(fp, st);
                break;
            default:
                st->io_err = 1U;
                return 0U;
        }

        if ((st->eof_hit != 0U) || (st->io_err != 0U)) {
            return 0U;
        }
        out_frame[s] = val;
    }

    return 1U;
}

////////////////////////////////////////////////////////////////////////////////
// PUBLIC FUNCTIONS
////////////////////////////////////////////////////////////////////////////////

/**
 * @brief Returns a descriptive static string for a wfdb_err_t status code.
 * @param err WFDB error code.
 * @return Static null-terminated error description string.
 */
const char *wfdb_err_str(wfdb_err_t err) {
    switch (err) {
        case WFDB_OK:
            return "OK";
        case WFDB_ERR_NOT_FOUND:
            return "Record header (.hea) not found";
        case WFDB_ERR_OPEN_HEA:
            return "Could not open .hea file";
        case WFDB_ERR_TOO_MANY_SIGS:
            return "Unparseable record: exceeds maximum of 16 signals";
        case WFDB_ERR_MULTI_SEG:
            return "Unsupported multi-segment WFDB record";
        case WFDB_ERR_BAD_FMT:
            return "Unsupported WFDB format (must be <=16-bit single-file)";
        case WFDB_ERR_BAD_HEADER:
            return "Malformed or corrupt .hea header file";
        case WFDB_ERR_NO_DATA_FILE:
            return "Referenced signal data file not found";
        case WFDB_ERR_READ_DATA:
            return "Error reading signal data file";
        default:
            return "Unknown WFDB error";
    }
}

/**
 * @brief Returns the nominal bit resolution implied by a WFDB format code.
 * @param fmt WFDB format code (e.g., 212, 16, 80).
 * @return Nominal bit width (8, 10, 12, or 16), or 0U if unsupported.
 */
u8 wfdb_fmt_bit_width(u16 fmt) {
    switch (fmt) {
        case 8U:
        case 80U:
            return 8U;
        case 310U:
        case 311U:
            return 10U;
        case 212U:
            return 12U;
        case 16U:
        case 61U:
        case 160U:
            return 16U;
        default:
            return 0U;
    }
}

/**
 * @brief Clears and invalidates a cached ANNOTATORS extension list.
 * @param cache Pointer to cache struct to reset (ignored if NULL).
 */
void wfdb_clear_ann_cache(wfdb_ann_cache_t *cache) {
    memset(&wfdb_last_rec, 0, sizeof(wfdb_last_rec));
    if (cache != NULL) {
        memset(cache, 0, sizeof(*cache));
    }
}

/**
 * @brief Populates cache from "<dir_path>/ANNOTATORS" (or parent directory).
 * @param dir_path Normalized directory path (e.g., "0:/mitbih").
 * @param cache    Destination cache populated with annotator extensions.
 */
void wfdb_refresh_annotators(const char *dir_path, wfdb_ann_cache_t *cache) {
    /* Reset per-listing 1-record memo so disk state is always fresh. */
    memset(&wfdb_last_rec, 0, sizeof(wfdb_last_rec));

    if ((dir_path == NULL) || (cache == NULL)) {
        return;
    }

    if ((cache->valid != 0U) && (strcmp(cache->dir_path, dir_path) == 0)) {
        return;
    }

    memset(cache, 0, sizeof(*cache));
    strncpy(cache->dir_path, dir_path, WFDB_PATH_SIZE - 1U);
    cache->valid = 1U;

    static char ann_path[WFDB_PATH_SIZE];
    if (wfdb_find_annotators_path(dir_path, ann_path) == 0U) {
        return;
    }

    if (f_open(&wfdb_fil, ann_path, FA_READ | FA_OPEN_EXISTING) != FR_OK) {
        return;
    }

    static char line[WFDB_LINE_SIZE];
    char *cursor = NULL;
    while ((cursor = wfdb_next_content_line(
                &wfdb_fil, line, sizeof(line))) != NULL) {
        char *ext_tok = wfdb_next_token(&cursor);
        if (ext_tok != NULL) {
            wfdb_add_ann_ext(cache, ext_tok);
        }
    }
    (void)f_close(&wfdb_fil);
}

/**
 * @brief Extracts the record stem if fname ends with ".hea".
 * @param fname    Filename to inspect (e.g., "100.hea").
 * @param out_stem Destination buffer receiving stem without ".hea".
 * @param out_size Capacity of out_stem in bytes.
 * @return 1U if fname is a valid ".hea" name and stem fit, 0U otherwise.
 */
u8 wfdb_extract_hea_stem(const char *fname, char *out_stem, u8 out_size) {
    if ((fname == NULL) || (out_stem == NULL) || (out_size < 2U)) {
        return 0U;
    }

    const char *dot = strrchr(fname, '.');
    if ((dot == NULL) || (dot == fname)) {
        return 0U;
    }

    if (wfdb_str_eq_ci(dot + 1, "hea") == 0U) {
        return 0U;
    }

    size_t stem_len = (size_t)(dot - fname);
    if (stem_len >= (size_t)out_size) {
        return 0U;
    }

    memcpy(out_stem, fname, stem_len);
    out_stem[stem_len] = '\0';
    return 1U;
}

/**
 * @brief Resolves a record target (stem, "<stem>.hea", or "<stem>.<data_ext>")
 *        in dir_path, parses the header, and verifies the data file exists.
 * @param dir_path  Normalized directory containing the record.
 * @param leaf_name Record stem or filename ("100", "100.hea", or "100.dat").
 * @param out_info  Non-NULL struct populated with record and signal metadata.
 * @return WFDB_OK on success, or specific wfdb_err_t reason on failure.
 */
wfdb_err_t wfdb_load_record(const char *dir_path,
                            const char *leaf_name,
                            wfdb_rec_info_t *out_info) {
    if ((dir_path == NULL) || (leaf_name == NULL) ||
        (leaf_name[0] == '\0') || (out_info == NULL)) {
        return WFDB_ERR_NOT_FOUND;
    }

    /* Case 1: Explicit "<stem>.hea" filename. */
    char stem[WFDB_MAX_NAME_SIZE] = {0};
    if (wfdb_extract_hea_stem(leaf_name, stem, (u8)sizeof(stem)) != 0U) {
        return wfdb_load_by_stem(dir_path, stem, out_info);
    }

    /* Case 2: Bare record stem "<stem>" where "<stem>.hea" exists. */
    wfdb_err_t direct_err = wfdb_load_by_stem(dir_path, leaf_name, out_info);
    if (direct_err != WFDB_ERR_NOT_FOUND) {
        return direct_err;
    }

    /* Case 3: Data filename "<stem>.<ext>" (e.g., "100.dat" or "101.mat")
     * where "<stem>.hea" exists and explicitly points to leaf_name. */
    const char *dot = strrchr(leaf_name, '.');
    if ((dot == NULL) || (dot == leaf_name)) {
        return WFDB_ERR_NOT_FOUND;
    }

    size_t stem_len = (size_t)(dot - leaf_name);
    if (stem_len >= sizeof(stem)) {
        return WFDB_ERR_NOT_FOUND;
    }
    memcpy(stem, leaf_name, stem_len);
    stem[stem_len] = '\0';

    static wfdb_rec_info_t candidate;
    wfdb_err_t cand_err = wfdb_load_by_stem(dir_path, stem, &candidate);
    if (cand_err == WFDB_ERR_NOT_FOUND) {
        return WFDB_ERR_NOT_FOUND;
    }
    if (cand_err != WFDB_OK) {
        /* Only surface header errors if the user named the stem or if
         * data_fname matches; otherwise report not found for non-records. */
        if (wfdb_str_eq_ci(candidate.data_fname, leaf_name) != 0U) {
            return cand_err;
        }
        return WFDB_ERR_NOT_FOUND;
    }

    if (wfdb_str_eq_ci(candidate.data_fname, leaf_name) == 0U) {
        return WFDB_ERR_NOT_FOUND;
    }

    *out_info = candidate;
    return WFDB_OK;
}

/**
 * @brief Checks whether "<dir_path>/<rec_stem>.hea" is a playable record.
 * @param dir_path Normalized directory path containing the record.
 * @param rec_stem Record name without extension (e.g., "100").
 * @param out_info Optional output struct receiving parsed header metadata.
 * @return 1U if playable, 0U otherwise.
 */
u8 wfdb_check_record_playable(const char *dir_path,
                              const char *rec_stem,
                              wfdb_rec_info_t *out_info) {
    static wfdb_rec_info_t playable_scratch;
    wfdb_rec_info_t *dst = (out_info != NULL) ? out_info : &playable_scratch;
    if (wfdb_load_by_stem(dir_path, rec_stem, dst) != WFDB_OK) {
        return 0U;
    }
    return 1U;
}

/**
 * @brief Discovers existing annotator files for rec_stem using ANNOTATORS.
 * @param dir_path Normalized directory path containing the record.
 * @param rec_stem Record stem without extension (e.g., "100").
 * @param data_fn  Primary data filename (excluded from annotator matches).
 * @param out_anns Array populated with discovered annotators and descriptions.
 * @param max_anns Capacity of out_anns array.
 * @return Number of matching annotator files found on disk (0..max_anns).
 */
u8 wfdb_find_record_annotators(const char *dir_path,
                               const char *rec_stem,
                               const char *data_fn,
                               wfdb_rec_ann_t *out_anns,
                               u8 max_anns) {
    if ((dir_path == NULL) || (rec_stem == NULL) ||
        (out_anns == NULL) || (max_anns == 0U)) {
        return 0U;
    }

    char ann_path[WFDB_PATH_SIZE] = {0};
    if (wfdb_find_annotators_path(dir_path, ann_path) == 0U) {
        return 0U;
    }

    if (f_open(&wfdb_fil, ann_path, FA_READ | FA_OPEN_EXISTING) != FR_OK) {
        return 0U;
    }

    u8 found = 0U;
    char line[WFDB_LINE_SIZE] = {0};
    char *cursor = NULL;

    while ((found < max_anns) &&
           ((cursor = wfdb_next_content_line(
                 &wfdb_fil, line, sizeof(line))) != NULL)) {
        char *ext_tok = wfdb_next_token(&cursor);
        if (ext_tok == NULL) {
            continue;
        }

        while (*ext_tok == '.') {
            ext_tok++;
        }
        if ((*ext_tok == '\0') || (wfdb_str_eq_ci(ext_tok, "hea") != 0U)) {
            continue;
        }

        char cand_fname[WFDB_MAX_NAME_SIZE] = {0};
        i32 n = (i32)snprintf(cand_fname, sizeof(cand_fname), "%s.%s",
                              rec_stem, ext_tok);
        if ((n <= 0) || ((size_t)n >= sizeof(cand_fname))) {
            continue;
        }

        if ((data_fn != NULL) &&
            (wfdb_str_eq_ci(cand_fname, data_fn) != 0U)) {
            continue;
        }

        /* Skip duplicate extensions in ANNOTATORS. */
        u8 dup = 0U;
        for (u8 i = 0U; i < found; i++) {
            if (wfdb_str_eq_ci(out_anns[i].fname, cand_fname) != 0U) {
                dup = 1U;
                break;
            }
        }
        if (dup != 0U) {
            continue;
        }

        static char cand_path[WFDB_PATH_SIZE];
        if (wfdb_join_path(dir_path, cand_fname, cand_path) == 0U) {
            continue;
        }

        if ((f_stat(cand_path, &wfdb_fno) != FR_OK) ||
            ((wfdb_fno.fattrib & AM_DIR) != 0U)) {
            continue;
        }

        while ((*cursor == ' ') || (*cursor == '\t')) {
            cursor++;
        }

        memset(&out_anns[found], 0, sizeof(out_anns[found]));
        strncpy(out_anns[found].fname, cand_fname, WFDB_MAX_NAME_SIZE - 1U);
        if (*cursor != '\0') {
            strncpy(out_anns[found].desc, cursor, WFDB_ANN_DESC_SIZE - 1U);
            wfdb_rtrim(out_anns[found].desc);
        } else {
            strncpy(out_anns[found].desc,
                    "No description provided",
                    WFDB_ANN_DESC_SIZE - 1U);
        }
        found++;
    }

    (void)f_close(&wfdb_fil);
    return found;
}

/**
 * @brief Decodes up to num_frames raw sample frames from a loaded WFDB record.
 * @param dir_path    Normalized directory containing info->data_fname.
 * @param info        Validated record metadata from wfdb_load_record().
 * @param num_frames  Requested sample frame count (<= WFDB_MAX_PREVIEW_N).
 * @param out_samples 2D output array [num_frames][WFDB_MAX_NSIG].
 * @param out_read    Populated with the actual number of frames decoded.
 * @return WFDB_OK on success (including EOF truncation), or error code.
 */
wfdb_err_t wfdb_read_samples(const char *dir_path,
                             const wfdb_rec_info_t *info,
                             u8 num_frames,
                             i32 out_samples[][WFDB_MAX_NSIG],
                             u8 *out_read) {
    if (out_read != NULL) {
        *out_read = 0U;
    }

    if ((dir_path == NULL) || (info == NULL) || (out_read == NULL)) {
        return WFDB_ERR_READ_DATA;
    }

    if (num_frames == 0U) {
        return WFDB_OK;
    }

    if ((out_samples == NULL) || (num_frames > WFDB_MAX_PREVIEW_N)) {
        return WFDB_ERR_READ_DATA;
    }

    char data_path[WFDB_PATH_SIZE] = {0};
    if (wfdb_join_path(dir_path, info->data_fname, data_path) == 0U) {
        return WFDB_ERR_READ_DATA;
    }

    if (f_open(&wfdb_fil, data_path, FA_READ | FA_OPEN_EXISTING) != FR_OK) {
        return WFDB_ERR_READ_DATA;
    }

    if (info->byte_offset > 0U) {
        if (f_lseek(&wfdb_fil, (FSIZE_t)info->byte_offset) != FR_OK) {
            (void)f_close(&wfdb_fil);
            return WFDB_ERR_READ_DATA;
        }
    }

    static wfdb_stream_t stream;
    memset(&stream, 0, sizeof(stream));
    for (u8 s = 0U; s < info->nsig; s++) {
        stream.accum[s] = info->sigs[s].init_val;
    }

    u8 frames_limit = num_frames;
    if ((info->nsamp > 0U) && ((u32)frames_limit > info->nsamp)) {
        frames_limit = (u8)info->nsamp;
    }

    u8 count = 0U;
    while (count < frames_limit) {
        if (wfdb_decode_frame(&wfdb_fil, info, &stream,
                              out_samples[count]) == 0U) {
            break;
        }
        count++;
    }

    (void)f_close(&wfdb_fil);

    if (stream.io_err != 0U) {
        return WFDB_ERR_READ_DATA;
    }

    *out_read = count;
    return WFDB_OK;
}

/**
 * @brief Determines extension-specific annotation interpretation role.
 * @param ann_fname Annotator filename (e.g., "01.pwave", "bidmc01.breath").
 * @return Matching wfdb_ann_role_t enum value.
 */
static wfdb_ann_role_t wfdb_detect_ann_role(const char *ann_fname) {
    if (ann_fname == NULL) {
        return WFDB_ANN_ROLE_STD;
    }

    const char *dot = strrchr(ann_fname, '.');
    if ((dot == NULL) || (dot[1] == '\0')) {
        return WFDB_ANN_ROLE_STD;
    }

    const char *ext = dot + 1;
    if (wfdb_str_eq_ci(ext, "pwave") != 0U) {
        return WFDB_ANN_ROLE_PWAVE;
    }
    if (wfdb_str_eq_ci(ext, "breath") != 0U) {
        return WFDB_ANN_ROLE_BREATH;
    }
    if ((wfdb_str_eq_ci(ext, "st") != 0U) ||
        (wfdb_str_eq_ci(ext, "st-") != 0U)) {
        return WFDB_ANN_ROLE_SLEEP;
    }
    return WFDB_ANN_ROLE_STD;
}

/**
 * @brief Initializes a binary annotation decoder at file offset base_ofs.
 * @param dec      Annotation decoder state to clear and initialize.
 * @param base_ofs Starting byte offset within the annotation file.
 */
static void wfdb_ann_dec_init(wfdb_ann_dec_t *dec, FSIZE_t base_ofs) {
    if (dec == NULL) {
        return;
    }
    memset(dec, 0, sizeof(*dec));
    dec->io.buf_ofs = base_ofs;
}

/**
 * @brief Ensures at least min_bytes are buffered in io (up to 2 bytes).
 * @param fp        Open FatFs annotation file handle.
 * @param io        Buffered byte reader state.
 * @param min_bytes Minimum unread bytes required in io->buf.
 * @return 1U if at least min_bytes are available, 0U on EOF or I/O error.
 */
static u8 wfdb_ann_fill(FIL *fp, wfdb_ann_io_t *io, u16 min_bytes) {
    if ((fp == NULL) || (io == NULL) || (io->io_err != 0U)) {
        return 0U;
    }

    u16 avail = (u16)(io->len - io->pos);
    if (avail >= min_bytes) {
        return 1U;
    }
    if (io->eof_hit != 0U) {
        return 0U;
    }

    if ((avail > 0U) && (io->pos > 0U)) {
        memmove(io->buf, &io->buf[io->pos], avail);
    }
    io->buf_ofs += (FSIZE_t)io->pos;
    io->pos = 0U;
    io->len = avail;

    UINT br = 0U;
    UINT want = (UINT)(WFDB_IO_BUF_SIZE - io->len);
    FRESULT fr = f_read(fp, &io->buf[io->len], want, &br);
    if (fr != FR_OK) {
        io->io_err = 1U;
        return 0U;
    }
    if (br == 0U) {
        io->eof_hit = 1U;
    }
    io->len = (u16)(io->len + (u16)br);

    return (io->len >= min_bytes) ? 1U : 0U;
}

/**
 * @brief Peeks the next little-endian 16-bit word without advancing io->pos.
 * @param fp    Open FatFs annotation file handle.
 * @param io    Buffered byte reader state.
 * @param out_w Destination receiving the peeked 16-bit word.
 * @return 1U on success, 0U on EOF or I/O error.
 */
static u8 wfdb_ann_peek_u16(FIL *fp, wfdb_ann_io_t *io, u16 *out_w) {
    if ((out_w == NULL) || (wfdb_ann_fill(fp, io, 2U) == 0U)) {
        return 0U;
    }

    u16 lo = (u16)io->buf[io->pos];
    u16 hi = (u16)io->buf[io->pos + 1U];
    *out_w = (u16)(lo | (u16)(hi << 8U));
    return 1U;
}

/**
 * @brief Reads and consumes one little-endian 16-bit word from io.
 * @param fp    Open FatFs annotation file handle.
 * @param io    Buffered byte reader state.
 * @param out_w Destination receiving the 16-bit word.
 * @return 1U on success, 0U on EOF or I/O error.
 */
static u8 wfdb_ann_get_u16(FIL *fp, wfdb_ann_io_t *io, u16 *out_w) {
    if (wfdb_ann_peek_u16(fp, io, out_w) == 0U) {
        return 0U;
    }
    io->pos = (u16)(io->pos + 2U);
    return 1U;
}

/**
 * @brief Reads and consumes one raw byte from io.
 * @param fp    Open FatFs annotation file handle.
 * @param io    Buffered byte reader state.
 * @param out_b Destination receiving the read byte.
 * @return 1U on success, 0U on EOF or I/O error.
 */
static u8 wfdb_ann_get_u8(FIL *fp, wfdb_ann_io_t *io, u8 *out_b) {
    if ((out_b == NULL) || (wfdb_ann_fill(fp, io, 1U) == 0U)) {
        return 0U;
    }
    *out_b = io->buf[io->pos];
    io->pos++;
    return 1U;
}

/**
 * @brief Decodes the next physiological WFDB annotation event, coalescing
 *        SKIP offsets, trailing NUM/SUB/CHN/AUX modifiers, and skipping
 *        NOTQRS / internal "## " metadata preambles.
 * @param fp     Open FatFs annotation file handle.
 * @param dec    Annotation decoder state.
 * @param out_ev Populated decoded event on success.
 * @return 1U if an event was decoded, 0U on EOF or I/O error.
 */
static u8 wfdb_ann_read_event(FIL *fp,
                              wfdb_ann_dec_t *dec,
                              wfdb_ann_ev_t *out_ev) {
    if ((fp == NULL) || (dec == NULL) || (out_ev == NULL)) {
        return 0U;
    }

    FSIZE_t ev_start_ofs = dec->io.buf_ofs + (FSIZE_t)dec->io.pos;
    i64     ev_start_t   = dec->cur_t;
    u8      ev_start_chn = dec->sticky_chan;
    u8      ev_start_num = dec->sticky_num;
    i64     pending_skip = 0;
    u8      in_skip_seq  = 0U;

    for (u16 guard = 0U; guard < WFDB_MAX_SKIP_CHAIN; guard++) {
        if (in_skip_seq == 0U) {
            ev_start_ofs = dec->io.buf_ofs + (FSIZE_t)dec->io.pos;
            ev_start_t   = dec->cur_t;
            ev_start_chn = dec->sticky_chan;
            ev_start_num = dec->sticky_num;
        }

        u16 w = 0U;
        if (wfdb_ann_get_u16(fp, &dec->io, &w) == 0U) {
            return 0U;
        }

        u8  a     = (u8)((w >> 10U) & 0x3FU);
        u16 i_val = (u16)(w & 0x03FFU);

        if ((a == 0U) && (i_val == 0U)) {
            return 0U;
        }

        if (a == WFDB_AC_SKIP) {
            in_skip_seq = 1U;
            if (i_val == 0U) {
                u16 hi16 = 0U;
                u16 lo16 = 0U;
                if ((wfdb_ann_get_u16(fp, &dec->io, &hi16) == 0U) ||
                    (wfdb_ann_get_u16(fp, &dec->io, &lo16) == 0U)) {
                    return 0U;
                }
                u32 raw32 = ((u32)hi16 << 16U) | (u32)lo16;
                pending_skip += (i64)((i32)raw32);
            } else {
                pending_skip += (i64)i_val;
            }
            continue;
        }

        i64 new_t = dec->cur_t + pending_skip + (i64)i_val;
        pending_skip = 0;
        in_skip_seq  = 0U;
        if (new_t < 0) {
            new_t = 0;
        }
        dec->cur_t = new_t;

        u8 ev_chan = dec->sticky_chan;
        u8 ev_num  = dec->sticky_num;
        u8 ev_sub  = 0U;
        char aux_s[WFDB_ANN_AUX_SIZE];
        aux_s[0] = '\0';

        /* Consume any trailing NUM, SUB, CHN, AUX modifiers for this event. */
        for (u8 m = 0U; m < WFDB_MAX_MODIFIERS; m++) {
            u16 mw = 0U;
            if (wfdb_ann_peek_u16(fp, &dec->io, &mw) == 0U) {
                break;
            }
            u8  ma = (u8)((mw >> 10U) & 0x3FU);
            u16 mi = (u16)(mw & 0x03FFU);
            if (ma < WFDB_AC_NUM) {
                break;
            }
            (void)wfdb_ann_get_u16(fp, &dec->io, &mw);

            if (ma == WFDB_AC_NUM) {
                dec->sticky_num = (u8)mi;
                ev_num          = (u8)mi;
            } else if (ma == WFDB_AC_SUB) {
                ev_sub = (u8)mi;
            } else if (ma == WFDB_AC_CHN) {
                dec->sticky_chan = (u8)mi;
                dec->saw_chn     = 1U;
                ev_chan          = (u8)mi;
            } else if (ma == WFDB_AC_AUX) {
                u16 out_idx = 0U;
                for (u16 k = 0U; k < mi; k++) {
                    u8 ch_b = 0U;
                    if (wfdb_ann_get_u8(fp, &dec->io, &ch_b) == 0U) {
                        return 0U;
                    }
                    if ((ch_b >= 0x20U) && (ch_b <= 0x7EU) &&
                        (out_idx < (WFDB_ANN_AUX_SIZE - 1U))) {
                        aux_s[out_idx] = (char)ch_b;
                        out_idx++;
                    }
                }
                aux_s[out_idx] = '\0';
                wfdb_rtrim(aux_s);
                if ((mi & 1U) != 0U) {
                    u8 pad_b = 0U;
                    (void)wfdb_ann_get_u8(fp, &dec->io, &pad_b);
                }
            }
        }

        if ((a == WFDB_AC_NOTQRS) || (a > WFDB_MAX_ANN_CODE)) {
            continue;
        }
        if ((a == WFDB_AC_NOTE) &&
            (aux_s[0] == '#') && (aux_s[1] == '#')) {
            continue;
        }

        out_ev->pre_ofs  = ev_start_ofs;
        out_ev->pre_t    = ev_start_t;
        out_ev->pre_chan = ev_start_chn;
        out_ev->pre_num  = ev_start_num;
        out_ev->sample   = (dec->cur_t > 0xFFFFFFFFLL)
                           ? 0xFFFFFFFFUL : (u32)dec->cur_t;
        out_ev->code     = a;
        out_ev->chan     = ev_chan;
        out_ev->num      = ev_num;
        out_ev->subtyp   = ev_sub;
        memcpy(out_ev->aux, aux_s, sizeof(out_ev->aux));
        return 1U;
    }

    return 0U;
}

/**
 * @brief Updates sleep/apnea sustained flags from an slpdb .st NOTE AUX line.
 * @param aux      Null-terminated AUX note string (e.g., "2 OA").
 * @param io_state Persistent channel state bitmask updated in place.
 */
static void wfdb_apply_sleep_aux(const char *aux, u32 *io_state) {
    if ((aux == NULL) || (io_state == NULL)) {
        return;
    }

    *io_state &= ~ANN_SLEEP_GROUP_MASK;

    const char *p = aux;
    while ((*p == ' ') || (*p == '\t')) {
        p++;
    }
    if (*p == '\0') {
        return;
    }

    if ((*p == 'W') || (*p == 'w')) {
        *io_state |= ANN_STATE_WAKE;
    } else if ((*p >= '1') && (*p <= '4')) {
        *io_state |= ANN_STATE_NREM;
    } else if ((*p == 'R') || (*p == 'r')) {
        *io_state |= ANN_STATE_REM;
    }

    /* Check space-delimited epoch modifiers for apnea / hypopnea tokens. */
    while (*p != '\0') {
        while ((*p == ' ') || (*p == '\t')) {
            p++;
        }
        if (*p == '\0') {
            break;
        }
        char tok[8] = {0};
        u8 tlen = 0U;
        while ((*p != '\0') && (*p != ' ') && (*p != '\t')) {
            if (tlen < (sizeof(tok) - 1U)) {
                tok[tlen] = *p;
                tlen++;
            }
            p++;
        }
        tok[tlen] = '\0';

        if ((wfdb_str_eq_ci(tok, "H") != 0U) ||
            (wfdb_str_eq_ci(tok, "HA") != 0U) ||
            (wfdb_str_eq_ci(tok, "OA") != 0U) ||
            (wfdb_str_eq_ci(tok, "OAA") != 0U) ||
            (wfdb_str_eq_ci(tok, "CA") != 0U) ||
            (wfdb_str_eq_ci(tok, "CAA") != 0U) ||
            (wfdb_str_eq_ci(tok, "X") != 0U) ||
            (wfdb_str_eq_ci(tok, "XA") != 0U)) {
            *io_state |= ANN_STATE_APNEA;
        }
    }
}

/**
 * @brief Updates sustained rhythm bits from a WFDB '+' (28) RHYTHM AUX label.
 * @param aux      Null-terminated AUX rhythm label (e.g., "(AFIB", "(N").
 * @param io_state Persistent channel state bitmask updated in place.
 */
static void wfdb_apply_rhythm_aux(const char *aux, u32 *io_state) {
    if (io_state == NULL) {
        return;
    }

    *io_state &= ~ANN_RHYTHM_GROUP_MASK;
    if (aux == NULL) {
        return;
    }

    const char *p = aux;
    while ((*p == ' ') || (*p == '\t') || (*p == '(')) {
        p++;
    }
    if ((*p == '\0') ||
        (wfdb_str_eq_ci(p, "N") != 0U) ||
        (wfdb_str_eq_ci(p, "NSR") != 0U)) {
        return;
    }

    if ((wfdb_str_eq_ci(p, "AFIB") != 0U) ||
        (wfdb_str_eq_ci(p, "AFL") != 0U)) {
        *io_state |= ANN_STATE_AFIB;
    } else if ((wfdb_str_eq_ci(p, "VT") != 0U) ||
               (wfdb_str_eq_ci(p, "VFL") != 0U)) {
        *io_state |= ANN_STATE_VT;
    } else {
        *io_state |= ANN_STATE_ARRHY;
    }
}

/**
 * @brief Maps one decoded WFDB annotation event into curated impulse bits
 *        and updates the channel's sustained state bits.
 * @param ev       Decoded annotation event.
 * @param role     Extension-derived role (.pwave, .breath, .st, or standard).
 * @param io_state Pointer to persistent upper-16-bit sustained state mask.
 * @return Lower-16-bit single-sample impulse bitmask for this event.
 */
static u32 wfdb_ann_map_event(const wfdb_ann_ev_t *ev,
                              wfdb_ann_role_t role,
                              u32 *io_state) {
    if ((ev == NULL) || (io_state == NULL)) {
        return 0UL;
    }

    if (role == WFDB_ANN_ROLE_PWAVE) {
        if (((ev->code >= 1U) && (ev->code <= 13U)) ||
            (ev->code == 24U) || (ev->code == 34U) ||
            (ev->code == 35U) || (ev->code == 38U) ||
            (ev->code == 41U)) {
            return ANN_BIT_PWAVE;
        }
    } else if (role == WFDB_ANN_ROLE_BREATH) {
        if ((ev->code == WFDB_AC_NOTE) || (ev->code == 1U)) {
            return ANN_BIT_BREATH;
        }
    } else if (role == WFDB_ANN_ROLE_SLEEP) {
        if (ev->code == WFDB_AC_NOTE) {
            wfdb_apply_sleep_aux(ev->aux, io_state);
            return 0UL;
        }
    }

    switch (ev->code) {
        case 1U:
            return ANN_BIT_QRS_ANY | ANN_BIT_NORMAL;
        case 2U:
            return ANN_BIT_QRS_ANY | ANN_BIT_LBBB;
        case 3U:
            return ANN_BIT_QRS_ANY | ANN_BIT_RBBB;
        case 4U:
        case 7U:
        case 8U:
        case 9U:
            return ANN_BIT_QRS_ANY | ANN_BIT_SVPB;
        case 5U:
        case 41U:
            return ANN_BIT_QRS_ANY | ANN_BIT_PVC;
        case 6U:
            return ANN_BIT_QRS_ANY | ANN_BIT_FUSION;
        case 10U:
        case 11U:
        case 34U:
        case 35U:
            return ANN_BIT_QRS_ANY | ANN_BIT_ESCAPE;
        case 12U:
        case 38U:
            return ANN_BIT_QRS_ANY | ANN_BIT_PACED;
        case 13U:
            return ANN_BIT_QRS_ANY | ANN_BIT_UNKNOWN;
        case 24U:
            return ANN_BIT_PWAVE;
        case 27U:
            return ANN_BIT_TWAVE;
        case 29U:
            return ANN_BIT_UWAVE;
        case 31U:
            return ANN_BIT_FLWAV;
        case 14U:
        case 16U:
        case 37U:
            return ANN_BIT_ARTIFACT;
        case 32U:
            *io_state |= ANN_STATE_VFIB;
            return 0UL;
        case 33U:
            *io_state &= ~ANN_STATE_VFIB;
            return 0UL;
        case 39U:
            *io_state |= ANN_STATE_WGATE;
            return 0UL;
        case 40U:
            *io_state &= ~ANN_STATE_WGATE;
            return 0UL;
        case WFDB_AC_RHYTHM:
            wfdb_apply_rhythm_aux(ev->aux, io_state);
            return 0UL;
        default:
            return 0UL;
    }
}

/**
 * @brief Rewinds one open background annotator stream to its O(1) checkpoint.
 * @param st Background annotator stream state.
 * @return 1U on success (or if stream is closed), 0U on seek/I/O error.
 */
static u8 wfdb_bg_ann_rewind_one(wfdb_bg_ann_t *st) {
    if ((st == NULL) || (st->is_open == 0U)) {
        return 1U;
    }

    if (f_lseek(&st->fil, st->ckpt.file_ofs) != FR_OK) {
        return 0U;
    }

    wfdb_ann_dec_init(&st->dec, st->ckpt.file_ofs);
    st->dec.cur_t       = st->ckpt.cur_t;
    st->dec.sticky_chan = st->ckpt.sticky_chan;
    st->dec.sticky_num  = st->ckpt.sticky_num;
    memcpy(st->state_mask, st->ckpt.state_mask, sizeof(st->state_mask));

    st->has_next_ev = wfdb_ann_read_event(&st->fil, &st->dec, &st->next_ev);
    return (st->dec.io.io_err == 0U) ? 1U : 0U;
}

/**
 * @brief Discovers, opens, pre-scans (for CHN usage), and checkpoints up to
 *        WFDB_MAX_BG_ANNS annotator files for background playback.
 * @param dir_path   Normalized directory containing the record.
 * @param info       Validated record metadata.
 * @param start_samp Inclusive loop start sample index for checkpointing.
 */
static void wfdb_bg_open_annotators(const char *dir_path,
                                    const wfdb_rec_info_t *info,
                                    u32 start_samp) {
    wfdb_bg_ann_cnt = 0U;
    u8 found = wfdb_find_record_annotators(dir_path,
                                           info->rec_stem,
                                           info->data_fname,
                                           wfdb_bg_ann_list,
                                           WFDB_MAX_ANN_EXTS);
    u8 limit = (found < WFDB_MAX_BG_ANNS) ? found : WFDB_MAX_BG_ANNS;
    static char ann_full_path[WFDB_PATH_SIZE];

    for (u8 k = 0U; k < limit; k++) {
        if (wfdb_join_path(dir_path,
                           wfdb_bg_ann_list[k].fname,
                           ann_full_path) == 0U) {
            continue;
        }

        wfdb_bg_ann_t *st = &wfdb_bg_anns[wfdb_bg_ann_cnt];
        memset(st, 0, sizeof(*st));
        if (f_open(&st->fil, ann_full_path,
                   FA_READ | FA_OPEN_EXISTING) != FR_OK) {
            continue;
        }
        st->is_open = 1U;
        st->role    = wfdb_detect_ann_role(wfdb_bg_ann_list[k].fname);

        /* Pass 1: quick scan to detect explicit CHN (62) usage anywhere. */
        wfdb_ann_dec_init(&st->dec, 0U);
        for (u32 ev_i = 0U; ev_i < WFDB_MAX_ANN_EVENTS; ev_i++) {
            if ((ev_i & (WFDB_WDT_EVENT_STEP - 1UL)) == 0UL) {
                bme463_hw_watchdog_kick();
            }
            if (wfdb_ann_read_event(&st->fil, &st->dec, &st->next_ev) == 0U) {
                break;
            }
            if (st->dec.saw_chn != 0U) {
                st->has_explicit_chn = 1U;
                break;
            }
        }

        /* Pass 2: pre-roll from byte 0 to start_samp to capture checkpoint. */
        if (f_lseek(&st->fil, 0U) != FR_OK) {
            (void)f_close(&st->fil);
            st->is_open = 0U;
            continue;
        }

        wfdb_ann_dec_init(&st->dec, 0U);
        memset(st->state_mask, 0, sizeof(st->state_mask));
        u8 ckpt_captured = 0U;

        for (u32 ev_i = 0U; ev_i < WFDB_MAX_ANN_EVENTS; ev_i++) {
            if ((ev_i & (WFDB_WDT_EVENT_STEP - 1UL)) == 0UL) {
                bme463_hw_watchdog_kick();
            }
            if (wfdb_ann_read_event(&st->fil, &st->dec, &st->next_ev) == 0U) {
                break;
            }
            if (st->next_ev.sample >= start_samp) {
                st->ckpt.file_ofs    = st->next_ev.pre_ofs;
                st->ckpt.cur_t       = st->next_ev.pre_t;
                st->ckpt.sticky_chan = st->next_ev.pre_chan;
                st->ckpt.sticky_num  = st->next_ev.pre_num;
                memcpy(st->ckpt.state_mask,
                       st->state_mask,
                       sizeof(st->ckpt.state_mask));
                st->has_next_ev = 1U;
                ckpt_captured   = 1U;
                break;
            }

            u8 ch_idx = ((st->has_explicit_chn != 0U) &&
                         (st->next_ev.chan < WFDB_MAX_NSIG))
                        ? st->next_ev.chan : 0U;
            (void)wfdb_ann_map_event(&st->next_ev,
                                     st->role,
                                     &st->state_mask[ch_idx]);
        }

        if (ckpt_captured == 0U) {
            st->ckpt.file_ofs    = st->dec.io.buf_ofs +
                                   (FSIZE_t)st->dec.io.pos;
            st->ckpt.cur_t       = st->dec.cur_t;
            st->ckpt.sticky_chan = st->dec.sticky_chan;
            st->ckpt.sticky_num  = st->dec.sticky_num;
            memcpy(st->ckpt.state_mask,
                   st->state_mask,
                   sizeof(st->ckpt.state_mask));
            st->has_next_ev = 0U;
        }

        wfdb_bg_ann_cnt++;
    }
}

/**
 * @brief Advances all open background annotator streams at frame samp and
 *        merges per-signal 32-bit masks via bitwise OR.
 * @param samp    Current 0-based WFDB sample frame index.
 * @param nsig    Number of signals in the active record.
 * @param out_ann Output array [WFDB_MAX_NSIG] receiving merged 32-bit masks.
 */
static void wfdb_bg_step_annotators(u32 samp,
                                    u8 nsig,
                                    u32 out_ann[WFDB_MAX_NSIG]) {
    memset(out_ann, 0, sizeof(u32) * WFDB_MAX_NSIG);

    for (u8 k = 0U; k < wfdb_bg_ann_cnt; k++) {
        wfdb_bg_ann_t *st = &wfdb_bg_anns[k];
        if (st->is_open == 0U) {
            continue;
        }

        u32 imp_by_ch[WFDB_MAX_NSIG] = {0};

        for (u8 c = 0U;
             (c < WFDB_MAX_COALESCE) &&
             (st->has_next_ev != 0U) &&
             (st->next_ev.sample <= samp);
             c++) {
            u8 ch_idx = ((st->has_explicit_chn != 0U) &&
                         (st->next_ev.chan < WFDB_MAX_NSIG))
                        ? st->next_ev.chan : 0U;
            u32 imp = wfdb_ann_map_event(&st->next_ev,
                                         st->role,
                                         &st->state_mask[ch_idx]);
            if (st->next_ev.sample == samp) {
                imp_by_ch[ch_idx] |= (imp & ANN_IMPULSE_MASK);
            }
            st->has_next_ev = wfdb_ann_read_event(&st->fil,
                                                  &st->dec,
                                                  &st->next_ev);
        }

        if (st->has_explicit_chn == 0U) {
            u32 merged = imp_by_ch[0] |
                         (st->state_mask[0] & ANN_STATE_MASK);
            for (u8 s = 0U; s < nsig; s++) {
                out_ann[s] |= merged;
            }
        } else {
            for (u8 s = 0U; s < nsig; s++) {
                out_ann[s] |= imp_by_ch[s] |
                              (st->state_mask[s] & ANN_STATE_MASK);
            }
        }
    }
}

/**
 * @brief Positions wfdb_bg_fil and primes wfdb_bg_st at wfdb_bg_start_samp.
 * @param info Validated record metadata.
 * @return 1U on success, 0U on seek/read failure.
 */
static u8 wfdb_bg_rewind_internal(const wfdb_rec_info_t *info) {
    if (f_lseek(&wfdb_bg_fil, wfdb_bg_seek_byte) != FR_OK) {
        return 0U;
    }

    memset(&wfdb_bg_st, 0, sizeof(wfdb_bg_st));
    for (u8 s = 0U; s < info->nsig; s++) {
        wfdb_bg_st.accum[s] = wfdb_bg_start_accum[s];
    }

    for (u8 r = 0U; r < wfdb_bg_seek_rem; r++) {
        if (info->fmt == 212U) {
            (void)wfdb_r212(&wfdb_bg_fil, &wfdb_bg_st);
        } else if (info->fmt == 310U) {
            (void)wfdb_r310(&wfdb_bg_fil, &wfdb_bg_st);
        } else if (info->fmt == 311U) {
            (void)wfdb_r311(&wfdb_bg_fil, &wfdb_bg_st);
        }
    }

    if ((wfdb_bg_st.io_err != 0U) || (wfdb_bg_st.eof_hit != 0U)) {
        return 0U;
    }

    for (u8 k = 0U; k < wfdb_bg_ann_cnt; k++) {
        (void)wfdb_bg_ann_rewind_one(&wfdb_bg_anns[k]);
    }

    wfdb_bg_cur_samp = wfdb_bg_start_samp;
    return 1U;
}

/**
 * @brief Closes any active background WFDB playback and annotator streams.
 */
void wfdb_bg_close(void) {
    for (u8 k = 0U; k < WFDB_MAX_BG_ANNS; k++) {
        if (wfdb_bg_anns[k].is_open != 0U) {
            (void)f_close(&wfdb_bg_anns[k].fil);
            wfdb_bg_anns[k].is_open = 0U;
        }
    }
    wfdb_bg_ann_cnt = 0U;

    if (wfdb_bg_is_open != 0U) {
        (void)f_close(&wfdb_bg_fil);
        wfdb_bg_is_open = 0U;
    }
}

/**
 * @brief Opens a WFDB data file and discovered annotators for looped playback
 *        over [start_samp, end_samp).
 * @param dir_path   Normalized directory containing info->data_fname.
 * @param info       Validated record metadata.
 * @param start_samp Inclusive starting sample frame index.
 * @param end_samp   Exclusive ending sample frame index (> start_samp).
 * @return WFDB_OK on success, or error code on open/seek failure.
 */
wfdb_err_t wfdb_bg_open(const char *dir_path,
                        const wfdb_rec_info_t *info,
                        u32 start_samp,
                        u32 end_samp) {
    wfdb_bg_close();

    if ((dir_path == NULL) || (info == NULL) || (info->nsig == 0U) ||
        (start_samp >= end_samp)) {
        return WFDB_ERR_READ_DATA;
    }

    static char data_path[WFDB_PATH_SIZE];
    if (wfdb_join_path(dir_path, info->data_fname, data_path) == 0U) {
        return WFDB_ERR_READ_DATA;
    }

    if (f_open(&wfdb_bg_fil, data_path, FA_READ | FA_OPEN_EXISTING) != FR_OK) {
        return WFDB_ERR_READ_DATA;
    }
    wfdb_bg_is_open = 1U;
    wfdb_bg_start_samp = start_samp;
    wfdb_bg_end_samp = end_samp;
    wfdb_bg_seek_rem = 0U;

    for (u8 s = 0U; s < info->nsig; s++) {
        wfdb_bg_start_accum[s] = info->sigs[s].init_val;
    }

    u64 scalar_idx = (u64)start_samp * (u64)info->nsig;
    u64 base_ofs = (u64)info->byte_offset;

    if (info->fmt == 8U) {
        /* Format 8 uses cumulative first-differences from frame 0; scan once
         * to start_samp so loop rewinds are instant O(1) seeks. */
        if (f_lseek(&wfdb_bg_fil, (FSIZE_t)base_ofs) != FR_OK) {
            wfdb_bg_close();
            return WFDB_ERR_READ_DATA;
        }
        memset(&wfdb_bg_st, 0, sizeof(wfdb_bg_st));
        for (u8 s = 0U; s < info->nsig; s++) {
            wfdb_bg_st.accum[s] = info->sigs[s].init_val;
        }
        i32 tmp_frame[WFDB_MAX_NSIG] = {0};
        for (u32 f = 0U; f < start_samp; f++) {
            if ((f & (WFDB_WDT_EVENT_STEP - 1UL)) == 0UL) {
                bme463_hw_watchdog_kick();
            }
            if (wfdb_decode_frame(&wfdb_bg_fil, info,
                                  &wfdb_bg_st, tmp_frame) == 0U) {
                wfdb_bg_close();
                return WFDB_ERR_READ_DATA;
            }
        }
        for (u8 s = 0U; s < info->nsig; s++) {
            wfdb_bg_start_accum[s] = wfdb_bg_st.accum[s];
        }
        wfdb_bg_seek_byte = (FSIZE_t)(base_ofs + scalar_idx);
    } else {
        switch (info->fmt) {
            case 80U:
                wfdb_bg_seek_byte = (FSIZE_t)(base_ofs + scalar_idx);
                break;
            case 16U:
            case 61U:
            case 160U:
                wfdb_bg_seek_byte = (FSIZE_t)(base_ofs + (scalar_idx * 2ULL));
                break;
            case 212U:
                wfdb_bg_seek_byte = (FSIZE_t)(base_ofs +
                                              ((scalar_idx / 2ULL) * 3ULL));
                wfdb_bg_seek_rem = (u8)(scalar_idx % 2ULL);
                break;
            case 310U:
            case 311U:
                wfdb_bg_seek_byte = (FSIZE_t)(base_ofs +
                                              ((scalar_idx / 3ULL) * 4ULL));
                wfdb_bg_seek_rem = (u8)(scalar_idx % 3ULL);
                break;
            default:
                wfdb_bg_close();
                return WFDB_ERR_READ_DATA;
        }
    }

    wfdb_bg_open_annotators(dir_path, info, start_samp);

    if (wfdb_bg_rewind_internal(info) == 0U) {
        wfdb_bg_close();
        return WFDB_ERR_READ_DATA;
    }

    return WFDB_OK;
}

/**
 * @brief Reads the next sample frame and per-signal 32-bit annotation masks
 *        from the open background stream, looping cleanly at end_samp.
 * @param info      Validated record metadata matching wfdb_bg_open().
 * @param out_frame Output array [WFDB_MAX_NSIG] receiving signed 16-bit codes.
 * @param out_ann   Output array [WFDB_MAX_NSIG] receiving 32-bit annotations.
 * @return 1U on success, 0U on fatal I/O error or if stream is closed.
 */
u8 wfdb_bg_next_frame(const wfdb_rec_info_t *info,
                      i16 out_frame[WFDB_MAX_NSIG],
                      u32 out_ann[WFDB_MAX_NSIG]) {
    if ((wfdb_bg_is_open == 0U) || (info == NULL) ||
        (out_frame == NULL) || (out_ann == NULL)) {
        return 0U;
    }

    if (wfdb_bg_cur_samp >= wfdb_bg_end_samp) {
        if (wfdb_bg_rewind_internal(info) == 0U) {
            return 0U;
        }
    }

    i32 decoded[WFDB_MAX_NSIG] = {0};
    if (wfdb_decode_frame(&wfdb_bg_fil, info, &wfdb_bg_st, decoded) == 0U) {
        if (wfdb_bg_st.io_err != 0U) {
            return 0U;
        }
        /* Reached physical EOF early; rewind once to loop seamlessly. */
        if (wfdb_bg_rewind_internal(info) == 0U) {
            return 0U;
        }
        if (wfdb_decode_frame(&wfdb_bg_fil, info,
                              &wfdb_bg_st, decoded) == 0U) {
            return 0U;
        }
    }

    for (u8 s = 0U; s < info->nsig; s++) {
        i32 v = decoded[s];
        if (v > 32767) {
            v = 32767;
        } else if (v < -32768) {
            v = -32768;
        }
        out_frame[s] = (i16)v;
    }

    wfdb_bg_step_annotators(wfdb_bg_cur_samp, info->nsig, out_ann);

    /* Mark the first sample of every loop pass (Pass 1 and wrap-arounds). */
    if (wfdb_bg_cur_samp == wfdb_bg_start_samp) {
        for (u8 s = 0U; s < info->nsig; s++) {
            out_ann[s] |= ANN_BIT_LOOP_START;
        }
    }

    wfdb_bg_cur_samp++;
    return 1U;
}

/**
 * @brief Returns the standard PhysioNet WFDB mnemonic symbol for an ann code.
 * @param code WFDB annotation code (0..49).
 * @return Short static ASCII symbol string (e.g., "N", "V", "+", "[").
 */
const char *wfdb_ann_code_sym(u8 code) {
    static const char *const syms[WFDB_MAX_ANN_CODE + 1U] = {
        ".", "N", "L", "R", "a", "V", "F", "J", "A", "S",
        "E", "j", "/", "Q", "~", "?", "|", "?", "s", "T",
        "*", "D", "\"", "=", "p", "B", "^", "t", "+", "u",
        "?", "!", "[", "]", "e", "n", "@", "x", "f", "(",
        ")", "r", "?", "?", "?", "?", "?", "?", "?", "?"
    };
    if (code > WFDB_MAX_ANN_CODE) {
        return "?";
    }
    return syms[code];
}

/**
 * @brief Returns a compact human-readable label for a WFDB annotation code.
 * @param code WFDB annotation code (0..49).
 * @return Short static ASCII name (e.g., "NORMAL", "PVC", "RHYTHM").
 */
const char *wfdb_ann_code_name(u8 code) {
    static const char *const names[WFDB_MAX_ANN_CODE + 1U] = {
        "NOTQRS", "NORMAL", "LBBB",   "RBBB",   "ABERR",
        "PVC",    "FUSION", "NPC",    "APC",    "SVPB",
        "VESC",   "NESC",   "PACE",   "UNKNOWN","NOISE",
        "CODE15", "ARFCT",  "CODE17", "STCH",   "TCH",
        "SYSTOLE","DIASTOL","NOTE",   "MEASURE","PWAVE",
        "BBB",    "PACESP", "TWAVE",  "RHYTHM", "UWAVE",
        "LEARN",  "FLWAV",  "VFON",   "VFOFF",  "AESC",
        "SVESC",  "LINK",   "NAPC",   "PFUS",   "WFON",
        "WFOFF",  "RONT",   "CODE42", "CODE43", "CODE44",
        "CODE45", "CODE46", "CODE47", "CODE48", "CODE49"
    };
    if (code > WFDB_MAX_ANN_CODE) {
        return "OTHER";
    }
    return names[code];
}

/**
 * @brief Scans a WFDB binary annotation file for `anninfo`, summarizing event
 *        counts, bitmasks, and up to max_items preview items in [start, end).
 * @param dir_path     Normalized directory containing ann_fname.
 * @param ann_fname    Annotator filename (e.g., "100.atr").
 * @param start_samp   Inclusive start sample filter (0 for start of file).
 * @param end_samp     Exclusive end sample filter (0 for no upper limit).
 * @param out_sum      Non-NULL output struct receiving counts and masks.
 * @param out_items    Optional preview buffer of size >= max_items (or NULL).
 * @param max_items    Max preview events to capture (0..WFDB_MAX_PREVIEW_N).
 * @param out_item_cnt Optional output receiving count of captured previews.
 * @return WFDB_OK on success, or error code if missing/unreadable.
 */
wfdb_err_t wfdb_inspect_annotator(const char *dir_path,
                                  const char *ann_fname,
                                  u32 start_samp,
                                  u32 end_samp,
                                  wfdb_ann_summary_t *out_sum,
                                  wfdb_ann_item_t *out_items,
                                  u8 max_items,
                                  u8 *out_item_cnt) {
    if (out_item_cnt != NULL) {
        *out_item_cnt = 0U;
    }
    if ((dir_path == NULL) || (ann_fname == NULL) || (out_sum == NULL)) {
        return WFDB_ERR_NOT_FOUND;
    }

    memset(out_sum, 0, sizeof(*out_sum));

    static char ann_path[WFDB_PATH_SIZE];
    if (wfdb_join_path(dir_path, ann_fname, ann_path) == 0U) {
        return WFDB_ERR_NOT_FOUND;
    }

    if ((f_stat(ann_path, &wfdb_fno) != FR_OK) ||
        ((wfdb_fno.fattrib & AM_DIR) != 0U)) {
        return WFDB_ERR_NOT_FOUND;
    }

    if (f_open(&wfdb_fg_ann_fil, ann_path,
               FA_READ | FA_OPEN_EXISTING) != FR_OK) {
        return WFDB_ERR_READ_DATA;
    }

    wfdb_ann_role_t role = wfdb_detect_ann_role(ann_fname);
    wfdb_ann_dec_init(&wfdb_fg_ann_dec, 0U);
    u32 ch_state[WFDB_MAX_NSIG] = {0};
    u8  stored = 0U;

    for (u32 ev_i = 0U; ev_i < WFDB_MAX_ANN_EVENTS; ev_i++) {
        if ((ev_i & (WFDB_WDT_EVENT_STEP - 1UL)) == 0UL) {
            bme463_hw_watchdog_kick();
        }
        if (wfdb_ann_read_event(&wfdb_fg_ann_fil,
                                &wfdb_fg_ann_dec,
                                &wfdb_fg_ann_ev) == 0U) {
            break;
        }

        u8 ch_idx = (wfdb_fg_ann_ev.chan < WFDB_MAX_NSIG)
                    ? wfdb_fg_ann_ev.chan : 0U;
        u32 imp = wfdb_ann_map_event(&wfdb_fg_ann_ev,
                                     role,
                                     &ch_state[ch_idx]);
        u32 full_mask = (imp & ANN_IMPULSE_MASK) |
                        (ch_state[ch_idx] & ANN_STATE_MASK);

        if ((end_samp != 0U) && (wfdb_fg_ann_ev.sample >= end_samp)) {
            if (wfdb_fg_ann_dec.saw_chn != 0U) {
                out_sum->has_explicit_chn = 1U;
            }
            continue;
        }

        if (wfdb_fg_ann_ev.sample >= start_samp) {
            if (out_sum->total_events == 0U) {
                out_sum->first_sample = wfdb_fg_ann_ev.sample;
            }
            out_sum->last_sample = wfdb_fg_ann_ev.sample;
            out_sum->total_events++;

            u8 c = wfdb_fg_ann_ev.code;
            if (c <= WFDB_MAX_ANN_CODE) {
                out_sum->code_counts[c]++;
                out_sum->code_masks[c] |= full_mask;
            }

            if ((out_items != NULL) && (stored < max_items)) {
                out_items[stored].sample = wfdb_fg_ann_ev.sample;
                out_items[stored].code   = wfdb_fg_ann_ev.code;
                out_items[stored].chan   = wfdb_fg_ann_ev.chan;
                out_items[stored].num    = wfdb_fg_ann_ev.num;
                out_items[stored].subtyp = wfdb_fg_ann_ev.subtyp;
                out_items[stored].mask   = full_mask;
                memcpy(out_items[stored].aux,
                       wfdb_fg_ann_ev.aux,
                       sizeof(out_items[stored].aux));
                stored++;
            }
        }
    }

    if (wfdb_fg_ann_dec.saw_chn != 0U) {
        out_sum->has_explicit_chn = 1U;
    }

    u8 had_io_err = wfdb_fg_ann_dec.io.io_err;
    (void)f_close(&wfdb_fg_ann_fil);

    if (had_io_err != 0U) {
        return WFDB_ERR_READ_DATA;
    }

    if (out_item_cnt != NULL) {
        *out_item_cnt = stored;
    }
    return WFDB_OK;
}

/**
 * @brief Classifies a directory entry for `ls` syntax highlighting.
 * @param dir_path  Normalized directory containing fname.
 * @param fname     Filename entry inside dir_path.
 * @param ann_cache Cached ANNOTATORS extensions for dir_path.
 * @return WFDB_ROLE_DATA (green), WFDB_ROLE_ANNOT (magenta), or
 *         WFDB_ROLE_OTHER.
 */
wfdb_file_role_t wfdb_classify_file(const char *dir_path,
                                    const char *fname,
                                    const wfdb_ann_cache_t *ann_cache) {
    if ((dir_path == NULL) || (fname == NULL)) {
        return WFDB_ROLE_OTHER;
    }

    const char *dot = strrchr(fname, '.');
    if ((dot == NULL) || (dot == fname) || (dot[1] == '\0')) {
        return WFDB_ROLE_OTHER;
    }

    const char *ext = dot + 1;
    if (wfdb_str_eq_ci(ext, "hea") != 0U) {
        /* Keep .hea files visible in plain default text. */
        return WFDB_ROLE_OTHER;
    }

    size_t stem_len = (size_t)(dot - fname);
    if ((stem_len == 0U) || (stem_len >= WFDB_MAX_NAME_SIZE)) {
        return WFDB_ROLE_OTHER;
    }

    char stem[WFDB_MAX_NAME_SIZE] = {0};
    memcpy(stem, fname, stem_len);
    stem[stem_len] = '\0';

    /* Reuse 1-record memo if we just checked another file with this stem. */
    if ((wfdb_last_rec.valid == 0U) ||
        (strcmp(wfdb_last_rec.dir_path, dir_path) != 0) ||
        (wfdb_str_eq_ci(wfdb_last_rec.stem, stem) == 0U)) {
        memset(&wfdb_last_rec, 0, sizeof(wfdb_last_rec));
        strncpy(wfdb_last_rec.dir_path, dir_path, WFDB_PATH_SIZE - 1U);
        memcpy(wfdb_last_rec.stem, stem, stem_len + 1U);
        wfdb_last_rec.valid = 1U;

        static wfdb_rec_info_t classify_info;
        if (wfdb_check_record_playable(dir_path,
                                       stem,
                                       &classify_info) != 0U) {
            wfdb_last_rec.playable = 1U;
            strncpy(wfdb_last_rec.data_fname,
                    classify_info.data_fname,
                    WFDB_MAX_NAME_SIZE - 1U);
        }
    }

    if (wfdb_last_rec.playable == 0U) {
        return WFDB_ROLE_OTHER;
    }

    /* Highlight data file only when the playable .hea explicitly names it. */
    if (wfdb_str_eq_ci(wfdb_last_rec.data_fname, fname) != 0U) {
        return WFDB_ROLE_DATA;
    }

    /* Highlight annotator file only if extension is in ANNOTATORS. */
    if (ann_cache != NULL) {
        for (u8 i = 0U; i < ann_cache->count; i++) {
            if (wfdb_str_eq_ci(ann_cache->exts[i], ext) != 0U) {
                return WFDB_ROLE_ANNOT;
            }
        }
    }

    return WFDB_ROLE_OTHER;
}
