/**
 * @file ansi_terminal.h
 * @brief ANSI/VT100 escape sequences and color-coded terminal print wrappers.
 *
 * @par Traceability
 * - User Needs: UN-04, UN-05
 * - Requirements: SRS-CLI-01, SRS-CLI-03, SRS-SYS-02
 * - Architecture: ARCH-03, ARCH-04
 */

#ifndef ANSI_TERMINAL_H
#define ANSI_TERMINAL_H

////////////////////////////////////////////////////////////////////////////////
// ANSI COLOR ESCAPES
////////////////////////////////////////////////////////////////////////////////

/* Define TERM_NO_COLOR to strip all ANSI color codes at compile time. */
#ifndef TERM_NO_COLOR
    #define TERM_RST  "\x1b[0m"
    #define TERM_ERR  "\x1b[91m" /* Bright Red: errors and faults           */
    #define TERM_WAR  "\x1b[93m" /* Bright Yellow: warnings                 */
    #define TERM_REC  "\x1b[92m" /* Bright Green: playable records / ON     */
    #define TERM_ANN  "\x1b[95m" /* Bright Magenta: WFDB annotator files    */
    #define TMER_HIS  "\x1b[37m" /* Dull White: recalled history text       */
    #define TERM_DES  "\x1b[96m" /* Bright Cyan: signal descriptions        */
#else
    #define TERM_RST  ""
    #define TERM_ERR  ""
    #define TERM_WAR  ""
    #define TERM_REC  ""
    #define TERM_ANN  ""
    #define TMER_HIS  ""
    #define TERM_DES  ""
#endif

////////////////////////////////////////////////////////////////////////////////
// FORMATTED LOGGING MACROS (EXEMPT PER GEMINI.MD RULE 8)
////////////////////////////////////////////////////////////////////////////////

/* Prints an error line in bright red followed by CRLF. */
#define PRINT_ERR(fmt, ...) printf(TERM_ERR fmt TERM_RST "\r\n", ##__VA_ARGS__)

/* Prints a warning line in bright yellow followed by CRLF. */
#define PRINT_WAR(fmt, ...) printf(TERM_WAR fmt TERM_RST "\r\n", ##__VA_ARGS__)

/* Prints a playable record filename in bright green followed by CRLF. */
#define PRINT_REC(fmt, ...) printf(TERM_REC fmt TERM_RST "\r\n", ##__VA_ARGS__)

/* Prints an annotator filename in bright magenta followed by CRLF. */
#define PRINT_ANN(fmt, ...) printf(TERM_ANN fmt TERM_RST "\r\n", ##__VA_ARGS__)

/* Prints a history command string in dull white followed by CRLF. */
#define PRINT_HIS(fmt, ...) printf(TMER_HIS fmt TERM_RST "\r\n", ##__VA_ARGS__)

/* Prints a signal descriptor string in bright cyan followed by CRLF. */
#define PRINT_DES(fmt, ...) printf(TERM_DES fmt TERM_RST "\r\n", ##__VA_ARGS__)

////////////////////////////////////////////////////////////////////////////////
// TERMINAL CONTROL SEQUENCES
////////////////////////////////////////////////////////////////////////////////

#define TERM_CLRL "\x1b[2K\r"         /* Clear line & return cursor to col 0 */
#define TERM_CLRS "\x1b[2J\x1b[3J\x1b[H" /* Clear screen/scrollback & home   */
#define TERM_BEEP "\a"                /* Audible/visual terminal bell        */
#define TERM_BKSP "\b \b"             /* Destructive single-char backspace   */

#endif /* ANSI_TERMINAL_H */
