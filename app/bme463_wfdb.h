/**
 * @file bme463_wfdb.h
 * @brief PhysioNet WFDB header parser, sample decoder, and ANNOTATORS helpers.
 *
 * @par Traceability
 * - User Needs: UN-01, UN-02
 * - Requirements: SRS-SIG-01, SRS-SIG-05, SRS-SIG-06, SRS-SIG-07,
 *                 SRS-SAF-01, SRS-SAF-03
 * - Architecture: ARCH-05
 */

#ifndef BME463_WFDB_H
#define BME463_WFDB_H

////////////////////////////////////////////////////////////////////////////////
// INCLUDES
////////////////////////////////////////////////////////////////////////////////

#include "cust_types.h"
#include "bme463_ann.h"

////////////////////////////////////////////////////////////////////////////////
// MACROS
////////////////////////////////////////////////////////////////////////////////

/* Maximum path buffer size for WFDB directory/file lookups. */
#define WFDB_PATH_SIZE      256U

/* Maximum characters read per line in .hea and ANNOTATORS files. */
#define WFDB_LINE_SIZE      256U

/* Hard cap on signals per record (records above 16 are rejected). */
#define WFDB_MAX_NSIG       16U

/* Maximum length of a record name or signal filename (including '\0'). */
#define WFDB_MAX_NAME_SIZE  64U

/* Maximum length of a signal description string (including '\0'). */
#define WFDB_MAX_DESC_SIZE  64U

/* Maximum annotator extensions cached from an ANNOTATORS file. */
#define WFDB_MAX_ANN_EXTS   16U

/* Maximum length of a single annotator extension (including '\0'). */
#define WFDB_MAX_EXT_SIZE   16U

/* Maximum length of an annotator meaning/description (including '\0'). */
#define WFDB_ANN_DESC_SIZE  80U

/* Maximum sample frames decoded in a single preview request. */
#define WFDB_MAX_PREVIEW_N  64U

/* Highest standard WFDB annotation code (ACMAX = 49 in ecgcodes.h). */
#define WFDB_MAX_ANN_CODE   49U

/* Maximum simultaneous annotator files merged during background playback. */
#define WFDB_MAX_BG_ANNS    4U

/* Maximum printable AUX string buffer length per annotation (incl. '\0'). */
#define WFDB_ANN_AUX_SIZE   32U

////////////////////////////////////////////////////////////////////////////////
// TYPES
////////////////////////////////////////////////////////////////////////////////

typedef enum {
    WFDB_OK = 0,
    WFDB_ERR_NOT_FOUND,     /* Header or matching record was not found.      */
    WFDB_ERR_OPEN_HEA,      /* Header file exists, failed to open/read.      */
    WFDB_ERR_TOO_MANY_SIGS, /* Record exceeds WFDB_MAX_NSIG (16) signals.    */
    WFDB_ERR_MULTI_SEG,     /* Multi-segment records are not supported.      */
    WFDB_ERR_BAD_FMT,       /* Unsupported format, spf != 1, skew != 0, etc. */
    WFDB_ERR_BAD_HEADER,    /* Malformed header syntax or invalid fields.    */
    WFDB_ERR_NO_DATA_FILE,  /* Referenced signal data file does not exist.   */
    WFDB_ERR_READ_DATA      /* Failed to open/seek/read signal data file.    */
} wfdb_err_t;

typedef enum {
    WFDB_ROLE_OTHER = 0, /* Metadata or non-playable file (default color). */
    WFDB_ROLE_DATA,      /* Playable signal data file (highlight record).  */
    WFDB_ROLE_ANNOT      /* Valid annotator for playable record.           */
} wfdb_file_role_t;

typedef struct {
    char dir_path[WFDB_PATH_SIZE];
    char exts[WFDB_MAX_ANN_EXTS][WFDB_MAX_EXT_SIZE];
    u8   count;
    u8   valid;
} wfdb_ann_cache_t;

typedef struct {
    char fname[WFDB_MAX_NAME_SIZE];
    char desc[WFDB_ANN_DESC_SIZE];
} wfdb_rec_ann_t;

typedef struct {
    u32  sample;
    u8   code;
    u8   chan;
    u8   num;
    u8   subtyp;
    u32  mask;
    char aux[WFDB_ANN_AUX_SIZE];
} wfdb_ann_item_t;

typedef struct {
    u32 total_events;
    u32 first_sample;
    u32 last_sample;
    u8  has_explicit_chn;
    u32 code_counts[WFDB_MAX_ANN_CODE + 1U];
    u32 code_masks[WFDB_MAX_ANN_CODE + 1U];
} wfdb_ann_summary_t;

typedef struct {
    char desc[WFDB_MAX_DESC_SIZE];
    f32  gain;
    i32  baseline;
    u8   adc_res;
    i32  adc_zero;
    i32  init_val;
} wfdb_sig_info_t;

typedef struct {
    char            rec_stem[WFDB_MAX_NAME_SIZE];
    char            rec_name[WFDB_MAX_NAME_SIZE];
    char            data_fname[WFDB_MAX_NAME_SIZE];
    u8              nsig;
    u16             fmt;
    u16             spf;
    u16             skew;
    u32             byte_offset;
    f32             fs;
    u32             nsamp;
    wfdb_sig_info_t sigs[WFDB_MAX_NSIG];
} wfdb_rec_info_t;

////////////////////////////////////////////////////////////////////////////////
// PROTOTYPES
////////////////////////////////////////////////////////////////////////////////

/**
 * @brief Returns a human-readable description for a WFDB error code.
 * @param err Error code returned by a WFDB function.
 * @return Null-terminated constant message string.
 */
const char *wfdb_err_str(wfdb_err_t err);

/**
 * @brief Returns the storage bit resolution for a supported <=16-bit format.
 * @param fmt WFDB format code (e.g., 212 -> 12, 16 -> 16, 310 -> 10).
 * @return Bit resolution (8, 10, 12, or 16), or 0U if unsupported (>16-bit).
 */
u8 wfdb_fmt_bit_width(u16 fmt);

/**
 * @brief Clears and invalidates an ANNOTATORS extension cache.
 * @param cache Pointer to cache instance to reset.
 */
void wfdb_clear_ann_cache(wfdb_ann_cache_t *cache);

/**
 * @brief Loads annotator extensions for dir_path (searching parent directories
 *        up to "0:" if needed) into cache, reusing cache if dir_path matches.
 * @param dir_path Canonical directory path ("0:" or "0:/dir").
 * @param cache    Pointer to caller-owned annotator cache.
 */
void wfdb_refresh_annotators(const char *dir_path, wfdb_ann_cache_t *cache);

/**
 * @brief Extracts the record stem if fname ends with ".hea" (ignore case).
 * @param fname    Null-terminated filename (e.g., "100.hea").
 * @param out_stem Output buffer for record stem (e.g., "100").
 * @param out_size Capacity of out_stem in bytes.
 * @return 1U if fname is a valid ".hea" filename and out_stem was written,
 *         0U otherwise.
 */
u8 wfdb_extract_hea_stem(const char *fname, char *out_stem, u8 out_size);

/**
 * @brief Loads and validates a WFDB record in dir_path given leaf_name
 *        (accepts bare record name, "<rec>.hea", or "<rec>.<data_ext>").
 * @param dir_path  Canonical directory path ("0:" or "0:/dir").
 * @param leaf_name Record target within dir_path (e.g., "100" or "100.hea").
 * @param out_info  Destination struct populated on WFDB_OK.
 * @return WFDB_OK if valid and playable, or specific wfdb_err_t reason.
 */
wfdb_err_t wfdb_load_record(const char *dir_path,
                            const char *leaf_name,
                            wfdb_rec_info_t *out_info);

/**
 * @brief Checks whether <dir_path>/<rec_stem>.hea is a valid playable WFDB
 *        record whose referenced signal data file exists on disk.
 * @param dir_path Canonical directory path ("0:" or "0:/dir").
 * @param rec_stem Record base name without extension (e.g., "100").
 * @param out_info Optional pointer to receive parsed header details (or NULL).
 * @return 1U if playable as-is, 0U otherwise.
 */
u8 wfdb_check_record_playable(const char *dir_path,
                              const char *rec_stem,
                              wfdb_rec_info_t *out_info);

/**
 * @brief Finds all annotator files existing on disk in dir_path for rec_stem
 *        based on the database's ANNOTATORS file (searching up to "0:").
 * @param dir_path Canonical directory containing the record.
 * @param rec_stem Record base name without extension (e.g., "100").
 * @param data_fn  Record's signal data filename (excluded from annotators).
 * @param out_anns Output array of discovered annotator files + descriptions.
 * @param max_anns Capacity of out_anns array.
 * @return Number of existing annotator files written to out_anns.
 */
u8 wfdb_find_record_annotators(const char *dir_path,
                               const char *rec_stem,
                               const char *data_fn,
                               wfdb_rec_ann_t *out_anns,
                               u8 max_anns);

/**
 * @brief Returns the standard WFDB short symbol for an annotation code.
 * @param code WFDB annotation code (0 .. WFDB_MAX_ANN_CODE).
 * @return Null-terminated symbol string (e.g., "N", "V", "p", "[", "+").
 */
const char *wfdb_ann_code_sym(u8 code);

/**
 * @brief Returns a compact mnemonic name for a WFDB annotation code.
 * @param code WFDB annotation code (0 .. WFDB_MAX_ANN_CODE).
 * @return Null-terminated name string (e.g., "NORMAL", "PVC", "VFON").
 */
const char *wfdb_ann_code_name(u8 code);

/**
 * @brief Scans a binary WFDB annotator file over [start_samp, end_samp)
 *        (end_samp == 0 scans to EOF), computing type counts and optional
 *        preview items.
 * @param dir_path     Canonical directory containing ann_fname.
 * @param ann_fname    Annotator filename (e.g., "100.atr" or "01.pwave").
 * @param start_samp   Inclusive start sample filter.
 * @param end_samp     Exclusive end sample filter (0 = no upper limit).
 * @param out_sum      Destination summary histogram struct.
 * @param out_items    Optional array receiving first max_items events.
 * @param max_items    Capacity of out_items (0 .. WFDB_MAX_PREVIEW_N).
 * @param out_item_cnt Optional count of preview items written.
 * @return WFDB_OK on success, or WFDB_ERR_NOT_FOUND / WFDB_ERR_READ_DATA.
 */
wfdb_err_t wfdb_inspect_annotator(const char *dir_path,
                                  const char *ann_fname,
                                  u32 start_samp,
                                  u32 end_samp,
                                  wfdb_ann_summary_t *out_sum,
                                  wfdb_ann_item_t *out_items,
                                  u8 max_items,
                                  u8 *out_item_cnt);

/**
 * @brief Reads up to num_frames sample frames from a loaded WFDB record.
 * @param dir_path    Canonical directory containing info->data_fname.
 * @param info        Validated record metadata from wfdb_load_record().
 * @param num_frames  Number of frames requested (0 .. WFDB_MAX_PREVIEW_N).
 * @param out_samples 2D array [frame][sig] receiving decoded raw ADC samples.
 * @param out_read    Number of complete frames actually decoded.
 * @return WFDB_OK on success (or clean EOF), WFDB_ERR_READ_DATA on I/O error.
 */
wfdb_err_t wfdb_read_samples(const char *dir_path,
                             const wfdb_rec_info_t *info,
                             u8 num_frames,
                             i32 out_samples[][WFDB_MAX_NSIG],
                             u8 *out_read);

/**
 * @brief Opens a validated WFDB record's data file for looped background
 *        streaming between [start_samp, end_samp).
 * @param dir_path   Canonical directory containing info->data_fname.
 * @param info       Validated record metadata from wfdb_load_record().
 * @param start_samp Starting frame index (0 .. end_samp - 1).
 * @param end_samp   Exclusive ending frame index (start_samp + 1 .. nsamp).
 * @return WFDB_OK on success, WFDB_ERR_READ_DATA on open/seek error.
 */
wfdb_err_t wfdb_bg_open(const char *dir_path,
                        const wfdb_rec_info_t *info,
                        u32 start_samp,
                        u32 end_samp);

/**
 * @brief Reads the next frame and merged per-signal 32-bit annotation masks
 *        from the open background WFDB stream, looping back to start_samp
 *        automatically upon reaching end_samp or EOF.
 * @param info      Validated record metadata matching wfdb_bg_open().
 * @param out_frame Output array receiving info->nsig signed 16-bit samples.
 * @param out_ann   Output array receiving info->nsig 32-bit annotation masks.
 * @return 1U if a frame was produced, 0U on unrecoverable I/O error.
 */
u8 wfdb_bg_next_frame(const wfdb_rec_info_t *info,
                      i16 out_frame[WFDB_MAX_NSIG],
                      u32 out_ann[WFDB_MAX_NSIG]);

/**
 * @brief Closes the background WFDB stream if currently open.
 */
void wfdb_bg_close(void);

/**
 * @brief Classifies a directory file entry for CLI highlighting.
 * @param dir_path  Canonical directory path ("0:" or "0:/dir").
 * @param fname     Filename inside dir_path (e.g., "100.dat", "100.atr").
 * @param ann_cache Loaded annotator cache for dir_path (may be NULL).
 * @return WFDB_ROLE_DATA, WFDB_ROLE_ANNOT, or WFDB_ROLE_OTHER.
 */
wfdb_file_role_t wfdb_classify_file(const char *dir_path,
                                    const char *fname,
                                    const wfdb_ann_cache_t *ann_cache);

#endif /* BME463_WFDB_H */
