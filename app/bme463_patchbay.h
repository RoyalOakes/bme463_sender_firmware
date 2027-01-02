/**
 * @file bme463_patchbay.h
 * @brief Core 0 exclusive source mode, 4-box routing (A..D), resampler,
 *        and Core 0 -> Core 1 FIFO feeder.
 *
 * @par Traceability
 * - User Needs: UN-01, UN-02, UN-03
 * - Requirements: SRS-RT-01, SRS-RT-04, SRS-SIG-01..05, SRS-SIG-07,
 *                 SRS-SYS-02
 * - Architecture: ARCH-08
 */

#ifndef BME463_PATCHBAY_H
#define BME463_PATCHBAY_H

////////////////////////////////////////////////////////////////////////////////
// INCLUDES
////////////////////////////////////////////////////////////////////////////////

#include "cust_types.h"
#include "bme463_noise.h"
#include "bme463_wavegen.h"
#include "bme463_wfdb.h"

////////////////////////////////////////////////////////////////////////////////
// MACROS
////////////////////////////////////////////////////////////////////////////////

/* Number of output boxes matching DAC channels A..D and SPI channels 0..3. */
#define PATCHBAY_NUM_BOXES    4U

/* Bitmask selecting all 4 boxes (A | B | C | D). */
#define PATCHBAY_ALL_BOX_MASK 0x0FU

////////////////////////////////////////////////////////////////////////////////
// TYPES
////////////////////////////////////////////////////////////////////////////////

typedef enum {
    PATCHBAY_MODE_NONE = 0,
    PATCHBAY_MODE_RECORD,
    PATCHBAY_MODE_WAVEGEN,
    PATCHBAY_MODE_ECGSIM
} patchbay_mode_t;

typedef enum {
    PATCHBAY_BOX_A = 0,
    PATCHBAY_BOX_B = 1,
    PATCHBAY_BOX_C = 2,
    PATCHBAY_BOX_D = 3
} patchbay_box_id_t;

typedef enum {
    PATCHBAY_INTERP_ZOH = 0,
    PATCHBAY_INTERP_LINEAR = 1
} patchbay_interp_t;

////////////////////////////////////////////////////////////////////////////////
// PROTOTYPES
////////////////////////////////////////////////////////////////////////////////

/**
 * @brief Initializes the 4-box output patchbay and source state on Core 0.
 */
void patchbay_init(void);

/**
 * @brief Non-blocking Core 0 service hook to top off the Core 0->1 FIFO.
 */
void patchbay_service(void);

/**
 * @brief Polls and clears any asynchronous mid-playback microSD read fault.
 * @return 1U if an SD read error halted playback since last check, 0U else.
 */
u8 patchbay_consume_sd_fault(void);

/**
 * @brief Emits yellow Nyquist aliasing warnings for any active WAVEGEN box
 *        whose frequency is >= 0.5 * pb_fs_out.
 */
void patchbay_warn_nyquist(void);

/**
 * @brief Returns the active exclusive signal source mode.
 * @return Current patchbay_mode_t enum value.
 */
patchbay_mode_t patchbay_get_mode(void);

/**
 * @brief Returns an uppercase label for a patchbay mode (e.g., "WAVEGEN").
 * @param mode Patchbay mode enum value.
 * @return Static null-terminated uppercase mode string.
 */
const char *patchbay_mode_name(patchbay_mode_t mode);

/**
 * @brief Returns the configured playback sample rate in Hz.
 * @return Output sample rate in Hz.
 */
f32 patchbay_get_fs_out(void);

/**
 * @brief Returns the currently loaded WFDB record metadata if in RECORD mode.
 * @return Pointer to loaded wfdb_rec_info_t, or NULL if not in RECORD mode.
 */
const wfdb_rec_info_t *patchbay_get_rec_info(void);

/**
 * @brief Loads a validated WFDB record into the patchbay, switching mode to
 *        PATCHBAY_MODE_RECORD and preserving per-box noise settings.
 * @param dir_path Canonical directory containing the record.
 * @param rec      Validated WFDB record metadata.
 * @param box_sigs Array of 1-based signal indices (1..nsig, or 0 for empty).
 */
void patchbay_load_record(const char *dir_path,
                          const wfdb_rec_info_t *rec,
                          const u8 box_sigs[PATCHBAY_NUM_BOXES]);

/**
 * @brief Configures wavegen DDS signal parameters on the selected box mask,
 *        switching mode to PATCHBAY_MODE_WAVEGEN if needed.
 * @param box_mask 4-bit mask of boxes A..D (bits 0..3).
 * @param cfg      Waveform configuration to assign.
 */
void patchbay_set_wavegen(u8 box_mask, const wavegen_cfg_t *cfg);

/**
 * @brief Configures simulated ECG signal parameters on the selected box mask,
 *        switching mode to PATCHBAY_MODE_ECGSIM if needed.
 * @param box_mask 4-bit mask of boxes A..D (bits 0..3).
 * @param cfg      ECG simulator configuration to assign.
 */
void patchbay_set_ecgsim(u8 box_mask, const ecgsim_cfg_t *cfg);

/**
 * @brief Assigns an additive noise configuration to the selected box mask
 *        (persists across signal/mode changes and updates live if playing).
 * @param box_mask 4-bit mask of boxes A..D (bits 0..3).
 * @param cfg      Noise configuration to assign.
 */
void patchbay_set_noise(u8 box_mask, const noise_cfg_t *cfg);

/**
 * @brief Clears signal assignments on the selected box mask without altering
 *        any box's noise slot. Resets mode to NONE if all 4 boxes are empty.
 * @param box_mask 4-bit mask of boxes A..D (bits 0..3).
 */
void patchbay_clear_signals(u8 box_mask);

/**
 * @brief Clears additive noise assignments on the selected box mask (updates
 *        live if playing) without altering any signal slots.
 * @param box_mask 4-bit mask of boxes A..D (bits 0..3).
 */
void patchbay_clear_noise(u8 box_mask);

/**
 * @brief Stops playback and resets all signal slots, noise slots, mode, and
 *        playback settings to defaults.
 */
void patchbay_clear_all(void);

/**
 * @brief Halts active PhysioNet playback, closes open WFDB files, and unloads
 *        any loaded record back to PATCHBAY_MODE_NONE (preserving noise).
 */
void patchbay_unload_record(void);

/**
 * @brief Updates sticky playback parameters prior to calling patchbay_play().
 * @param set_fs     Non-zero to update output sample rate to fs_out.
 * @param fs_out     New output sample rate in Hz (10..1000).
 * @param set_interp Non-zero to update resampler interpolation mode.
 * @param interp     New interpolation mode (ZOH or LINEAR).
 * @param set_bounds Non-zero to update RECORD loop sample bounds.
 * @param start_samp Inclusive starting sample index.
 * @param end_samp   Exclusive ending sample index (> start_samp).
 */
void patchbay_configure_play(u8 set_fs,
                             f32 fs_out,
                             u8 set_interp,
                             patchbay_interp_t interp,
                             u8 set_bounds,
                             u32 start_samp,
                             u32 end_samp);

/**
 * @brief Starts (or restarts) non-blocking background playback using the
 *        patchbay's current signals, noises, and sticky playback settings.
 * @return 1U if playback started, 0U on error (error message printed).
 */
u8 patchbay_play(void);

/**
 * @brief Stops background playback and closes any open background WFDB file.
 */
void patchbay_stop(void);

/**
 * @brief Queries whether background playback is currently active.
 * @return 1U if playing, 0U if stopped.
 */
u8 patchbay_is_playing(void);

/**
 * @brief Prints the compact 7-bit ASCII (<80-col) patchbay status table.
 */
void patchbay_print_status(void);

#endif /* BME463_PATCHBAY_H */
