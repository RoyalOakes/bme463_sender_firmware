/**
 * @file bme463_wavegen.h
 * @brief Synthetic 12-bit signal generators (wavegen DDS and ECG simulator).
 *
 * @par Traceability
 * - User Needs: UN-02, UN-03
 * - Requirements: SRS-SIG-03, SRS-SIG-06, SRS-SAF-03
 * - Architecture: ARCH-06
 */

#ifndef BME463_WAVEGEN_H
#define BME463_WAVEGEN_H

////////////////////////////////////////////////////////////////////////////////
// INCLUDES
////////////////////////////////////////////////////////////////////////////////

#include "cust_types.h"
#include "bme463_ann.h"

////////////////////////////////////////////////////////////////////////////////
// MACROS
////////////////////////////////////////////////////////////////////////////////

/* 12-bit unipolar DAC output range and midpoint baseline. */
#define WAVEGEN_MID_CODE         2048
#define WAVEGEN_MAX_CODE         4095

/* Default wavegen parameters. */
#define WAVEGEN_DFT_AMP_PCT      100.0f
#define WAVEGEN_DFT_FREQ_HZ      1.0f
#define WAVEGEN_DFT_OFFSET_PCT   50.0f
#define WAVEGEN_DFT_PHASE_DEG    0.0f
#define WAVEGEN_DFT_DUTY_PCT     50.0f
#define WAVEGEN_DFT_FS_HZ        200.0f

/* Default and limit parameters for ecgsim (360 Hz native template rate). */
#define ECGSIM_NATIVE_FS_HZ      360.0f
#define ECGSIM_MIN_BPM           20U
#define ECGSIM_MAX_BPM           240U
#define ECGSIM_DFT_BPM           60U
#define ECGSIM_DFT_AMP_PCT       30.0f

////////////////////////////////////////////////////////////////////////////////
// TYPES
////////////////////////////////////////////////////////////////////////////////

typedef enum {
    WAVEGEN_SHAPE_NONE = 0,
    WAVEGEN_SHAPE_SINE,
    WAVEGEN_SHAPE_SQUARE,
    WAVEGEN_SHAPE_TRIANGLE
} wavegen_shape_t;

typedef struct {
    wavegen_shape_t shape;
    f32             amp_pct;    /* Peak-to-peak % of 12-bit range (0..100). */
    f32             freq_hz;    /* Waveform frequency in Hz (> 0).          */
    f32             offset_pct; /* DC center offset % of rail (0..100).     */
    f32             phase_deg;  /* Initial phase angle in degrees (0..360). */
    f32             duty_pct;   /* Square wave duty cycle % (1..99).        */
} wavegen_cfg_t;

typedef struct {
    f32 phase;
    f32 phase_inc;
    f32 center;
    f32 radius;
    f32 duty_frac;
} wavegen_state_t;

typedef enum {
    ECGSIM_PHASE_TPL_NORM = 0,
    ECGSIM_PHASE_TPL_PVC,
    ECGSIM_PHASE_ISO
} ecgsim_phase_t;

typedef struct {
    u8  enabled;
    u16 bpm;          /* Heart rate in beats per minute (20..240).        */
    f32 amp_pct;      /* Peak-to-peak % of 12-bit range (default 30%).    */
    u8  pvc_enabled;  /* Non-zero if -P flag was specified.               */
    u16 pvc_period;   /* Normal beats before each PVC (0 = all PVC).      */
    u8  skip_enabled; /* Non-zero if -S flag was specified.               */
    u16 skip_period;  /* Normal beats before each SKIP (0 = all SKIP).    */
} ecgsim_cfg_t;

typedef struct {
    ecgsim_phase_t phase;
    f32            tpl_pos;
    f32            tpl_step;
    u32            iso_rem;
    u32            std_iso_samps;
    u32            rr_samps;
    u16            norm_since_pvc;
    u16            norm_since_skip;
    u8             premature_pvc;
    u8             alt_pvc_skip;
} ecgsim_state_t;

////////////////////////////////////////////////////////////////////////////////
// PROTOTYPES
////////////////////////////////////////////////////////////////////////////////

/**
 * @brief Initializes synthetic waveform and ECG simulator module state.
 */
void wavegen_init(void);

/**
 * @brief Returns a lowercase display name for a wavegen shape.
 * @param shape Waveform shape enum.
 * @return Null-terminated string ("sine", "square", "triangle", or "None").
 */
const char *wavegen_shape_name(wavegen_shape_t shape);

/**
 * @brief Populates a wavegen_cfg_t with default parameters for shape.
 * @param cfg   Destination configuration struct.
 * @param shape Waveform shape.
 */
void wavegen_cfg_set_defaults(wavegen_cfg_t *cfg, wavegen_shape_t shape);

/**
 * @brief Prepares runtime DDS phase state from cfg at output rate fs_out.
 * @param state  Runtime state struct to initialize.
 * @param cfg    Waveform configuration.
 * @param fs_out Active playback output sample rate in Hz.
 */
void wavegen_state_reset(wavegen_state_t *state,
                         const wavegen_cfg_t *cfg,
                         f32 fs_out);

/**
 * @brief Generates the next 12-bit sample (0..4095) for a wavegen channel.
 * @param state Runtime DDS state.
 * @param cfg   Waveform configuration.
 * @return Clamped 12-bit sample in [0, 4095] (or 2048 if inactive).
 */
i16 wavegen_step(wavegen_state_t *state, const wavegen_cfg_t *cfg);

/**
 * @brief Populates an ecgsim_cfg_t with default 60 BPM normal sinus settings.
 * @param cfg Destination ECG simulator configuration struct.
 */
void ecgsim_cfg_set_defaults(ecgsim_cfg_t *cfg);

/**
 * @brief Prepares runtime ECG beat scheduler state for cfg at rate fs_out.
 * @param state  Runtime ECG state struct to initialize.
 * @param cfg    ECG simulator configuration.
 * @param fs_out Active playback output sample rate in Hz.
 */
void ecgsim_state_reset(ecgsim_state_t *state,
                        const ecgsim_cfg_t *cfg,
                        f32 fs_out);

/**
 * @brief Generates the next 12-bit ECG sample (0..4095) and synthetic 32-bit
 *        fiducial annotation bitmask (P, QRS, T) for one box.
 * @param state   Runtime ECG state.
 * @param cfg     ECG simulator configuration.
 * @param out_ann Optional destination receiving synthetic annotation mask.
 * @return Clamped 12-bit sample in [0, 4095] (or 2048 if disabled).
 */
i16 ecgsim_step(ecgsim_state_t *state,
                const ecgsim_cfg_t *cfg,
                u32 *out_ann);

#endif /* BME463_WAVEGEN_H */
