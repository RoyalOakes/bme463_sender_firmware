/**
 * @file bme463_wavegen.c
 * @brief Synthetic 12-bit DDS waveform generator and 360 Hz ECG simulator.
 *
 * @par Traceability
 * - **User Needs:** UN-02, UN-03
 * - **SRS:** SRS-SIG-03, SRS-SIG-06, SRS-SAF-03
 * - **Architecture:** ARCH-06
 */

////////////////////////////////////////////////////////////////////////////////
// INCLUDES
////////////////////////////////////////////////////////////////////////////////

#include "bme463_wavegen.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

////////////////////////////////////////////////////////////////////////////////
// MACROS
////////////////////////////////////////////////////////////////////////////////

#define WAVEGEN_TWO_PI       6.2831853f
#define ECGSIM_TPL_LEN       163U

/* Fiducial peak indices in the 163-pt 360 Hz Normal and PVC templates. */
#define ECGSIM_NORM_P_IDX    15.0f
#define ECGSIM_NORM_R_IDX    54.0f
#define ECGSIM_NORM_T_IDX    131.0f
#define ECGSIM_PVC_QRS_IDX   41.0f
#define ECGSIM_PVC_T_IDX     115.0f

////////////////////////////////////////////////////////////////////////////////
// CONSTANTS
////////////////////////////////////////////////////////////////////////////////

/* Normal sinus P-QRS-T template (163 samples @ 360 Hz, 0..1, baseline 0.5). */
static const f32 ecgsim_tpl_norm[ECGSIM_TPL_LEN] = {
    0.500f, 0.501f, 0.500f, 0.500f, 0.499f, 0.501f, 0.502f,
    0.500f, 0.500f, 0.509f, 0.524f, 0.538f, 0.547f, 0.562f, 0.566f, 0.566f,
    0.566f, 0.557f, 0.552f, 0.543f, 0.533f, 0.524f, 0.519f, 0.509f, 0.505f,
    0.505f, 0.500f, 0.500f, 0.505f, 0.505f, 0.505f, 0.505f, 0.505f, 0.509f,
    0.509f, 0.509f, 0.514f, 0.514f, 0.514f, 0.514f, 0.514f, 0.514f, 0.514f,
    0.514f, 0.514f, 0.514f, 0.528f, 0.552f, 0.595f, 0.657f, 0.742f, 0.842f,
    0.932f, 0.990f, 0.999f, 0.956f, 0.866f, 0.752f, 0.628f, 0.524f, 0.304f,
    0.091f, 0.001f, 0.001f, 0.091f, 0.197f, 0.322f, 0.411f, 0.482f, 0.500f,
    0.505f, 0.509f, 0.505f, 0.505f, 0.505f, 0.505f, 0.500f, 0.500f, 0.500f,
    0.500f, 0.500f, 0.500f, 0.500f, 0.500f, 0.500f, 0.500f, 0.500f, 0.500f,
    0.505f, 0.505f, 0.509f, 0.509f, 0.514f, 0.514f, 0.519f, 0.519f, 0.524f,
    0.528f, 0.533f, 0.538f, 0.538f, 0.543f, 0.547f, 0.547f, 0.552f, 0.552f,
    0.557f, 0.557f, 0.557f, 0.562f, 0.566f, 0.576f, 0.585f, 0.595f, 0.604f,
    0.614f, 0.628f, 0.638f, 0.647f, 0.661f, 0.676f, 0.685f, 0.700f, 0.709f,
    0.723f, 0.733f, 0.747f, 0.757f, 0.761f, 0.766f, 0.771f, 0.771f, 0.776f,
    0.776f, 0.771f, 0.771f, 0.766f, 0.766f, 0.757f, 0.747f, 0.738f, 0.723f,
    0.704f, 0.690f, 0.671f, 0.657f, 0.638f, 0.623f, 0.609f, 0.595f, 0.581f,
    0.566f, 0.557f, 0.547f, 0.538f, 0.533f, 0.524f, 0.514f, 0.509f, 0.505f,
    0.505f, 0.500f, 0.500f
};

/* Premature Ventricular Contraction (PVC) template (163 samples @ 360 Hz). */
static const f32 ecgsim_tpl_pvc[ECGSIM_TPL_LEN] = {
    0.500f, 0.500f, 0.500f, 0.500f, 0.499f, 0.501f, 0.502f, 0.500f,
    0.500f, 0.495f, 0.489f, 0.484f, 0.478f, 0.467f, 0.451f, 0.434f, 0.418f,
    0.407f, 0.396f, 0.385f, 0.374f, 0.363f, 0.352f, 0.341f, 0.319f, 0.297f,
    0.275f, 0.253f, 0.231f, 0.209f, 0.182f, 0.154f, 0.132f, 0.110f, 0.089f,
    0.067f, 0.045f, 0.028f, 0.017f, 0.006f, 0.001f, 0.001f, 0.001f, 0.006f,
    0.012f, 0.023f, 0.039f, 0.061f, 0.083f, 0.116f, 0.149f, 0.193f, 0.237f,
    0.281f, 0.319f, 0.352f, 0.385f, 0.418f, 0.451f, 0.484f, 0.500f, 0.527f,
    0.561f, 0.595f, 0.636f, 0.664f, 0.684f, 0.698f, 0.705f, 0.718f, 0.725f,
    0.739f, 0.746f, 0.752f, 0.752f, 0.759f, 0.759f, 0.766f, 0.766f, 0.773f,
    0.773f, 0.780f, 0.787f, 0.800f, 0.800f, 0.807f, 0.807f, 0.814f, 0.821f,
    0.834f, 0.841f, 0.841f, 0.848f, 0.855f, 0.862f, 0.869f, 0.875f, 0.882f,
    0.889f, 0.896f, 0.903f, 0.909f, 0.923f, 0.930f, 0.937f, 0.944f, 0.950f,
    0.964f, 0.971f, 0.971f, 0.978f, 0.978f, 0.985f, 0.991f, 0.998f, 0.998f,
    0.998f, 0.998f, 0.991f, 0.985f, 0.978f, 0.971f, 0.957f, 0.944f, 0.937f,
    0.923f, 0.909f, 0.896f, 0.875f, 0.855f, 0.834f, 0.821f, 0.807f, 0.787f,
    0.793f, 0.752f, 0.739f, 0.718f, 0.698f, 0.677f, 0.657f, 0.643f, 0.623f,
    0.609f, 0.595f, 0.582f, 0.568f, 0.561f, 0.554f, 0.541f, 0.527f, 0.520f,
    0.513f, 0.513f, 0.507f, 0.507f, 0.500f, 0.500f, 0.500f, 0.500f, 0.500f,
    0.500f, 0.500f
};

////////////////////////////////////////////////////////////////////////////////
// STATIC FUNCTIONS
////////////////////////////////////////////////////////////////////////////////

/**
 * @brief Clamps an integer to the 12-bit DAC code range [0, 4095].
 * @param val Unclamped signed 32-bit sample code.
 * @return Saturated 12-bit sample code in [0, WAVEGEN_MAX_CODE].
 */
static i16 wavegen_clamp12(i32 val) {
    if (val < 0) {
        return 0;
    }
    if (val > WAVEGEN_MAX_CODE) {
        return WAVEGEN_MAX_CODE;
    }
    return (i16)val;
}

/**
 * @brief Linearly interpolates a 163-point ECG template at fractional index.
 * @param tpl Pointer to 163-element normalized template array.
 * @param pos Fractional template index in [0.0f, 162.0f].
 * @return Linearly interpolated normalized template amplitude in [0.0f, 1.0f].
 */
static f32 ecgsim_sample_tpl(const f32 *tpl, f32 pos) {
    if (pos <= 0.0f) {
        return tpl[0];
    }
    u32 i0 = (u32)pos;
    if (i0 >= (ECGSIM_TPL_LEN - 1U)) {
        return tpl[ECGSIM_TPL_LEN - 1U];
    }
    f32 frac = pos - (f32)i0;
    return tpl[i0] + (frac * (tpl[i0 + 1U] - tpl[i0]));
}

/**
 * @brief Selects and schedules the next beat (Normal, PVC, or SKIP).
 *        Collision rule: if both PVC and SKIP trigger on the same beat,
 *        PVC executes first, followed by SKIP on the next beat.
 * @param state Runtime ECG simulator state updated in place.
 * @param cfg   Active ECG simulator configuration.
 */
static void ecgsim_schedule_next_beat(ecgsim_state_t *state,
                                      const ecgsim_cfg_t *cfg) {
    state->tpl_pos = 0.0f;
    state->premature_pvc = 0U;

    /* Handle -P 0 / -S 0 continuous abnormal modes. */
    if ((cfg->pvc_enabled != 0U) && (cfg->pvc_period == 0U) &&
        (cfg->skip_enabled != 0U) && (cfg->skip_period == 0U)) {
        if (state->alt_pvc_skip == 0U) {
            state->alt_pvc_skip = 1U;
            state->phase = ECGSIM_PHASE_TPL_PVC;
        } else {
            state->alt_pvc_skip = 0U;
            state->phase = ECGSIM_PHASE_ISO;
            state->iso_rem = (state->rr_samps > 0U) ? state->rr_samps : 1U;
        }
        return;
    }

    if ((cfg->pvc_enabled != 0U) && (cfg->pvc_period == 0U)) {
        state->phase = ECGSIM_PHASE_TPL_PVC;
        return;
    }

    if ((cfg->skip_enabled != 0U) && (cfg->skip_period == 0U)) {
        state->phase = ECGSIM_PHASE_ISO;
        state->iso_rem = (state->rr_samps > 0U) ? state->rr_samps : 1U;
        return;
    }

    /* PVC check goes BEFORE SKIP check so PVC wins collisions. */
    if ((cfg->pvc_enabled != 0U) &&
        (state->norm_since_pvc >= cfg->pvc_period)) {
        state->norm_since_pvc = 0U;
        state->phase = ECGSIM_PHASE_TPL_PVC;
        state->premature_pvc = 1U;
        return;
    }

    if ((cfg->skip_enabled != 0U) &&
        (state->norm_since_skip >= cfg->skip_period)) {
        state->norm_since_skip = 0U;
        state->phase = ECGSIM_PHASE_ISO;
        state->iso_rem = (state->rr_samps > 0U) ? state->rr_samps : 1U;
        return;
    }

    /* Otherwise emit a Normal beat and advance both normal-beat counters. */
    state->phase = ECGSIM_PHASE_TPL_NORM;
    state->norm_since_pvc++;
    state->norm_since_skip++;
}

////////////////////////////////////////////////////////////////////////////////
// PUBLIC FUNCTIONS
////////////////////////////////////////////////////////////////////////////////

/**
 * @brief Initializes the synthetic waveform and ECG simulator subsystem.
 */
void wavegen_init(void) {
    /* Pure per-box state; initialized via wavegen/ecgsim reset helpers. */
}

/**
 * @brief Returns a lowercase string name for a waveform shape.
 * @param shape Waveform shape enum.
 * @return Static null-terminated string name (e.g., "sine", "None").
 */
const char *wavegen_shape_name(wavegen_shape_t shape) {
    switch (shape) {
        case WAVEGEN_SHAPE_SINE:
            return "sine";
        case WAVEGEN_SHAPE_SQUARE:
            return "square";
        case WAVEGEN_SHAPE_TRIANGLE:
            return "triangle";
        default:
            return "None";
    }
}

/**
 * @brief Populates a wavegen config struct with lab defaults.
 * @param cfg   Destination configuration struct.
 * @param shape Waveform shape to assign.
 */
void wavegen_cfg_set_defaults(wavegen_cfg_t *cfg, wavegen_shape_t shape) {
    if (cfg == NULL) {
        return;
    }
    memset(cfg, 0, sizeof(*cfg));
    cfg->shape = shape;
    cfg->amp_pct = WAVEGEN_DFT_AMP_PCT;
    cfg->freq_hz = WAVEGEN_DFT_FREQ_HZ;
    cfg->offset_pct = WAVEGEN_DFT_OFFSET_PCT;
    cfg->phase_deg = WAVEGEN_DFT_PHASE_DEG;
    cfg->duty_pct = WAVEGEN_DFT_DUTY_PCT;
}

/**
 * @brief Resets runtime DDS oscillator state for a box at sample rate fs_out.
 * @param state  Destination DDS runtime state.
 * @param cfg    Active waveform configuration.
 * @param fs_out Output sample rate in Hz.
 */
void wavegen_state_reset(wavegen_state_t *state,
                         const wavegen_cfg_t *cfg,
                         f32 fs_out) {
    if ((state == NULL) || (cfg == NULL)) {
        return;
    }
    memset(state, 0, sizeof(*state));

    f32 safe_fs = (fs_out > 1.0f) ? fs_out : WAVEGEN_DFT_FS_HZ;
    f32 init_cyc = fmodf(cfg->phase_deg / 360.0f, 1.0f);
    if (init_cyc < 0.0f) {
        init_cyc += 1.0f;
    }

    state->phase = init_cyc;
    state->phase_inc = cfg->freq_hz / safe_fs;
    state->center = (cfg->offset_pct * 0.01f) * (f32)WAVEGEN_MAX_CODE;
    state->radius = 0.5f * (cfg->amp_pct * 0.01f) * (f32)WAVEGEN_MAX_CODE;
    state->duty_frac = cfg->duty_pct * 0.01f;
}

/**
 * @brief Advances the DDS oscillator by one tick and returns a 12-bit sample.
 * @param state Active DDS runtime state.
 * @param cfg   Active waveform configuration.
 * @return 12-bit sample code clamped to [0, 4095].
 */
i16 wavegen_step(wavegen_state_t *state, const wavegen_cfg_t *cfg) {
    if ((state == NULL) || (cfg == NULL) ||
        (cfg->shape == WAVEGEN_SHAPE_NONE)) {
        return (i16)WAVEGEN_MID_CODE;
    }

    f32 p = state->phase;
    f32 bipolar = 0.0f;

    switch (cfg->shape) {
        case WAVEGEN_SHAPE_SINE:
            bipolar = sinf(WAVEGEN_TWO_PI * p);
            break;
        case WAVEGEN_SHAPE_SQUARE:
            bipolar = (p < state->duty_frac) ? 1.0f : -1.0f;
            break;
        case WAVEGEN_SHAPE_TRIANGLE: {
            f32 shifted = p + 0.25f;
            if (shifted >= 1.0f) {
                shifted -= 1.0f;
            }
            bipolar = 1.0f - (4.0f * fabsf(shifted - 0.5f));
            break;
        }
        default:
            return (i16)WAVEGEN_MID_CODE;
    }

    f32 next_p = p + state->phase_inc;
    if (next_p >= 1.0f) {
        next_p = fmodf(next_p, 1.0f);
    }
    state->phase = next_p;

    i32 code = (i32)lrintf(state->center + (state->radius * bipolar));
    return wavegen_clamp12(code);
}

/**
 * @brief Populates an ECG simulator config struct with lab defaults.
 * @param cfg Destination ECG configuration struct.
 */
void ecgsim_cfg_set_defaults(ecgsim_cfg_t *cfg) {
    if (cfg == NULL) {
        return;
    }
    memset(cfg, 0, sizeof(*cfg));
    cfg->enabled = 1U;
    cfg->bpm = ECGSIM_DFT_BPM;
    cfg->amp_pct = ECGSIM_DFT_AMP_PCT;
    cfg->pvc_enabled = 0U;
    cfg->pvc_period = 0U;
    cfg->skip_enabled = 0U;
    cfg->skip_period = 0U;
}

/**
 * @brief Resets runtime ECG beat sequencer state at output rate fs_out.
 * @param state  Destination ECG runtime state.
 * @param cfg    Active ECG configuration.
 * @param fs_out Output sample rate in Hz.
 */
void ecgsim_state_reset(ecgsim_state_t *state,
                        const ecgsim_cfg_t *cfg,
                        f32 fs_out) {
    if ((state == NULL) || (cfg == NULL)) {
        return;
    }
    memset(state, 0, sizeof(*state));

    if (cfg->enabled == 0U) {
        return;
    }

    f32 safe_fs = (fs_out > 1.0f) ? fs_out : ECGSIM_NATIVE_FS_HZ;
    u16 bpm = cfg->bpm;
    if (bpm < ECGSIM_MIN_BPM) {
        bpm = ECGSIM_MIN_BPM;
    } else if (bpm > ECGSIM_MAX_BPM) {
        bpm = ECGSIM_MAX_BPM;
    }

    f32 t_rr = 60.0f / (f32)bpm;
    f32 t_tpl = (f32)ECGSIM_TPL_LEN / ECGSIM_NATIVE_FS_HZ;
    u32 rr_samps = (u32)lrintf(t_rr * safe_fs);
    if (rr_samps < 1U) {
        rr_samps = 1U;
    }
    state->rr_samps = rr_samps;

    if (t_rr >= t_tpl) {
        /* Exact native 453 ms template speed + integer isoelectric pause. */
        state->tpl_step = ECGSIM_NATIVE_FS_HZ / safe_fs;
        u32 tpl_samps = (u32)lrintf(t_tpl * safe_fs);
        state->std_iso_samps = (rr_samps > tpl_samps)
                               ? (rr_samps - tpl_samps) : 0U;
    } else {
        /* >132 BPM: compress template smoothly to hit true target BPM. */
        state->tpl_step = (f32)ECGSIM_TPL_LEN / (t_rr * safe_fs);
        state->std_iso_samps = 0U;
    }

    ecgsim_schedule_next_beat(state, cfg);
}

/**
 * @brief Advances the ECG simulator by one sample and returns a 12-bit code.
 * @param state   Active ECG runtime state.
 * @param cfg     Active ECG configuration.
 * @param out_ann Optional output annotation bitmask for this sample (or NULL).
 * @return 12-bit sample code clamped to [0, 4095].
 */
i16 ecgsim_step(ecgsim_state_t *state,
                const ecgsim_cfg_t *cfg,
                u32 *out_ann) {
    if (out_ann != NULL) {
        *out_ann = 0UL;
    }

    if ((state == NULL) || (cfg == NULL) || (cfg->enabled == 0U)) {
        return (i16)WAVEGEN_MID_CODE;
    }

    f32 norm_v = 0.5f;
    u32 ann_mask = 0UL;

    if (state->phase == ECGSIM_PHASE_ISO) {
        norm_v = 0.5f;
        if (state->iso_rem > 0U) {
            state->iso_rem--;
        }
        if (state->iso_rem == 0U) {
            ecgsim_schedule_next_beat(state, cfg);
        }
    } else {
        u8 is_pvc = (state->phase == ECGSIM_PHASE_TPL_PVC) ? 1U : 0U;
        const f32 *tpl = (is_pvc != 0U) ? ecgsim_tpl_pvc : ecgsim_tpl_norm;
        f32 prev_pos = state->tpl_pos;
        f32 next_pos = prev_pos + state->tpl_step;

        if (is_pvc == 0U) {
            if ((prev_pos <= ECGSIM_NORM_P_IDX) &&
                (next_pos > ECGSIM_NORM_P_IDX)) {
                ann_mask |= ANN_BIT_PWAVE;
            }
            if ((prev_pos <= ECGSIM_NORM_R_IDX) &&
                (next_pos > ECGSIM_NORM_R_IDX)) {
                ann_mask |= (ANN_BIT_QRS_ANY | ANN_BIT_NORMAL);
            }
            if ((prev_pos <= ECGSIM_NORM_T_IDX) &&
                (next_pos > ECGSIM_NORM_T_IDX)) {
                ann_mask |= ANN_BIT_TWAVE;
            }
        } else {
            if ((prev_pos <= ECGSIM_PVC_QRS_IDX) &&
                (next_pos > ECGSIM_PVC_QRS_IDX)) {
                ann_mask |= (ANN_BIT_QRS_ANY | ANN_BIT_PVC);
            }
            if ((prev_pos <= ECGSIM_PVC_T_IDX) &&
                (next_pos > ECGSIM_PVC_T_IDX)) {
                ann_mask |= ANN_BIT_TWAVE;
            }
        }

        norm_v = ecgsim_sample_tpl(tpl, prev_pos);
        state->tpl_pos = next_pos;

        if (state->tpl_pos >= (f32)ECGSIM_TPL_LEN) {
            u8 was_norm = (state->phase == ECGSIM_PHASE_TPL_NORM) ? 1U : 0U;
            u8 next_is_premature_pvc = 0U;

            if ((was_norm != 0U) &&
                (cfg->pvc_enabled != 0U) &&
                (cfg->pvc_period > 0U) &&
                (state->norm_since_pvc >= cfg->pvc_period)) {
                /* Skip pre-PVC baseline so PVC fires prematurely after T. */
                next_is_premature_pvc = 1U;
            }

            u32 pause_samps = state->std_iso_samps;
            if (next_is_premature_pvc != 0U) {
                pause_samps = 0U;
            } else if (state->premature_pvc != 0U) {
                /* Double compensatory pause after a premature PVC. */
                pause_samps = state->std_iso_samps * 2U;
            }

            if (pause_samps > 0U) {
                state->phase = ECGSIM_PHASE_ISO;
                state->iso_rem = pause_samps;
            } else {
                ecgsim_schedule_next_beat(state, cfg);
            }
        }
    }

    if (out_ann != NULL) {
        *out_ann = ann_mask;
    }

    f32 scaled = 0.5f + ((cfg->amp_pct * 0.01f) * (norm_v - 0.5f));
    i32 code = (i32)lrintf(scaled * (f32)WAVEGEN_MAX_CODE);
    return wavegen_clamp12(code);
}
