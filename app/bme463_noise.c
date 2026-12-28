/**
 * @file bme463_noise.c
 * @brief Real-time per-box additive noise generators for Core 1 streaming.
 *
 * @par Traceability
 * - **User Needs:** UN-02, UN-03
 * - **SRS:** SRS-SIG-04, SRS-SAF-03
 * - **Architecture:** ARCH-07
 */

////////////////////////////////////////////////////////////////////////////////
// INCLUDES
////////////////////////////////////////////////////////////////////////////////

#include "bme463_noise.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

////////////////////////////////////////////////////////////////////////////////
// MACROS
////////////////////////////////////////////////////////////////////////////////

#define NOISE_TWO_PI      6.2831853f
#define NOISE_SIXTY_HZ    60.0f
#define NOISE_PERLIN_WRAP 65536.0f
#define NOISE_SEED_BASE   0x9E3779B9UL

////////////////////////////////////////////////////////////////////////////////
// STATIC FUNCTIONS
////////////////////////////////////////////////////////////////////////////////

/**
 * @brief Steps Xorshift32 PRNG and returns uniform u32.
 * @param rng Non-NULL PRNG state word updated in place.
 * @return Pseudo-random unsigned 32-bit integer.
 */
static u32 noise_xorshift32(u32 *rng) {
    u32 x = *rng;
    if (x == 0U) {
        x = NOISE_SEED_BASE;
    }
    x ^= (x << 13U);
    x ^= (x >> 17U);
    x ^= (x << 5U);
    *rng = x;
    return x;
}

/**
 * @brief Draws a uniform float in [0.0f, 1.0f).
 * @param rng Non-NULL PRNG state word updated in place.
 * @return Uniform pseudo-random float in [0.0f, 1.0f).
 */
static f32 noise_rand_u01(u32 *rng) {
    u32 r = noise_xorshift32(rng);
    return (f32)(r >> 8U) * (1.0f / 16777216.0f);
}

/**
 * @brief Draws a uniform bipolar float in [-1.0f, +1.0f].
 * @param rng Non-NULL PRNG state word updated in place.
 * @return Uniform bipolar pseudo-random float in [-1.0f, +1.0f].
 */
static f32 noise_rand_bipolar(u32 *rng) {
    u32 r = noise_xorshift32(rng);
    return ((f32)(r & 0xFFFFU) * (1.0f / 32767.5f)) - 1.0f;
}

/**
 * @brief Deterministic 1D lattice gradient in [-1.0f, +1.0f] for Perlin noise.
 * @param lattice_x Integer 1D lattice coordinate.
 * @param seed      Per-octave hash seed.
 * @return Deterministic gradient scalar in [-1.0f, +1.0f].
 */
static f32 noise_perlin_grad(u32 lattice_x, u32 seed) {
    u32 h = lattice_x ^ seed;
    h ^= (h >> 16U);
    h *= 0x85EBCA6BUL;
    h ^= (h >> 13U);
    h *= 0xC2B2AE35UL;
    h ^= (h >> 16U);
    return ((f32)(h & 0xFFFFU) * (1.0f / 32767.5f)) - 1.0f;
}

/**
 * @brief Evaluates 1D gradient Perlin octave in [-1.0f, +1.0f].
 * @param x    Continuous 1D phase coordinate.
 * @param seed Per-octave hash seed.
 * @return Interpolated 1D Perlin octave value in [-1.0f, +1.0f].
 */
static f32 noise_perlin_1d(f32 x, u32 seed) {
    f32 xi = floorf(x);
    f32 t = x - xi;
    u32 i0 = (u32)((i32)xi);
    u32 i1 = i0 + 1U;

    f32 g0 = noise_perlin_grad(i0, seed);
    f32 g1 = noise_perlin_grad(i1, seed);
    f32 d0 = g0 * t;
    f32 d1 = g1 * (t - 1.0f);

    /* Quintic fade u = 6t^5 - 15t^4 + 10t^3. */
    f32 u = t * t * t * ((t * ((t * 6.0f) - 15.0f)) + 10.0f);
    f32 v = (d0 + (u * (d1 - d0))) * 2.0f;
    if (v > 1.0f) {
        v = 1.0f;
    } else if (v < -1.0f) {
        v = -1.0f;
    }
    return v;
}

////////////////////////////////////////////////////////////////////////////////
// PUBLIC FUNCTIONS
////////////////////////////////////////////////////////////////////////////////

/**
 * @brief Initializes the noise synthesis subsystem.
 */
void noise_init(void) {
    /* Per-box state structs live inside bme463_stream. */
}

/**
 * @brief Returns a canonical lowercase string name for a noise type.
 * @param type Noise generator type enum.
 * @return Static null-terminated string name (e.g., "perlin", "None").
 */
const char *noise_type_name(noise_type_t type) {
    switch (type) {
        case NOISE_TYPE_SIXTY:
            return "sixty";
        case NOISE_TYPE_PERLIN:
            return "perlin";
        case NOISE_TYPE_WHITE:
            return "white";
        case NOISE_TYPE_PINK:
            return "pink";
        case NOISE_TYPE_IMPULSE:
            return "impulse";
        default:
            return "None";
    }
}

/**
 * @brief Populates a noise configuration struct with safe defaults.
 * @param cfg  Destination config struct.
 * @param type Noise type to assign and initialize defaults for.
 */
void noise_cfg_set_defaults(noise_cfg_t *cfg, noise_type_t type) {
    if (cfg == NULL) {
        return;
    }
    memset(cfg, 0, sizeof(*cfg));
    cfg->type = type;

    switch (type) {
        case NOISE_TYPE_SIXTY:
            cfg->amp_pct = NOISE_DFT_SIXTY_AMP;
            break;
        case NOISE_TYPE_WHITE:
            cfg->amp_pct = NOISE_DFT_WHITE_AMP;
            break;
        case NOISE_TYPE_PERLIN:
            cfg->amp_pct = NOISE_DFT_PERLIN_AMP;
            cfg->freq_hz = NOISE_DFT_PERLIN_FREQ;
            cfg->octaves = NOISE_DFT_PERLIN_OCT;
            cfg->lacunarity = NOISE_DFT_PERLIN_LAC;
            cfg->persistence = NOISE_DFT_PERLIN_PERS;
            break;
        case NOISE_TYPE_PINK:
            cfg->amp_pct = NOISE_DFT_PINK_AMP;
            cfg->octaves = NOISE_DFT_PINK_OCT;
            cfg->exponent = NOISE_DFT_PINK_EXP;
            break;
        case NOISE_TYPE_IMPULSE:
            cfg->amp_pct = NOISE_DFT_IMPULSE_AMP;
            cfg->freq_hz = NOISE_DFT_IMPULSE_FREQ;
            cfg->pulse_width = NOISE_DFT_IMPULSE_WIDTH;
            break;
        default:
            break;
    }
}

/**
 * @brief Resets runtime noise generator state for a box at sample rate fs_out.
 * @param state   Destination runtime state struct.
 * @param cfg     Active noise configuration for this box.
 * @param fs_out  Active output sample rate in Hz.
 * @param box_idx Box index (0..3) used to diversify PRNG seeds across boxes.
 */
void noise_state_reset(noise_state_t *state,
                       const noise_cfg_t *cfg,
                       f32 fs_out,
                       u8 box_idx) {
    if ((state == NULL) || (cfg == NULL)) {
        return;
    }
    memset(state, 0, sizeof(*state));

    state->rng = NOISE_SEED_BASE ^ ((u32)(box_idx + 1U) * 0x45D9F3BUL);
    (void)noise_xorshift32(&state->rng);

    f32 safe_fs = (fs_out > 1.0f) ? fs_out : 200.0f;

    if (cfg->type == NOISE_TYPE_SIXTY) {
        state->phase_inc = NOISE_SIXTY_HZ / safe_fs;
    } else if (cfg->type == NOISE_TYPE_PERLIN) {
        state->phase_inc = cfg->freq_hz / safe_fs;
        u8 oct = cfg->octaves;
        if (oct < 1U) {
            oct = 1U;
        } else if (oct > NOISE_MAX_PERLIN_OCTAVES) {
            oct = NOISE_MAX_PERLIN_OCTAVES;
        }
        f32 amp = 1.0f;
        f32 sum_amp = 0.0f;
        for (u8 k = 0U; k < oct; k++) {
            sum_amp += amp;
            amp *= cfg->persistence;
        }
        state->perlin_norm = (sum_amp > 0.0001f) ? (1.0f / sum_amp) : 1.0f;
    } else if (cfg->type == NOISE_TYPE_PINK) {
        u8 oct = cfg->octaves;
        if (oct < 1U) {
            oct = 1U;
        } else if (oct > NOISE_MAX_PINK_OCTAVES) {
            oct = NOISE_MAX_PINK_OCTAVES;
        }
        f32 var_sum = 0.0f;
        f32 alpha = 1.0f;
        for (u8 k = 0U; k < oct; k++) {
            /* Scale octave amplitude by 2^(k * E / 2) and normalize for
             * low-pass EMA variance alpha / (2 - alpha). */
            f32 ema_rms = sqrtf(alpha / (2.0f - alpha));
            f32 slope_gain = powf(2.0f, (f32)k * (cfg->exponent * 0.5f));
            f32 w = (ema_rms > 0.0001f) ? (slope_gain / ema_rms) : slope_gain;
            state->pink_weights[k] = w;
            var_sum += (w * w);
            alpha *= 0.5f;
        }
        /* Divide by ~2.5 * RMS so peaks stay cleanly within [-1, +1]. */
        f32 rms_total = sqrtf(var_sum);
        state->pink_norm = (rms_total > 0.0001f)
                           ? (1.0f / (2.5f * rms_total)) : 1.0f;
    } else if (cfg->type == NOISE_TYPE_IMPULSE) {
        f32 p = cfg->freq_hz / safe_fs;
        if (p < 0.0f) {
            p = 0.0f;
        } else if (p > 1.0f) {
            p = 1.0f;
        }
        state->impulse_prob = p;
    }
}

/**
 * @brief Generates the next additive signed noise offset in raw signal counts.
 * @param state             Active runtime noise state for this box.
 * @param cfg               Active noise configuration for this box.
 * @param full_scale_counts Full-scale span of the box's signal (e.g., 4096).
 * @return Signed integer delta to add to the box's raw sample.
 */
i32 noise_step(noise_state_t *state,
               const noise_cfg_t *cfg,
               u32 full_scale_counts) {
    if ((state == NULL) || (cfg == NULL) ||
        (cfg->type == NOISE_TYPE_NONE) || (cfg->amp_pct <= 0.0f)) {
        return 0;
    }

    f32 norm = 0.0f;

    switch (cfg->type) {
        case NOISE_TYPE_SIXTY:
            norm = sinf(NOISE_TWO_PI * state->phase);
            state->phase += state->phase_inc;
            if (state->phase >= 1.0f) {
                state->phase = fmodf(state->phase, 1.0f);
            }
            break;

        case NOISE_TYPE_WHITE:
            norm = noise_rand_bipolar(&state->rng);
            break;

        case NOISE_TYPE_PERLIN: {
            u8 oct = cfg->octaves;
            if (oct < 1U) {
                oct = 1U;
            } else if (oct > NOISE_MAX_PERLIN_OCTAVES) {
                oct = NOISE_MAX_PERLIN_OCTAVES;
            }
            f32 sum = 0.0f;
            f32 amp = 1.0f;
            f32 freq_mul = 1.0f;
            for (u8 k = 0U; k < oct; k++) {
                u32 oct_seed = state->rng ^ ((u32)k * 0x9E3779B9UL);
                sum += amp * noise_perlin_1d(state->phase * freq_mul,
                                             oct_seed);
                amp *= cfg->persistence;
                freq_mul *= cfg->lacunarity;
            }
            state->phase += state->phase_inc;
            if (state->phase >= NOISE_PERLIN_WRAP) {
                state->phase -= NOISE_PERLIN_WRAP;
            }
            norm = sum * state->perlin_norm;
            break;
        }

        case NOISE_TYPE_PINK: {
            u8 oct = cfg->octaves;
            if (oct < 1U) {
                oct = 1U;
            } else if (oct > NOISE_MAX_PINK_OCTAVES) {
                oct = NOISE_MAX_PINK_OCTAVES;
            }
            f32 white = noise_rand_bipolar(&state->rng);
            f32 alpha = 1.0f;
            f32 sum = 0.0f;
            for (u8 k = 0U; k < oct; k++) {
                state->pink_lp[k] += alpha * (white - state->pink_lp[k]);
                sum += state->pink_lp[k] * state->pink_weights[k];
                alpha *= 0.5f;
            }
            norm = sum * state->pink_norm;
            break;
        }

        case NOISE_TYPE_IMPULSE:
            if (state->impulse_rem > 0U) {
                state->impulse_rem--;
                norm = state->impulse_val;
            } else if (noise_rand_u01(&state->rng) < state->impulse_prob) {
                u32 sign_bit = noise_xorshift32(&state->rng) & 1U;
                state->impulse_val = (sign_bit != 0U) ? 1.0f : -1.0f;
                u8 w = (cfg->pulse_width >= 1U) ? cfg->pulse_width : 1U;
                state->impulse_rem = (u16)(w - 1U);
                norm = state->impulse_val;
            } else {
                norm = 0.0f;
            }
            break;

        default:
            return 0;
    }

    if (norm > 1.0f) {
        norm = 1.0f;
    } else if (norm < -1.0f) {
        norm = -1.0f;
    }

    f32 radius = 0.5f * (cfg->amp_pct * 0.01f) * (f32)full_scale_counts;
    return (i32)lrintf(norm * radius);
}
