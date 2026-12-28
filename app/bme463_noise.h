/**
 * @file bme463_noise.h
 * @brief Per-box additive noise generators (sixty, white, Perlin, pink,
 *        impulse).
 *
 * @par Traceability
 * - User Needs: UN-02, UN-03
 * - Requirements: SRS-SIG-04, SRS-SAF-03
 * - Architecture: ARCH-07
 */

#ifndef BME463_NOISE_H
#define BME463_NOISE_H

////////////////////////////////////////////////////////////////////////////////
// INCLUDES
////////////////////////////////////////////////////////////////////////////////

#include "cust_types.h"

////////////////////////////////////////////////////////////////////////////////
// MACROS
////////////////////////////////////////////////////////////////////////////////

/* Limits and defaults for noise types. */
#define NOISE_MAX_PINK_OCTAVES   8U
#define NOISE_MAX_PERLIN_OCTAVES 6U
#define NOISE_MAX_IMPULSE_WIDTH  100U

#define NOISE_DFT_SIXTY_AMP      10.0f
#define NOISE_DFT_WHITE_AMP      10.0f

#define NOISE_DFT_PERLIN_AMP     20.0f
#define NOISE_DFT_PERLIN_FREQ    0.25f
#define NOISE_DFT_PERLIN_OCT     3U
#define NOISE_DFT_PERLIN_LAC     2.0f
#define NOISE_DFT_PERLIN_PERS    0.5f

#define NOISE_DFT_PINK_AMP       10.0f
#define NOISE_DFT_PINK_OCT       5U
#define NOISE_DFT_PINK_EXP       1.0f

#define NOISE_DFT_IMPULSE_AMP    50.0f
#define NOISE_DFT_IMPULSE_FREQ   1.0f
#define NOISE_DFT_IMPULSE_WIDTH  1U

////////////////////////////////////////////////////////////////////////////////
// TYPES
////////////////////////////////////////////////////////////////////////////////

typedef enum {
    NOISE_TYPE_NONE = 0,
    NOISE_TYPE_SIXTY,
    NOISE_TYPE_PERLIN,
    NOISE_TYPE_WHITE,
    NOISE_TYPE_PINK,
    NOISE_TYPE_IMPULSE
} noise_type_t;

typedef struct {
    noise_type_t type;
    f32          amp_pct;      /* Peak-to-peak % of box full-scale range. */
    f32          freq_hz;      /* Perlin base Hz or Impulse mean rate Hz. */
    u8           octaves;      /* Octaves for Perlin (1..6) / Pink (1..8).*/
    f32          lacunarity;   /* Perlin octave freq multiplier (> 0).    */
    f32          persistence;  /* Perlin octave amp multiplier (0..1).    */
    f32          exponent;     /* Pink spectral exponent E in 1/f^E.      */
    u8           pulse_width;  /* Impulse duration in samples (1..100).   */
} noise_cfg_t;

typedef struct {
    u32 rng;
    f32 phase;
    f32 phase_inc;
    f32 pink_lp[NOISE_MAX_PINK_OCTAVES];
    f32 pink_weights[NOISE_MAX_PINK_OCTAVES];
    f32 pink_norm;
    f32 perlin_norm;
    f32 impulse_prob;
    f32 impulse_val;
    u16 impulse_rem;
} noise_state_t;

////////////////////////////////////////////////////////////////////////////////
// PROTOTYPES
////////////////////////////////////////////////////////////////////////////////

/**
 * @brief Initializes global noise module state.
 */
void noise_init(void);

/**
 * @brief Returns a short display name for a noise type.
 * @param type Noise enum value.
 * @return Null-terminated string ("sixty", "perlin", "white", "pink", etc.).
 */
const char *noise_type_name(noise_type_t type);

/**
 * @brief Populates cfg with default parameters for the specified noise type.
 * @param cfg  Destination noise configuration struct.
 * @param type Selected noise type.
 */
void noise_cfg_set_defaults(noise_cfg_t *cfg, noise_type_t type);

/**
 * @brief Resets runtime state for one box's noise generator at rate fs_out.
 * @param state   Destination runtime state struct.
 * @param cfg     Noise configuration for this box.
 * @param fs_out  Active output sample rate in Hz.
 * @param box_idx Box index (0..3) used to decorrelate PRNG seeds across boxes.
 */
void noise_state_reset(noise_state_t *state,
                       const noise_cfg_t *cfg,
                       f32 fs_out,
                       u8 box_idx);

/**
 * @brief Generates the next additive signed integer noise delta for one box.
 * @param state             Runtime noise state for this box.
 * @param cfg               Noise configuration for this box.
 * @param full_scale_counts Full-scale count span of the box (e.g., 4096).
 * @return Signed additive offset to sum onto the box's signal sample.
 */
i32 noise_step(noise_state_t *state,
               const noise_cfg_t *cfg,
               u32 full_scale_counts);

#endif /* BME463_NOISE_H */
