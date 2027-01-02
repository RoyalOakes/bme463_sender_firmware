/**
 * @file bme463_patchbay.c
 * @brief Core 0 exclusive source mode, 4-box routing (A..D), resampler,
 *        and Core 0 -> Core 1 FIFO feeder.
 *
 * @par Traceability
 * - **User Needs:** UN-01, UN-02, UN-03
 * - **SRS:** SRS-RT-01, SRS-RT-04, SRS-SIG-01, SRS-SIG-02, SRS-SIG-03,
 *            SRS-SIG-04, SRS-SIG-05, SRS-SIG-07, SRS-SYS-02
 * - **Architecture:** ARCH-08
 */

////////////////////////////////////////////////////////////////////////////////
// INCLUDES
////////////////////////////////////////////////////////////////////////////////

#include "bme463_patchbay.h"

#include <inttypes.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include "ansi_terminal.h"
#include "bme463_stream.h"
#include "hw_config.h"
#include "sd_card.h"

////////////////////////////////////////////////////////////////////////////////
// MACROS
////////////////////////////////////////////////////////////////////////////////

/* Maximum frames pre-filled into the FIFO before launching Core 1. */
#define PB_PREFILL_MAX_FRAMES  512U
#define PB_PREFILL_MIN_FRAMES  4U

/* Maximum frames generated per main-loop service pass to keep CLI snappy. */
#define PB_SERVICE_BATCH       64U

/* Minimum FIFO depth floor for low sample rates (e.g., 1..4 SPS). */
#define PB_MIN_TARGET_DEPTH    16U

/* Safety cap on input WFDB steps consumed per single resampled frame
 * (allows downsampling a 1000 Hz record all the way down to 1 SPS). */
#define PB_MAX_RESAMP_ADVANCE  1024U

/* Buffer sizes for 7-bit ASCII status formatting (< 80 cols). */
#define PB_STR_BUF_SIZE        64U
#define PB_NUM_BUF_SIZE        20U
#define PB_MIN_SIG_COL_W       12U
#define PB_MAX_SIG_COL_W       38U
#define PB_REC_LABEL_MAX       18U

/* Signed 16-bit bounds for interpolated WFDB samples. */
#define PB_I16_MIN             (-32768)
#define PB_I16_MAX             32767

////////////////////////////////////////////////////////////////////////////////
// STATIC VARIABLES
////////////////////////////////////////////////////////////////////////////////

/* Exclusive active signal source mode. */
static patchbay_mode_t pb_mode = PATCHBAY_MODE_NONE;

/* Sticky playback settings preserved across play/stop cycles. */
static f32               pb_fs_out     = WAVEGEN_DFT_FS_HZ;
static patchbay_interp_t pb_interp     = PATCHBAY_INTERP_ZOH;
static u32               pb_start_samp = 0U;
static u32               pb_end_samp   = 0U;

/* Loaded PhysioNet WFDB record metadata and per-box 1-based signal routing. */
static char            pb_rec_dir[WFDB_PATH_SIZE];
static wfdb_rec_info_t pb_rec_info;
static wfdb_rec_ann_t  pb_rec_anns[WFDB_MAX_ANN_EXTS];
static u8              pb_rec_ann_count = 0U;
static u8              pb_rec_box_sig[PATCHBAY_NUM_BOXES];

/* Core 0 resampler state for WFDB background streaming. */
static i16 pb_rec_prev[WFDB_MAX_NSIG];
static i16 pb_rec_curr[WFDB_MAX_NSIG];
static u32 pb_ann_prev[WFDB_MAX_NSIG];
static u32 pb_ann_curr[WFDB_MAX_NSIG];
static u32 pb_ann_pend_imp[WFDB_MAX_NSIG];
static f64 pb_resamp_pos  = 0.0;
static f64 pb_resamp_step = 1.0;
static u8  pb_sd_fault_latched = 0U;
static u8  pb_sd_fault_event   = 0U;

/* Per-box synthetic signal configurations and runtime states. */
static wavegen_cfg_t   pb_wave_cfg[PATCHBAY_NUM_BOXES];
static wavegen_state_t pb_wave_st[PATCHBAY_NUM_BOXES];
static ecgsim_cfg_t    pb_ecg_cfg[PATCHBAY_NUM_BOXES];
static ecgsim_state_t  pb_ecg_st[PATCHBAY_NUM_BOXES];

/* Per-box persistent additive noise configurations. */
static noise_cfg_t pb_noise_cfg[PATCHBAY_NUM_BOXES];

////////////////////////////////////////////////////////////////////////////////
// STATIC FUNCTIONS
////////////////////////////////////////////////////////////////////////////////

/**
 * @brief Clamps an output sample rate into [STREAM_MIN_FS_HZ..MAX].
 * @param fs Candidate sample rate in Hz.
 * @return Clamped sample rate in Hz.
 */
static f32 pb_clamp_fs(f32 fs) {
    if (fs < STREAM_MIN_FS_HZ) {
        return STREAM_MIN_FS_HZ;
    }
    if (fs > STREAM_MAX_FS_HZ) {
        return STREAM_MAX_FS_HZ;
    }
    return fs;
}

/**
 * @brief Formats a floating-point value with up to 2 decimal places,
 *        stripping trailing fractional zeros.
 * @param buf Destination string buffer.
 * @param sz  Capacity of buf in bytes.
 * @param val Floating-point number to format.
 */
static void pb_fmt_f32(char *buf, size_t sz, f32 val) {
    if ((buf == NULL) || (sz == 0U)) {
        return;
    }

    (void)snprintf(buf, sz, "%.2f", (double)val);
    char *dot = strchr(buf, '.');
    if (dot != NULL) {
        size_t len = strlen(buf);
        while ((len > 0U) && (buf[len - 1U] == '0')) {
            buf[len - 1U] = '\0';
            len--;
        }
        if ((len > 0U) && (buf[len - 1U] == '.')) {
            buf[len - 1U] = '\0';
        }
    }
    if (strcmp(buf, "-0") == 0) {
        buf[0] = '0';
        buf[1] = '\0';
    }
}

/**
 * @brief Resets all 4 signal slots without modifying any noise slot.
 */
static void pb_wipe_all_signals(void) {
    wfdb_bg_close();
    memset(pb_rec_dir, 0, sizeof(pb_rec_dir));
    memset(&pb_rec_info, 0, sizeof(pb_rec_info));
    memset(pb_rec_anns, 0, sizeof(pb_rec_anns));
    pb_rec_ann_count = 0U;
    memset(pb_rec_box_sig, 0, sizeof(pb_rec_box_sig));
    memset(pb_rec_prev, 0, sizeof(pb_rec_prev));
    memset(pb_rec_curr, 0, sizeof(pb_rec_curr));
    memset(pb_ann_prev, 0, sizeof(pb_ann_prev));
    memset(pb_ann_curr, 0, sizeof(pb_ann_curr));
    memset(pb_ann_pend_imp, 0, sizeof(pb_ann_pend_imp));

    for (u8 b = 0U; b < PATCHBAY_NUM_BOXES; b++) {
        wavegen_cfg_set_defaults(&pb_wave_cfg[b], WAVEGEN_SHAPE_NONE);
        memset(&pb_wave_st[b], 0, sizeof(pb_wave_st[b]));
        ecgsim_cfg_set_defaults(&pb_ecg_cfg[b]);
        pb_ecg_cfg[b].enabled = 0U;
        memset(&pb_ecg_st[b], 0, sizeof(pb_ecg_st[b]));
    }
}

/**
 * @brief Checks whether box b currently holds an active signal source.
 * @param b Box index (0..3).
 * @return 1U if box b has a signal assigned, 0U if empty.
 */
static u8 pb_box_has_signal(u8 b) {
    if (b >= PATCHBAY_NUM_BOXES) {
        return 0U;
    }

    if (pb_mode == PATCHBAY_MODE_RECORD) {
        return (pb_rec_box_sig[b] != 0U) ? 1U : 0U;
    }
    if (pb_mode == PATCHBAY_MODE_WAVEGEN) {
        return (pb_wave_cfg[b].shape != WAVEGEN_SHAPE_NONE) ? 1U : 0U;
    }
    if (pb_mode == PATCHBAY_MODE_ECGSIM) {
        return (pb_ecg_cfg[b].enabled != 0U) ? 1U : 0U;
    }
    return 0U;
}

/**
 * @brief Checks if any box has an active signal or active additive noise.
 * @return 1U if at least one signal or noise generator is configured.
 */
static u8 pb_has_any_content(void) {
    for (u8 b = 0U; b < PATCHBAY_NUM_BOXES; b++) {
        if (pb_box_has_signal(b) != 0U) {
            return 1U;
        }
        if (pb_noise_cfg[b].type != NOISE_TYPE_NONE) {
            return 1U;
        }
    }
    return 0U;
}

/**
 * @brief Generates one 4-channel output frame at pb_fs_out on Core 0.
 * @param out Destination 4-channel stream frame.
 */
static void pb_produce_frame(stream_frame_t *out) {
    if (out == NULL) {
        return;
    }

    if (pb_mode == PATCHBAY_MODE_RECORD) {
        u16 guard = 0U;
        while ((pb_resamp_pos >= 1.0) && (guard < PB_MAX_RESAMP_ADVANCE)) {
            memcpy(pb_rec_prev, pb_rec_curr, sizeof(pb_rec_prev));
            memcpy(pb_ann_prev, pb_ann_curr, sizeof(pb_ann_prev));
            for (u8 s = 0U; s < pb_rec_info.nsig; s++) {
                pb_ann_pend_imp[s] |= (pb_ann_prev[s] & ANN_IMPULSE_MASK);
            }
            if (wfdb_bg_next_frame(&pb_rec_info,
                                   pb_rec_curr,
                                   pb_ann_curr) == 0U) {
                pb_sd_fault_latched = 1U;
                pb_resamp_pos = 0.0;
                break;
            }
            pb_resamp_pos -= 1.0;
            guard++;
        }

        /* Broadcast ANN_BIT_LOOP_START to all 4 channels (including empty
         * boxes) whenever start_samp is emitted. */
        u32 loop_pulse = pb_ann_pend_imp[0] & ANN_BIT_LOOP_START;
        f32 frac = (f32)pb_resamp_pos;
        for (u8 b = 0U; b < PATCHBAY_NUM_BOXES; b++) {
            u8 sig_num = pb_rec_box_sig[b];
            if ((sig_num == 0U) || (sig_num > pb_rec_info.nsig)) {
                out->ch[b]  = (i16)WAVEGEN_MID_CODE;
                out->ann[b] = loop_pulse;
            } else {
                u8 s = (u8)(sig_num - 1U);
                if (pb_interp == PATCHBAY_INTERP_LINEAR) {
                    f32 v0 = (f32)pb_rec_prev[s];
                    f32 v1 = (f32)pb_rec_curr[s];
                    f32 interp_v = v0 + (frac * (v1 - v0));
                    i32 rounded = (interp_v >= 0.0f)
                                  ? (i32)(interp_v + 0.5f)
                                  : (i32)(interp_v - 0.5f);
                    if (rounded < PB_I16_MIN) {
                        rounded = PB_I16_MIN;
                    } else if (rounded > PB_I16_MAX) {
                        rounded = PB_I16_MAX;
                    }
                    out->ch[b] = (i16)rounded;
                } else {
                    out->ch[b] = pb_rec_prev[s];
                }
                out->ann[b] = pb_ann_pend_imp[s] |
                              (pb_ann_prev[s] & ANN_STATE_MASK) |
                              loop_pulse;
            }
        }

        memset(pb_ann_pend_imp, 0, sizeof(pb_ann_pend_imp));
        pb_resamp_pos += pb_resamp_step;
        return;
    }

    if (pb_mode == PATCHBAY_MODE_WAVEGEN) {
        for (u8 b = 0U; b < PATCHBAY_NUM_BOXES; b++) {
            if (pb_wave_cfg[b].shape != WAVEGEN_SHAPE_NONE) {
                out->ch[b] = wavegen_step(&pb_wave_st[b], &pb_wave_cfg[b]);
            } else {
                out->ch[b] = (i16)WAVEGEN_MID_CODE;
            }
            out->ann[b] = 0UL;
        }
        return;
    }

    if (pb_mode == PATCHBAY_MODE_ECGSIM) {
        for (u8 b = 0U; b < PATCHBAY_NUM_BOXES; b++) {
            if (pb_ecg_cfg[b].enabled != 0U) {
                u32 ecg_ann = 0UL;
                out->ch[b]  = ecgsim_step(&pb_ecg_st[b],
                                          &pb_ecg_cfg[b],
                                          &ecg_ann);
                out->ann[b] = ecg_ann;
            } else {
                out->ch[b]  = (i16)WAVEGEN_MID_CODE;
                out->ann[b] = 0UL;
            }
        }
        return;
    }

    for (u8 b = 0U; b < PATCHBAY_NUM_BOXES; b++) {
        out->ch[b]  = (i16)WAVEGEN_MID_CODE;
        out->ann[b] = 0UL;
    }
}

/**
 * @brief Formats one box's visible signal summary string (without ANSI codes).
 * @param b   Box index (0..3).
 * @param buf Output character buffer.
 * @param sz  Capacity of buf in bytes.
 */
static void pb_format_sig_str(u8 b, char *buf, size_t sz) {
    if ((buf == NULL) || (sz == 0U)) {
        return;
    }

    if ((b >= PATCHBAY_NUM_BOXES) || (pb_box_has_signal(b) == 0U)) {
        (void)snprintf(buf, sz, "None");
        return;
    }

    if (pb_mode == PATCHBAY_MODE_RECORD) {
        u8 sig_num = pb_rec_box_sig[b];
        const char *desc = pb_rec_info.sigs[sig_num - 1U].desc;
        (void)snprintf(buf, sz, "[%u] %.*s",
                       (u16)sig_num,
                       (int)PB_REC_LABEL_MAX,
                       desc);
        return;
    }

    if (pb_mode == PATCHBAY_MODE_WAVEGEN) {
        const wavegen_cfg_t *c = &pb_wave_cfg[b];
        char a_s[PB_NUM_BUF_SIZE];
        char f_s[PB_NUM_BUF_SIZE];
        char o_s[PB_NUM_BUF_SIZE];
        char p_s[PB_NUM_BUF_SIZE];
        pb_fmt_f32(a_s, sizeof(a_s), c->amp_pct);
        pb_fmt_f32(f_s, sizeof(f_s), c->freq_hz);
        pb_fmt_f32(o_s, sizeof(o_s), c->offset_pct);
        pb_fmt_f32(p_s, sizeof(p_s), c->phase_deg);

        if (c->shape == WAVEGEN_SHAPE_SQUARE) {
            char d_s[PB_NUM_BUF_SIZE];
            pb_fmt_f32(d_s, sizeof(d_s), c->duty_pct);
            (void)snprintf(buf, sz, "%s (A=%s,F=%s,O=%s,P=%s,D=%s)",
                           wavegen_shape_name(c->shape),
                           a_s, f_s, o_s, p_s, d_s);
        } else {
            (void)snprintf(buf, sz, "%s (A=%s,F=%s,O=%s,P=%s)",
                           wavegen_shape_name(c->shape),
                           a_s, f_s, o_s, p_s);
        }
        return;
    }

    if (pb_mode == PATCHBAY_MODE_ECGSIM) {
        const ecgsim_cfg_t *c = &pb_ecg_cfg[b];
        char a_s[PB_NUM_BUF_SIZE];
        pb_fmt_f32(a_s, sizeof(a_s), c->amp_pct);

        if ((c->pvc_enabled != 0U) && (c->skip_enabled != 0U)) {
            (void)snprintf(buf, sz, "ecg (R=%u,A=%s,P=%u,S=%u)",
                           (u16)c->bpm, a_s,
                           (u16)c->pvc_period, (u16)c->skip_period);
        } else if (c->pvc_enabled != 0U) {
            (void)snprintf(buf, sz, "ecg (R=%u,A=%s,P=%u)",
                           (u16)c->bpm, a_s, (u16)c->pvc_period);
        } else if (c->skip_enabled != 0U) {
            (void)snprintf(buf, sz, "ecg (R=%u,A=%s,S=%u)",
                           (u16)c->bpm, a_s, (u16)c->skip_period);
        } else {
            (void)snprintf(buf, sz, "ecg (R=%u,A=%s)",
                           (u16)c->bpm, a_s);
        }
        return;
    }

    (void)snprintf(buf, sz, "None");
}

/**
 * @brief Formats one box's visible noise summary string.
 * @param b   Box index (0..3).
 * @param buf Output character buffer.
 * @param sz  Capacity of buf in bytes.
 */
static void pb_format_noise_str(u8 b, char *buf, size_t sz) {
    if ((buf == NULL) || (sz == 0U)) {
        return;
    }

    if (b >= PATCHBAY_NUM_BOXES) {
        (void)snprintf(buf, sz, "None");
        return;
    }

    const noise_cfg_t *c = &pb_noise_cfg[b];
    char a_s[PB_NUM_BUF_SIZE];
    pb_fmt_f32(a_s, sizeof(a_s), c->amp_pct);

    switch (c->type) {
        case NOISE_TYPE_SIXTY:
        case NOISE_TYPE_WHITE:
            (void)snprintf(buf, sz, "%s (A=%s)",
                           noise_type_name(c->type), a_s);
            break;

        case NOISE_TYPE_PERLIN: {
            char f_s[PB_NUM_BUF_SIZE];
            char l_s[PB_NUM_BUF_SIZE];
            char p_s[PB_NUM_BUF_SIZE];
            pb_fmt_f32(f_s, sizeof(f_s), c->freq_hz);
            pb_fmt_f32(l_s, sizeof(l_s), c->lacunarity);
            pb_fmt_f32(p_s, sizeof(p_s), c->persistence);
            (void)snprintf(buf, sz, "perlin (A=%s,F=%s,N=%u,L=%s,P=%s)",
                           a_s, f_s, (u16)c->octaves, l_s, p_s);
            break;
        }

        case NOISE_TYPE_PINK: {
            char e_s[PB_NUM_BUF_SIZE];
            pb_fmt_f32(e_s, sizeof(e_s), c->exponent);
            (void)snprintf(buf, sz, "pink (A=%s,N=%u,E=%s)",
                           a_s, (u16)c->octaves, e_s);
            break;
        }

        case NOISE_TYPE_IMPULSE: {
            char f_s[PB_NUM_BUF_SIZE];
            pb_fmt_f32(f_s, sizeof(f_s), c->freq_hz);
            (void)snprintf(buf, sz, "impulse (A=%s,F=%s,W=%u)",
                           a_s, f_s, (u16)c->pulse_width);
            break;
        }

        case NOISE_TYPE_NONE:
        default:
            (void)snprintf(buf, sz, "None");
            break;
    }
}

////////////////////////////////////////////////////////////////////////////////
// PUBLIC FUNCTIONS
////////////////////////////////////////////////////////////////////////////////

/**
 * @brief Initializes the 4-box patchbay to empty signal and noise slots.
 */
void patchbay_init(void) {
    wavegen_init();
    noise_init();
    pb_mode       = PATCHBAY_MODE_NONE;
    pb_fs_out     = WAVEGEN_DFT_FS_HZ;
    pb_interp     = PATCHBAY_INTERP_ZOH;
    pb_start_samp = 0U;
    pb_end_samp   = 0U;

    pb_wipe_all_signals();
    for (u8 b = 0U; b < PATCHBAY_NUM_BOXES; b++) {
        noise_cfg_set_defaults(&pb_noise_cfg[b], NOISE_TYPE_NONE);
    }
}

/**
 * @brief Non-blocking Core 0 background feeder that tops off the SPSC FIFO.
 */
void patchbay_service(void) {
    if (stream_is_running() == 0U) {
        return;
    }

    /* Cap queued depth to ~4.1 s of audio so low rates (e.g., 1 SPS) stay
     * responsive while 1000 SPS uses the full 4095-frame SD cushion. */
    u32 target_depth = (u32)((pb_fs_out * 4.1f) + 0.5f);
    if (target_depth < PB_MIN_TARGET_DEPTH) {
        target_depth = PB_MIN_TARGET_DEPTH;
    } else if (target_depth > (STREAM_FIFO_FRAMES - 1U)) {
        target_depth = STREAM_FIFO_FRAMES - 1U;
    }

    u32 queued = stream_queued_frames();
    if (queued >= target_depth) {
        return;
    }

    u32 needed = target_depth - queued;
    u32 free_slots = stream_free_space();
    if (needed > free_slots) {
        needed = free_slots;
    }
    u32 count = (needed < PB_SERVICE_BATCH) ? needed : PB_SERVICE_BATCH;

    for (u32 i = 0U; i < count; i++) {
        stream_frame_t frame;
        pb_produce_frame(&frame);
        if (pb_sd_fault_latched != 0U) {
            pb_sd_fault_latched = 0U;
            patchbay_unload_record();
            pb_sd_fault_event = 1U;
            return;
        }
        if (stream_push_frame(&frame) == 0U) {
            break;
        }
    }
}

/**
 * @brief Polls and clears any asynchronous mid-playback microSD read fault.
 * @return 1U if an SD read error halted playback since last check, 0U else.
 */
u8 patchbay_consume_sd_fault(void) {
    u8 ev = pb_sd_fault_event;
    pb_sd_fault_event = 0U;
    return ev;
}

/**
 * @brief Emits yellow Nyquist aliasing warnings for any active WAVEGEN box
 *        whose frequency is >= 0.5 * pb_fs_out.
 */
void patchbay_warn_nyquist(void) {
    if (pb_mode != PATCHBAY_MODE_WAVEGEN) {
        return;
    }

    f32 nyquist = 0.5f * pb_fs_out;
    for (u8 b = 0U; b < PATCHBAY_NUM_BOXES; b++) {
        if ((pb_wave_cfg[b].shape != WAVEGEN_SHAPE_NONE) &&
            (pb_wave_cfg[b].freq_hz >= nyquist)) {
            PRINT_WAR("wavegen: [%c] F=%.2f Hz >= Nyquist (%.2f Hz); "
                      "output will alias",
                      (char)('A' + b),
                      (double)pb_wave_cfg[b].freq_hz,
                      (double)nyquist);
        }
    }
}

/**
 * @brief Queries the currently active exclusive signal source mode.
 * @return Active patchbay_mode_t enum.
 */
patchbay_mode_t patchbay_get_mode(void) {
    return pb_mode;
}

/**
 * @brief Returns an uppercase label for a patchbay mode (e.g., "WAVEGEN").
 * @param mode Patchbay mode enum value.
 * @return Static null-terminated uppercase mode string.
 */
const char *patchbay_mode_name(patchbay_mode_t mode) {
    switch (mode) {
        case PATCHBAY_MODE_RECORD:
            return "PHYSIONET";
        case PATCHBAY_MODE_WAVEGEN:
            return "WAVEGEN";
        case PATCHBAY_MODE_ECGSIM:
            return "ECGSIM";
        case PATCHBAY_MODE_NONE:
        default:
            return "NONE";
    }
}

/**
 * @brief Queries the currently configured output sample rate in Hz.
 * @return Output sample rate in Hz.
 */
f32 patchbay_get_fs_out(void) {
    return pb_fs_out;
}

/**
 * @brief Returns a read-only pointer to the loaded WFDB record info when in
 *        PATCHBAY_MODE_RECORD, or NULL otherwise.
 * @return Pointer to loaded wfdb_rec_info_t, or NULL.
 */
const wfdb_rec_info_t *patchbay_get_rec_info(void) {
    if (pb_mode != PATCHBAY_MODE_RECORD) {
        return NULL;
    }
    return &pb_rec_info;
}

/**
 * @brief Switches to PATCHBAY_MODE_RECORD and assigns signals to boxes A..D.
 *        Stops active playback and preserves per-box noise slots.
 * @param dir_path Normalized directory path containing the record.
 * @param rec      Parsed WFDB record metadata.
 * @param box_sigs 4-element array of 1-based signal numbers (0 = None).
 */
void patchbay_load_record(const char *dir_path,
                          const wfdb_rec_info_t *rec,
                          const u8 box_sigs[PATCHBAY_NUM_BOXES]) {
    if ((dir_path == NULL) || (rec == NULL) || (box_sigs == NULL)) {
        return;
    }

    patchbay_stop();
    pb_wipe_all_signals();

    pb_mode = PATCHBAY_MODE_RECORD;
    strncpy(pb_rec_dir, dir_path, sizeof(pb_rec_dir) - 1U);
    pb_rec_dir[sizeof(pb_rec_dir) - 1U] = '\0';
    pb_rec_info = *rec;
    pb_rec_ann_count = wfdb_find_record_annotators(pb_rec_dir,
                                                   pb_rec_info.rec_stem,
                                                   pb_rec_info.data_fname,
                                                   pb_rec_anns,
                                                   WFDB_MAX_ANN_EXTS);

    for (u8 b = 0U; b < PATCHBAY_NUM_BOXES; b++) {
        if (box_sigs[b] <= rec->nsig) {
            pb_rec_box_sig[b] = box_sigs[b];
        } else {
            pb_rec_box_sig[b] = 0U;
        }
    }

    pb_fs_out     = pb_clamp_fs(rec->fs);
    pb_interp     = PATCHBAY_INTERP_ZOH;
    pb_start_samp = 0U;
    pb_end_samp   = rec->nsamp;
}

/**
 * @brief Assigns a DDS waveform config to the selected box bitmask (bits 0..3)
 *        and switches to PATCHBAY_MODE_WAVEGEN if not already in it.
 *        Same-mode edits hot-restart active playback; mode changes halt it.
 * @param box_mask Bitmask of target boxes (bit 0=A, 1=B, 2=C, 3=D).
 * @param cfg      Waveform configuration to copy into selected boxes.
 */
void patchbay_set_wavegen(u8 box_mask, const wavegen_cfg_t *cfg) {
    if ((cfg == NULL) || ((box_mask & PATCHBAY_ALL_BOX_MASK) == 0U)) {
        return;
    }

    if (pb_mode != PATCHBAY_MODE_WAVEGEN) {
        patchbay_stop();
        pb_wipe_all_signals();
        pb_mode       = PATCHBAY_MODE_WAVEGEN;
        pb_fs_out     = WAVEGEN_DFT_FS_HZ;
        pb_interp     = PATCHBAY_INTERP_ZOH;
        pb_start_samp = 0U;
        pb_end_samp   = 0U;

        for (u8 b = 0U; b < PATCHBAY_NUM_BOXES; b++) {
            if ((box_mask & (u8)(1U << b)) != 0U) {
                pb_wave_cfg[b] = *cfg;
            }
        }
        return;
    }

    u8 was_playing = patchbay_is_playing();
    if (was_playing != 0U) {
        stream_pause();
    }

    for (u8 b = 0U; b < PATCHBAY_NUM_BOXES; b++) {
        if ((box_mask & (u8)(1U << b)) != 0U) {
            pb_wave_cfg[b] = *cfg;
        }
    }

    if (was_playing != 0U) {
        (void)patchbay_play();
    }
}

/**
 * @brief Assigns an ECG simulator config to the selected box bitmask (0..3)
 *        and switches to PATCHBAY_MODE_ECGSIM if not already in it.
 *        Same-mode edits hot-restart active playback; mode changes halt it.
 * @param box_mask Bitmask of target boxes (bit 0=A, 1=B, 2=C, 3=D).
 * @param cfg      ECG simulator configuration to copy into selected boxes.
 */
void patchbay_set_ecgsim(u8 box_mask, const ecgsim_cfg_t *cfg) {
    if ((cfg == NULL) || ((box_mask & PATCHBAY_ALL_BOX_MASK) == 0U)) {
        return;
    }

    if (pb_mode != PATCHBAY_MODE_ECGSIM) {
        patchbay_stop();
        pb_wipe_all_signals();
        pb_mode       = PATCHBAY_MODE_ECGSIM;
        pb_fs_out     = ECGSIM_NATIVE_FS_HZ;
        pb_interp     = PATCHBAY_INTERP_ZOH;
        pb_start_samp = 0U;
        pb_end_samp   = 0U;

        for (u8 b = 0U; b < PATCHBAY_NUM_BOXES; b++) {
            if ((box_mask & (u8)(1U << b)) != 0U) {
                pb_ecg_cfg[b] = *cfg;
                pb_ecg_cfg[b].enabled = 1U;
            }
        }
        return;
    }

    u8 was_playing = patchbay_is_playing();
    if (was_playing != 0U) {
        stream_pause();
    }

    for (u8 b = 0U; b < PATCHBAY_NUM_BOXES; b++) {
        if ((box_mask & (u8)(1U << b)) != 0U) {
            pb_ecg_cfg[b] = *cfg;
            pb_ecg_cfg[b].enabled = 1U;
        }
    }

    if (was_playing != 0U) {
        (void)patchbay_play();
    }
}

/**
 * @brief Assigns an additive noise config to the selected box bitmask (0..3).
 *        Updates live on Core 1 without interrupting active playback.
 * @param box_mask Bitmask of target boxes (bit 0=A, 1=B, 2=C, 3=D).
 * @param cfg      Noise configuration to copy into selected boxes.
 */
void patchbay_set_noise(u8 box_mask, const noise_cfg_t *cfg) {
    if ((cfg == NULL) || ((box_mask & PATCHBAY_ALL_BOX_MASK) == 0U)) {
        return;
    }

    for (u8 b = 0U; b < PATCHBAY_NUM_BOXES; b++) {
        if ((box_mask & (u8)(1U << b)) != 0U) {
            pb_noise_cfg[b] = *cfg;
            stream_set_box_noise(b, &pb_noise_cfg[b]);
        }
    }
}

/**
 * @brief Clears primary signal assignments on the selected box bitmask (0..3)
 *        while leaving noise slots untouched. Keeps playback rolling and mode
 *        unchanged unless all signal and noise slots become empty.
 * @param box_mask Bitmask of target boxes (bit 0=A, 1=B, 2=C, 3=D).
 */
void patchbay_clear_signals(u8 box_mask) {
    u8 mask = (u8)(box_mask & PATCHBAY_ALL_BOX_MASK);
    if (mask == 0U) {
        return;
    }

    u8 was_playing = patchbay_is_playing();
    if (was_playing != 0U) {
        stream_pause();
        wfdb_bg_close();
    }

    for (u8 b = 0U; b < PATCHBAY_NUM_BOXES; b++) {
        if ((mask & (u8)(1U << b)) != 0U) {
            pb_rec_box_sig[b] = 0U;
            wavegen_cfg_set_defaults(&pb_wave_cfg[b], WAVEGEN_SHAPE_NONE);
            ecgsim_cfg_set_defaults(&pb_ecg_cfg[b]);
            pb_ecg_cfg[b].enabled = 0U;
        }
    }

    if (pb_has_any_content() == 0U) {
        patchbay_stop();
        pb_wipe_all_signals();
        pb_mode       = PATCHBAY_MODE_NONE;
        pb_start_samp = 0U;
        pb_end_samp   = 0U;
        return;
    }

    if (was_playing != 0U) {
        if (patchbay_play() == 0U) {
            patchbay_stop();
        }
    }
}

/**
 * @brief Clears additive noise assignments on the selected box bitmask (0..3)
 *        while leaving primary signals untouched. Resets mode to NONE and
 *        halts playback only if all signal and noise bays become empty.
 * @param box_mask Bitmask of target boxes (bit 0=A, 1=B, 2=C, 3=D).
 */
void patchbay_clear_noise(u8 box_mask) {
    u8 mask = (u8)(box_mask & PATCHBAY_ALL_BOX_MASK);
    if (mask == 0U) {
        return;
    }

    for (u8 b = 0U; b < PATCHBAY_NUM_BOXES; b++) {
        if ((mask & (u8)(1U << b)) != 0U) {
            noise_cfg_set_defaults(&pb_noise_cfg[b], NOISE_TYPE_NONE);
            stream_set_box_noise(b, &pb_noise_cfg[b]);
        }
    }

    if (pb_has_any_content() == 0U) {
        patchbay_stop();
        pb_wipe_all_signals();
        pb_mode       = PATCHBAY_MODE_NONE;
        pb_start_samp = 0U;
        pb_end_samp   = 0U;
    }
}

/**
 * @brief Stops playback and resets all signal slots, noise slots, and mode.
 */
void patchbay_clear_all(void) {
    patchbay_stop();
    pb_wipe_all_signals();
    pb_mode       = PATCHBAY_MODE_NONE;
    pb_fs_out     = WAVEGEN_DFT_FS_HZ;
    pb_interp     = PATCHBAY_INTERP_ZOH;
    pb_start_samp = 0U;
    pb_end_samp   = 0U;

    for (u8 b = 0U; b < PATCHBAY_NUM_BOXES; b++) {
        noise_cfg_set_defaults(&pb_noise_cfg[b], NOISE_TYPE_NONE);
        stream_set_box_noise(b, &pb_noise_cfg[b]);
    }
}

/**
 * @brief Halts active PhysioNet playback, closes open WFDB files, and unloads
 *        any loaded record back to PATCHBAY_MODE_NONE (preserving noise).
 */
void patchbay_unload_record(void) {
    if (pb_mode == PATCHBAY_MODE_RECORD) {
        patchbay_stop();
        pb_wipe_all_signals();
        pb_mode       = PATCHBAY_MODE_NONE;
        pb_start_samp = 0U;
        pb_end_samp   = 0U;
    } else {
        wfdb_bg_close();
    }
}

/**
 * @brief Updates playback rate, interpolation mode, and/or record loop bounds.
 * @param set_fs     Non-zero to update output sample rate to fs_out.
 * @param fs_out     New output sample rate in Hz.
 * @param set_interp Non-zero to update interpolation mode to interp.
 * @param interp     New interpolation mode (ZOH or LINEAR).
 * @param set_bounds Non-zero to update record loop sample bounds.
 * @param start_samp Inclusive starting sample index.
 * @param end_samp   Exclusive ending sample index.
 */
void patchbay_configure_play(u8 set_fs,
                             f32 fs_out,
                             u8 set_interp,
                             patchbay_interp_t interp,
                             u8 set_bounds,
                             u32 start_samp,
                             u32 end_samp) {
    if (set_fs != 0U) {
        pb_fs_out = pb_clamp_fs(fs_out);
    }
    if (set_interp != 0U) {
        pb_interp = interp;
    }
    if ((set_bounds != 0U) && (pb_mode == PATCHBAY_MODE_RECORD)) {
        pb_start_samp = start_samp;
        pb_end_samp   = end_samp;
    }
}

/**
 * @brief Validates patchbay state, pre-fills the SPSC FIFO, and starts Core 1.
 * @return 1U if playback started successfully, 0U on error (message printed).
 */
u8 patchbay_play(void) {
    if (pb_has_any_content() == 0U) {
        PRINT_ERR("play: patchbay is empty (load a signal or noise first)");
        return 0U;
    }

    if (stream_is_running() != 0U) {
        stream_pause();
    }
    wfdb_bg_close();
    pb_sd_fault_latched = 0U;
    pb_sd_fault_event   = 0U;

    stream_box_scale_t scales[STREAM_NUM_CHANNELS];
    for (u8 b = 0U; b < PATCHBAY_NUM_BOXES; b++) {
        scales[b].adc_zero = WAVEGEN_MID_CODE;
        scales[b].adc_res  = 12U;
    }

    if (pb_mode == PATCHBAY_MODE_RECORD) {
        sd_card_t *p_sd = sd_get_by_num(0U);
        if ((p_sd == NULL) || (!p_sd->mounted)) {
            PRINT_ERR("play: SD card is not mounted");
            return 0U;
        }

        if ((pb_end_samp <= pb_start_samp) ||
            (pb_end_samp > pb_rec_info.nsamp)) {
            PRINT_ERR("play: invalid record sample bounds");
            return 0U;
        }

        wfdb_err_t err = wfdb_bg_open(pb_rec_dir,
                                      &pb_rec_info,
                                      pb_start_samp,
                                      pb_end_samp);
        if (err != WFDB_OK) {
            PRINT_ERR("play: [%s] %s",
                      pb_rec_info.data_fname,
                      wfdb_err_str(err));
            return 0U;
        }

        if ((wfdb_bg_next_frame(&pb_rec_info,
                                pb_rec_prev,
                                pb_ann_prev) == 0U) ||
            (wfdb_bg_next_frame(&pb_rec_info,
                                pb_rec_curr,
                                pb_ann_curr) == 0U)) {
            wfdb_bg_close();
            PRINT_ERR("play: failed to prime WFDB sample stream");
            return 0U;
        }

        for (u8 s = 0U; s < pb_rec_info.nsig; s++) {
            pb_ann_pend_imp[s] = pb_ann_prev[s] & ANN_IMPULSE_MASK;
        }

        pb_resamp_pos  = 0.0;
        pb_resamp_step = (f64)pb_rec_info.fs / (f64)pb_fs_out;

        u8 fmt_bits = wfdb_fmt_bit_width(pb_rec_info.fmt);
        for (u8 b = 0U; b < PATCHBAY_NUM_BOXES; b++) {
            u8 sig_num = pb_rec_box_sig[b];
            if ((sig_num >= 1U) && (sig_num <= pb_rec_info.nsig)) {
                const wfdb_sig_info_t *si = &pb_rec_info.sigs[sig_num - 1U];
                u8 res = si->adc_res;
                if ((res < 2U) || (res > 16U)) {
                    res = ((fmt_bits >= 2U) && (fmt_bits <= 16U))
                          ? fmt_bits : 12U;
                }
                scales[b].adc_zero = si->adc_zero;
                scales[b].adc_res  = res;
            }
        }
    } else if (pb_mode == PATCHBAY_MODE_WAVEGEN) {
        for (u8 b = 0U; b < PATCHBAY_NUM_BOXES; b++) {
            wavegen_state_reset(&pb_wave_st[b], &pb_wave_cfg[b], pb_fs_out);
        }
    } else if (pb_mode == PATCHBAY_MODE_ECGSIM) {
        for (u8 b = 0U; b < PATCHBAY_NUM_BOXES; b++) {
            ecgsim_state_reset(&pb_ecg_st[b], &pb_ecg_cfg[b], pb_fs_out);
        }
    }

    u32 prefill = (u32)((pb_fs_out * 0.5f) + 0.5f);
    if (prefill < PB_PREFILL_MIN_FRAMES) {
        prefill = PB_PREFILL_MIN_FRAMES;
    } else if (prefill > PB_PREFILL_MAX_FRAMES) {
        prefill = PB_PREFILL_MAX_FRAMES;
    }

    for (u16 i = 0U; i < (u16)prefill; i++) {
        stream_frame_t frame;
        pb_produce_frame(&frame);
        if (stream_push_frame(&frame) == 0U) {
            break;
        }
    }

    stream_start(pb_fs_out, scales, pb_noise_cfg);
    return 1U;
}

/**
 * @brief Stops Core 1 playback and closes any open background WFDB files.
 */
void patchbay_stop(void) {
    stream_stop();
    wfdb_bg_close();
}

/**
 * @brief Queries whether playback is currently active.
 * @return 1U if playing, 0U if stopped.
 */
u8 patchbay_is_playing(void) {
    return stream_is_running();
}

/**
 * @brief Prints formatted 7-bit ASCII patchbay status table (`status -p`).
 */
void patchbay_print_status(void) {
    const char *interp_str = (pb_interp == PATCHBAY_INTERP_LINEAR)
                             ? "LIN" : "ZOH";
    char fs_s[PB_NUM_BUF_SIZE];
    pb_fmt_f32(fs_s, sizeof(fs_s), pb_fs_out);

    if (stream_is_running() != 0U) {
        printf("Playback: [" TERM_REC "ON" TERM_RST "]\r\n");
    } else {
        printf("Playback: [OFF]\r\n");
    }

    if (pb_mode == PATCHBAY_MODE_RECORD) {
        u32 span = (pb_end_samp > pb_start_samp)
                   ? (pb_end_samp - pb_start_samp) : 0U;
        u32 total_sec = (pb_rec_info.fs > 0.0f)
                        ? (u32)(((f64)span / (f64)pb_rec_info.fs) + 0.5)
                        : 0U;
        u32 mins = total_sec / 60U;
        u32 secs = total_sec % 60U;

        printf("Physionet ~~~ " TERM_REC "%.20s" TERM_RST
               " ~~~ %s Hz ~~~ %" PRIu32 "..%" PRIu32
               " (%" PRIu32 ":%02" PRIu32 ") ~~~ %s\r\n",
               pb_rec_info.data_fname,
               fs_s,
               pb_start_samp,
               pb_end_samp,
               mins,
               secs,
               interp_str);

        if (pb_rec_ann_count == 0U) {
            printf("Annotators: None\r\n");
        } else {
            printf("Annotators: ");
            u16 col = 12U;
            for (u8 a = 0U; a < pb_rec_ann_count; a++) {
                u16 flen = (u16)strlen(pb_rec_anns[a].fname);
                u16 sep = (a > 0U) ? 2U : 0U;
                if ((a > 0U) && ((col + sep + flen) > 79U)) {
                    printf(",\r\n            ");
                    col = 12U;
                } else if (a > 0U) {
                    printf(", ");
                    col = (u16)(col + 2U);
                }
                printf(TERM_ANN "%s" TERM_RST, pb_rec_anns[a].fname);
                col = (u16)(col + flen);
            }
            printf("\r\n");
        }
    } else {
        const char *mode_str = "Empty";
        if (pb_mode == PATCHBAY_MODE_WAVEGEN) {
            mode_str = "Wavegen";
        } else if (pb_mode == PATCHBAY_MODE_ECGSIM) {
            mode_str = "ECGSim";
        }
        printf("%s ~~~ %s Hz ~~~ %s\r\n", mode_str, fs_s, interp_str);
    }

    static char sig_strs[PATCHBAY_NUM_BOXES][PB_STR_BUF_SIZE];
    static char nse_strs[PATCHBAY_NUM_BOXES][PB_STR_BUF_SIZE];
    u16 sig_col_w = PB_MIN_SIG_COL_W;

    for (u8 b = 0U; b < PATCHBAY_NUM_BOXES; b++) {
        pb_format_sig_str(b, sig_strs[b], sizeof(sig_strs[b]));
        pb_format_noise_str(b, nse_strs[b], sizeof(nse_strs[b]));
        u16 slen = (u16)strlen(sig_strs[b]);
        if (slen > PB_MAX_SIG_COL_W) {
            sig_strs[b][PB_MAX_SIG_COL_W] = '\0';
            slen = PB_MAX_SIG_COL_W;
        }
        if (slen > sig_col_w) {
            sig_col_w = slen;
        }
    }

    printf("--------------------------------------------------------"
           "----------------\r\n");
    printf("  %-*s   Noise\r\n", (int)sig_col_w, "Signal");

    for (u8 b = 0U; b < PATCHBAY_NUM_BOXES; b++) {
        char box_ch = (char)('A' + b);
        u16 slen = (u16)strlen(sig_strs[b]);
        u16 pad = (sig_col_w > slen) ? (u16)(sig_col_w - slen) : 0U;

        /* Ensure total visible line width never exceeds 79 columns. */
        u16 prefix_w = (u16)(2U + sig_col_w + 3U);
        u16 max_nse = (prefix_w < 79U) ? (u16)(79U - prefix_w) : 0U;

        if (pb_box_has_signal(b) != 0U) {
            printf("%c " TERM_DES "%s" TERM_RST "%*s + %.*s\r\n",
                   box_ch,
                   sig_strs[b],
                   (int)pad,
                   "",
                   (int)max_nse,
                   nse_strs[b]);
        } else {
            printf("%c %-*s + %.*s\r\n",
                   box_ch,
                   (int)sig_col_w,
                   sig_strs[b],
                   (int)max_nse,
                   nse_strs[b]);
        }
    }
}
