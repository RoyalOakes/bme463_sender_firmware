/**
 * @file bme463_stream.c
 * @brief Core 0<->Core 1 SPSC sample FIFO and Core 1 real-time output engine.
 *
 * @par Traceability
 * - **User Needs:** UN-01, UN-02, UN-03
 * - **SRS:** SRS-RT-01, SRS-RT-02, SRS-RT-03, SRS-IF-01, SRS-IF-03,
 *            SRS-IF-04, SRS-SIG-04, SRS-SAF-01
 * - **Architecture:** ARCH-09
 */

////////////////////////////////////////////////////////////////////////////////
// INCLUDES
////////////////////////////////////////////////////////////////////////////////

#include "bme463_stream.h"

#include <stddef.h>
#include <string.h>
#include "hardware/sync.h"
#include "hardware/timer.h"
#include "bme463_hw.h"
#include "mcp4728t.h"
#include "pico/multicore.h"
#include "pico/stdlib.h"
#include "slave_spi.h"

////////////////////////////////////////////////////////////////////////////////
// MACROS
////////////////////////////////////////////////////////////////////////////////

/* Bitmask for power-of-two SPSC ring buffer index wrapping. */
#define STREAM_FIFO_MASK      (STREAM_FIFO_FRAMES - 1U)

/* Maximum lag (100 ms) before Core 1 resynchronizes its deadline clock. */
#define STREAM_MAX_LAG_US     100000ULL

/* Timeout in microseconds when waiting for Core 1 state acknowledgement. */
#define STREAM_ACK_TIMEOUT_US 250000ULL

/* Signed 16-bit clamp bounds for Slave Pico SPI frames. */
#define STREAM_I16_MIN        (-32768)
#define STREAM_I16_MAX        32767

_Static_assert((STREAM_FIFO_FRAMES & STREAM_FIFO_MASK) == 0U,
               "STREAM_FIFO_FRAMES must be a power of two");
_Static_assert(STREAM_NUM_CHANNELS == MCP4728T_NUM_CHANNELS,
               "STREAM_NUM_CHANNELS must match MCP4728T_NUM_CHANNELS");
_Static_assert(STREAM_NUM_CHANNELS == SLAVE_SPI_NUM_CHANNELS,
               "STREAM_NUM_CHANNELS must match SLAVE_SPI_NUM_CHANNELS");
_Static_assert(sizeof(stream_frame_t) == 24U,
               "stream_frame_t must be 24 bytes (192 bits)");

////////////////////////////////////////////////////////////////////////////////
// STATIC VARIABLES
////////////////////////////////////////////////////////////////////////////////

/* SPSC frame buffer written by Core 0 and read by Core 1. */
static stream_frame_t stream_fifo[STREAM_FIFO_FRAMES];
static volatile u32   stream_wr_idx = 0U;
static volatile u32   stream_rd_idx = 0U;

/* Core 0 <-> Core 1 run handshake and telemetry flags. */
static volatile u8  stream_core1_ready  = 0U;
static volatile u8  stream_req_run      = 0U;
static volatile u8  stream_park_on_stop = 1U;
static volatile u8  stream_core1_ack    = 0U;
static volatile u32 stream_underruns    = 0U;

/* Stream timing and scaling latched prior to raising stream_req_run. */
static f32                stream_fs_out    = 200.0f;
static u64                stream_step_us   = 5000ULL;
static u32                stream_step_frac = 0U;
static stream_box_scale_t stream_scales[STREAM_NUM_CHANNELS];

/* Hardware spinlock protecting live Core 0 -> Core 1 noise updates. */
static spin_lock_t *stream_lock = NULL;
static noise_cfg_t  stream_shared_noise[STREAM_NUM_CHANNELS];
static volatile u8  stream_noise_dirty = 0U;

////////////////////////////////////////////////////////////////////////////////
// STATIC FUNCTIONS
////////////////////////////////////////////////////////////////////////////////

/**
 * @brief Clamps a 32-bit signed value into the 16-bit signed range.
 * @param val Signed 32-bit integer sample.
 * @return Clamped signed 16-bit sample.
 */
static i16 stream_clamp_i16(i32 val) {
    if (val < STREAM_I16_MIN) {
        return (i16)STREAM_I16_MIN;
    }
    if (val > STREAM_I16_MAX) {
        return (i16)STREAM_I16_MAX;
    }
    return (i16)val;
}

/**
 * @brief Scales a raw sample into a 12-bit unsigned DAC code in [0..4095].
 * @param sample Signed 32-bit raw sample (including additive noise).
 * @param scale  Per-box ADC zero and bit resolution metadata.
 * @return Unsigned 12-bit DAC code in [0, MCP4728T_MAX_CODE].
 */
static u16 stream_scale_to_dac12(i32 sample,
                                 const stream_box_scale_t *scale) {
    u8 res = ((scale != NULL) && (scale->adc_res >= 2U) &&
              (scale->adc_res <= 16U)) ? scale->adc_res : 12U;
    i32 zero = (scale != NULL) ? scale->adc_zero : (i32)MCP4728T_MID_CODE;

    i32 half_span = (i32)(1UL << (res - 1U));
    i64 num = (i64)(sample - zero) * (i64)MCP4728T_MID_CODE;
    i32 code = (i32)MCP4728T_MID_CODE + (i32)(num / (i64)half_span);

    if (code < 0) {
        return 0U;
    }
    if (code > (i32)MCP4728T_MAX_CODE) {
        return (u16)MCP4728T_MAX_CODE;
    }
    return (u16)code;
}

/**
 * @brief Pops one frame from the SPSC FIFO on Core 1 if available.
 * @param out_frame Destination frame populated on success.
 * @return 1U if a frame was popped, 0U if the FIFO was empty.
 */
static u8 stream_pop_frame_c1(stream_frame_t *out_frame) {
    u32 rd = stream_rd_idx;
    u32 wr = stream_wr_idx;
    __dmb();

    if (rd == wr) {
        return 0U;
    }

    *out_frame = stream_fifo[rd];
    __dmb();
    stream_rd_idx = (rd + 1U) & STREAM_FIFO_MASK;
    return 1U;
}

/**
 * @brief Core 1 dedicated real-time sample consumer and DAC/SPI driver loop.
 */
static void stream_core1_entry(void) {
    static noise_cfg_t        c1_noise_cfg[STREAM_NUM_CHANNELS];
    static noise_state_t      c1_noise_st[STREAM_NUM_CHANNELS];
    static stream_box_scale_t c1_scales[STREAM_NUM_CHANNELS];
    stream_frame_t            hold_frame;

    bme463_hw_guard_core1_stack();

    memset(c1_noise_cfg, 0, sizeof(c1_noise_cfg));
    memset(c1_noise_st, 0, sizeof(c1_noise_st));
    memset(c1_scales, 0, sizeof(c1_scales));
    memset(&hold_frame, 0, sizeof(hold_frame));

    __dmb();
    stream_core1_ready = 1U;

    while (true) {
        if (stream_req_run == 0U) {
            if (stream_core1_ack != 0U) {
                if (stream_park_on_stop != 0U) {
                    u16 mid_dac[MCP4728T_NUM_CHANNELS] = {
                        MCP4728T_MID_CODE, MCP4728T_MID_CODE,
                        MCP4728T_MID_CODE, MCP4728T_MID_CODE
                    };
                    mcp4728t_write_frame(mid_dac);
                }
                __dmb();
                stream_core1_ack = 0U;
            }
            sleep_us(100ULL);
            continue;
        }

        /* Latch session timing and per-box scaling before acknowledging. */
        __dmb();
        f32 fs_out    = stream_fs_out;
        u64 step_us   = stream_step_us;
        u32 step_frac = stream_step_frac;
        for (u8 b = 0U; b < STREAM_NUM_CHANNELS; b++) {
            c1_scales[b] = stream_scales[b];
            hold_frame.ch[b]  = stream_clamp_i16(c1_scales[b].adc_zero);
            hold_frame.ann[b] = 0UL;
        }

        u64 next_us  = time_us_64();
        u32 frac_q32 = 0U;

        __dmb();
        stream_core1_ack = 1U;

        while (stream_req_run != 0U) {
            u64 now_us = time_us_64();
            if (now_us < next_us) {
                while ((stream_req_run != 0U) && (time_us_64() < next_us)) {
                    u64 cur_us = time_us_64();
                    if ((cur_us < next_us) && ((next_us - cur_us) > 40ULL)) {
                        busy_wait_us_32(20U);
                    } else {
                        tight_loop_contents();
                    }
                }
                if (stream_req_run == 0U) {
                    break;
                }
            } else if ((now_us - next_us) > STREAM_MAX_LAG_US) {
                next_us  = now_us;
                frac_q32 = 0U;
            }

            /* Advance Q32.32 microsecond deadline for the next sample tick. */
            u64 sum_frac = (u64)frac_q32 + (u64)step_frac;
            frac_q32 = (u32)sum_frac;
            next_us += step_us + (sum_frac >> 32U);

            /* Apply any live per-box noise config updates from Core 0. */
            if (stream_noise_dirty != 0U) {
                u8 dirty = 0U;
                if (stream_lock != NULL) {
                    u32 save = spin_lock_blocking(stream_lock);
                    dirty = stream_noise_dirty;
                    for (u8 b = 0U; b < STREAM_NUM_CHANNELS; b++) {
                        if ((dirty & (u8)(1U << b)) != 0U) {
                            c1_noise_cfg[b] = stream_shared_noise[b];
                        }
                    }
                    stream_noise_dirty = 0U;
                    spin_unlock(stream_lock, save);
                }
                for (u8 b = 0U; b < STREAM_NUM_CHANNELS; b++) {
                    if ((dirty & (u8)(1U << b)) != 0U) {
                        noise_state_reset(&c1_noise_st[b],
                                          &c1_noise_cfg[b],
                                          fs_out,
                                          b);
                    }
                }
            }

            /* Pop next frame or hold previous frame on underrun (stripping
             * impulse bits on hold so beats are never double-triggered). */
            stream_frame_t raw_frame;
            if (stream_pop_frame_c1(&raw_frame) != 0U) {
                hold_frame = raw_frame;
            } else {
                raw_frame = hold_frame;
                for (u8 b = 0U; b < STREAM_NUM_CHANNELS; b++) {
                    raw_frame.ann[b] &= ANN_STATE_MASK;
                }
                stream_underruns = stream_underruns + 1U;
            }

            /* Mix additive noise, build raw SPI frame and 12-bit DAC frame. */
            i16 spi_out[SLAVE_SPI_NUM_CHANNELS];
            u16 dac_out[MCP4728T_NUM_CHANNELS];

            for (u8 b = 0U; b < STREAM_NUM_CHANNELS; b++) {
                u8 res = ((c1_scales[b].adc_res >= 2U) &&
                          (c1_scales[b].adc_res <= 16U))
                         ? c1_scales[b].adc_res : 12U;
                u32 full_counts = 1UL << res;
                i32 delta = noise_step(&c1_noise_st[b],
                                       &c1_noise_cfg[b],
                                       full_counts);
                i32 mixed = (i32)raw_frame.ch[b] + delta;

                spi_out[b] = stream_clamp_i16(mixed);
                dac_out[b] = stream_scale_to_dac12(mixed, &c1_scales[b]);
            }

            /* Pre-load DAC registers with LDACn=HIGH, clock 28-byte SPI0
             * frame to RECEIVER, then pulse LDACn LOW (< 5 us skew). */
            mcp4728t_preload_frame(dac_out);
            slave_spi_send_frame(spi_out, raw_frame.ann);
            mcp4728t_latch();
        }
    }
}

////////////////////////////////////////////////////////////////////////////////
// PUBLIC FUNCTIONS
////////////////////////////////////////////////////////////////////////////////

/**
 * @brief Initializes the SPSC stream FIFO and launches the Core 1 engine.
 */
void stream_init(void) {
    static u8 initialized = 0U;
    if (initialized != 0U) {
        return;
    }

    int lock_num = spin_lock_claim_unused(true);
    if (lock_num >= 0) {
        stream_lock = spin_lock_init((uint)lock_num);
    }

    for (u8 b = 0U; b < STREAM_NUM_CHANNELS; b++) {
        stream_scales[b].adc_zero = (i32)MCP4728T_MID_CODE;
        stream_scales[b].adc_res  = 12U;
        noise_cfg_set_defaults(&stream_shared_noise[b], NOISE_TYPE_NONE);
    }

    stream_wr_idx      = 0U;
    stream_rd_idx      = 0U;
    stream_req_run     = 0U;
    stream_core1_ack   = 0U;
    stream_underruns   = 0U;
    stream_noise_dirty = 0U;

    multicore_launch_core1(stream_core1_entry);

    u64 t0 = time_us_64();
    while ((stream_core1_ready == 0U) &&
           ((time_us_64() - t0) < STREAM_ACK_TIMEOUT_US)) {
        tight_loop_contents();
    }

    initialized = 1U;
}

/**
 * @brief Returns the number of unread frames currently queued in the FIFO.
 * @return Count of queued frames (0 .. STREAM_FIFO_FRAMES - 1).
 */
u32 stream_queued_frames(void) {
    u32 wr = stream_wr_idx;
    u32 rd = stream_rd_idx;
    return (wr - rd) & STREAM_FIFO_MASK;
}

/**
 * @brief Returns the number of free frame slots available for Core 0 pushes.
 * @return Available frame capacity (0 .. STREAM_FIFO_FRAMES - 1).
 */
u32 stream_free_space(void) {
    u32 used = stream_queued_frames();
    return (STREAM_FIFO_FRAMES - 1U) - used;
}

/**
 * @brief Pushes one 4-channel sample + annotation frame onto the SPSC FIFO.
 * @param frame Non-NULL pointer to the 4-channel frame to enqueue.
 * @return 1U on success, 0U if the FIFO is full or frame is NULL.
 */
u8 stream_push_frame(const stream_frame_t *frame) {
    if (frame == NULL) {
        return 0U;
    }

    u32 wr = stream_wr_idx;
    u32 rd = stream_rd_idx;
    u32 next_wr = (wr + 1U) & STREAM_FIFO_MASK;
    if (next_wr == rd) {
        return 0U;
    }

    stream_fifo[wr] = *frame;
    __dmb();
    stream_wr_idx = next_wr;
    return 1U;
}

/**
 * @brief Updates the additive noise configuration for a single box (0..3).
 *        Safe to call from Core 0 both while idle and during active playback.
 * @param box_idx Box index in [0, 3].
 * @param cfg     Noise configuration copied atomically for Core 1.
 */
void stream_set_box_noise(u8 box_idx, const noise_cfg_t *cfg) {
    if ((box_idx >= STREAM_NUM_CHANNELS) || (cfg == NULL)) {
        return;
    }

    if (stream_lock != NULL) {
        u32 save = spin_lock_blocking(stream_lock);
        stream_shared_noise[box_idx] = *cfg;
        stream_noise_dirty = (u8)(stream_noise_dirty | (u8)(1U << box_idx));
        spin_unlock(stream_lock, save);
    } else {
        stream_shared_noise[box_idx] = *cfg;
        stream_noise_dirty = (u8)(stream_noise_dirty | (u8)(1U << box_idx));
    }
}

/**
 * @brief Latches scaling/noise configs and starts Core 1 timed streaming.
 *        Caller should pre-fill the FIFO via stream_push_frame() first.
 * @param fs_out Output sample rate in Hz [STREAM_MIN_FS_HZ..STREAM_MAX_FS_HZ].
 * @param scales 4-element array of per-box DAC scaling metadata.
 * @param noises 4-element array of initial per-box noise configs.
 */
void stream_start(f32 fs_out,
                  const stream_box_scale_t scales[STREAM_NUM_CHANNELS],
                  const noise_cfg_t noises[STREAM_NUM_CHANNELS]) {
    if (fs_out < STREAM_MIN_FS_HZ) {
        fs_out = STREAM_MIN_FS_HZ;
    } else if (fs_out > STREAM_MAX_FS_HZ) {
        fs_out = STREAM_MAX_FS_HZ;
    }

    f64 period_us    = 1000000.0 / (f64)fs_out;
    u64 step_us      = (u64)period_us;
    u32 step_frac    = (u32)((period_us - (f64)step_us) * 4294967296.0);

    stream_fs_out    = fs_out;
    stream_step_us   = step_us;
    stream_step_frac = step_frac;
    stream_underruns = 0U;

    for (u8 b = 0U; b < STREAM_NUM_CHANNELS; b++) {
        if (scales != NULL) {
            stream_scales[b] = scales[b];
        } else {
            stream_scales[b].adc_zero = (i32)MCP4728T_MID_CODE;
            stream_scales[b].adc_res  = 12U;
        }
    }

    if (stream_lock != NULL) {
        u32 save = spin_lock_blocking(stream_lock);
        for (u8 b = 0U; b < STREAM_NUM_CHANNELS; b++) {
            if (noises != NULL) {
                stream_shared_noise[b] = noises[b];
            } else {
                noise_cfg_set_defaults(&stream_shared_noise[b],
                                       NOISE_TYPE_NONE);
            }
        }
        stream_noise_dirty = 0x0FU;
        spin_unlock(stream_lock, save);
    }

    __dmb();
    stream_req_run = 1U;

    u64 t0 = time_us_64();
    while ((stream_core1_ack == 0U) &&
           ((time_us_64() - t0) < STREAM_ACK_TIMEOUT_US)) {
        tight_loop_contents();
    }
}

/**
 * @brief Halts Core 1 timed streaming and resets SPSC FIFO indices.
 * @param park_dac Non-zero to park DAC outputs at 2048 (1.65 V); 0U to hold
 *                 the last analog voltage steady across a hot restart.
 */
static void stream_halt_internal(u8 park_dac) {
    stream_park_on_stop = park_dac;
    __dmb();
    stream_req_run = 0U;
    __dmb();

    u64 t0 = time_us_64();
    while ((stream_core1_ack != 0U) &&
           ((time_us_64() - t0) < STREAM_ACK_TIMEOUT_US)) {
        tight_loop_contents();
    }

    stream_wr_idx    = 0U;
    stream_rd_idx    = 0U;
    stream_underruns = 0U;
    __dmb();
}

/**
 * @brief Stops Core 1 timed streaming, flushes the FIFO, and parks the DAC.
 */
void stream_stop(void) {
    stream_halt_internal(1U);
}

/**
 * @brief Pauses Core 1 timed streaming and flushes the FIFO without parking
 *        the DAC at mid-scale, preventing glitches during a hot restart.
 */
void stream_pause(void) {
    stream_halt_internal(0U);
}

/**
 * @brief Queries whether Core 1 real-time playback is currently active.
 * @return 1U if streaming is active, 0U if stopped.
 */
u8 stream_is_running(void) {
    return (stream_req_run != 0U) ? 1U : 0U;
}

/**
 * @brief Returns the cumulative FIFO underrun count for the active session.
 * @return Number of Core 1 sample ticks that suffered a FIFO underrun.
 */
u32 stream_get_underruns(void) {
    return stream_underruns;
}
