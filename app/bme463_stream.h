/**
 * @file bme463_stream.h
 * @brief Core 0<->Core 1 SPSC sample FIFO and Core 1 real-time output engine.
 *
 * @par Traceability
 * - User Needs: UN-01, UN-02, UN-03
 * - Requirements: SRS-RT-01..03, SRS-IF-01, SRS-IF-03, SRS-IF-04,
 *                 SRS-SIG-04, SRS-SAF-01
 * - Architecture: ARCH-09
 */

#ifndef BME463_STREAM_H
#define BME463_STREAM_H

////////////////////////////////////////////////////////////////////////////////
// INCLUDES
////////////////////////////////////////////////////////////////////////////////

#include "cust_types.h"
#include "bme463_ann.h"
#include "bme463_noise.h"

////////////////////////////////////////////////////////////////////////////////
// MACROS
////////////////////////////////////////////////////////////////////////////////

/* Number of simultaneous 16-bit channels per streamed sample frame. */
#define STREAM_NUM_CHANNELS 4U

/* Power-of-two capacity of the Core 0 -> Core 1 SPSC frame ring buffer. */
#define STREAM_FIFO_FRAMES  4096U

/* Allowed output playback sample rate bounds in Hz (1 .. 1000 SPS). */
#define STREAM_MIN_FS_HZ    1.0f
#define STREAM_MAX_FS_HZ    1000.0f

////////////////////////////////////////////////////////////////////////////////
// TYPES
////////////////////////////////////////////////////////////////////////////////

typedef struct {
    i16 ch[STREAM_NUM_CHANNELS];
    u32 ann[STREAM_NUM_CHANNELS];
} stream_frame_t;

typedef struct {
    i32 adc_zero; /* Raw ADC midpoint/zero value (2048 for 12-bit synth). */
    u8  adc_res;  /* Bit resolution in [2..16] (12 for 12-bit synth).     */
} stream_box_scale_t;

////////////////////////////////////////////////////////////////////////////////
// PROTOTYPES
////////////////////////////////////////////////////////////////////////////////

/**
 * @brief Initializes the Core 0->1 SPSC ring buffer and launches Core 1.
 */
void stream_init(void);

/**
 * @brief Returns the number of free frame slots available in the SPSC FIFO.
 * @return Free frame capacity in [0 .. STREAM_FIFO_FRAMES - 1].
 */
u32 stream_free_space(void);

/**
 * @brief Returns the number of queued frames waiting in the SPSC FIFO.
 * @return Queued frame count in [0 .. STREAM_FIFO_FRAMES - 1].
 */
u32 stream_queued_frames(void);

/**
 * @brief Pushes one 4-channel sample frame from Core 0 into the SPSC FIFO.
 * @param frame Pointer to 4-channel frame to enqueue.
 * @return 1U if pushed, 0U if the FIFO was full.
 */
u8 stream_push_frame(const stream_frame_t *frame);

/**
 * @brief Atomically updates one box's live additive noise configuration.
 * @param box_idx Box index in [0..3].
 * @param cfg     New noise configuration for that box.
 */
void stream_set_box_noise(u8 box_idx, const noise_cfg_t *cfg);

/**
 * @brief Starts Core 1 real-time output at fs_out using pre-filled FIFO data.
 * @param fs_out Output sample rate in Hz (STREAM_MIN_FS_HZ..STREAM_MAX_FS_HZ).
 * @param scales Per-box scaling parameters for 12-bit DAC conversion.
 * @param noises Initial per-box additive noise configurations.
 */
void stream_start(f32 fs_out,
                  const stream_box_scale_t scales[STREAM_NUM_CHANNELS],
                  const noise_cfg_t noises[STREAM_NUM_CHANNELS]);

/**
 * @brief Stops Core 1 real-time playback, flushes the FIFO, and parks DAC
 *        outputs at mid-scale (2048 / 1.65 V).
 */
void stream_stop(void);

/**
 * @brief Pauses Core 1 real-time playback and flushes the FIFO while holding
 *        the last DAC voltage steady for a glitch-free hot restart.
 */
void stream_pause(void);

/**
 * @brief Queries whether Core 1 real-time playback is currently active.
 * @return 1U if playing, 0U if stopped.
 */
u8 stream_is_running(void);

/**
 * @brief Returns the cumulative FIFO underrun count since stream_start().
 * @return Number of ticks where Core 1 had to hold the previous sample frame.
 */
u32 stream_get_underruns(void);

#endif /* BME463_STREAM_H */
