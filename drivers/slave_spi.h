/**
 * @file slave_spi.h
 * @brief Driver interface and 28-byte CRC-protected packet format for the
 *        4 MHz SPI0 (Mode 0) interconnect to the RECEIVER Pico.
 *
 * @par Traceability
 * - User Needs: UN-01, UN-02, UN-03, UN-05
 * - Requirements: SRS-RT-02, SRS-IF-01, SRS-IF-02
 * - Architecture: ARCH-10
 */

#ifndef BME463_SLAVE_SPI_H
#define BME463_SLAVE_SPI_H

////////////////////////////////////////////////////////////////////////////////
// INCLUDES
////////////////////////////////////////////////////////////////////////////////

#include "cust_types.h"

////////////////////////////////////////////////////////////////////////////////
// MACROS
////////////////////////////////////////////////////////////////////////////////

/* Number of simultaneous signal + annotation channels per SPI packet. */
#define SLAVE_SPI_NUM_CHANNELS 4U

/* Little-endian sync word (0xA55A -> wire bytes 0x5A, 0xA5) for frame lock. */
#define SLAVE_SPI_SYNC_WORD      0xA55AU

/* Distinct sync word ("PG") for non-sample PIO ping packets while idle. */
#define SLAVE_SPI_PING_SYNC_WORD 0x5047U

/* Expected 32-bit MISO ACK word ("RXOK") shifted back by RECEIVER PIO. */
#define SLAVE_SPI_PING_ACK_MAGIC 0x52584F4BUL

/* Total wire packet size in bytes (7x 32-bit words = 224 bits = 56 us @4M). */
#define SLAVE_SPI_PACKET_BYTES 28U

/* CRC-16/CCITT-FALSE polynomial and seed over bytes 0..25 (sync+samp+ann). */
#define SLAVE_SPI_CRC16_POLY   0x1021U
#define SLAVE_SPI_CRC16_SEED   0xFFFFU

////////////////////////////////////////////////////////////////////////////////
// TYPES
////////////////////////////////////////////////////////////////////////////////

typedef struct __attribute__((packed)) {
    u16 sync;                            /* 2 B: SLAVE_SPI_SYNC_WORD (LE).  */
    i16 samples[SLAVE_SPI_NUM_CHANNELS]; /* 8 B: Ch A..D raw i16 samples.   */
    u32 ann[SLAVE_SPI_NUM_CHANNELS];     /* 16 B: Ch A..D u32 ann bitmasks. */
    u16 crc16;                           /* 2 B: CRC-16 over bytes 0..25.   */
} slave_spi_packet_t;

_Static_assert(sizeof(slave_spi_packet_t) == SLAVE_SPI_PACKET_BYTES,
               "slave_spi_packet_t must be exactly 28 bytes (224 bits)");

////////////////////////////////////////////////////////////////////////////////
// PROTOTYPES
////////////////////////////////////////////////////////////////////////////////

/**
 * @brief Initializes the 4 MHz Master Mode 0 (CPOL=0, CPHA=0) SPI0 link.
 */
void slave_spi_init(void);

/**
 * @brief Computes CRC-16/CCITT-FALSE over a byte buffer.
 * @param data Input byte buffer.
 * @param len  Number of bytes to hash.
 * @return 16-bit CRC checksum.
 */
u16 slave_spi_crc16(const u8 *data, u32 len);

/**
 * @brief Packs 4x i16 samples and 4x u32 annotation masks into a 28-byte
 *        little-endian packet with sync word and CRC-16.
 * @param out_pkt   Destination 28-byte packet struct.
 * @param samples   Array of 4 raw signed 16-bit samples (Boxes A..D).
 * @param ann_masks Array of 4 curated 32-bit annotation masks (Boxes A..D).
 */
void slave_spi_pack_frame(slave_spi_packet_t *out_pkt,
                          const i16 samples[SLAVE_SPI_NUM_CHANNELS],
                          const u32 ann_masks[SLAVE_SPI_NUM_CHANNELS]);

/**
 * @brief Builds and transmits one 28-byte CRC-protected packet to the
 *        RECEIVER Pico over SPI0 (stubbed wire TX until GP18..21 populated).
 * @param samples   Array of 4 raw signed 16-bit samples (Boxes A..D).
 * @param ann_masks Array of 4 curated 32-bit annotation masks (Boxes A..D).
 */
void slave_spi_send_frame(const i16 samples[SLAVE_SPI_NUM_CHANNELS],
                          const u32 ann_masks[SLAVE_SPI_NUM_CHANNELS]);

/**
 * @brief Sends a non-sample ping frame (sync 0x5047) over the GP18..21 PIO
 *        interconnect while idle and checks for RECEIVER MISO signature.
 * @return 1U if RECEIVER replied with SLAVE_SPI_PING_ACK_MAGIC, 0U otherwise.
 */
u8 slave_spi_ping(void);

#endif /* BME463_SLAVE_SPI_H */
