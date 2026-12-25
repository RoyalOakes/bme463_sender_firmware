/**
 * @file slave_spi.c
 * @brief Packetizer, CRC-16 calculator, and SPI0 TX stub for RECEIVER link.
 */

////////////////////////////////////////////////////////////////////////////////
// INCLUDES
////////////////////////////////////////////////////////////////////////////////

#include "slave_spi.h"

#include <stddef.h>
#include "bme463_hw.h"

////////////////////////////////////////////////////////////////////////////////
// MACROS
////////////////////////////////////////////////////////////////////////////////

#define SLAVE_SPI_CRC_PAYLOAD_LEN ((u32)offsetof(slave_spi_packet_t, crc16))

_Static_assert(SLAVE_SPI_CRC_PAYLOAD_LEN == 26U,
               "slave_spi_packet_t CRC payload must be 26 bytes");

////////////////////////////////////////////////////////////////////////////////
// STATIC VARIABLES
////////////////////////////////////////////////////////////////////////////////

/* Most recently assembled 28-byte wire packet (ready for SPI0/PIO TX). */
static slave_spi_packet_t slave_spi_tx_pkt;

////////////////////////////////////////////////////////////////////////////////
// PUBLIC FUNCTIONS
////////////////////////////////////////////////////////////////////////////////

void slave_spi_init(void) {
    /* Reserved pins (GP18=SCK, GP19=TX, GP20=RX, GP21=CSn) will be configured
     * for SPI0 Master Mode 0 (CPOL=0, CPHA=0) at HW_SLAVE_SPI_BAUD_HZ (4 MHz)
     * once the dual-Pico motherboard interconnect is populated. */
}

u16 slave_spi_crc16(const u8 *data, u32 len) {
    u16 crc = SLAVE_SPI_CRC16_SEED;

    if (data == NULL) {
        return 0U;
    }

    for (u32 i = 0U; i < len; i++) {
        crc ^= (u16)((u16)data[i] << 8U);
        for (u8 bit = 0U; bit < 8U; bit++) {
            if ((crc & 0x8000U) != 0U) {
                crc = (u16)((crc << 1U) ^ SLAVE_SPI_CRC16_POLY);
            } else {
                crc = (u16)(crc << 1U);
            }
        }
    }

    return crc;
}

void slave_spi_pack_frame(slave_spi_packet_t *out_pkt,
                          const i16 samples[SLAVE_SPI_NUM_CHANNELS],
                          const u32 ann_masks[SLAVE_SPI_NUM_CHANNELS]) {
    if ((out_pkt == NULL) || (samples == NULL) || (ann_masks == NULL)) {
        return;
    }

    out_pkt->sync = SLAVE_SPI_SYNC_WORD;
    for (u8 b = 0U; b < SLAVE_SPI_NUM_CHANNELS; b++) {
        out_pkt->samples[b] = samples[b];
        out_pkt->ann[b]     = ann_masks[b];
    }
    out_pkt->crc16 = slave_spi_crc16((const u8 *)out_pkt,
                                     SLAVE_SPI_CRC_PAYLOAD_LEN);
}

void slave_spi_send_frame(const i16 samples[SLAVE_SPI_NUM_CHANNELS],
                          const u32 ann_masks[SLAVE_SPI_NUM_CHANNELS]) {
    slave_spi_pack_frame(&slave_spi_tx_pkt, samples, ann_masks);
    /* Hardware SPI0 / PIO burst of sizeof(slave_spi_tx_pkt) (28 B = 56 us @
     * 4 MHz) framed by GP21 CSn will be triggered here. */
}
