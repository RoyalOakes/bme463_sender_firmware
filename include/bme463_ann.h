/**
 * @file bme463_ann.h
 * @brief Curated 32-bit annotation bitmask definitions (impulse & state bits).
 *
 * @par Traceability
 * - User Needs: UN-01, UN-02, UN-03
 * - Requirements: SRS-IF-01, SRS-SIG-05, SRS-SIG-06, SRS-SIG-07
 * - Architecture: ARCH-05, ARCH-06, ARCH-08, ARCH-10
 */

#ifndef BME463_ANN_H
#define BME463_ANN_H

////////////////////////////////////////////////////////////////////////////////
// INCLUDES
////////////////////////////////////////////////////////////////////////////////

#include "cust_types.h"

////////////////////////////////////////////////////////////////////////////////
// BITMASK PARTITIONS
////////////////////////////////////////////////////////////////////////////////

/* Single-sample impulse bits (Bits 0..15 + Bit 31 loop-start marker):
 * OR-accumulated on downsampling, single-tick edge on upsampling. */
#define ANN_IMPULSE_MASK       0x8000FFFFUL

/* Sustained interval/regime state bits (Bits 16..30): held across episode. */
#define ANN_STATE_MASK         0x7FFF0000UL

////////////////////////////////////////////////////////////////////////////////
// IMPULSE BITS (BITS 0..15)
////////////////////////////////////////////////////////////////////////////////

#define ANN_BIT_QRS_ANY        (1UL << 0U)  /* Any QRS beat (Bits 1..9)      */
#define ANN_BIT_NORMAL         (1UL << 1U)  /* 'N' (1) Normal beat           */
#define ANN_BIT_LBBB           (1UL << 2U)  /* 'L' (2) Left BBB beat         */
#define ANN_BIT_RBBB           (1UL << 3U)  /* 'R' (3) Right BBB beat        */
#define ANN_BIT_SVPB           (1UL << 4U)  /* 'A','a','J','S' (4,7,8,9)     */
#define ANN_BIT_PVC            (1UL << 5U)  /* 'V','r' (5,41) Ventric. ect.  */
#define ANN_BIT_FUSION         (1UL << 6U)  /* 'F' (6) Fusion beat           */
#define ANN_BIT_ESCAPE         (1UL << 7U)  /* 'E','j','e','n' (10,11,34,35) */
#define ANN_BIT_PACED          (1UL << 8U)  /* '/','f' (12,38) Paced beat    */
#define ANN_BIT_UNKNOWN        (1UL << 9U)  /* 'Q' (13) Unclassifiable beat  */
#define ANN_BIT_PWAVE          (1UL << 10U) /* 'p' (24) or .pwave P-peak     */
#define ANN_BIT_TWAVE          (1UL << 11U) /* 't' (27) T-wave peak          */
#define ANN_BIT_UWAVE          (1UL << 12U) /* 'u' (29) U-wave peak          */
#define ANN_BIT_FLWAV          (1UL << 13U) /* '!' (31) Ventric. flutter wav */
#define ANN_BIT_ARTIFACT       (1UL << 14U) /* '~','|','x' (14,16,37)        */
#define ANN_BIT_BREATH         (1UL << 15U) /* '"' (22) in .breath (bidmc)   */
#define ANN_BIT_LOOP_START     (1UL << 31U) /* First sample of record loop   */

////////////////////////////////////////////////////////////////////////////////
// SUSTAINED STATE BITS (BITS 16..31)
////////////////////////////////////////////////////////////////////////////////

#define ANN_STATE_VFIB         (1UL << 16U) /* '[' (32) .. ']' (33) VFib     */
#define ANN_STATE_AFIB         (1UL << 17U) /* '+' (AFIB / (AFL rhythm       */
#define ANN_STATE_VT           (1UL << 18U) /* '+' (VT / (VFL rhythm         */
#define ANN_STATE_ARRHY        (1UL << 19U) /* '+' other non-sinus rhythm    */
#define ANN_STATE_WGATE        (1UL << 20U) /* '(' (39) .. ')' (40) wave     */
#define ANN_STATE_WAKE         (1UL << 21U) /* .st 'W' awake epoch (slpdb)   */
#define ANN_STATE_NREM         (1UL << 22U) /* .st '1'..'4' NREM (slpdb)     */
#define ANN_STATE_REM          (1UL << 23U) /* .st 'R' REM epoch (slpdb)     */
#define ANN_STATE_APNEA        (1UL << 24U) /* .st H/HA/OA/CA/X apnea        */

#define ANN_RHYTHM_GROUP_MASK  \
    (ANN_STATE_AFIB | ANN_STATE_VT | ANN_STATE_ARRHY)

#define ANN_SLEEP_GROUP_MASK   \
    (ANN_STATE_WAKE | ANN_STATE_NREM | ANN_STATE_REM | ANN_STATE_APNEA)

#endif /* BME463_ANN_H */
