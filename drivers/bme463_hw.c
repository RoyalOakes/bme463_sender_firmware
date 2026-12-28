/**
 * @file bme463_hw.c
 * @brief Board-level hardware init, Cortex-M33 MSPLIM guards, stack painting,
 *        stack-protector handler, and hardware watchdog helpers.
 *
 * @par Traceability
 * - User Needs: UN-01, UN-03, UN-05
 * - Requirements: SRS-IF-02, SRS-SYS-02, SRS-SAF-01, SRS-SAF-02, SRS-SAF-03
 * - Architecture: ARCH-01, ARCH-02
 */

////////////////////////////////////////////////////////////////////////////////
// INCLUDES
////////////////////////////////////////////////////////////////////////////////

#include "bme463_hw.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "cat24c256.h"
#include "hardware/sync.h"
#include "hardware/watchdog.h"
#include "mcp4728t.h"
#include "pico/stdlib.h"
#include "slave_spi.h"
#include "status_leds.h"

////////////////////////////////////////////////////////////////////////////////
// MACROS
////////////////////////////////////////////////////////////////////////////////

/* Base address of RP2350 main SRAM (512 KB: 0x20000000..0x20080000). */
#define HW_SRAM_BASE_ADDR     0x20000000UL

/* Sentinel word painted across unused Core 0 and Core 1 stack memory. */
#define HW_STACK_PAINT_WORD   0xDEADBEEFUL

/* Safety cushion (bytes) left below live SP when painting unused stack. */
#define HW_STACK_PAINT_MARGIN 128UL

/* Bounded iteration cap (words) for stack paint/scan loops (8 KB max). */
#define HW_STACK_MAX_WORDS    2048U

////////////////////////////////////////////////////////////////////////////////
// LINKER SYMBOLS
////////////////////////////////////////////////////////////////////////////////

extern char __flash_binary_start[];
extern char __flash_binary_end[];
extern char __bss_end__[];
extern char __StackBottom[];
extern char __StackTop[];
extern char __StackOneBottom[];
extern char __StackOneTop[];

////////////////////////////////////////////////////////////////////////////////
// STATIC VARIABLES
////////////////////////////////////////////////////////////////////////////////

/* Latched on Core 1 after arming Core 1's MSPLIM hardware register. */
static volatile u8 hw_core1_msplim_on = 0U;

/* Weak GCC -fstack-protector-strong canary value if libc omits one. */
__attribute__((weak)) uintptr_t __stack_chk_guard = 0x595E9FBDUL;

////////////////////////////////////////////////////////////////////////////////
// STATIC FUNCTIONS
////////////////////////////////////////////////////////////////////////////////

/**
 * @brief Reads the calling Cortex-M33 core's Main Stack Pointer (MSP).
 * @return Current MSP address.
 */
static u32 hw_read_msp(void) {
    u32 sp = 0U;
    __asm volatile ("mrs %0, msp" : "=r" (sp));
    return sp;
}

/**
 * @brief Reads the calling Cortex-M33 core's MSPLIM register.
 * @return Current MSPLIM limit address.
 */
static u32 hw_read_msplim(void) {
    u32 lim = 0U;
    __asm volatile ("mrs %0, msplim" : "=r" (lim));
    return lim;
}

/**
 * @brief Writes the calling Cortex-M33 core's 8-byte-aligned MSPLIM register.
 * @param limit_addr Lower stack boundary address.
 */
static void hw_write_msplim(u32 limit_addr) {
    u32 aligned = (limit_addr + 7UL) & ~7UL;
    __asm volatile ("msr msplim, %0" : : "r" (aligned) : "memory");
}

/**
 * @brief Paints [bottom_addr .. current_sp - margin) with HW_STACK_PAINT_WORD.
 * @param bottom_addr Lowest address of the calling core's stack region.
 * @param top_addr    Highest address (+1) of the calling core's stack region.
 */
__attribute__((no_stack_protector))
static void hw_paint_active_stack(u32 bottom_addr, u32 top_addr) {
    u32 sp = hw_read_msp();
    if ((sp <= (bottom_addr + HW_STACK_PAINT_MARGIN)) || (sp > top_addr)) {
        return;
    }

    u32 start = (bottom_addr + 3UL) & ~3UL;
    u32 stop  = (sp - HW_STACK_PAINT_MARGIN) & ~3UL;
    volatile u32 *ptr = (volatile u32 *)start;
    const volatile u32 *end_ptr = (const volatile u32 *)stop;

    for (u16 step = 0U; (step < HW_STACK_MAX_WORDS) && (ptr < end_ptr);
         step++) {
        *ptr = HW_STACK_PAINT_WORD;
        ptr++;
    }
}

/**
 * @brief Computes peak bytes used in painted stack [bottom_addr .. top_addr).
 * @param bottom_addr Lowest address of the stack region.
 * @param top_addr    Highest address (+1) of the stack region.
 * @return Peak stack usage in bytes based on untouched paint words.
 */
static u32 hw_measure_stack_peak(u32 bottom_addr, u32 top_addr) {
    if (top_addr <= bottom_addr) {
        return 0U;
    }

    u32 total = top_addr - bottom_addr;
    u32 start = (bottom_addr + 3UL) & ~3UL;
    u32 stop  = top_addr & ~3UL;
    const volatile u32 *ptr = (const volatile u32 *)start;
    const volatile u32 *end_ptr = (const volatile u32 *)stop;

    u32 unused_words = 0U;
    for (u16 step = 0U; (step < HW_STACK_MAX_WORDS) && (ptr < end_ptr);
         step++) {
        if (*ptr != HW_STACK_PAINT_WORD) {
            break;
        }
        unused_words++;
        ptr++;
    }

    u32 unused_bytes = unused_words * 4U;
    if (unused_bytes >= total) {
        return 0U;
    }
    return total - unused_bytes;
}

////////////////////////////////////////////////////////////////////////////////
// PUBLIC FUNCTIONS
////////////////////////////////////////////////////////////////////////////////

/**
 * @brief Invoked by GCC -fstack-protector-strong if a stack canary is smashed.
 *        Forces an immediate watchdog reset so recovery is reported on boot.
 */
__attribute__((weak, noreturn)) void __stack_chk_fail(void) {
    watchdog_enable(1U, false);
    while (true) {
        tight_loop_contents();
    }
}

/**
 * @brief Paints Core 0 unused stack words and arms Core 0 Cortex-M33 MSPLIM.
 */
void bme463_hw_guard_core0_stack(void) {
    u32 bottom = (u32)(uintptr_t)__StackBottom;
    u32 top    = (u32)(uintptr_t)__StackTop;
    hw_paint_active_stack(bottom, top);
    hw_write_msplim(bottom);
}

/**
 * @brief Paints Core 1 unused stack words and arms Core 1 Cortex-M33 MSPLIM.
 */
void bme463_hw_guard_core1_stack(void) {
    u32 bottom = (u32)(uintptr_t)__StackOneBottom;
    u32 top    = (u32)(uintptr_t)__StackOneTop;
    hw_paint_active_stack(bottom, top);
    hw_write_msplim(bottom);

    u32 lim = hw_read_msplim();
    hw_core1_msplim_on = (lim >= bottom) ? 1U : 0U;
    __dmb();
}

/**
 * @brief Initializes board-level hardware peripheral drivers.
 */
void bme463_hw_init(void) {
    status_leds_init();
    cat24c256_init();
    mcp4728t_init();
    slave_spi_init();
}

/**
 * @brief Checks if the chip just rebooted due to a hardware watchdog timeout.
 * @return 1U if the watchdog intervened, 0U on normal power-on/flash boot.
 */
u8 bme463_hw_watchdog_intervened(void) {
    return watchdog_enable_caused_reboot() ? 1U : 0U;
}

/**
 * @brief Enables the 10-second hardware watchdog (paused during SWD debug).
 */
void bme463_hw_watchdog_start(void) {
    watchdog_enable(HW_WATCHDOG_TIMEOUT_MS, true);
}

/**
 * @brief Feeds/reloads the hardware watchdog timer from the main superloop.
 */
void bme463_hw_watchdog_kick(void) {
    watchdog_update();
}

/**
 * @brief Populates flash, static SRAM, stack high-water, and MSPLIM stats.
 * @param out_stats Destination telemetry struct.
 */
void bme463_hw_get_mem_stats(hw_mem_stats_t *out_stats) {
    if (out_stats == NULL) {
        return;
    }

    uintptr_t flash_start = (uintptr_t)__flash_binary_start;
    uintptr_t flash_end   = (uintptr_t)__flash_binary_end;
    uintptr_t bss_end     = (uintptr_t)__bss_end__;

    u32 c0_bot = (u32)(uintptr_t)__StackBottom;
    u32 c0_top = (u32)(uintptr_t)__StackTop;
    u32 c1_bot = (u32)(uintptr_t)__StackOneBottom;
    u32 c1_top = (u32)(uintptr_t)__StackOneTop;

    out_stats->flash_used_bytes  = (flash_end > flash_start)
                                   ? (u32)(flash_end - flash_start) : 0U;
    out_stats->flash_total_bytes = (u32)HW_FLASH_TOTAL_BYTES;

    out_stats->sram_static_bytes = (bss_end > (uintptr_t)HW_SRAM_BASE_ADDR)
                                   ? (u32)(bss_end - HW_SRAM_BASE_ADDR) : 0U;
    out_stats->sram_main_bytes   = (u32)HW_SRAM_MAIN_BYTES;

    out_stats->core0_stack_total = (c0_top > c0_bot) ? (c0_top - c0_bot) : 0U;
    out_stats->core0_stack_peak  = hw_measure_stack_peak(c0_bot, c0_top);
    out_stats->core0_msplim_on   = (hw_read_msplim() >= c0_bot) ? 1U : 0U;

    out_stats->core1_stack_total = (c1_top > c1_bot) ? (c1_top - c1_bot) : 0U;
    out_stats->core1_stack_peak  = hw_measure_stack_peak(c1_bot, c1_top);
    out_stats->core1_msplim_on   = hw_core1_msplim_on;
}
