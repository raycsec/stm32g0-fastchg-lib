#ifndef FASTCHG_INTERNAL_IRQ_LOCK_H
#define FASTCHG_INTERNAL_IRQ_LOCK_H

#include <stdint.h>

/*
 * Lightweight interrupt critical-section primitives for Cortex-M0+/M4/M7.
 * On ARM/Thumb targets, saves PRIMASK and disables IRQs (~3 cycles @ 64 MHz)
 * so main-loop PRL/PE state mutations cannot race with UCPD1_2_IRQHandler.
 * On host/x86/AArch64 unit-test builds, acts as a compiler memory barrier.
 */
static inline uint32_t fastchg_irq_save(void) {
#if (defined(__GNUC__) || defined(__clang__)) && (defined(__arm__) || defined(__thumb__)) && !defined(__aarch64__)
    uint32_t primask;
    __asm__ volatile ("mrs %0, primask\n\tcpsid i" : "=r"(primask) :: "memory");
    return primask;
#elif defined(__GNUC__) || defined(__clang__)
    __asm__ volatile ("" ::: "memory");
    return 0u;
#else
    return 0u;
#endif
}

static inline void fastchg_irq_restore(uint32_t state) {
#if (defined(__GNUC__) || defined(__clang__)) && (defined(__arm__) || defined(__thumb__)) && !defined(__aarch64__)
    __asm__ volatile ("msr primask, %0" :: "r"(state) : "memory");
#elif defined(__GNUC__) || defined(__clang__)
    (void)state;
    __asm__ volatile ("" ::: "memory");
#else
    (void)state;
#endif
}

#endif /* FASTCHG_INTERNAL_IRQ_LOCK_H */
