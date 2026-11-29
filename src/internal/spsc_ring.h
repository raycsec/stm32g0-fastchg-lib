#ifndef FASTCHG_INTERNAL_SPSC_RING_H
#define FASTCHG_INTERNAL_SPSC_RING_H

#include "fastchg/config.h"
#include "fastchg/types.h"

FASTCHG_STATIC_ASSERT((FASTCHG_ISR_QUEUE_SIZE & (FASTCHG_ISR_QUEUE_SIZE - 1u)) == 0u &&
                      FASTCHG_ISR_QUEUE_SIZE >= 4u && FASTCHG_ISR_QUEUE_SIZE <= 256u, isr_queue_pow2);

/* Hardware Data Memory Barrier (DMB) for safe portability across Cortex-M0+/M4/M7 & host CPUs */
#if defined(__aarch64__)
#define FASTCHG_DMB() __asm__ __volatile__("dmb ish" ::: "memory")
#elif defined(__arm__) || defined(__thumb__) || defined(__ARM_ARCH)
#define FASTCHG_DMB() __asm__ __volatile__("dmb" ::: "memory")
#elif defined(__GNUC__) || defined(__clang__)
#define FASTCHG_DMB() __sync_synchronize()
#else
#define FASTCHG_DMB() ((void)0)
#endif

/* Lock-free Single-Producer (single ISR priority or PRIMASK-guarded) / Single-Consumer ring */
static inline void fastchg_spsc_init(fastchg_spsc_queue_t *q) {
    q->head = 0u;
    q->tail = 0u;
    q->overflow_cnt = 0u;
}

static inline bool fastchg_spsc_push(fastchg_spsc_queue_t *q, const fastchg_isr_event_t *ev) {
    uint8_t h = q->head;
    uint8_t next = (uint8_t)((h + 1u) & (FASTCHG_ISR_QUEUE_SIZE - 1u));
    if (next == q->tail) {
        q->overflow_cnt++;
        return false;
    }
    q->buf[h] = *ev;
    FASTCHG_DMB();
    q->head = next;
    return true;
}

static inline bool fastchg_spsc_pop(fastchg_spsc_queue_t *q, fastchg_isr_event_t *out) {
    uint8_t t = q->tail;
    if (t == q->head) { return false; }
    FASTCHG_DMB();
    *out = q->buf[t];
    FASTCHG_DMB();
    q->tail = (uint8_t)((t + 1u) & (FASTCHG_ISR_QUEUE_SIZE - 1u));
    return true;
}

#endif
