#ifndef FASTCHG_PROTO_SCANNER_H
#define FASTCHG_PROTO_SCANNER_H

#include "fastchg/types.h"
#if FASTCHG_ENABLE_PD
#include "fastchg/pd_pe.h"
#endif
#if FASTCHG_ENABLE_DPDM
#include "fastchg/dpdm.h"
#endif
#include "fastchg/vendor.h"

#if FASTCHG_ENABLE_SCANNER

typedef struct {
#if FASTCHG_ENABLE_PD
    pd_pe_t *pe;
#endif
#if FASTCHG_ENABLE_DPDM
    dpdm_engine_t *dpdm;
#endif
    const fastchg_interlock_t *interlock;
    const void *vendor_arena_ptr;
    bool scan_complete;
} fastchg_scanner_t;

void fastchg_scanner_init(fastchg_scanner_t *sc,
                          void *pe_ptr,
                          void *dpdm_ptr,
                          const fastchg_interlock_t *il,
                          const void *vendor_arena_ptr);

/* Caller supplies out_report on stack (zero persistent report RAM inside ctx!) */
fastchg_err_t fastchg_scanner_run(fastchg_scanner_t *sc, uint32_t now_ms,
                                  fastchg_charger_report_t *out_report);
fastchg_err_t fastchg_scanner_lock_protocol(fastchg_scanner_t *sc, fastchg_proto_t proto,
                                            uint32_t target_mv, uint32_t target_ma);

#endif
#endif
