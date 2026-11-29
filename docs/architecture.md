# Architecture (`libfastchg-g0`)

## Layered Decoupling
1. **Top-Level Orchestrator (`fastchg.c`)**: Holds a single re-entrant `fastchg_ctx_t` (1,864 bytes in Profile C, 1,152 bytes in Profile A, 0 static globals) binding Policy Engine, D+/D- Engine, 4 Vendor Modules, Scanner, and Policy Arbitrator.
2. **USB-PD Stack (`pd_typec.c` → `pd_prl.c` → `pd_ext_msgs.c` → `pd_pe.c`)**:
   - `pd_typec`: DRP Rp/Rd toggling, CC1/CC2 debounce (`tCCDebounce=120ms`, `tPDDebounce=15ms`), native Rp current classification, FRS signaling.
   - `pd_prl`: SOP/SOP'/SOP'' MessageID counters, GoodCRC ACK, deterministic retry timer (`tReceive`), and reusable 260-byte static scratchpad for Chunked Extended Message TX/RX.
   - `pd_ext_msgs`: Bidirectional Responder & Active Requester for all 14 standard Extended/Data/VDM message families + Unstructured VDM router.
   - `pd_pe`: Sink PD 2.0–3.3 (Fixed, DPS, PPS + 6 s heartbeat, EPR + 300 ms KeepAlive, SPR/EPR AVS, QC4/5+, SFC 2.0) and Source OTG zero-spark ramp + ≤275 ms `vSafe0V` bleed.
3. **D+/D- & VBUS Stack (`dpdm_engine.c`)**: Non-blocking TIM-driven state machine for BC 1.2 (`CH442E` Ch0/Ch1 control), Apple 2.4 A, Samsung 2 A, QC 2.0/3.0/3+, UFCS 1.0/2.0 (Sink + Source reverse charging), AFC, FCP, and MTK PE+ 1.1/2.0.
4. **Vendor Protocol Modules (`src/vendor/`)**: Compile-time gated (`FASTCHG_ENABLE_*`) state machines consuming runtime `fastchg_vendor_keys_t` with zero hardcoded OEM secrets.
5. **External Hardware Boundary (`hal_ops.h` & `port/stm32g0b1/`)**: Zero-overhead vtables (`fastchg_ucpd_hal_t`, `fastchg_dpdm_hal_t`, `fastchg_power_ops_t`, `fastchg_bms_ops_t`, `fastchg_cfg_ops_t`, `fastchg_mux_ops_t`, `fastchg_time_ops_t`).
