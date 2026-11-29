# Changelog

## [0.1.3] - 2026-11-29
### Removed
- Dropped the write-only `pd_pe_t.src_pd_goodcrc_seen` field. PD-priority locking is already performed by `FASTCHG_LOCK_PD_ACTIVE` inside `pe_on_prl_event()` / `pe_handle_sink_rdo()`; the flag was never read and only occupied struct space.

### Verification
- GCC 15.2 / Clang 21 ASan+UBSan: 220 PASSED, 0 FAILED; fuzz suite 2/2.
- `gcc -O0 -fanalyzer`, Cppcheck, Valgrind: clean.

## [0.1.2] - 2026-11-29
### Added
- OTG Source-Mode engine: `lock_local_power()` anti-loop bring-up/teardown, BC 1.2 DCP 0.6 V mirror, QC 2.0/3.0/3+ Source with hard PD-priority mutex, `fastchg_source_set_power_budget()` (50 W / 100 W / 140 W+ EPR/AVS/PPS dynamic renegotiation + proactive `Alert`), 15 s `tPPSTimeout` & 500 ms EPR Source watchdogs, and hot-swap battery Ref 4/5/6/7 mapping.
- Deterministic USB-PD PRL RX & UFCS decoder fuzz suite (`tests/fuzz_pd_ufcs.c`, 8,192 frames) wired into Makefile and CMake/CTest.
### Fixed
- Restored `prl_tx_raw()` NULL pointer & length guards and explicit stack buffer zeroing (`gcc -O0 -fanalyzer` 0 warnings / 0 CWE-457).
- Upgraded `FASTCHG_PROTO_BIT()` to a Cppcheck-clean 64-bit `static inline` helper and verified `fastchg_scan_charger()` sets bit 32 for Huawei SCP.
- Restored full minimal `make stripped_size` target, `-O0 -fanalyzer` in `make analyzer`, complete `.PHONY` list, `sim_env.c` chunk offset bounds guard, and universal LF `.gitattributes`.

## [0.1.1] - 2026-11-28
### Fixed
- Fixed NULL dereference before check in `pd_pe.c` and `pd_prl.c`, 1-byte OOB read in `copy_str_bounded()`, `Chunked=0` for `<= 26 B` extended messages, illegal `Chunked=0 && DataSize>26` rejection, zero-length `ext_buf` zeroing, `uint64_t proto_mask`, CMake parent-option gating, and `SIM_MMIO` hardware CRC equivalence.

## [0.1.0] - 2026-11-28
### Added
- Initial release of `libfastchg-g0`: STM32G0B1CET6 bare-metal/RTOS-agnostic ISO C99 fast-charging stack (USB-PD 2.0–3.3, QC 2.0–5+, UFCS 1.0/2.0, BC 1.2, AFC/FCP, MTK PE+, 4 runtime-keyed vendor engines, SPSC ISR queue, `fastchg_next_wakeup_ms()`, 3 compilable examples).

## [1.5.0] - 2026-11-28
### Added
- **Two-Tier Compile-Time Pruning (`include/fastchg/config.h`)**: Added per-protocol sub-feature enable flags with auto-cascading defaults and `#error` dependency guards:
  - USB-PD: `PD_SINK`, `PD_SWAP`, `PD_BATTERY_PDO`, `PD_BIST`, `PD_SVDM`, and 5 granular Extended Message groups (`PD_EXT_BATTERY`, `PD_EXT_STATUS`, `PD_EXT_CAPS_INFO`, `PD_EXT_VDEDB`, `PD_EXT_SEC_FW`).
  - D+/D-: `DPDM_SOURCE`, `APPLE_SAMSUNG_2A`, `QC2`, `QC3`, `UFCS_AUTH`, `UFCS_INFO`, `UFCS_SOURCE`, `AFC`, `FCP`, `MTK_PE11`, `MTK_PE20`.
  - Vendor & SDK: `XIAOMI_AUTH`, `VOOC_SUPERVOOC`, `VIVO_AUTH`, `SCP_HV`, `WIRE_OBSERVER` (also strips RAM fields), and `PLUGIN_API`.
- **Profile D Matrix Verification**: Verified 5 compile profiles including granular sub-feature pruning (`28,476 B` `.text`, `0 B` `.data`/`.bss`, `151/151` tests passed).

## [1.4.0] - 2026-11-28
### Added
- **Unified Power Profile API (`fastchg/api.h`)**: Added `fastchg_power_profile_t`, `fastchg_api_get_peer_profiles()`, `fastchg_api_get_local_profiles()`, and `fastchg_api_request_profile()` for protocol-agnostic fixed & programmable rail discovery and negotiation across PD Fixed/PPS/SPR-AVS/EPR-AVS/Battery/Variable, UFCS, QC 3.0/3+, and Vendor protocols.
- **Unified Source Broadcast API**: Added `fastchg_broadcast_cfg_t` and `fastchg_api_source_advertise()` to synchronously advertise PD fixed rails, PPS, SPR AVS, EPR 240 W, UFCS 2.0 `PowerChange`, and legacy D+/D- protocols in one call.
- **All-Bus Wire Telemetry**: Extended `fastchg_txrx_stats_t` and `fastchg_wire_msg_t` to track CC, D+/D-, and VBUS TX/RX events (`dpdm_tx_cnt`, `dpdm_rx_cnt`, `last_tx_bus`, `last_rx_bus`).
- **Extensible Custom Protocol Plugin Hook**: Added `fastchg_plugin_t`, `fastchg_api_register_plugin()`, `fastchg_api_plugin_start()`, `fastchg_api_plugin_set_vi()`, and `fastchg_api_plugin_stop()`, automatically integrated into `fastchg_tick()` and `fastchg_dynamic_adjust()`.
- **Comprehensive Bilingual Documentation**: Rewrote `README_CN.md` and `README.md` with full architecture, protocol matrix, interlock table, memory optimization, compile flags, API reference, STM32G0B1 errata, porting guide, and safety precautions.
- **Verification**: Expanded test suite to **151 PASSED, 0 FAILED** across all 4 compile profiles.

## [1.3.0] - 2026-11-28
### Added
- Added global/per-role `fastchg_limits_t` (`fastchg_set_limits`/`fastchg_get_limits`), Source EPR 240 W broadcast, PD `Enter_USB`, `Data_Reset`, `GotoMin`, `Ping`, `BIST`, Battery/Variable PDOs, Source QC 3.0/3+ pulse responder, UFCS >40 W runtime-key auth & `ExitUFCS`, and initial `fastchg/api.h` + wire observer.

## [1.2.0] - 2026-11-28
### Added
- Fine-grained compile-time protocol pruning (`FASTCHG_ENABLE_*`), 7-rule hardware/protocol interlock engine (`src/interlock.c`), 100% non-blocking MTK PE+ state machine, Overlay Arena RAM sharing (`fastchg_vendor_arena_t` + `dpdm_proto_overlay_t`), and AVS/PPS dynamic adjustment + Source dynamic re-advertisement.

## [1.0.0] - 2026-11-28
### Added
- Initial release of `libfastchg-g0` with Phase 0 STM32G0B1CET6 (RM0444/DS13560/ES0548) & multi-protocol specification verification matrix, complete USB-PD 2.0–3.3, D+/D- & VBUS, 4 vendor modules (zero hardcoded keys), Auto-Detector, Central Policy Arbitrator, and STM32G0B1 hardware port.
