# Changelog

## [0.1.1] - 2026-11-29
### Fixed
- **CMake parent/child gating**: disabling `PD`, `DPDM`, `PD_EXT_MSGS`, `QC`, `UFCS`, `AFC_FCP`, `MTK_PE`, or vendor parent switches now consistently disables their dependent sub-features instead of tripping `#error`.
- **64-bit protocol mask**: `fastchg_charger_report_t.proto_mask` now covers Huawei SCP (protocol ID 32); this removes the undefined 32-bit shift and preserves the SCP capability bit in scanner results.
- **Hardware CRC test link**: the host test target now links `crc_hw_g0b1.c`; simulation builds provide software-equivalent CRC vectors when `FASTCHG_USE_HW_CRC=ON`.
- **PD-Sink-only Clang build**: the disabled wire-observer stub no longer causes `-Wunused-function`; the PD Sink minimal profile now compiles with Clang `-Werror`.

### Added
- Deterministic malformed-frame fuzz harness (`tests/fuzz_pd_ufcs.c`) covering PD receive, extended-message dispatch, and UFCS decode/source handling.
- Regressions for the 64-bit SCP mask and all newly fixed paths.

### Verification
- `217 PASSED, 0 FAILED` with GCC 15.2 and Clang 21 under ASan + UBSan.
- Valgrind: 0 errors, no leaks. Cppcheck: 0 findings. Clang static analyzer: 0 findings.
- Five CMake feature profiles pass; Makefile `test`, `profile_matrix`, `negative_interlocks`, and `stripped_size` pass.

## [0.1.0] - 2026-11-29
### Added
- First public GitHub release of `libfastchg-g0`: STM32G0B1CET6 C99 multi-protocol fast-charging library with USB PD 2.0-3.3 (SPR/EPR/PPS/AVS), UFCS 1.0/2.0, QC 2.0-5+, BC 1.2, AFC/FCP/SCP/VOOC/Mi VDM, scanner, policy arbiter, examples, and STM32G0B1 hardware port.

### Fixed
- Corrected NULL-pointer check ordering in PRL/PE public send paths.
- Extended-message chunking now uses `Chunked=0` for payloads up to 26 bytes and rejects oversized unchunked frames on receive.
- Zero-length extended messages now transmit deterministic zero-filled payloads.
- Bounded manufacturer/serial string copying no longer reads past a non-NUL-terminated string.
- VDEDB payload construction now zero-initializes its full stack buffer.
- Added the missing `stripped_size` Make target required by CI and corrected the project version to `0.1.0`.

### Verification
- `210 PASSED, 0 FAILED` on GCC 15.1 host simulation; GCC `-fanalyzer` clean across core, port, and test sources.
- CMake, Makefile test targets, and stripped vendor-off build pass locally; GitHub Actions runs the same on Ubuntu.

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
