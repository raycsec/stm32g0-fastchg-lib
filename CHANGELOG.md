# Changelog

## [0.1.5] - 2026-11-29
### Fixed
- Source EPR entry (`PD_EPRM_ACTION_ENTER`) now refreshes `epr_hb_ts_ms`. Previously only `PE_FLAG_EPR` was set, so an EPR request arriving later than 500 ms after attach immediately tripped the 500 ms Source watchdog and forced a spurious Hard Reset.

### Added
- Regression test: Source EPR ENTER at +900 ms must refresh the watchdog baseline and must not send Hard Reset.
## [0.1.4] - 2026-11-29
### Added
- `tests/test_scenarios.c`: six real-world scenario suites (dual-slot hot-unplug 140 W->50 W, QC-vs-PD mutex, live PR_Swap under load, CH442E/USB-SOF interlock, AWD OVP cutoff and recovery, boundary + 32-bit tick wrap).

### Fixed
- `dpdm_sink_ufcs_request()`: the zero-voltage guard ran *after* `fastchg_clamp_sink_vi()`, which raised `0 V` to `sink_min_mv`, making the guard unreachable. Input is now validated before clamping, so `mv == 0` returns `FASTCHG_ERR_INVALID_ARG` instead of a divide.
- `prl_tx_raw()`: restored explicit zero-then-byte-copy of `tx_raw_buf`, clearing `gcc -O0 -fanalyzer` CWE-457 on the extended-message path.
- `dpdm_source_start()`: DCP entry now uses the configured `slew_mv_per_ms` and releases D+ to Hi-Z after the 1.25 s hold so the sink can drive its QC request levels.
- `pd_pe.c`: EPR KeepAlive / KeepAlive ACK now refresh `epr_hb_ts_ms`, preventing a false 500 ms Source Hard Reset.
- `Makefile`: complete `.PHONY` list; `negative_interlocks` banner corrected to 5 checks.
- Docs: README/README_CN core `.text` figures re-measured (20,191 / 44,800 / 56,698 B); version macros aligned to `0.1.4`.

### Verification
- GCC 15.2 and Clang 21 ASan+UBSan: 224 assertions + 43 scenario checks + 8,192 fuzz frames, all pass.
- `gcc -O0 -fanalyzer` (22 translation units), Cppcheck, Valgrind (3 binaries): clean.
- 8 CMake feature profiles build with `-Werror`.
## [0.1.3] - 2026-11-29
### Fixed
- BC 1.2 DCP Source (`dpdm_source_start()`) now explicitly drives `D+ = 600 mV`, `D- = 600 mV`, and `VBUS = 5000 mV / 3000 mA` on entry so real sinks recognize DCP immediately.
- Zero-initialized `prl->tx_raw_buf` in `prl_tx_raw()` and `buf` in `tests/fuzz_pd_ufcs.c` (`gcc -O0 -fanalyzer` and Cppcheck 0 warnings).
- Removed write-only `pd_pe_t.src_pd_goodcrc_seen` (PD priority locking is enforced by `FASTCHG_LOCK_PD_ACTIVE`).
- Fixed `Makefile` `negative_interlocks` banner count (`All 5 MUST fail`) and aligned version macros to `0.1.3`.

## [0.1.2] - 2026-11-29
### Added
- OTG Source-Mode engine: `lock_local_power()` anti-loop bring-up/teardown, BC 1.2 DCP, QC 2.0/3.0/3+ Source with hard PD-priority mutex, `fastchg_source_set_power_budget()` (50 W / 100 W / 140 W+ EPR/AVS/PPS dynamic renegotiation + proactive `Alert`), 15 s `tPPSTimeout` & 500 ms EPR Source watchdogs, unified `PR_Swap`/`FR_Swap` transition, and hot-swap battery Ref 4/5/6/7 mapping.
- Deterministic USB-PD PRL RX & UFCS decoder fuzz suite (`tests/fuzz_pd_ufcs.c`, 8,192 frames) wired into Makefile and CMake/CTest.

## [0.1.1] - 2026-11-28
### Fixed
- Fixed NULL dereference before check in `pd_pe.c` and `pd_prl.c`, 1-byte OOB read in `copy_str_bounded()`, `Chunked=0` for `<= 26 B` extended messages, illegal `Chunked=0 && DataSize>26` rejection, zero-length `ext_buf` zeroing, 64-bit `proto_mask`, CMake parent-option gating, and `SIM_MMIO` hardware CRC equivalence.

## [0.1.0] - 2026-11-28
### Added
- Initial tagged public release consolidating all pre-release milestones (`1.0.0`–`1.5.0`): STM32G0B1CET6 bare-metal/RTOS-agnostic ISO C99 fast-charging stack, SPSC ISR queue, `fastchg_next_wakeup_ms()`, and 3 compilable examples.

## [1.5.0] - 2026-11-28 (Pre-release milestone)
- Two-tier compile-time feature gating (`config.h` + CMake), anti-backfeed `vSafe0V` interlock, `fastchg_poll(ctx, now_ms)`, and 3 compilable examples.

## [1.4.0] - 2026-11-28 (Pre-release milestone)
- Unified upper-layer SDK API (`include/fastchg/api.h`): protocol-agnostic profiles, Source broadcast, all-bus wire observer, and runtime protocol plugin hook.

## [1.3.0] - 2026-11-28 (Pre-release milestone)
- Global/per-role `fastchg_limits_t`, Source EPR 240 W broadcast, PD `Enter_USB`/`Data_Reset`/`GotoMin`/`Ping`/`BIST`, Battery/Variable PDOs, UFCS >40 W auth & `ExitUFCS`.

## [1.2.0] - 2026-11-28 (Pre-release milestone)
- Selective protocol compilation, 7-rule interlock engine, non-blocking MTK PE+, tagged-union Overlay Arena RAM sharing, and AVS/PPS dynamic adjustment.

## [1.0.0] - 2026-11-28 (Pre-release milestone)
- Initial STM32G0B1CET6 (RM0444/DS13560/ES0548) verification matrix, USB-PD 2.0–3.3, D+/D- & VBUS, 4 runtime-keyed vendor engines, scanner, and policy arbiter.
