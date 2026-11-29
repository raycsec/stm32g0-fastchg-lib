# Changelog

## [0.2.0] - 2026-11-29

### Added
- `tests/test_extended_coverage.c` (171 assertions): `uint32_t` wraparound, STM32G0B1 MMIO/ISR registers, USB PD 3.1/3.2/3.3 & UFCS spec conformance, HW-vs-SW CRC differential tests, vendor 3-strike watchdog faults, dual-instance isolation, and adversarial fuzzing.
- `Makefile` targets `hw_crc_test` (static-archive `FASTCHG_USE_HW_CRC=1` link & test) and `non_sim_port` (bare-metal STM32G0B1 port compilation audit), plus corresponding CI steps.

### Fixed
- **USB-PD & Type-C**: USB PD 3.1/3.2 E-Marker B17/B9 & SPR RDO B22 EPR_Mode_Capable alignment; MIDB NUL termination; Type-C `ATTACH_WAIT_SNK` vSafe5V guard; 2-phase `PR_Swap` with `PE_PRS_SRC_OFF` vSafe0V bleed before `PS_RDY`; 2-step Source `EPR_Mode` (`ENTER_ACK -> ENTER_OK`); zero-copy `pd_prl_msg_t.data` (saves 260 B ISR stack & eliminates per-packet 272 B `memset`); Sink `REQUEST` `REJECT`/`WAIT`/timeout full rollback; Sink EPR KeepAlive missing-ACK Hard Reset; reserved APDO subtype 3 invalidation; Source `nCapsCount=50 -> PE_SRC_DISABLED`; `PE_SNK_WAIT_CAP` Non-PD 5V fallback; `ATTACHED_SNK` VBUS-decay `detach_debouncing` wakeup; FRS `swap_in_progress` timeout; `prl_reset_chunk()` clearing pending chunk flags; Hard/Soft Reset FET & bleed cleanup; `pe_clamp_source_vi()` clamping across all PD Source 5 V bring-up/reset paths; `pe_handle_sink_rdo()` checking `set_vbus_target()` before sending `Accept`; Sink `PS_RDY` programming `set_vbus_target()` to recover from `GotoMin`/Hard Reset; `src/internal/irq_lock.h` `PRIMASK` critical sections protecting PRL/PE shared state against `UCPD1_2_IRQHandler` preemption.
- **DPDM, UFCS & Vendors**: UFCS 5-byte Control frame & Table 16/17 Output_Capabilities/Request layout (TTAF 083-2022 §5.3.2/§7.2.4), unified UFCS Source capability derivation (`dpdm_ufcs_build_source_caps()`) shared by `GET_OUT_CAP` broadcast and strict `REQUEST` validation against hardware limits & 40 W auth ceiling (refusing out-of-range voltages/currents), 16-byte domain-separated mutual auth (`'S'`/`'R'`), Source `EXIT`/`SOFT_RESET` 5V VBUS restore, `dpdm_source_start()` programming `set_vbus_target()` with `dpdm_clamp_source_vi()` across all Source branches (UFCS, SDP/CDP/Apple 2.4A/Samsung 2A/fallback), Sink periodic heartbeat 3-failure convergence; QC3.0 3.6 V vs QC3+ 3.3 V floor; FCP `0x2C+0x2B` register write; MTK PE+ 1.1 exact step delta; vendor 3-strike `ERROR` auto-release of arena & `FASTCHG_LOCK_DPDM_BUS`; Detach cleanup of `FASTCHG_LOCK_USB_HUB`, DPDM, vendor arena, and stale `peer_info`.
- **STM32G0B1 Port, Concurrency & Build**: Multi-instance `UCPD1`/`UCPD2` abstraction (`fastchg_g0b1_bind_ucpd_ex()`, `fastchg_g0b1_ucpd_isr()`) with configurable DMA1 channels; configurable `sysclk_hz` (`fastchg_g0b1_set_sysclk()`) driving `USART3->BRR`, `TIM2->PSC`, `TIM3->PSC`, and `ADVREGEN` delay; zero-spin non-blocking `UCPD` TX, `TIM3` OPM QC3 (`fastchg_g0b1_tim3_isr()`), and async `USART3` DMA+IDLE (`fastchg_g0b1_usart3_isr()`); bare-metal `TIM3` 1-Wire (SCP/vivo), 2-Wire sync (VOOC), and `USB_DRD_FS` SOF drivers with board override hooks (`onewire_cb`/`vooc_cb`/`usb_sof_cb`); hardware `dmb` (`FASTCHG_DMB()`) in `spsc_ring.h` for M0+/M4/M7 cache-coherent portability; `UCPD` RX DMA freeze on `RXMSGEND`, `UCPDEN` toggle on BIST exit, `ADC1` `DMAEN=0` before `ADCAL`, and `fastchg_vendor_default_mac` using `fastchg_crc32_pd_sw` under `FASTCHG_USE_HW_CRC=1`.
- **API, Plugins & Policy**: `wire_observer` non-NULL payload safety; `FASTCHG_ENABLE_PD_BIST=0` carrier lockup fix; `FASTCHG_ENABLE_PD_EXT_MSGS=0` clean EPR cascade; `ext_plugin_active` lifecycle isolation; `policy_arbiter` PD-only E-Marker clamp & discrete voltage quantization; C99 designated initializers in `proto_scanner.c`; decoupled `examples/proto_scanner` from `tests/sim_env.c`.

## [0.1.4] - 2026-11-29
### Fixed (Multi-Agent Deep Audit & 10-Round Verification)
- **STM32G0B1 Hardware Port**: Fixed RM0444 4b5b UCPD1 ordered sets (`SOP`/`SOP'`/`SOP''`/`CABLE_RST`), `UCPD_CR` `FRSRXEN`/`FRSTX` bit positions (bits 16/17), `TXMODE` explicit selection for Cable Reset (`01b`) and normal packets (`00b`), `UCPDEN` disable before `CFG1` modification, `RX_ORDSETR` Cable Reset decoding, `ADC1` stop/disable/`ADVREGEN`/`ADRDY`/`AWD1SGL`/`AWD2CR` + `TIM1_AF1` break routing, `TIM3` OPM `EGR` latch & `UIF` wait, `TIM2` 1 kHz full 32-bit unsigned ms wrap, `volatile adc_dma_buf[4]`, and `#if FASTCHG_ENABLE_PD` port guarding.
- **USB-PD & Type-C Stack**: Synchronized `pe->typec.state` and CC `Rp`/`Rd` termination on `PR_Swap`/`FR_Swap`; added deferred back-to-back TX serialization (`DATA_RESET_COMPLETE`, `VCONN_Swap` `PS_RDY`, EPR Source Caps, `Source_Capabilities` after EPR exit); fixed `PE_SRC_RAMP_VBUS` timeout state reset; added timeouts for `PE_SWAP_IN_PROGRESS`, `PE_SNK_SELECT_CAP`, `PE_SNK_TRANSITION`, `PE_SNK_EPR_ENTER`, and `PE_SNK_EPR_WAIT_CAP`; aligned `PD_T_EPR_SRC_TIMEOUT_MS` to `750 ms` (`tSourceEPRKeepAlive`); fixed `Soft_Reset` PRL `tx_in_flight`/MsgID reset, extended header validation, `SCEDB` bytes 21/22, `CCDB` count (`1`), reserved battery `ref >= 8` rejection, Cable VDO bit 20 (`EPR Mode Capable`), and RDO `source_max_mw`/AVS validation.
- **DPDM, Interlocks, Vendor & Concurrency**: Added full `fastchg_interlock_check_dpdm_enter()` & `FAULT_OVP`/`PD_ACTIVE`/`USB_HUB` gates to `dpdm_sink_start_bc12()`, `dpdm_source_start()`, QC, UFCS, and `fastchg_dynamic_adjust()`; prevented 5 V `BC12_DCP`-only source ports from escalating to QC; fixed destructive bitwise-OR in `vendor_vooc_set_vi()`; enforced strict state transitions in `vendor_xiaomi_on_uvdm_rx()` to prevent auth bypass; moved `fastchg_vendor_default_mac()` to `src/crc_sw.c` with stack key zeroization; added acquire compiler barrier in `fastchg_spsc_pop()` and `volatile overflow_cnt`; propagated `FASTCHG_ISR_EV_PD_HARD_RESET` through `pd_prl_on_phy_hard_reset()`.
- **Build & Tests**: Added 7 missing `#error` guards to `include/fastchg/config.h` (12 negative interlocks total), fixed `pd_hdr_make()` arg order in `examples/pd_sink_minimal/main.c`, added all 3 examples to CTest, expanded CI with ASan/UBSan + `-fanalyzer` + negative interlocks + profile matrix, and added 14 new audit regression assertions (`224` unit + `57` scenario + `8,192` fuzz).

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
