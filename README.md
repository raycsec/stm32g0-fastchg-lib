# libfastchg-g0

ISO C99 non-blocking, zero-heap multi-protocol fast-charging library for **STM32G0B1CET6** supporting USB Type-C 2.4, USB PD 2.0–3.3 (SPR/EPR/PPS/AVS), QC 2.0–5+, UFCS 1.0/2.0, BC 1.2, Apple 2.4 A, Samsung 2 A, AFC, FCP, MTK PE+ 1.1/2.0, and runtime-keyed Xiaomi/VOOC/vivo/SCP engines.

English | [简体中文](README_CN.md)

## 1. Implemented Protocols & Features

| Protocol / Feature | Role | Compile Flag(s) | STM32G0B1 Peripheral(s) |
|---|---|---|---|
| USB Type-C Rev 2.4 (Default / 1.5 A / 3.0 A Rp, DRP, VCONN, dead-battery release) | Sink / Source | `FASTCHG_ENABLE_PD`, `PD_SINK`, `PD_SOURCE` | `UCPD1` (`PA8`/`PB15`), `SYSCFG_CFGR1` |
| USB PD 2.0 / 3.0 / 3.1 EPR (240 W) / 3.2 / 3.3 SPR & EPR AVS, PPS, Battery/Variable PDO | Sink / Source | `PD_PPS`, `PD_AVS`, `PD_EPR`, `PD_BATTERY_PDO`, `PD_SWAP`, `PD_BIST` | `UCPD1` + `DMA1` (`DMAMUX1` 58/59) |
| USB PD Extended & VDM (14 messages: `BCDB`, `BSDO`, `ADO`, `SDB`, `PPSSDB`, `SIDO`, `SCEDB`, `SKEDB`, `MIDB`, `RMDO`, `CCDB`, `CIDB`, 260 B `VDEDB`, `Security`/`FW_Update`, `SOP'`/`SOP''` E-Marker) | Responder / Requester | `PD_EXT_MSGS`, `PD_EXT_BATTERY`, `PD_EXT_STATUS`, `PD_EXT_CAPS_INFO`, `PD_EXT_VDEDB`, `PD_EXT_SEC_FW`, `PD_EMARKER`, `PD_SVDM` | `UCPD1` + `DMA1` |
| Qualcomm QC 2.0 / 3.0 / 3+ & QC 4–5+ / Samsung SFC 2.0 | Sink / Source | `FASTCHG_ENABLE_QC`, `QC2`, `QC3`, `PD_PPS` | `DAC1`, `ADC1`, `TIM3` |
| UFCS 1.0 / 2.0 (115200 bps, CRC-8 `0x29`, 40 W auth-free, >40 W auth, reverse charge) | Sink / Source | `FASTCHG_ENABLE_UFCS`, `UFCS_AUTH`, `UFCS_INFO`, `UFCS_SOURCE` | `USART3` + `DMA1` (54/55), `CRC` |
| BC 1.2 (SDP/CDP/DCP), Apple 2.4 A, Samsung 2 A | Sink / Source | `BC12_LEGACY`, `APPLE_SAMSUNG_2A` | `DAC1`, `COMP1/2`, `ADC1`, `TIM3`, `CH442E` |
| Samsung AFC, Huawei FCP, MTK PE+ 1.1 / 2.0 | Sink | `AFC`, `FCP`, `MTK_PE11`, `MTK_PE20` | `DAC1`, `ADC1`, `TIM3`, `CH442E` |
| Vendor Engines: Xiaomi VDM (`0x2717`), OPPO VOOC/SuperVOOC, vivo FlashCharge, Huawei SCP | Sink | `XIAOMI`/`XIAOMI_AUTH`, `VOOC`/`VOOC_SUPERVOOC`, `VIVO`/`VIVO_AUTH`, `SCP`/`SCP_HV` | `UCPD1` / `USART3` / `TIM3` / `CRC` |
| System & Diagnostics: Lock-free SPSC ISR queue, `fastchg_next_wakeup_ms()`, Unified Profiles, Source Broadcast, Wire Observer, Trace Hook, Plugin API, Scanner, Policy | App / System | `WIRE_OBSERVER`, `PLUGIN_API`, `SCANNER`, `POLICY`, `TRACE` | Platform-independent |

## 2. Directory Layout

```text
include/fastchg/    Public headers (config.h, fastchg_config.h, types.h, api.h, fastchg.h, hal_ops.h, trace.h, ...)
src/                Core entry, interlock, CRC fallback, scanner, policy, upper-layer SDK API
src/internal/       Private headers (spsc_ring.h lock-free ISR queue)
src/pd/             USB Type-C, PRL, Extended/VDM, and Policy Engine implementation
src/dpdm/           D+/D- & VBUS protocol engine (BC 1.2, QC, UFCS, AFC, FCP, MTK PE+)
src/vendor/         Xiaomi VDM, OPPO VOOC, vivo FlashCharge, Huawei SCP (runtime-keyed)
port/stm32g0b1/     STM32G0B1CET6 register port (UCPD1+DMA, CRC, DAC/COMP/ADC/USART3/TIM)
examples/           Compilable examples: pd_sink_minimal/, dual_slot_hub_full/, proto_scanner/
tests/              Host simulation environment and unit/fault-injection test suite
docs/               Register/spec verification matrix, architecture, and porting notes
```

## 3. Compile-Time Configuration & Footprint

All flags are defined in `include/fastchg/config.h` (aliased by `include/fastchg/fastchg_config.h`) and mirrored as CMake `option(...)` entries. Tier-2 sub-feature macros cascade from their parent macro when not overridden.

| Group | Macros (Defaults) | Compile-Time `#error` / Static-Assert Rules |
|---|---|---|
| USB-PD | `FASTCHG_ENABLE_PD=1`, `PD_SINK`, `PD_SOURCE`, `PD_SWAP`, `PD_PPS`, `PD_AVS`, `PD_EPR`, `PD_BATTERY_PDO`, `PD_EMARKER`, `PD_BIST`, `PD_SVDM` | `PD=0 && DPDM=0` -> `#error`; `PD=1 && !PD_SINK && !PD_SOURCE` -> `#error`; PD child or `XIAOMI=1` with `PD=0` -> `#error`; `PD_EPR=1` with `PD_EXT_MSGS=0` -> `#error` |
| PD Extended | `FASTCHG_ENABLE_PD_EXT_MSGS`, `PD_EXT_BATTERY`, `PD_EXT_STATUS`, `PD_EXT_CAPS_INFO`, `PD_EXT_VDEDB`, `PD_EXT_SEC_FW` | Any `PD_EXT_*=1` with `PD_EXT_MSGS=0` -> `#error` |
| D+/D- & VBUS | `FASTCHG_ENABLE_DPDM=1`, `DPDM_SINK`, `DPDM_SOURCE`, `BC12_LEGACY`, `APPLE_SAMSUNG_2A`, `QC`, `QC2`, `QC3`, `UFCS`, `UFCS_AUTH`, `UFCS_INFO`, `UFCS_SOURCE`, `AFC_FCP`, `AFC`, `FCP`, `MTK_PE`, `MTK_PE11`, `MTK_PE20` | `DPDM=1 && !DPDM_SINK && !DPDM_SOURCE` -> `#error`; DPDM child or `VOOC`/`VIVO`/`SCP=1` with `DPDM=0` -> `#error`; child `=1` with parent `=0` -> `#error` |
| Vendors & SDK | `XIAOMI`/`XIAOMI_AUTH`, `VOOC`/`VOOC_SUPERVOOC`, `VIVO`/`VIVO_AUTH`, `SCP`/`SCP_HV`, `SCANNER=1`, `POLICY=1`, `WIRE_OBSERVER=1`, `PLUGIN_API=1`, `FASTCHG_ENABLE_TRACE=0` | `FASTCHG_ENABLE_TRACE=0` compiles trace hooks to `((void)0)` (`0 B` Flash/RAM) |
| Hardware & Buffers | `FASTCHG_USE_HW_CRC=0`, `FASTCHG_USE_DMA=1`, `FASTCHG_EXT_BUF_SIZE=260`, `FASTCHG_PD_MAX_RAW_LEN=32`, `FASTCHG_ISR_QUEUE_SIZE=16` | `FASTCHG_STATIC_ASSERT`: `EXT_BUF_SIZE >= 260`, `PD_MAX_RAW_LEN >= 32`, `sizeof(fastchg_vendor_arena_t) <= 64`, `ISR_QUEUE_SIZE` power of 2 |

Measured with `gcc 12.2.0` (`-std=c99 -Wall -Wextra -Wpedantic -Werror -Os -ffunction-sections -fdata-sections`, `FASTCHG_ENABLE_TRACE=0`):

| Profile | Core `.text` | `.data` | `.bss` | `sizeof(fastchg_ctx_t)` |
|---|---:|---:|---:|---:|
| Profile A: Minimal PD-Sink-Only | `19,961 B` | `0 B` | `0 B` | `1,152 B` |
| Profile B: Standard Hub (PD DRP + PPS + Ext Bat/Status + BC 1.2/QC/UFCS 40 W) | `49,114 B` | `0 B` | `0 B` | `1,808 B` |
| Profile C: Full Features (All protocols + 4 Vendors + Observer + Plugin) | `65,671 B` | `0 B` | `0 B` | `1,864 B` |

## 4. Integration Steps

### CMake
```cmake
add_subdirectory(third_party/libfastchg-g0)
target_link_libraries(firmware PRIVATE fastchg::core fastchg::stm32g0b1)
```

### STM32CubeIDE / Makefile
1. Include paths: `-Iinclude -Isrc -Iport/stm32g0b1`.
2. Core sources: `src/crc_sw.c`, `src/interlock.c`, `src/fastchg.c`, `src/fastchg_api.c`, plus enabled modules in `src/pd/*.c`, `src/dpdm/dpdm_engine.c`, `src/proto_scanner.c`, `src/policy_arbiter.c`, `src/vendor/*.c`.
3. Target port sources: `port/stm32g0b1/pd_phy_g0b1.c`, `port/stm32g0b1/dpdm_hw_g0b1.c`, `port/stm32g0b1/crc_hw_g0b1.c` (compile with `-DFASTCHG_USE_HW_CRC=1`).
4. Flags: `-std=c99 -Os -ffunction-sections -fdata-sections` and linker `-Wl,--gc-sections`.

### Board Vtables & ISR Wiring
- Implement `fastchg_power_ops_t` (including `lock_local_power(true/false)` for anti-loop dual-input muxes such as `TPS2121`), `fastchg_bms_ops_t` (hot-swappable slots Ref 4/5/6+), `fastchg_cfg_ops_t`, and `fastchg_mux_ops_t` from `include/fastchg/hal_ops.h` (unused tables may be `NULL`).
- From `UCPD1`, `DMA1`, `ADC1` AWD, or `TIM` ISRs, push events via `fastchg_isr_push(&g_fc, ev_type, arg0, arg1, now_ms)`; `fastchg_poll()` drains the lock-free SPSC ring buffer in thread context.

## 5. Usage & Runnable Examples

| Example | Binary | Scope |
|---|---|---|
| `examples/pd_sink_minimal/main.c` | `build/pd_sink_minimal` | Standalone PD-Sink-Only (`FASTCHG_ENABLE_PD_SINK=1`, `PD_EMARKER=1`, all other stacks `0`) |
| `examples/dual_slot_hub_full/main.c` | `build/dual_slot_hub_full` | Dual-slot STM32G0B1 hub: DRP, EPR 240 W + UFCS 2.0 broadcast, 14 ext messages, `CH442E` mux, placeholder keys |
| `examples/proto_scanner/main.c` | `build/proto_scanner` | Charger & E-Marker cable auto-detector printing `fastchg_charger_report_t` |

### Non-Blocking Poll & STOP-Mode Wakeup Pattern
```c
#include "fastchg/api.h"

static fastchg_ctx_t g_fc;

void app_init(const fastchg_init_t *hal_cfg, const fastchg_vendor_keys_t *runtime_keys) {
    fastchg_init(&g_fc, hal_cfg);
    if (runtime_keys) {
        fastchg_set_vendor_keys(&g_fc, runtime_keys); /* Load keys at runtime; unconfigured returns KEY_NOT_SET */
    }
}

void app_loop(void) {
    uint32_t now = board_now_ms();
    fastchg_poll(&g_fc, now);
    uint32_t sleep_ms = fastchg_next_wakeup_ms(&g_fc, now);
    if (sleep_ms == FASTCHG_WAIT_FOREVER) {
        board_enter_stop_until_exti(); /* Detached/idle: enter STM32G0B1 STOP mode */
    } else if (sleep_ms > 0u) {
        board_sleep_ms(sleep_ms);      /* Sleep until next protocol timer deadline */
    }
}
```

## 6. STM32G0B1CET6 Peripheral Map & Electrical Precautions

| Peripheral | Pin(s) / Base | Configuration & DMA | Errata / Electrical Notes |
|---|---|---|---|
| `UCPD1` | `PA8` (CC1), `PB15` (CC2), `0x4000A000` | HSI16: `PSC=0`, `HBITCLKDIV=26`, `TRANSWIN=7`, `IFRGAP=15`; `DMAMUX1` RX=`58`, TX=`59` | **ES0548 §2.17.1**: TX DMA high priority + `TXUND` recovery; set `SYSCFG_CFGR1.UCPD1_STROBE` (bit 9) after init; external CC ESD/OVP clamps (`<= 24 V`) |
| `CRC` | `0x40023000` | Programmable poly (`0x29` UFCS CRC-8, CRC-16, CRC-32) + bit reversal | `436 B` driver; host fallback in `src/crc_sw.c` |
| `USART3` | `PA5` (AF4, Open-Drain, `HDSEL=1`) | 115200 bps 8N1; `DMAMUX1` RX=`54`, TX=`55` | DMA-driven UFCS framing (SCP/VOOC use board 1-Wire / bit-bang hooks) |
| `ADC1` + AWD | `PA0`/`PA2`/`PA4`/`PA5` (VBUS / IBUS / D+ / D-) | 16x HW oversampling + `AWD1`/`AWD2`; `DMAMUX1`=`5` | **ES0548 §2.6.2**: ensure `ADEN=0` before writing `ADC_CFGR1`/`CFGR2` |
| `DMA1` / `DMAMUX1` | Ch1–Ch5 | Static channel routing (ADC1 / USART3 / UCPD1) | **ES0548 §2.5.4**: disable DMA channel and clear `DMAREQ_ID=0` before remapping |
| `DAC1` + `COMP1/2` + `TIM1/2/3` | `PA4`/`PA5` (DAC), `PA1`/`PA3` (COMP), `PB0`/`PB1` (`CH442E`) | D+/D- bias, 1.2 V slicer, `TIM1_BKIN` hardware fault brake | Hardware cutoff independent of CPU latency |
| `CH442E` | GPIO SEL | `CH0` = MCU, `CH1` = USB 2.0 Hub | Interlocked against active D+/D- protocols and USB SOF |

### Electrical Precautions
1. **Anti-Loop Power Lock, Anti-Backfeed & `vSafe0V` 275 ms Bleed**: On Source attach, `lock_local_power(true)` is invoked before `vSafe5V` bring-up and `lock_local_power(false)` is restored only after `vSafe0V` (`<= 800 mV` within `275 ms`). Call `fastchg_source_set_power_budget(ctx, max_mw, active_slots_mask)` to dynamically step between 50 W / 100 W / 140 W+ EPR/AVS/PPS tiers or exit EPR mid-discharge without dropping VBUS.  Check `fastchg_interlock_check_source_fet_enable(&g_fc.interlock, port_vbus_mv, sink_path_active)` before closing Source VBUS FET (rejects `> 800 mV`, active Sink path, or latched `FAULT_OVP`). Wire a discharge circuit to `pwr->set_vbus_bleed(true)` so VBUS falls `< 0.8 V` within `275 ms` on detach.
2. **E-Marker 3 A / 5 A & 20 V / 50 V EPR Gating**: Requests `> 3000 mA` return `FASTCHG_ERR_CABLE_LIMIT` and `> 20000 mV` return `FASTCHG_ERR_INTERLOCK` until `SOP'` E-Marker verification completes.
3. **`CH442E` Switching**: Call `fastchg_api_dpdm_reset()` then `fastchg_api_switch_mux_to_hub()` before USB enumeration. USB SOF blocks D+/D- fast-charge injection with `FASTCHG_ERR_INTERLOCK`.
4. **PD-Priority QC Mutex & Source Watchdogs**: D+/D- BC 1.2 DCP (0.6 V mirror) and QC 2.0/3.0/3+ Source (1.25 s hold) are locked out immediately upon USB-PD `GoodCRC` (`FASTCHG_LOCK_PD_ACTIVE`). Service `fastchg_poll()` before `fastchg_next_wakeup_ms()` expires so `tPPSRequest` (`<= 8 s`), Source `tPPSTimeout` (`15 s` Hard Reset watchdog), and EPR KeepAlive (`<= 300 ms` Sink / `750 ms` Source watchdog) stay synchronized.
5. **Interlock Errors**: On `FASTCHG_ERR_INTERLOCK`, check `g_fc.interlock.last_violation_mask`; on `FASTCHG_ERR_HW_FAULT`, open VBUS FET and clear via `fastchg_api_set_fault_latch(&g_fc, false)` only after telemetry returns to safe limits.

## 7. Build, Verification & License

```bash
make clean && make all && make test
make asan
make analyzer
make hw_crc_test         # FASTCHG_USE_HW_CRC=1 static archive link & 123-assertion test
make non_sim_port        # Bare-metal non-SIM_MMIO STM32G0B1 port compile audit
make stripped_size
make profile_matrix
make negative_interlocks
```

MIT License — see [LICENSE](LICENSE).
