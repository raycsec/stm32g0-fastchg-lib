# Porting Guide (`libfastchg-g0`)

## STM32G0B1CET6 Real-Hardware Integration
1. Enable `FASTCHG_USE_HW_CRC=1` and `FASTCHG_USE_DMA=1` in your CMake or compiler flags.
2. Link `fastchg::core` and `fastchg::stm32g0b1` (do **not** define `FASTCHG_STM32G0B1_SIM_MMIO` on target hardware).
3. Bind the built-in STM32G0B1 HALs:
   ```c
   fastchg_g0b1_bind_ucpd(&g0_port, &fc.pe.prl, &fc.pe.typec, &ucpd_hal);
   fastchg_g0b1_bind_dpdm(&g0_port, 3300u, &dpdm_hal, &mux_ops);
   fastchg_g0b1_bind_time(&g0_port, &time_ops);
   fastchg_g0b1_adc_awd_init(&g0_port, vbus_ovp_raw, ibus_ocp_raw);
   ```
4. Route `UCPD1_2_IRQHandler()` directly to `fastchg_g0b1_ucpd1_isr(&g0_port)`.
5. Implement your board-specific `fastchg_power_ops_t` (buck-boost controller e.g. SC8815/BQ25756/SC8886) and `fastchg_bms_ops_t` (fuel gauge e.g. BQ40Z50/BQ27Z561).
6. Call `fastchg_tick(&fc)` periodically from your main superloop or a 1–5 ms timer/RTOS task.

## Porting to Other MCUs
Implement `fastchg_ucpd_hal_t`, `fastchg_dpdm_hal_t`, and `fastchg_time_ops_t`, set `FASTCHG_USE_HW_CRC=0` to use `src/crc_sw.c`, and link only `fastchg::core`.

## Multi-Port UCPD2, Configurable Clock & Non-Blocking ISR Hooks (v0.2.0)

- **Multi-Instance UCPD1 / UCPD2**: Use `fastchg_g0b1_bind_ucpd_ex(&port, 2u, 5u, 6u, &fc.pe.prl, &fc.pe.typec, &hal.ucpd)` to bind `UCPD2` (`PD0`/`PD2`, `DMA1_Ch6`/`Ch7`, DMAMUX `60`/`61`, `SYSCFG_CFGR1` bit 10) alongside `UCPD1` (`PA8`/`PB15`, `DMA1_Ch4`/`Ch5`), and dispatch both from `UCPD1_2_IRQHandler()` via `fastchg_g0b1_ucpd_isr(&port)`.
- **Configurable System Clock**: Call `fastchg_g0b1_set_sysclk(&port, sysclk_hz)` before binding DPDM/time (defaults to `64000000` Hz if omitted) to derive `USART3->BRR`, `TIM3->PSC` (1 µs), `TIM2->PSC` (1 ms), and `ADC1` `ADVREGEN` startup delay automatically.
- **Zero-Wait Non-Blocking Interrupts**:
  - `g0b1_ucpd_tx_packet()` performs a single-check status reap and returns `FASTCHG_ERR_BUSY` without spin-waiting.
  - Wire `TIM3_IRQHandler()` -> `fastchg_g0b1_tim3_isr(&port)` for zero-wait One-Pulse Mode QC 3.0/3+ pulses.
  - Set `port.uart_async_mode = true` and wire `USART3_4_5_6_LPUART1_IRQHandler()` -> `fastchg_g0b1_usart3_isr(&port)` for zero-wait DMA+IDLE UFCS Source event loops (synchronous Sink `ufcs_tx_rx()` keeps `uart_async_mode = false` with configurable `uart_rx_timeout_ms`, default 5 ms).
- **1-Wire / VOOC / USB SOF Board Hooks**: `dpdm_hw_g0b1.c` provides bare-metal `TIM3`-timed `PA5` open-drain 1-Wire (SCP/vivo/AFC/FCP), `PA4`/`PA5` 2-Wire sync (VOOC), and `USB_DRD_FS` SOF detection out of the box, and exposes `port.onewire_cb`, `port.vooc_cb`, and `port.usb_sof_cb` for custom board circuits.
- **Proprietary Vendor Engine Wire Models**: `vendor_xiaomi_vdm.c`, `vendor_vooc.c`, `vendor_vivo_fc.c`, and `vendor_huawei_scp.c` provide the runtime-keyed authentication, zeroization, interlock, and 3-strike watchdog state machines with simplified public wire framing; production integration against commercial OEM adapters requires supplying the external `sign_cb` and matching captured adapter command/challenge lengths.
