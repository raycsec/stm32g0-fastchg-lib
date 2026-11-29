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
