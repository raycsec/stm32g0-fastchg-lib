# Supported Protocols (`libfastchg-g0`)

| Protocol Family | Sink | Source | Transport | Notes |
|---|---|---|---|---|
| Type-C Native Rp (Default / 1.5 A / 3.0 A) | Yes | Yes | CC1/CC2 | Automatic fallback when PD absent |
| USB PD 2.0 / 3.0 Fixed + DPS | Yes | Yes | CC (UCPD1) | Dynamic Source_Capabilities reallocation |
| USB PD 3.0 PPS / QC 4 / 4+ / 5 / 5+ | Yes | Yes | CC (UCPD1) | 20 mV / 50 mA step + 6 s heartbeat |
| Samsung SFC (25 W) / SFC 2.0 (45 W) | Yes | Yes | CC (UCPD1) | 5 A E-Marker gating enforced for SFC 2.0 |
| USB PD 3.1 EPR (28 / 36 / 48 V, 240 W) | Yes | Yes | CC (UCPD1) | 2-step ENTER_ACK/ENTER_OK entry, 2-DO EPR_Request, 300 ms Sink / 750 ms Source KeepAlive |
| USB PD 3.2 / 3.3 SPR AVS & EPR AVS | Yes | Yes | CC (UCPD1) | 100 mV step + RMDO PD 3.3 Rev 1.0 |
| E-Marker Cable Reader (SOP'/SOP'') | Active | Active | CC (VCONN) | Passive/Active VDO, 3 A/20 V safety clamp |
| BC 1.2 (SDP / CDP / DCP) | Yes | Yes | D+/D- | Auto `CH442E` Ch1 switch on SDP/CDP |
| Apple 2.4 A (2.7 V) / Samsung 2 A (1.2 V) | Yes | Yes | D+/D- | DAC1 bias + ADC classification |
| Qualcomm QC 2.0 / 3.0 / 3+ | Yes | Yes | D+/D- | Non-blocking TIM 1.25 s hold + 1 ms pulses |
| UFCS 1.0 / 2.0 (40 W auth-free + PowerChange) | Yes | Yes | D+/D- (USART3) | 115200 bps half-duplex + HW CRC-8 (`0x29`) |
| Samsung AFC / Huawei FCP | Yes | — | D+ (COMP+TIM) | 160 µs 1-wire framing |
| MediaTek PE+ 1.1 / 2.0 | Yes | — | VBUS load pulse | Driven via `power_ops->pulse_load` |
| Xiaomi Mi Turbo / HyperCharge (`0x2717`) | Yes | — | CC Unstruct VDM | Runtime key injection (`fastchg_vendor_keys_t`) |
| OPPO / OnePlus VOOC & SuperVOOC | Yes | — | D+/D- sync | Runtime key injection + 1 s watchdog |
| vivo FlashCharge / Super FlashCharge | Yes | — | D+/D- 1-wire | Runtime key injection + 1.5 s keepalive |
| Huawei SCP (LV-SCP & HV-SCP) | Yes | — | D+ register map | Runtime key injection + cable R / temp query |
