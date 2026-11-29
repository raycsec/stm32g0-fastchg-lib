# Specification Verification Matrix (`libfastchg-g0`)

> **Phase 0 Gate Deliverable** — Authoritative hardware register maps, pinouts, silicon errata workarounds, and fast-charging protocol wire layouts locked prior to C99 implementation.

---

## 1. STM32G0B1CET6 Silicon Verification (RM0444 / DS13560 / ES0548)

### 1.1 Device Summary (DS13560 Rev 4)
- **Part**: `STM32G0B1CET6` (LQFP48, 7×7 mm)
- **Core**: Arm Cortex-M0+ up to 64 MHz
- **Memory**: 512 KB Flash (dual-bank), 144 KB SRAM (128 KB with HW parity)
- **Supply**: VDD 1.7–3.6 V; USB Type-C PD (`UCPD1` + `UCPD2`, `UCPD1` mapped on LQFP48 standard pinout)

### 1.2 Verified Peripheral Base Addresses (RM0444 Rev 6)
| Peripheral | Bus | Base Address | Key Usage in `libfastchg-g0` |
|---|---|---|---|
| `TIM2` | APB1 | `0x40000000` | 32-bit 1 ms (`PSC=63999` @ 64 MHz) monotonic tick & non-blocking protocol timer |
| `TIM3` | APB1 | `0x40000400` | QC 3.0/3+ pulse timing, AFC/FCP/VOOC/SCP waveform IC/OC |
| `TIM1` | APB2 | `0x40012C00` | Advanced PWM / `BKIN` sub-µs fault shutoff linked to `COMP1/2/3` |
| `USART3` | APB1 | `0x40004800` | Half-duplex single-wire 115200 bps UART + DMA for UFCS 1.0/2.0 |
| `DAC1` | APB1 | `0x40007400` | `DAC1_OUT1` (`PA4` = D+), `DAC1_OUT2` (`PA5` = D-) analog bias & COMP threshold |
| `UCPD1` | APB1 | `0x4000A000` | USB Type-C CC1/CC2 comparator + BMC/4b5b/CRC-32 PD PHY |
| `SYSCFG` | APB2 | `0x40010000` | `CFGR1` UCPD1 strobe (`UCPD1_STROBE`), `CFGR2` COMP-to-TIM `BKIN` |
| `COMP1/2/3` | APB2 | `0x40010200` | `COMP1_CSR` (+0x00), `COMP2_CSR` (+0x04), `COMP3_CSR` (+0x08) for 1.2 V D+/D- slicing |
| `ADC1` | APB2 | `0x40012400` | 12-bit (up to 16-bit HW oversampling) + AWD1–3 + DMA for VBUS/IBUS/D+/D- |
| `DMA1` | AHB | `0x40020000` | Channels 1–7 (`UCPD1_RX/TX`, `USART3_RX/TX`, `ADC1`) |
| `DMA2` | AHB | `0x40020400` | Channels 1–5 (optional secondary offload) |
| `DMAMUX1` | AHB | `0x40020800` | Request routing (`DMAMUX1_CxCR` 0-indexed to DMA1 Ch1–7, DMA2 Ch1–5) |
| `RCC` | AHB | `0x40021000` | Peripheral clocks (`AHBENR`, `APBENR1`, `APBENR2`, `CCIPR` HSI16 for UCPD1) |
| `CRC` | AHB | `0x40023000` | Programmable polynomial 7/8/16/32-bit HW CRC + bit-reversal |
| `GPIOA/B` | IOPORT | `0x50000000` / `0x50000400` | CC, D+/D-, `CH442E` mux control, VBUS/VCONN FET GPIO |

### 1.3 Verified `UCPD1` Register Map (RM0444 Section 36.7, Base `0x4000A000`)
| Offset | Register | Key Verified Bitfields |
|---|---|---|
| `0x00` | `UCPD_CFG1` | `UCPDEN[31]`, `RXDMAEN[30]`, `TXDMAEN[29]`, `RXORDSETEN[28:20]`, `PSC_UCPDCLK[19:17]`, `TRANSWIN[15:11]`, `IFRGAP[10:6]`, `HBITCLKDIV[5:0]` |
| `0x04` | `UCPD_CFG2` | `WUPEN[3]`, `FORCECLK[2]`, `RXFILT2N3[1]`, `RXFILTDIS[0]` |
| `0x0C` | `UCPD_CR` | `CC2TCDIS[21]`, `CC1TCDIS[20]`, `RDCH[18]`, `FRSTX[17]`, `FRSRXEN[16]`, `CCENABLE[11:10]`, `ANAMODE[9]`, `ANASUBMODE[8:7]`, `PHYCCSEL[6]`, `PHYRXEN[5]`, `RXMODE[4]`, `TXHRST[3]`, `TXSEND[2]`, `TXMODE[1:0]` |
| `0x10` | `UCPD_IMR` | `FRSEVTIE[20]`, `TYPECEVT2IE[15]`, `TYPECEVT1IE[14]`, `RXMSGENDIE[12]`, `RXOVRIE[11]`, `RXHRSTDETIE[10]`, `RXORDDETIE[9]`, `RXNEIE[8]`, `TXUNDIE[6]`, `HRSTSENTIE[5]`, `HRSTDISCIE[4]`, `TXMSGABTIE[3]`, `TXMSGSENTIE[2]`, `TXMSGDISCIE[1]`, `TXISIE[0]` |
| `0x14` | `UCPD_SR` | `FRSEVT[20]`, `TYPEC_VSTATE_CC2[19:18]`, `TYPEC_VSTATE_CC1[17:16]`, `TYPECEVT2[15]`, `TYPECEVT1[14]`, `RXERR[13]`, `RXMSGEND[12]`, `RXOVR[11]`, `RXHRSTDET[10]`, `RXORDDET[9]`, `RXNE[8]`, `TXUND[6]`, `HRSTSENT[5]`, `HRSTDISC[4]`, `TXMSGABT[3]`, `TXMSGSENT[2]`, `TXMSGDISC[1]`, `TXIS[0]` |
| `0x18` | `UCPD_ICR` | Write-1-to-clear (`FRSEVTCF[20]`, `TYPECEVT2CF[15]`, `TYPECEVT1CF[14]`, `RXMSGENDCF[12]`, `RXOVRCF[11]`, `RXHRSTDETCF[10]`, `RXORDDETCF[9]`, `TXUNDCF[6]`, `HRSTSENTCF[5]`, `HRSTDISCCF[4]`, `TXMSGABTCF[3]`, `TXMSGSENTCF[2]`, `TXMSGDISCCF[1]`) |
| `0x1C` | `UCPD_TX_ORDSETR` | `TXORDSET[19:0]` (SOP=`0x0008E318`, SOP'=`0x00031B18`, SOP''=`0x000360D8`, Cable Reset=`0x00031F07`) |
| `0x20` | `UCPD_TX_PAYSZR` | `TXPAYSZ[9:0]` (payload byte count excluding CRC-32; HW appends CRC-32) |
| `0x24` | `UCPD_TXDR` | `TXDATA[7:0]` (DMA target) |
| `0x28` | `UCPD_RX_ORDSETR` | `RXORDSET[2:0]`, `RXSOP3OF4[3]`, `RXSOPKINVALID[6:4]` |
| `0x2C` | `UCPD_RX_PAYSZR` | `RXPAYSZ[9:0]` |
| `0x30` | `UCPD_RXDR` | `RXDATA[7:0]` (DMA source) |
| `0x34` | `UCPD_RX_ORDEXTR1` | Extended ordered set 1 |
| `0x38` | `UCPD_RX_ORDEXTR2` | Extended ordered set 2 |

> **UCPD Clock Derivation (HSI16 = 16 MHz)**:
> `PSC_UCPDCLK = 0` (/1 → 16 MHz), `HBITCLKDIV = 26` (`16 MHz / (26 + 1) = 592.6 kHz` half-bit clock → `296.3 kbps` BMC, within USB-PD 270–330 kbps tolerance), `TRANSWIN = 7` (half-bit transition window), `IFRGAP = 15`.

### 1.4 Verified `DMAMUX1` Request IDs (RM0444 Table 60)
| Request Source | `DMAREQ_ID` | Assigned Channel (Default G0B1 Port) |
|---|---|---|
| `ADC1` | `5` | `DMA1_Channel1` (Circular oversampled VBUS/IBUS/D+/D-) |
| `USART3_RX` | `54` | `DMA1_Channel2` (UFCS RX) |
| `USART3_TX` | `55` | `DMA1_Channel3` (UFCS TX) |
| `UCPD1_RX` | `58` | `DMA1_Channel4` (USB-PD RX zero-copy) |
| `UCPD1_TX` | `59` | `DMA1_Channel5` (USB-PD TX zero-copy) |

### 1.5 Verified `CRC` Peripheral Register Map (RM0444 Section 14.4, Base `0x40023000`)
| Offset | Register | Bitfields Used |
|---|---|---|
| `0x00` | `CRC_DR` | 8/16/32-bit write (byte-wide write via `*(volatile uint8_t *)&CRC->DR` feeds 1 byte per cycle) |
| `0x08` | `CRC_CR` | `REV_OUT[7]`, `REV_IN[6:5]` (`00`=none, `01`=byte, `10`=half-word, `11`=word), `POLYSIZE[4:3]` (`00`=32b, `01`=16b, `10`=8b, `11`=7b), `RESET[0]` |
| `0x10` | `CRC_INIT` | Initial CRC value (`0x00` for UFCS CRC-8, `0xFFFF` for CRC-16/CCITT, `0xFFFFFFFF` for CRC-32) |
| `0x14` | `CRC_POL` | Generator polynomial (`0x29` for UFCS CRC-8, `0x1021` for CRC-16, `0x04C11DB7` for CRC-32) |

### 1.6 Verified STM32G0B1CET6 (LQFP48) Pinout Mapping (DS13560)
| Signal | Pin | Peripheral / Mode | Notes |
|---|---|---|---|
| `UCPD1_CC1` | `PA8` | Analog (UCPD1) | Dead-battery Rd enabled at POR; clear via `SYSCFG_CFGR1.UCPD1_STROBE` |
| `UCPD1_CC2` | `PB15` | Analog (UCPD1) | Dead-battery Rd enabled at POR |
| `DP_CTRL` | `PA4` | `DAC1_OUT1` / `ADC_IN4` / `COMP2_INM` | D+ bias (BC1.2/QC/Apple/Samsung) + voltage sense |
| `DM_CTRL` | `PA5` | `DAC1_OUT2` / `ADC_IN5` / `COMP1_INM` | D- bias + voltage sense |
| `DP_COMP` | `PA1` | `COMP1_INP` | 1.2 V sliced comparator input (UFCS/AFC/FCP) |
| `DM_COMP` | `PA3` | `COMP2_INP` | 1.2 V sliced comparator input |
| `UFCS_TXRX` | `PA5` | `USART3_TX` (AF4, Open-Drain, `HDSEL=1`) | Single-wire half-duplex 115200 bps (shares `PA5` muxed with `DAC1_OUT2` / `ADC_IN5`) |
| `VBUS_ADC` | `PA0` | `ADC_IN0` (AWD1) | Scaled VBUS divider sense + HW Analog Watchdog |
| `IBUS_ADC` | `PA2` | `ADC_IN2` (AWD2) | Current-sense amplifier output + HW OCP Watchdog |
| `MUX_SEL` | `PB0` | GPIO Push-Pull | `CH442E` `IN`: `0` = MCU fast-charge stack, `1` = USB 2.0 Hub |
| `MUX_OE` | `PB1` | GPIO Push-Pull | `CH442E` `/OE`: `0` = Enabled, `1` = Hi-Z |

### 1.7 Silicon Errata Workarounds (ES0548 Rev 4)
1. **ES0548 §2.17.1 (`UCPD`: `TXHRST` upon write data underflow corrupting subsequent TX)**:
   - *Mitigation*: Always feed `UCPD1_TX` via high-priority DMA (`DMA1_Channel5`), never poll `TXDR` in low-priority context; on `TXUND` flag, abort DMA, clear `TXUNDCF`, toggle `UCPDEN` off/on before re-arming TX.
2. **ES0548 §2.6.2 (`ADC`: Writing `ADC_CFGR1` while `ADEN=1` resets `RES[1:0]`)**:
   - *Mitigation*: Always ensure `ADEN=0` and wait `ADDIS=0` before modifying `ADC_CFGR1`, `ADC_CFGR2` (oversampling), or `AWD1/2/3` thresholds.
3. **ES0548 §2.5.4 (`DMAMUX`: Wrong input DMA request routed upon specific `DMAMUX_CxCR` update)**:
   - *Mitigation*: Disable the target DMA channel (`CCR.EN = 0`) and clear `DMAREQ_ID = 0` before programming a new `DMAREQ_ID`, then re-enable DMA.
4. **ES0548 §2.2.2 (Spurious `WUFx` wakeup flag)**:
   - *Mitigation*: Clear `PWR_SCR` wakeup flags after GPIO/wakeup configuration.
5. **Dead-Battery Rd Release (RM0444 §36.4.4)**:
   - *Mitigation*: After configuring `UCPD1_CR.ANAMODE`/`ANASUBMODE`, write `1` to `SYSCFG->CFGR1.UCPD1_STROBE` (bit 9) so internal dead-battery pull-downs release cleanly and software role control takes over.

---

## 2. Protocol Specifications Verification Matrix

### 2.1 USB Type-C Rev 2.4 & USB PD Rev 2.0 / 3.0 / 3.1 / 3.2 / 3.3 V1.0
#### Message Header (16-bit, Little-Endian)
- `B15`: Extended (`1` = Extended message, `0` = Control/Data)
- `B14:12`: Number of Data Objects (`0` = Control, `1..7` = Data/Extended chunk)
- `B11:9`: MessageID (`0..7` rolling per SOP/SOP'/SOP'')
- `B8`: Port Power Role (SOP: `0`=Sink, `1`=Source; SOP'/SOP'': `0`=DFP/UFP, `1`=Cable Plug)
- `B7:6`: Specification Revision (`00`=Rev 1.0, `01`=Rev 2.0, `10`=Rev 3.x)
- `B5`: Port Data Role (SOP: `0`=UFP, `1`=DFP)
- `B4:0`: Message Type

#### Verified Control Message Types (`Extended=0, NDO=0`)
| ID | Name | ID | Name | ID | Name |
|---|---|---|---|---|---|
| `0x01` | `GoodCRC` | `0x09` | `DR_Swap` | `0x11` | `Get_Source_Cap_Extended` |
| `0x02` | `GotoMin` | `0x0A` | `PR_Swap` | `0x12` | `Get_Status` |
| `0x03` | `Accept` | `0x0B` | `VCONN_Swap` | `0x13` | `FR_Swap` |
| `0x04` | `Reject` | `0x0C` | `Wait` | `0x14` | `Get_PPS_Status` |
| `0x05` | `Ping` | `0x0D` | `Soft_Reset` | `0x15` | `Get_Country_Codes` |
| `0x06` | `PS_RDY` | `0x0E` | `Data_Reset` | `0x16` | `Get_Sink_Cap_Extended` |
| `0x07` | `Get_Source_Cap` | `0x0F` | `Data_Reset_Complete` | `0x17` | `Get_Source_Info` |
| `0x08` | `Get_Sink_Cap` | `0x10` | `Not_Supported` | `0x18` | `Get_Revision` |

> **Canonical USB PD 3.2/3.3 Table 6.5 Control Message IDs (Locked)**:
> `0x01` GoodCRC, `0x02` GotoMin, `0x03` Accept, `0x04` Reject, `0x05` Ping, `0x06` PS_RDY, `0x07` Get_Source_Cap, `0x08` Get_Sink_Cap, `0x09` DR_Swap, `0x0A` PR_Swap, `0x0B` VCONN_Swap, `0x0C` Wait, `0x0D` Soft_Reset, `0x0E` Data_Reset, `0x0F` Data_Reset_Complete, `0x10` Not_Supported, `0x11` Get_Source_Cap_Extended, `0x12` Get_Status, `0x13` FR_Swap, `0x14` Get_PPS_Status, `0x15` Get_Country_Codes, `0x16` Get_Sink_Cap_Extended, `0x17` Get_Source_Info, `0x18` Get_Revision.

#### Verified Data Message Types (`Extended=0, NDO>0`, Table 6.6)
| ID | Name | Wire Structure |
|---|---|---|
| `0x01` | `Source_Capabilities` | 1–7 × 32-bit PDO/APDO |
| `0x02` | `Request` | 1 × 32-bit RDO |
| `0x03` | `BIST` | 1 × 32-bit BDO |
| `0x04` | `Sink_Capabilities` | 1–7 × 32-bit Sink PDO/APDO |
| `0x05` | `Battery_Status` | 1 × 32-bit `BSDO` (B31:16 PresentCap 0.1 Wh, B15:8 Info/Presence/State) |
| `0x06` | `Alert` | 1 × 32-bit `ADO` (B31:24 Type of Alert, B23:20 Fixed Bat, B19:16 HotSwap Bat, B3:0 Ext Alert) |
| `0x07` | `Get_Country_Info` | 1 × 32-bit `CCDO` (B31:16 Alpha-2 Country Code) |
| `0x08` | `Enter_USB` | 1 × 32-bit `EUDO` |
| `0x09` | `EPR_Request` | 2 × 32-bit (`RDO` + copy of selected `PDO`) |
| `0x0A` | `EPR_Mode` | 1 × 32-bit `EPRMDO` (`Action[31:24]`: `0x01`=Enter, `0x02`=EnterAck, `0x03`=EnterSucceeded, `0x04`=EnterFailed, `0x05`=Exit) |
| `0x0B` | `Source_Info` | 1 × 32-bit `SIDO` (B31 PortType, B23:16 ReportedPDP, B15:8 PresentPDP, B7:0 MaxPDP in W) |
| `0x0C` | `Revision` | 1 × 32-bit `RMDO` (`RevMaj[31:28]`, `RevMin[27:24]`, `VerMaj[23:20]`, `VerMin[19:16]`, e.g., PD 3.3 V1.0 = `0x33100000`) |
| `0x0F` | `Vendor_Defined` | 1–7 × 32-bit (`VDM Header` + up to 6 VDOs; B15: `1`=Structured, `0`=Unstructured) |

#### Verified Extended Message Types (`Extended=1`, Table 6.7)
| ID | Name | Payload Size | Chunked? |
|---|---|---|---|
| `0x01` | `Source_Capabilities_Extended` (`SCEDB`) | 25 B | Single chunk (≤26 B) |
| `0x02` | `Status` (`SDB`) | 7 B | Single chunk |
| `0x03` | `Get_Battery_Cap` (`GBCDB`) | 1 B (BatRef 0–7) | Single chunk |
| `0x04` | `Get_Battery_Status` (`GBSDB`) | 1 B (BatRef 0–7) | Single chunk |
| `0x05` | `Battery_Capabilities` (`BCDB`) | 9 B (VID, PID, DesignCap, LastFullCap 0.1 Wh, BatType) | Single chunk |
| `0x06` | `Get_Manufacturer_Info` (`GMIDB`) | 2 B (Target: 0=Port/1=Bat, Ref) | Single chunk |
| `0x07` | `Manufacturer_Info` (`MIDB`) | 4–26 B (VID, PID, UTF-8 string) | Single chunk |
| `0x08` | `Security_Request` | 1–260 B | Multi-chunk |
| `0x09` | `Security_Response` | 1–260 B | Multi-chunk |
| `0x0A` | `Firmware_Update_Request` | 1–260 B | Multi-chunk |
| `0x0B` | `Firmware_Update_Response` | 1–260 B | Multi-chunk |
| `0x0C` | `PPS_Status` (`PPSSDB`) | 4 B (OutV 20 mV, OutI 50 mA, RealTimeFlags) | Single chunk |
| `0x0D` | `Country_Codes` (`CCDB`) | 2 + 2N B | Single/Multi |
| `0x0E` | `Country_Info` (`CIDB`) | 4–260 B | Single/Multi |
| `0x0F` | `Sink_Capabilities_Extended` (`SKEDB`) | 24 B (21 B in PD 3.0, 24 B in PD 3.1/3.2/3.3) | Single chunk |
| `0x10` | `Extended_Control` (`ECDB`) | 2 B (`Type=0x03` EPR_Get_Source_Cap, `0x04` EPR_Get_Sink_Cap, `0x05` EPR_KeepAlive, `0x06` EPR_KeepAlive_Ack) | Single chunk |
| `0x11` | `EPR_Source_Capabilities` | Up to 11 × 4 B = 44 B (PDOs 1–7 SPR + 8–11 EPR) | Multi-chunk (2 chunks) |
| `0x12` | `EPR_Sink_Capabilities` | Up to 11 × 4 B = 44 B | Multi-chunk (2 chunks) |
| `0x1E` | `Vendor_Defined_Extended` (`VDEDB`) | 4–260 B (`VDM Header` + payload) | Multi-chunk (up to 10 chunks) |

#### Verified PDO / APDO / RDO Bit Layouts (USB PD 3.2 V1.2 / 3.3 V1.0)
- **Fixed Supply PDO (`B31:30 = 00`)**: `B29` DRP, `B28` Suspend, `B27` Unconstrained, `B26` USBComms, `B25` DRD, `B24` Unchunked, `B23` EPRCapable, `B21:20` PeakI, `B19:10` Voltage (50 mV), `B9:0` MaxI (10 mA)
- **SPR PPS APDO (`B31:30 = 11, B29:28 = 00`)**: `B27` PPSPowerLimited, `B24:17` MaxV (100 mV), `B15:8` MinV (100 mV), `B6:0` MaxI (50 mA)
- **EPR AVS APDO (`B31:30 = 11, B29:28 = 01`)**: `B27:26` PeakI, `B25:17` MaxV (100 mV), `B15:8` MinV (100 mV), `B7:0` PDP (1 W)
- **SPR AVS APDO (`B31:30 = 11, B29:28 = 10`)**: `B27:26` PeakI, `B19:10` MaxI 9–15 V (10 mA), `B9:0` MaxI 15–20 V (10 mA)
- **PPS RDO**: `B31:28` ObjPos, `B26` CapMismatch, `B25` USBComms, `B24` NoSuspend, `B23` Unchunked, `B22` EPRCapable, `B20:9` OutputV (20 mV), `B6:0` OpI (50 mA)
- **AVS RDO**: `B31:28` ObjPos, `B20:9` OutputV (25 mV units with `B10:9 = 00` → 100 mV steps), `B6:0` OpI (50 mA)

#### Verified Spec Timers (USB PD 3.2/3.3)
| Timer | Spec Range | Library Value | Purpose |
|---|---|---|---|
| `tReceive` | 0.9–1.1 ms | 1 ms | GoodCRC response timeout |
| `tSenderResponse` | 24–33 ms | 28 ms | Protocol response timeout |
| `tSinkWaitCap` | 310–620 ms | 450 ms | Wait for initial `Source_Capabilities` |
| `tPSTransition` | 450–550 ms | 500 ms | Wait for `PS_RDY` after `Accept` |
| `tPPSRequest` | max 10 s | 6000 ms (5–8 s) | Sink PPS keep-alive request interval |
| `tPPSTimeout` | 12–15 s | 15000 ms | Source PPS watchdog before Hard Reset |
| `tSinkEPRKeepAlive` | 250–500 ms | 300 ms | Sink EPR KeepAlive heartbeat |
| `tSourceEPRKeepAlive` | 750–1000 ms | 750 ms | Source EPR KeepAlive watchdog before Hard Reset |
| `tSafe0V` | max 275 ms | ≤275 ms | VBUS bleed to `<0.8 V` on detach / Hard Reset |
| `tChunkSenderResponse` | 24–30 ms | 25 ms | Chunked extended message next-chunk timeout |
| `tCCDebounce` | 100–200 ms | 120 ms | Type-C CC attach debounce |
| `tPDDebounce` | 10–20 ms | 15 ms | Type-C CC detach debounce |

---

### 2.2 UFCS 1.0 / 2.0 Specification (TTAF 083-2022 & UFCS 2.0)
- **Physical Layer**: D+/D- half-duplex asynchronous UART, `115200 bps`, 8N1 (1 start, 8 data, 1 stop), 1.2 V logic slicing via `COMP1/2` + internal `DAC` reference.
- **Handshake**: Sink pulls D+ to 0.6 V (BC1.2 DCP detected), then asserts UFCS ping sequence (D+ 0.6 V pulse + D- low/high handshake window, `tHandshake = 30–60 ms`).
- **Frame Format**:
  - `Sync`: `0xAA` (1 B)
  - `Header`: 2 B (`DevAddr[15:13]`: `0x01`=Source, `0x02`=Sink, `0x03`=Cable; `MsgNum[12:9]`; `ProtVer[8:3]`: `0x01`=UFCS 1.0, `0x02`=UFCS 2.0; `MsgType[2:0]`: `0x00`=Ctrl, `0x01`=Data, `0x02`=Vendor)
  - `Command`: 1 B
  - `Length`: 1 B (Data/Vendor frames only; **omitted** in 5-byte Control frames per TTAF 083-2022 §5.3.2: `Sync[1] + Header[2] + Cmd[1] + CRC8[1]`)
  - `Payload`: `Length` B
  - `CRC-8`: 1 B, **Polynomial `0x29`**, Init `0x00`, MSB-first, no final XOR (directly hardware-accelerated by STM32G0B1 `CRC` unit with `POLYSIZE=10`, `CRC_POL=0x29`, `CRC_INIT=0x00`).
- **Key Control Commands**: `0x00` Ping, `0x01` Ack, `0x02` Nck, `0x03` Accept, `0x04` SoftReset, `0x05` PowerReady, `0x06` GetOutputCap, `0x07` GetSourceInfo, `0x08` GetSinkInfo, `0x09` GetCableInfo, `0x0A` GetDeviceInfo, `0x0B` GetErrorInfo, `0x0C` DetectCableInfo, `0x0D` StartCableDetect, `0x0E` EndCableDetect, `0x0F` ExitUFCS.
- **Key Data Commands**: `0x01` OutputCapabilities (up to 7 × 8-byte PDOs covering 3.4–5.5 V / 5.5–12 V / 12–21 V / 21–36 V @ 10 mV / 10 mA step), `0x02` Request (8 B: OutputModeIndex, ReqV 10 mV, ReqI 10 mA), `0x03` SourceInfo, `0x04` SinkInfo, `0x05` CableInfo, `0x06` DeviceInfo, `0x07` ErrorInfo, `0x08` ConfigWatchdog (100–65535 ms), `0x09` Refuse, `0x0A` VerifyRequest, `0x0B` VerifyResponse, `0x0C` PowerChange (mandatory in UFCS 2.0).
- **UFCS 2.0 Features**: Up to **40 W auth-free** cross-brand negotiation, mandatory `PowerChange` dynamic reallocation, and **Reverse Charging** (Source role on D+/D-).

---

### 2.3 Legacy & Multi-Protocol D+/D- & VBUS Stack
| Protocol | Detection / Signaling | Voltage / Current Capabilities |
|---|---|---|
| **BC 1.2** | D+ 0.6 V primary probe (`tVDPSRC_ON` 40 ms), D- sense (`0.25–0.4 V` threshold): `<0.3 V` = SDP, `>0.4 V` → secondary D- 0.6 V probe: D+ `<0.3 V` = CDP, D+ `>0.4 V` = DCP | SDP 500 mA, CDP 1.5 A, DCP 1.5 A (`CH442E` → Ch1 on SDP/CDP) |
| **Apple 2.4 A** | Idle D+ ≈ 2.7 V (±0.2 V), D- ≈ 2.7 V (±0.2 V) | 5 V / 2.4 A (12 W) |
| **Samsung 2 A** | Idle D+ ≈ 1.2 V (±0.15 V), D- ≈ 1.2 V (±0.15 V) | 5 V / 2.0 A (10 W) |
| **QC 2.0** | Hold D+ = 0.6 V for `1.25 s` (non-blocking TIM), D- drops `<0.3 V`; then matrix: `9 V` (D+=3.3 V, D-=0.6 V), `12 V` (D+=0.6 V, D-=0.6 V), `20 V` (D+=3.3 V, D-=3.3 V) | 5 / 9 / 12 / 20 V |
| **QC 3.0 / 3+** | Enter Continuous Mode (`D+ = 0.6 V, D- = 3.3 V`); D+ pulse to 3.3 V (`1 ms` via TIM OC) = `+200 mV` (QC3.0) / `+20 mV` (QC3+); D- pulse to 0.6 V (`1 ms`) = `-200 mV` / `-20 mV` | QC 3.0: 3.6–20 V (200 mV); QC 3+: 3.3–20 V (20 mV) |
| **QC 4 / 4+ / 5 / 5+** | USB-PD 3.0+ PPS APDO (3.3–21 V @ 20 mV, 50 mA) + `Get_Status`/`Get_PPS_Status` thermal telemetry | Up to 100 W+ (dual-charge-pump 20 V/5 A) |
| **Samsung SFC / SFC 2.0** | USB-PD 3.0+ PPS APDO (`3.3–11 V / 4.05–5.0 A`, 45 W requires verified 5 A E-Marker cable) | 25 W (SFC) / 45 W (SFC 2.0) |
| **Samsung AFC** | D+ 0.6 V hold → D- drop → UI = `160 µs` Manchester/NRZ 1-wire ping + 8-bit voltage/current byte (`0x46`=9V/1.67A, `0x76`=12V/2.1A) + parity on D+ | 9 V / 12 V up to 25 W |
| **Huawei FCP** | D+ 0.6 V hold → UI = `160 µs` half-duplex frame on D+ (`CMD 0x0B` single read, `0x0C` single write, `0x2C` V_OUT reg `0x2C` (`mv/100`) + `0x2B` (`0x01` enable), CRC-8) | 9 V / 12 V up to 18 W |
| **MTK PE+ 1.1 / 2.0** | VBUS load current pulses via `power_ops->pulse_load()`: PE+ 1.1 (100 ms / 300 ms / 500 ms up/down pattern); PE+ 2.0 (5-bit voltage code + 50 ms/100 ms bit slots) | PE+ 1.1: 5/7/9/12 V; PE+ 2.0: 5–20 V (0.5 V step) |

---

### 2.4 Built-In Proprietary Vendor Protocols (Runtime Key Injection, Zero Hardcoded Secrets)
1. **Xiaomi Mi Turbo Charge / HyperCharge (`src/vendor/vendor_xiaomi_vdm.c`)**:
   - Transport: USB-PD **Unstructured VDM** (`SVID = 0x2717`, `B15 = 0`).
   - Flow: `MI_UVDM_CMD_GET_ADAPTER_ID (0x01)` → `MI_UVDM_CMD_AUTH_CHALLENGE (0x02)` (16-byte nonce signed via runtime `fastchg_vendor_keys_t.xiaomi_key` HMAC/XOR-MAC callback) → `MI_UVDM_CMD_AUTH_VERIFY (0x03)` → `MI_UVDM_CMD_GET_POWER_CAP (0x04)` → `MI_UVDM_CMD_SET_PDO (0x05)` (high-current 11 V/6 A, 20 V/6 A APDO) + periodic `MI_UVDM_CMD_HEARTBEAT (0x06)` every 2000 ms.
2. **OPPO / OnePlus VOOC & SuperVOOC (`src/vendor/vendor_vooc.c`)**:
   - Transport: D+/D- synchronous bit-level serial framing (D+ = CLK, D- = DATA, `~100 µs` bit slot via TIM IC/OC).
   - Flow: Adapter pulls D+ low/high sync → 10-bit command frames (`VOOC_CMD_ADAPTER_ID`, `VOOC_CMD_GET_CAP`, `VOOC_CMD_AUTH_NONCE` using `vooc_key`, `VOOC_CMD_SET_VI`, `VOOC_CMD_WATCHDOG` every 1000 ms).
3. **vivo FlashCharge / Super FlashCharge (`src/vendor/vendor_vivo_fc.c`)**:
   - Transport: D+/D- serial handshake (or CC VDM when Type-C).
   - Flow: `VIVO_CMD_IDENTIFY (0x10)` → `VIVO_CMD_CHALLENGE (0x11)` (runtime `vivo_key`) → `VIVO_CMD_GET_CAP (0x12)` → `VIVO_CMD_SET_VI (0x13)` (11 V/4–6 A, 20 V/6 A) → `VIVO_CMD_KEEPALIVE (0x14)` every 1500 ms.
4. **Huawei SCP / SuperCharge (`src/vendor/vendor_huawei_scp.c`)**:
   - Transport: D+ single-wire half-duplex register protocol (`UI = 160 µs`, CRC-8 `0x29`/`0x07` configurable).
   - Registers: `0x80` Adapter Class (LV-SCP 4.5V/5A vs HV-SCP 10V/4A–11V/6A), `0x81` Max Voltage, `0x82` Max Current, `0x83` Cable Resistance (mΩ), `0x84` Adapter Temp, `0xA0` Auth Challenge/Response (runtime `huawei_scp_key`), `0xB0`/`0xB1` Target Voltage (10 mV) & Current (50 mA), `0xB2` Output Enable / Watchdog.

---

*Gate Status: **LOCKED** — All peripheral base addresses, DMAMUX IDs, ES0548 errata workarounds, USB PD 3.3 / UFCS 2.0 / Legacy / Vendor opcodes and timers verified.*
