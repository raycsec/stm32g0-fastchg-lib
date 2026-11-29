# libfastchg-g0

面向 **STM32G0B1CET6** 的 ISO C99 非阻塞、零堆分配多协议快充库，支持 USB Type-C 2.4、USB PD 2.0–3.3（SPR/EPR/PPS/AVS）、QC 2.0–5+、UFCS 1.0/2.0、BC 1.2、Apple 2.4 A、Samsung 2 A、AFC、FCP、MTK PE+ 1.1/2.0 及运行时密钥注入的小米/VOOC/vivo/SCP 协议引擎。

[English](README.md) | 简体中文

## 1. 已实现协议与特性

| 协议 / 特性 | 角色 | 编译裁剪宏 | STM32G0B1 硬件外设 |
|---|---|---|---|
| USB Type-C Rev 2.4（Default / 1.5 A / 3.0 A Rp、DRP、VCONN、死电池释放） | Sink / Source | `FASTCHG_ENABLE_PD`、`PD_SINK`、`PD_SOURCE` | `UCPD1`（`PA8`/`PB15`）、`SYSCFG_CFGR1` |
| USB PD 2.0 / 3.0 / 3.1 EPR (240 W) / 3.2 / 3.3 SPR & EPR AVS、PPS、Battery/Variable PDO | Sink / Source | `PD_PPS`、`PD_AVS`、`PD_EPR`、`PD_BATTERY_PDO`、`PD_SWAP`、`PD_BIST` | `UCPD1` + `DMA1`（`DMAMUX1` 58/59） |
| USB PD 扩展与 VDM（14 项：`BCDB`、`BSDO`、`ADO`、`SDB`、`PPSSDB`、`SIDO`、`SCEDB`、`SKEDB`、`MIDB`、`RMDO`、`CCDB`、`CIDB`、260 B `VDEDB`、`Security`/`FW_Update`、`SOP'`/`SOP''` E-Marker） | Responder / Requester | `PD_EXT_MSGS`、`PD_EXT_BATTERY`、`PD_EXT_STATUS`、`PD_EXT_CAPS_INFO`、`PD_EXT_VDEDB`、`PD_EXT_SEC_FW`、`PD_EMARKER`、`PD_SVDM` | `UCPD1` + `DMA1` |
| Qualcomm QC 2.0 / 3.0 / 3+ 与 QC 4–5+ / Samsung SFC 2.0 | Sink / Source | `FASTCHG_ENABLE_QC`、`QC2`、`QC3`、`PD_PPS` | `DAC1`、`ADC1`、`TIM3` |
| UFCS 1.0 / 2.0（115200 bps、CRC-8 `0x29`、40 W 免鉴权、>40 W 鉴权、反向充电） | Sink / Source | `FASTCHG_ENABLE_UFCS`、`UFCS_AUTH`、`UFCS_INFO`、`UFCS_SOURCE` | `USART3` + `DMA1`（54/55）、`CRC` |
| BC 1.2（SDP/CDP/DCP）、Apple 2.4 A、Samsung 2 A | Sink / Source | `BC12_LEGACY`、`APPLE_SAMSUNG_2A` | `DAC1`、`COMP1/2`、`ADC1`、`TIM3`、`CH442E` |
| Samsung AFC、Huawei FCP、MTK PE+ 1.1 / 2.0 | Sink | `AFC`、`FCP`、`MTK_PE11`、`MTK_PE20` | `DAC1`、`ADC1`、`TIM3`、`CH442E` |
| 私有协议引擎：小米 VDM (`0x2717`)、OPPO VOOC/SuperVOOC、vivo FlashCharge、华为 SCP | Sink | `XIAOMI`/`XIAOMI_AUTH`、`VOOC`/`VOOC_SUPERVOOC`、`VIVO`/`VIVO_AUTH`、`SCP`/`SCP_HV` | `UCPD1` / `USART3` / `TIM3` / `CRC` |
| 系统与诊断：无锁 SPSC ISR 队列、`fastchg_next_wakeup_ms()`、统一档位、Source 播发、报文观察器、追踪钩子、插件 API、扫描器、策略 | 应用 / 系统 | `WIRE_OBSERVER`、`PLUGIN_API`、`SCANNER`、`POLICY`、`TRACE` | 平台无关 |

## 2. 目录结构

```text
include/fastchg/    公开头文件（config.h、fastchg_config.h、types.h、api.h、fastchg.h、hal_ops.h、trace.h 等）
src/                主调度、互锁引擎、CRC 软实现、扫描器、策略仲裁、上层 SDK API
src/internal/       私有内部头文件（spsc_ring.h 无锁 ISR 环形队列）
src/pd/             USB Type-C、PRL、扩展/VDM 与策略引擎实现
src/dpdm/           D+/D- 与 VBUS 协议引擎（BC 1.2、QC、UFCS、AFC、FCP、MTK PE+）
src/vendor/         小米 VDM、OPPO VOOC、vivo FlashCharge、华为 SCP（运行时密钥注入）
port/stm32g0b1/     STM32G0B1CET6 寄存器移植层（UCPD1+DMA、CRC、DAC/COMP/ADC/USART3/TIM）
examples/           可编译示例：pd_sink_minimal/、dual_slot_hub_full/、proto_scanner/
tests/              主机仿真环境与单元测试/故障注入套件
docs/               规范与寄存器核验矩阵、架构说明与移植文档
```

## 3. 编译期配置与实测体积

全部开关定义于 `include/fastchg/config.h`（别名 `include/fastchg/fastchg_config.h`），并与 `CMakeLists.txt` 中 `option(...)` 一一对应。未显式覆盖时，二级子特性宏自动跟随父宏级联。

| 分组 | 宏名称（默认值） | 编译期 `#error` 与静态断言规则 |
|---|---|---|
| USB-PD | `FASTCHG_ENABLE_PD=1`、`PD_SINK`、`PD_SOURCE`、`PD_SWAP`、`PD_PPS`、`PD_AVS`、`PD_EPR`、`PD_BATTERY_PDO`、`PD_EMARKER`、`PD_BIST`、`PD_SVDM` | `PD=0 && DPDM=0` 触发 `#error`；`PD=1 && !PD_SINK && !PD_SOURCE` 触发 `#error`；`PD=0` 时开启 PD 子项或 `XIAOMI=1` 触发 `#error`；`PD_EXT_MSGS=0` 时开启 `PD_EPR=1` 触发 `#error` |
| PD 扩展消息 | `FASTCHG_ENABLE_PD_EXT_MSGS`、`PD_EXT_BATTERY`、`PD_EXT_STATUS`、`PD_EXT_CAPS_INFO`、`PD_EXT_VDEDB`、`PD_EXT_SEC_FW` | `PD_EXT_MSGS=0` 时开启任意 `PD_EXT_*=1` 触发 `#error` |
| D+/D- & VBUS | `FASTCHG_ENABLE_DPDM=1`、`DPDM_SINK`、`DPDM_SOURCE`、`BC12_LEGACY`、`APPLE_SAMSUNG_2A`、`QC`、`QC2`、`QC3`、`UFCS`、`UFCS_AUTH`、`UFCS_INFO`、`UFCS_SOURCE`、`AFC_FCP`、`AFC`、`FCP`、`MTK_PE`、`MTK_PE11`、`MTK_PE20` | `DPDM=1 && !DPDM_SINK && !DPDM_SOURCE` 触发 `#error`；`DPDM=0` 时开启 DPDM 子项或 `VOOC`/`VIVO`/`SCP=1` 触发 `#error`；父宏为 `0` 且子宏为 `1` 触发 `#error` |
| 私有与 SDK | `XIAOMI`/`XIAOMI_AUTH`、`VOOC`/`VOOC_SUPERVOOC`、`VIVO`/`VIVO_AUTH`、`SCP`/`SCP_HV`、`SCANNER=1`、`POLICY=1`、`WIRE_OBSERVER=1`、`PLUGIN_API=1`、`FASTCHG_ENABLE_TRACE=0` | `FASTCHG_ENABLE_TRACE=0` 时追踪宏编译为 `((void)0)`（`0 B` Flash/RAM） |
| 硬件与缓存 | `FASTCHG_USE_HW_CRC=0`、`FASTCHG_USE_DMA=1`、`FASTCHG_EXT_BUF_SIZE=260`、`FASTCHG_PD_MAX_RAW_LEN=32`、`FASTCHG_ISR_QUEUE_SIZE=16` | `FASTCHG_STATIC_ASSERT`：`EXT_BUF_SIZE >= 260`、`PD_MAX_RAW_LEN >= 32`、`sizeof(fastchg_vendor_arena_t) <= 64`、`ISR_QUEUE_SIZE` 为 2 的幂 |

主机 `gcc 12.2.0`（`-std=c99 -Wall -Wextra -Wpedantic -Werror -Os -ffunction-sections -fdata-sections`，`FASTCHG_ENABLE_TRACE=0`）实测结果：

| 配置 Profile | 核心 `.text` | `.data` | `.bss` | `sizeof(fastchg_ctx_t)` |
|---|---:|---:|---:|---:|
| Profile A：极简 PD-Sink-Only | `20,982 B` | `0 B` | `0 B` | `1,152 B` |
| Profile B：标准 Hub（PD DRP + PPS + 扩展电池/状态 + BC 1.2/QC/UFCS 40 W） | `51,438 B` | `0 B` | `0 B` | `1,808 B` |
| Profile C：全功能（全协议 + 4 私有协议 + 观察器 + 插件） | `68,063 B` | `0 B` | `0 B` | `1,864 B` |

## 4. 项目集成步骤

### CMake
```cmake
add_subdirectory(third_party/libfastchg-g0)
target_link_libraries(firmware PRIVATE fastchg::core fastchg::stm32g0b1)
```

### STM32CubeIDE / Makefile
1. 头文件路径：`-Iinclude -Isrc -Iport/stm32g0b1`。
2. 核心源文件：`src/crc_sw.c`、`src/interlock.c`、`src/fastchg.c`、`src/fastchg_api.c`，按需加入 `src/pd/*.c`、`src/dpdm/dpdm_engine.c`、`src/proto_scanner.c`、`src/policy_arbiter.c`、`src/vendor/*.c`。
3. 目标移植文件：`port/stm32g0b1/pd_phy_g0b1.c`、`port/stm32g0b1/dpdm_hw_g0b1.c`、`port/stm32g0b1/crc_hw_g0b1.c`（目标板加 `-DFASTCHG_USE_HW_CRC=1`）。
4. 编译选项：`-std=c99 -Os -ffunction-sections -fdata-sections`，链接选项 `-Wl,--gc-sections`。

### 板级 Vtable 与 ISR 接入
- 按 `include/fastchg/hal_ops.h` 实现 `fastchg_power_ops_t`（含 `lock_local_power(true/false)` 防止 `TPS2121` 等双输入开关 OTG 自环）、`fastchg_bms_ops_t`（支持热插拔电池槽 Ref 4/5/6+）、`fastchg_cfg_ops_t`、`fastchg_mux_ops_t`（未使用表可传 `NULL`）。
- 在 `UCPD1`、`DMA1`、`ADC1` AWD 或 `TIM` 中断中调用 `fastchg_isr_push(&g_fc, ev_type, arg0, arg1, now_ms)` 入队；主循环调用 `fastchg_poll()` 消费无锁 SPSC 环形队列。

## 5. 使用方式与可运行示例

| 示例源码 | 目标程序 | 说明 |
|---|---|---|
| `examples/pd_sink_minimal/main.c` | `build/pd_sink_minimal` | 独立极简 PD-Sink-Only（`FASTCHG_ENABLE_PD_SINK=1`、`PD_EMARKER=1`，其余协议全关） |
| `examples/dual_slot_hub_full/main.c` | `build/dual_slot_hub_full` | STM32G0B1 双槽扩展坞：DRP、EPR 240 W + UFCS 2.0 播发、14 项扩展消息、`CH442E` 切换、占位密钥注入 |
| `examples/proto_scanner/main.c` | `build/proto_scanner` | 充电器与 E-Marker 线缆自动扫描，输出 `fastchg_charger_report_t` |

### 非阻塞轮询与 STOP 模式低功耗唤醒
```c
#include "fastchg/api.h"

static fastchg_ctx_t g_fc;

void app_init(const fastchg_init_t *hal_cfg, const fastchg_vendor_keys_t *runtime_keys) {
    fastchg_init(&g_fc, hal_cfg);
    if (runtime_keys) {
        fastchg_set_vendor_keys(&g_fc, runtime_keys); /* 运行时加载密钥；未配置返回 KEY_NOT_SET */
    }
}

void app_loop(void) {
    uint32_t now = board_now_ms();
    fastchg_poll(&g_fc, now);
    uint32_t sleep_ms = fastchg_next_wakeup_ms(&g_fc, now);
    if (sleep_ms == FASTCHG_WAIT_FOREVER) {
        board_enter_stop_until_exti(); /* 未连接/空闲：进入 STM32G0B1 STOP 模式 */
    } else if (sleep_ms > 0u) {
        board_sleep_ms(sleep_ms);      /* 休眠至下一个协议定时点 */
    }
}
```

## 6. STM32G0B1CET6 外设引脚表与电气注意事项

| 外设 | 引脚 / 基址 | 配置与 DMA | 勘误与电气要求 |
|---|---|---|---|
| `UCPD1` | `PA8`（CC1）、`PB15`（CC2）、`0x4000A000` | HSI16：`PSC=0`、`HBITCLKDIV=26`、`TRANSWIN=7`、`IFRGAP=15`；`DMAMUX1` RX=`58`、TX=`59` | **ES0548 §2.17.1**：TX DMA 高优先级 + `TXUND` 恢复；初始化后置位 `SYSCFG_CFGR1.UCPD1_STROBE`（bit 9）；外部 CC 加 `<= 24 V` ESD/OVP 钳位 |
| `CRC` | `0x40023000` | 可编程多项式（UFCS CRC-8 `0x29`、CRC-16、CRC-32）+ 位反转 | 驱动 `436 B`；软回退位于 `src/crc_sw.c` |
| `USART3` | `PA5`（AF4、开漏、`HDSEL=1`） | 115200 bps 8N1；`DMAMUX1` RX=`54`、TX=`55` | DMA 驱动 UFCS 帧收发（SCP/VOOC 走板级单线/位操作钩子） |
| `ADC1` + AWD | `PA0`/`PA2`/`PA4`/`PA5`（VBUS / IBUS / D+ / D-） | 16x 硬件过采样 + `AWD1`/`AWD2`；`DMAMUX1`=`5` | **ES0548 §2.6.2**：修改 `ADC_CFGR1`/`CFGR2` 前必须确保 `ADEN=0` |
| `DMA1` / `DMAMUX1` | Ch1–Ch5 | 静态通道路由（ADC1 / USART3 / UCPD1） | **ES0548 §2.5.4**：重配前先失能 DMA 通道并将 `DMAREQ_ID` 清零 |
| `DAC1` + `COMP1/2` + `TIM1/2/3` | `PA4`/`PA5`（DAC）、`PA1`/`PA3`（COMP）、`PB0`/`PB1`（`CH442E`） | D+/D- 偏置、1.2 V 比较切片、`TIM1_BKIN` 硬件刹车 | 硬件级关断，不依赖 CPU 响应延迟 |
| `CH442E` | GPIO SEL | `CH0` = MCU、`CH1` = USB 2.0 Hub | 与活跃 D+/D- 协议及 USB SOF 互锁 |

### 电气安全检查清单
1. **抗环路锁电、抗倒灌与 `vSafe0V` 275 ms 泄放**：Source 接入时先调用 `lock_local_power(true)` 再建立 `vSafe5V`，拔出泄放至 `vSafe0V`（`275 ms` 内 `<= 800 mV`）后调用 `lock_local_power(false)` 恢复外部供电优先。调用 `fastchg_source_set_power_budget(ctx, max_mw, active_slots_mask)` 可在 50 W / 100 W / 140 W+ EPR/AVS/PPS 档位间动态切换，并在放电中掉电降额时不断电退出 EPR。开启 Source VBUS FET 前调用 `fastchg_interlock_check_source_fet_enable(&g_fc.interlock, port_vbus_mv, sink_path_active)`（拦截 `> 800 mV`、Sink 通路活跃或 `FAULT_OVP` 锁存）。拔出时在 `pwr->set_vbus_bleed(true)` 接入泄放回路，保证 `275 ms` 内 VBUS 降至 `< 0.8 V`。
2. **E-Marker 3 A / 5 A 与 20 V / 50 V EPR 门控**：未完成 `SOP'` E-Marker 认证前，请求 `> 3000 mA` 返回 `FASTCHG_ERR_CABLE_LIMIT`，请求 `> 20000 mV` 返回 `FASTCHG_ERR_INTERLOCK`。
3. **`CH442E` 切换**：USB 枚举前先调用 `fastchg_api_dpdm_reset()` 再调用 `fastchg_api_switch_mux_to_hub()`。检测到 USB SOF 时拒绝 D+/D- 高压注入并返回 `FASTCHG_ERR_INTERLOCK`。
4. **PD 优先 QC 互斥与 Source 看门狗**：USB-PD 收到 `GoodCRC` 后立即通过 `FASTCHG_LOCK_PD_ACTIVE` 锁死 D+/D- BC 1.2 DCP（0.6 V 镜像）与 QC 2.0/3.0/3+（1.25 s 保持）源端状态机。在 `fastchg_next_wakeup_ms()` 到期前调用 `fastchg_poll()`，保证 `tPPSRequest`（`<= 8 s`）、Source 端 `15 s` `tPPSTimeout` Hard Reset 看门狗及 EPR KeepAlive（`<= 300 ms` Sink / `750 ms` 源端看门狗）正常触发。
5. **互锁错误处理**：`FASTCHG_ERR_INTERLOCK` 排查 `g_fc.interlock.last_violation_mask`；`FASTCHG_ERR_HW_FAULT` 断开 VBUS FET，遥测恢复安全后调用 `fastchg_api_set_fault_latch(&g_fc, false)` 解除。

## 7. 构建、测试与协议

```bash
make clean && make all && make test
make asan
make analyzer
make hw_crc_test         # FASTCHG_USE_HW_CRC=1 静态库链接与 171 项扩展测试
make non_sim_port        # 裸机非 SIM_MMIO STM32G0B1 移植层编译核验
make stripped_size
make profile_matrix
make negative_interlocks
```

MIT License — 详见 [LICENSE](LICENSE)。
