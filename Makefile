CC ?= gcc
CFLAGS := -std=c99 -Wall -Wextra -Wpedantic -Werror -Os -ffunction-sections -fdata-sections
INCLUDES := -Iinclude -Isrc -Iport/stm32g0b1 -Itests

CORE_SRCS := \
	src/crc_sw.c \
	src/interlock.c \
	src/pd/pd_prl.c \
	src/pd/pd_typec.c \
	src/pd/pd_ext_msgs.c \
	src/pd/pd_pe.c \
	src/dpdm/dpdm_engine.c \
	src/proto_scanner.c \
	src/policy_arbiter.c \
	src/fastchg.c \
	src/fastchg_api.c \
	src/vendor/vendor_xiaomi_vdm.c \
	src/vendor/vendor_vooc.c \
	src/vendor/vendor_vivo_fc.c \
	src/vendor/vendor_huawei_scp.c

PORT_SRCS := \
	port/stm32g0b1/pd_phy_g0b1.c \
	port/stm32g0b1/dpdm_hw_g0b1.c \
	port/stm32g0b1/crc_hw_g0b1.c

BUILD_DIR := build

.PHONY: all test hw_crc_test non_sim_port profile_matrix negative_interlocks asan stripped_size analyzer clean

all: $(BUILD_DIR)/libfastchg_core.a $(BUILD_DIR)/test_suite $(BUILD_DIR)/test_scenarios $(BUILD_DIR)/test_extended_coverage $(BUILD_DIR)/fuzz_pd_ufcs $(BUILD_DIR)/pd_sink_minimal $(BUILD_DIR)/dual_slot_hub_full $(BUILD_DIR)/proto_scanner

$(BUILD_DIR):
	@mkdir -p $(BUILD_DIR)/core $(BUILD_DIR)/port

$(BUILD_DIR)/libfastchg_core.a: $(CORE_SRCS) | $(BUILD_DIR)
	@for f in $(CORE_SRCS); do \
		$(CC) $(CFLAGS) $(INCLUDES) -c $$f -o $(BUILD_DIR)/core/$$(basename $$f .c).o || exit 1; \
	done
	@ar rcs $@ $(BUILD_DIR)/core/*.o
	@size -t $(BUILD_DIR)/core/*.o

$(BUILD_DIR)/test_suite: $(CORE_SRCS) $(PORT_SRCS) tests/sim_env.c tests/test_suite.c | $(BUILD_DIR)
	$(CC) $(CFLAGS) -DFASTCHG_STM32G0B1_SIM_MMIO=1 $(INCLUDES) \
		$(CORE_SRCS) $(PORT_SRCS) tests/sim_env.c tests/test_suite.c -o $@

$(BUILD_DIR)/dual_slot_hub_full: $(CORE_SRCS) $(PORT_SRCS) examples/dual_slot_hub_full/main.c | $(BUILD_DIR)
	$(CC) $(CFLAGS) -DFASTCHG_STM32G0B1_SIM_MMIO=1 -Iinclude -Isrc -Iport/stm32g0b1 \
		$(CORE_SRCS) $(PORT_SRCS) examples/dual_slot_hub_full/main.c -o $@

$(BUILD_DIR)/proto_scanner: $(CORE_SRCS) examples/proto_scanner/main.c | $(BUILD_DIR)
	$(CC) $(CFLAGS) -Iinclude -Isrc \
		$(CORE_SRCS) examples/proto_scanner/main.c -o $@

$(BUILD_DIR)/pd_sink_minimal: src/crc_sw.c src/interlock.c src/pd/pd_prl.c src/pd/pd_typec.c src/pd/pd_ext_msgs.c src/pd/pd_pe.c src/fastchg.c src/fastchg_api.c examples/pd_sink_minimal/main.c | $(BUILD_DIR)
	$(CC) $(CFLAGS) -Iinclude -Isrc \
		-DFASTCHG_ENABLE_PD=1 -DFASTCHG_ENABLE_PD_SINK=1 -DFASTCHG_ENABLE_PD_EMARKER=1 \
		-DFASTCHG_ENABLE_PD_SOURCE=0 -DFASTCHG_ENABLE_PD_SWAP=0 -DFASTCHG_ENABLE_PD_AVS=0 \
		-DFASTCHG_ENABLE_PD_PPS=0 -DFASTCHG_ENABLE_PD_EPR=0 -DFASTCHG_ENABLE_PD_BATTERY_PDO=0 -DFASTCHG_ENABLE_PD_EXT_MSGS=0 \
		-DFASTCHG_ENABLE_PD_BIST=0 -DFASTCHG_ENABLE_PD_SVDM=0 -DFASTCHG_ENABLE_DPDM=0 \
		-DFASTCHG_ENABLE_XIAOMI=0 -DFASTCHG_ENABLE_SCANNER=0 -DFASTCHG_ENABLE_POLICY=0 \
		-DFASTCHG_ENABLE_WIRE_OBSERVER=0 -DFASTCHG_ENABLE_PLUGIN_API=0 \
		src/crc_sw.c src/interlock.c src/pd/pd_prl.c src/pd/pd_typec.c src/pd/pd_ext_msgs.c src/pd/pd_pe.c src/fastchg.c src/fastchg_api.c examples/pd_sink_minimal/main.c -o $@

$(BUILD_DIR)/test_scenarios: $(CORE_SRCS) $(PORT_SRCS) tests/sim_env.c tests/test_scenarios.c | $(BUILD_DIR)
	$(CC) $(CFLAGS) -DFASTCHG_STM32G0B1_SIM_MMIO=1 $(INCLUDES) \
		$(CORE_SRCS) $(PORT_SRCS) tests/sim_env.c tests/test_scenarios.c -o $@

$(BUILD_DIR)/fuzz_pd_ufcs: $(CORE_SRCS) $(PORT_SRCS) tests/sim_env.c tests/fuzz_pd_ufcs.c | $(BUILD_DIR)
	$(CC) $(CFLAGS) -DFASTCHG_STM32G0B1_SIM_MMIO=1 $(INCLUDES) \
		$(CORE_SRCS) $(PORT_SRCS) tests/sim_env.c tests/fuzz_pd_ufcs.c -o $@

$(BUILD_DIR)/test_extended_coverage: $(CORE_SRCS) $(PORT_SRCS) tests/sim_env.c tests/test_extended_coverage.c | $(BUILD_DIR)
	$(CC) $(CFLAGS) -DFASTCHG_STM32G0B1_SIM_MMIO=1 $(INCLUDES) \
		$(CORE_SRCS) $(PORT_SRCS) tests/sim_env.c tests/test_extended_coverage.c -o $@

test: $(BUILD_DIR)/test_suite $(BUILD_DIR)/test_scenarios $(BUILD_DIR)/test_extended_coverage $(BUILD_DIR)/fuzz_pd_ufcs $(BUILD_DIR)/pd_sink_minimal $(BUILD_DIR)/dual_slot_hub_full $(BUILD_DIR)/proto_scanner
	./$(BUILD_DIR)/test_suite
	./$(BUILD_DIR)/test_scenarios
	./$(BUILD_DIR)/test_extended_coverage
	./$(BUILD_DIR)/fuzz_pd_ufcs
	./$(BUILD_DIR)/pd_sink_minimal
	./$(BUILD_DIR)/dual_slot_hub_full
	./$(BUILD_DIR)/proto_scanner

# 3-Profile Build & Footprint Matrix (.text / .data / .bss + exact sizeof(fastchg_ctx_t))
profile_matrix: | $(BUILD_DIR)
	@echo "=== Profile A: Minimal (PD-Sink-Only, All Optional Stripped) ==="
	@mkdir -p $(BUILD_DIR)/prof_a
	@for f in $(CORE_SRCS); do \
		$(CC) $(CFLAGS) -DFASTCHG_ENABLE_PD_SOURCE=0 -DFASTCHG_ENABLE_PD_SWAP=0 -DFASTCHG_ENABLE_PD_AVS=0 \
			-DFASTCHG_ENABLE_PD_PPS=0 -DFASTCHG_ENABLE_PD_EPR=0 -DFASTCHG_ENABLE_PD_BATTERY_PDO=0 -DFASTCHG_ENABLE_PD_EXT_MSGS=0 \
			-DFASTCHG_ENABLE_PD_EMARKER=0 -DFASTCHG_ENABLE_PD_BIST=0 -DFASTCHG_ENABLE_PD_SVDM=0 \
			-DFASTCHG_ENABLE_DPDM=0 -DFASTCHG_ENABLE_XIAOMI=0 -DFASTCHG_ENABLE_SCANNER=0 -DFASTCHG_ENABLE_POLICY=0 \
			-DFASTCHG_ENABLE_WIRE_OBSERVER=0 -DFASTCHG_ENABLE_PLUGIN_API=0 \
			$(INCLUDES) -c $$f -o $(BUILD_DIR)/prof_a/$$(basename $$f .c).o || exit 1; \
	done
	@size -t $(BUILD_DIR)/prof_a/*.o | tail -n 1
	@printf '#include <stdio.h>\n#include "fastchg/fastchg.h"\nint main(void){printf("Profile A sizeof(fastchg_ctx_t) = %%zu B\\n", sizeof(fastchg_ctx_t));return 0;}\n' \
		| $(CC) $(CFLAGS) -DFASTCHG_ENABLE_PD_SOURCE=0 -DFASTCHG_ENABLE_PD_SWAP=0 -DFASTCHG_ENABLE_PD_AVS=0 \
			-DFASTCHG_ENABLE_PD_PPS=0 -DFASTCHG_ENABLE_PD_EPR=0 -DFASTCHG_ENABLE_PD_BATTERY_PDO=0 -DFASTCHG_ENABLE_PD_EXT_MSGS=0 \
			-DFASTCHG_ENABLE_PD_EMARKER=0 -DFASTCHG_ENABLE_PD_BIST=0 -DFASTCHG_ENABLE_PD_SVDM=0 \
			-DFASTCHG_ENABLE_DPDM=0 -DFASTCHG_ENABLE_XIAOMI=0 -DFASTCHG_ENABLE_SCANNER=0 -DFASTCHG_ENABLE_POLICY=0 \
			-DFASTCHG_ENABLE_WIRE_OBSERVER=0 -DFASTCHG_ENABLE_PLUGIN_API=0 \
			$(INCLUDES) -x c - -o $(BUILD_DIR)/prof_a/probe && $(BUILD_DIR)/prof_a/probe

	@echo "=== Profile B: Standard Hub (PD DRP+PPS+ExtBat/Status+EMarker + BC1.2/QC/UFCS-40W + Policy, No EPR/Vendors) ==="
	@mkdir -p $(BUILD_DIR)/prof_b
	@for f in $(CORE_SRCS); do \
		$(CC) $(CFLAGS) -DFASTCHG_ENABLE_PD_EPR=0 -DFASTCHG_ENABLE_PD_AVS=0 \
			-DFASTCHG_ENABLE_PD_EXT_VDEDB=0 -DFASTCHG_ENABLE_PD_EXT_SEC_FW=0 \
			-DFASTCHG_ENABLE_UFCS_AUTH=0 -DFASTCHG_ENABLE_AFC_FCP=0 -DFASTCHG_ENABLE_MTK_PE=0 \
			-DFASTCHG_ENABLE_XIAOMI=0 -DFASTCHG_ENABLE_VOOC=0 -DFASTCHG_ENABLE_VIVO=0 -DFASTCHG_ENABLE_SCP=0 \
			-DFASTCHG_ENABLE_PLUGIN_API=0 \
			$(INCLUDES) -c $$f -o $(BUILD_DIR)/prof_b/$$(basename $$f .c).o || exit 1; \
	done
	@size -t $(BUILD_DIR)/prof_b/*.o | tail -n 1
	@printf '#include <stdio.h>\n#include "fastchg/fastchg.h"\nint main(void){printf("Profile B sizeof(fastchg_ctx_t) = %%zu B\\n", sizeof(fastchg_ctx_t));return 0;}\n' \
		| $(CC) $(CFLAGS) -DFASTCHG_ENABLE_PD_EPR=0 -DFASTCHG_ENABLE_PD_AVS=0 \
			-DFASTCHG_ENABLE_PD_EXT_VDEDB=0 -DFASTCHG_ENABLE_PD_EXT_SEC_FW=0 \
			-DFASTCHG_ENABLE_UFCS_AUTH=0 -DFASTCHG_ENABLE_AFC_FCP=0 -DFASTCHG_ENABLE_MTK_PE=0 \
			-DFASTCHG_ENABLE_XIAOMI=0 -DFASTCHG_ENABLE_VOOC=0 -DFASTCHG_ENABLE_VIVO=0 -DFASTCHG_ENABLE_SCP=0 \
			-DFASTCHG_ENABLE_PLUGIN_API=0 \
			$(INCLUDES) -x c - -o $(BUILD_DIR)/prof_b/probe && $(BUILD_DIR)/prof_b/probe

	@echo "=== Profile C: Full Features (All Protocols + EPR 240W + AVS + 14 Ext Msgs + 4 Vendors + Observer + Plugin) ==="
	@mkdir -p $(BUILD_DIR)/prof_c
	@for f in $(CORE_SRCS); do \
		$(CC) $(CFLAGS) $(INCLUDES) -c $$f -o $(BUILD_DIR)/prof_c/$$(basename $$f .c).o || exit 1; \
	done
	@size -t $(BUILD_DIR)/prof_c/*.o | tail -n 1
	@printf '#include <stdio.h>\n#include "fastchg/fastchg.h"\nint main(void){printf("Profile C sizeof(fastchg_ctx_t) = %%zu B\\n", sizeof(fastchg_ctx_t));return 0;}\n' \
		| $(CC) $(CFLAGS) $(INCLUDES) -x c - -o $(BUILD_DIR)/prof_c/probe && $(BUILD_DIR)/prof_c/probe

negative_interlocks: | $(BUILD_DIR)
	@echo "=== Compile-Time Interlock Negative Tests (All 16 MUST fail with #error) ==="
	@! $(CC) $(CFLAGS) $(INCLUDES) -DFASTCHG_ENABLE_PD=0 -DFASTCHG_ENABLE_XIAOMI=1 -fsyntax-only src/fastchg.c 2>/dev/null
	@echo "[PASS] PD=0 + XIAOMI=1 rejected"
	@! $(CC) $(CFLAGS) $(INCLUDES) -DFASTCHG_ENABLE_PD_EXT_MSGS=0 -DFASTCHG_ENABLE_PD_EPR=1 -fsyntax-only src/fastchg.c 2>/dev/null
	@echo "[PASS] PD_EXT_MSGS=0 + PD_EPR=1 rejected"
	@! $(CC) $(CFLAGS) $(INCLUDES) -DFASTCHG_ENABLE_DPDM=0 -DFASTCHG_ENABLE_UFCS=1 -fsyntax-only src/fastchg.c 2>/dev/null
	@echo "[PASS] DPDM=0 + UFCS=1 rejected"
	@! $(CC) $(CFLAGS) $(INCLUDES) -DFASTCHG_ENABLE_QC=0 -DFASTCHG_ENABLE_QC3=1 -fsyntax-only src/fastchg.c 2>/dev/null
	@echo "[PASS] QC=0 + QC3=1 rejected"
	@! $(CC) $(CFLAGS) $(INCLUDES) -DFASTCHG_ENABLE_PD=0 -DFASTCHG_ENABLE_DPDM=0 -fsyntax-only src/fastchg.c 2>/dev/null
	@echo "[PASS] PD=0 + DPDM=0 rejected"
	@! $(CC) $(CFLAGS) $(INCLUDES) -DFASTCHG_ENABLE_DPDM=0 -DFASTCHG_ENABLE_DPDM_SINK=1 -fsyntax-only src/fastchg.c 2>/dev/null
	@echo "[PASS] DPDM=0 + DPDM_SINK=1 rejected"
	@! $(CC) $(CFLAGS) $(INCLUDES) -DFASTCHG_ENABLE_BC12_LEGACY=0 -DFASTCHG_ENABLE_APPLE_SAMSUNG_2A=1 -fsyntax-only src/fastchg.c 2>/dev/null
	@echo "[PASS] BC12_LEGACY=0 + APPLE_SAMSUNG_2A=1 rejected"
	@! $(CC) $(CFLAGS) $(INCLUDES) -DFASTCHG_ENABLE_DPDM_SOURCE=0 -DFASTCHG_ENABLE_UFCS_SOURCE=1 -fsyntax-only src/fastchg.c 2>/dev/null
	@echo "[PASS] DPDM_SOURCE=0 + UFCS_SOURCE=1 rejected"
	@! $(CC) $(CFLAGS) $(INCLUDES) -DFASTCHG_ENABLE_XIAOMI=0 -DFASTCHG_ENABLE_XIAOMI_AUTH=1 -fsyntax-only src/fastchg.c 2>/dev/null
	@echo "[PASS] XIAOMI=0 + XIAOMI_AUTH=1 rejected"
	@! $(CC) $(CFLAGS) $(INCLUDES) -DFASTCHG_ENABLE_VOOC=0 -DFASTCHG_ENABLE_VOOC_SUPERVOOC=1 -fsyntax-only src/fastchg.c 2>/dev/null
	@echo "[PASS] VOOC=0 + VOOC_SUPERVOOC=1 rejected"
	@! $(CC) $(CFLAGS) $(INCLUDES) -DFASTCHG_ENABLE_VIVO=0 -DFASTCHG_ENABLE_VIVO_AUTH=1 -fsyntax-only src/fastchg.c 2>/dev/null
	@echo "[PASS] VIVO=0 + VIVO_AUTH=1 rejected"
	@! $(CC) $(CFLAGS) $(INCLUDES) -DFASTCHG_ENABLE_SCP=0 -DFASTCHG_ENABLE_SCP_HV=1 -fsyntax-only src/fastchg.c 2>/dev/null
	@echo "[PASS] SCP=0 + SCP_HV=1 rejected"
	@! $(CC) $(CFLAGS) $(INCLUDES) -DFASTCHG_ENABLE_PD=1 -DFASTCHG_ENABLE_PD_SINK=0 -DFASTCHG_ENABLE_PD_SOURCE=0 -fsyntax-only src/fastchg.c 2>/dev/null
	@echo "[PASS] PD=1 + SINK=0 + SOURCE=0 rejected"
	@! $(CC) $(CFLAGS) $(INCLUDES) -DFASTCHG_ENABLE_DPDM=1 -DFASTCHG_ENABLE_DPDM_SINK=0 -DFASTCHG_ENABLE_DPDM_SOURCE=0 -fsyntax-only src/fastchg.c 2>/dev/null
	@echo "[PASS] DPDM=1 + SINK=0 + SOURCE=0 rejected"
	@! $(CC) $(CFLAGS) $(INCLUDES) -DFASTCHG_ENABLE_AFC_FCP=0 -DFASTCHG_ENABLE_AFC=1 -fsyntax-only src/fastchg.c 2>/dev/null
	@echo "[PASS] AFC_FCP=0 + AFC=1 rejected"
	@! $(CC) $(CFLAGS) $(INCLUDES) -DFASTCHG_ENABLE_MTK_PE=0 -DFASTCHG_ENABLE_MTK_PE20=1 -fsyntax-only src/fastchg.c 2>/dev/null
	@echo "[PASS] MTK_PE=0 + MTK_PE20=1 rejected"

asan: | $(BUILD_DIR)
	@echo "=== ASan + UBSan Verification (with FASTCHG_ENABLE_TRACE=1) ==="
	$(CC) -std=c99 -Wall -Wextra -Wpedantic -Werror -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer \
		-DFASTCHG_STM32G0B1_SIM_MMIO=1 -DFASTCHG_ENABLE_TRACE=1 $(INCLUDES) \
		$(CORE_SRCS) $(PORT_SRCS) tests/sim_env.c tests/test_suite.c -o $(BUILD_DIR)/test_suite_asan
	./$(BUILD_DIR)/test_suite_asan
	$(CC) -std=c99 -Wall -Wextra -Wpedantic -Werror -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer \
		-DFASTCHG_STM32G0B1_SIM_MMIO=1 -DFASTCHG_ENABLE_TRACE=1 $(INCLUDES) \
		$(CORE_SRCS) $(PORT_SRCS) tests/sim_env.c tests/test_scenarios.c -o $(BUILD_DIR)/test_scenarios_asan
	./$(BUILD_DIR)/test_scenarios_asan
	$(CC) -std=c99 -Wall -Wextra -Wpedantic -Werror -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer \
		-DFASTCHG_STM32G0B1_SIM_MMIO=1 -DFASTCHG_ENABLE_TRACE=1 $(INCLUDES) \
		$(CORE_SRCS) $(PORT_SRCS) tests/sim_env.c tests/fuzz_pd_ufcs.c -o $(BUILD_DIR)/fuzz_pd_ufcs_asan
	$(CC) -std=c99 -Wall -Wextra -Wpedantic -Werror -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer -DFASTCHG_STM32G0B1_SIM_MMIO=1 -DFASTCHG_ENABLE_TRACE=1 $(INCLUDES) \
		$(CORE_SRCS) $(PORT_SRCS) tests/sim_env.c tests/test_extended_coverage.c -o $(BUILD_DIR)/test_extended_coverage_asan
	./$(BUILD_DIR)/test_extended_coverage_asan
	./$(BUILD_DIR)/fuzz_pd_ufcs_asan

stripped_size: | $(BUILD_DIR)
	@echo "=== Stripped Vendor-Off Build Audit ==="
	@mkdir -p $(BUILD_DIR)/stripped
	@for f in $(CORE_SRCS); do \
		$(CC) $(CFLAGS) -DFASTCHG_ENABLE_PD_SOURCE=0 -DFASTCHG_ENABLE_PD_SWAP=0 -DFASTCHG_ENABLE_PD_AVS=0 \
			-DFASTCHG_ENABLE_PD_PPS=0 -DFASTCHG_ENABLE_PD_EPR=0 -DFASTCHG_ENABLE_PD_BATTERY_PDO=0 -DFASTCHG_ENABLE_PD_EXT_MSGS=0 \
			-DFASTCHG_ENABLE_PD_EMARKER=0 -DFASTCHG_ENABLE_PD_BIST=0 -DFASTCHG_ENABLE_PD_SVDM=0 \
			-DFASTCHG_ENABLE_DPDM=0 -DFASTCHG_ENABLE_XIAOMI=0 -DFASTCHG_ENABLE_SCANNER=0 \
			-DFASTCHG_ENABLE_POLICY=0 -DFASTCHG_ENABLE_WIRE_OBSERVER=0 -DFASTCHG_ENABLE_PLUGIN_API=0 \
			$(INCLUDES) -c $$f -o $(BUILD_DIR)/stripped/$$(basename $$f .c).o || exit 1; \
	done
	@size -t $(BUILD_DIR)/stripped/*.o | tail -n 1

analyzer: | $(BUILD_DIR)
	@echo "=== GCC -fanalyzer Static Analysis ==="
	@mkdir -p $(BUILD_DIR)/analyzer
	@for f in $(CORE_SRCS) $(PORT_SRCS); do \
		$(CC) -std=c99 -Wall -Wextra -Wpedantic -Werror -O0 -fanalyzer -DFASTCHG_STM32G0B1_SIM_MMIO=1 $(INCLUDES) -c $$f -o $(BUILD_DIR)/analyzer/$$(basename $$f .c).o || exit 1; \
	done
	@$(CC) -std=c99 -Wall -Wextra -Wpedantic -Werror -O0 -fanalyzer -DFASTCHG_STM32G0B1_SIM_MMIO=1 -DFASTCHG_USE_HW_CRC=1 $(INCLUDES) -c port/stm32g0b1/crc_hw_g0b1.c -o $(BUILD_DIR)/analyzer/crc_hw_g0b1_hw.o
	@echo "[PASS] GCC -fanalyzer 0 warnings / 0 errors across all 18 TUs + HW_CRC=1"

hw_crc_test: | $(BUILD_DIR)
	@echo "=== Hardware CRC (FASTCHG_USE_HW_CRC=1) Static Archive Link & Test ==="
	@mkdir -p $(BUILD_DIR)/hw_core $(BUILD_DIR)/hw_port
	@for f in $(CORE_SRCS); do \
		$(CC) $(CFLAGS) -DFASTCHG_STM32G0B1_SIM_MMIO=1 -DFASTCHG_USE_HW_CRC=1 $(INCLUDES) -c $$f -o $(BUILD_DIR)/hw_core/$$(basename $$f .c).o || exit 1; \
	done
	@for f in $(PORT_SRCS); do \
		$(CC) $(CFLAGS) -DFASTCHG_STM32G0B1_SIM_MMIO=1 -DFASTCHG_USE_HW_CRC=1 $(INCLUDES) -c $$f -o $(BUILD_DIR)/hw_port/$$(basename $$f .c).o || exit 1; \
	done
	@ar rcs $(BUILD_DIR)/libfastchg_core_hw.a $(BUILD_DIR)/hw_core/*.o
	@ar rcs $(BUILD_DIR)/libfastchg_port_hw.a $(BUILD_DIR)/hw_port/*.o
	$(CC) $(CFLAGS) -DFASTCHG_STM32G0B1_SIM_MMIO=1 -DFASTCHG_USE_HW_CRC=1 $(INCLUDES) \
		tests/sim_env.c tests/test_extended_coverage.c \
		$(BUILD_DIR)/libfastchg_port_hw.a $(BUILD_DIR)/libfastchg_core_hw.a -o $(BUILD_DIR)/test_extended_hw_crc
	./$(BUILD_DIR)/test_extended_hw_crc

non_sim_port: | $(BUILD_DIR)
	@echo "=== Non-SIM_MMIO STM32G0B1 Port Compile Audit ==="
	@mkdir -p $(BUILD_DIR)/non_sim
	@for f in $(PORT_SRCS); do \
		$(CC) $(CFLAGS) $(INCLUDES) -c $$f -o $(BUILD_DIR)/non_sim/$$(basename $$f .c).o || exit 1; \
	done
	@$(CC) $(CFLAGS) -DFASTCHG_USE_HW_CRC=1 $(INCLUDES) -c port/stm32g0b1/crc_hw_g0b1.c -o $(BUILD_DIR)/non_sim/crc_hw_g0b1_hw.o
	@echo "[PASS] Non-SIM_MMIO STM32G0B1 port (SW + HW_CRC=1) compiled cleanly"

clean:
	@rm -rf $(BUILD_DIR)
