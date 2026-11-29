cmake_minimum_required(VERSION 3.16)
project(libfastchg-g0 VERSION 0.2.0 LANGUAGES C)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

# Tier 1 & Tier 2 Compile-Time Feature Gating (Synchronized with include/fastchg/config.h)
option(FASTCHG_ENABLE_PD               "Enable USB-PD core stack" ON)
option(FASTCHG_ENABLE_PD_SINK          "Enable USB-PD Sink role" ON)
option(FASTCHG_ENABLE_PD_SOURCE        "Enable USB-PD Source / OTG + dynamic broadcast" ON)
option(FASTCHG_ENABLE_PD_SWAP          "Enable DR/PR/VCONN Swap, FRS, Data_Reset" ON)
option(FASTCHG_ENABLE_PD_PPS           "Enable USB-PD PPS / QC4-5+ / SFC2.0" ON)
option(FASTCHG_ENABLE_PD_AVS           "Enable USB-PD 3.2/3.3 SPR & EPR AVS" ON)
option(FASTCHG_ENABLE_PD_EPR           "Enable USB-PD 3.1/3.3 EPR (28-48V / 240W)" ON)
option(FASTCHG_ENABLE_PD_BATTERY_PDO   "Enable Battery & Variable PDO/RDO" ON)
option(FASTCHG_ENABLE_PD_EMARKER       "Enable SOP'/SOP'' E-Marker reader" ON)
option(FASTCHG_ENABLE_PD_BIST          "Enable BIST Carrier, Ping, GotoMin, Enter_USB" ON)
option(FASTCHG_ENABLE_PD_SVDM          "Enable Structured VDM responder" ON)
option(FASTCHG_ENABLE_PD_EXT_MSGS      "Enable PD Extended messages" ON)
option(FASTCHG_ENABLE_PD_EXT_BATTERY   "Enable BCDB / BSDO / ADO battery reporting" ON)
option(FASTCHG_ENABLE_PD_EXT_STATUS    "Enable SDB / PPSSDB / SIDO status reporting" ON)
option(FASTCHG_ENABLE_PD_EXT_CAPS_INFO "Enable SCEDB / SKEDB / MIDB / RMDO / CCDB / CIDB" ON)
option(FASTCHG_ENABLE_PD_EXT_VDEDB     "Enable 260B chunked VDEDB custom telemetry" ON)
option(FASTCHG_ENABLE_PD_EXT_SEC_FW    "Enable Security & FW_Update extended messages" ON)

option(FASTCHG_ENABLE_DPDM             "Enable D+/D- & VBUS stack" ON)
option(FASTCHG_ENABLE_DPDM_SINK        "Enable D+/D- Sink mode" ON)
option(FASTCHG_ENABLE_DPDM_SOURCE      "Enable D+/D- Source broadcast mode" ON)
option(FASTCHG_ENABLE_BC12_LEGACY      "Enable BC 1.2 (SDP/CDP/DCP)" ON)
option(FASTCHG_ENABLE_APPLE_SAMSUNG_2A "Enable Apple 2.4A & Samsung 2A dividers" ON)
option(FASTCHG_ENABLE_QC               "Enable Qualcomm QC stack" ON)
option(FASTCHG_ENABLE_QC2              "Enable QC 2.0 (5/9/12/20V)" ON)
option(FASTCHG_ENABLE_QC3              "Enable QC 3.0 / 3+ stepping & Source responder" ON)
option(FASTCHG_ENABLE_UFCS             "Enable UFCS 1.0 / 2.0 core" ON)
option(FASTCHG_ENABLE_UFCS_AUTH        "Enable UFCS >40W runtime-key authentication" ON)
option(FASTCHG_ENABLE_UFCS_INFO        "Enable UFCS Device/Cable/Battery info queries" ON)
option(FASTCHG_ENABLE_UFCS_SOURCE      "Enable UFCS 2.0 Source / reverse charging" ON)
option(FASTCHG_ENABLE_AFC_FCP          "Enable Samsung AFC & Huawei FCP" ON)
option(FASTCHG_ENABLE_AFC              "Enable Samsung AFC" ON)
option(FASTCHG_ENABLE_FCP              "Enable Huawei FCP" ON)
option(FASTCHG_ENABLE_MTK_PE           "Enable MTK PE+ non-blocking pulse engine" ON)
option(FASTCHG_ENABLE_MTK_PE11         "Enable MTK PE+ 1.1" ON)
option(FASTCHG_ENABLE_MTK_PE20         "Enable MTK PE+ 2.0" ON)

option(FASTCHG_ENABLE_XIAOMI           "Enable Xiaomi VDM (0x2717)" ON)
option(FASTCHG_ENABLE_XIAOMI_AUTH      "Enable Xiaomi challenge-response auth" ON)
option(FASTCHG_ENABLE_VOOC             "Enable OPPO/OnePlus VOOC" ON)
option(FASTCHG_ENABLE_VOOC_SUPERVOOC   "Enable SuperVOOC" ON)
option(FASTCHG_ENABLE_VIVO             "Enable vivo FlashCharge" ON)
option(FASTCHG_ENABLE_VIVO_AUTH        "Enable vivo auth hook" ON)
option(FASTCHG_ENABLE_SCP              "Enable Huawei SCP" ON)
option(FASTCHG_ENABLE_SCP_HV           "Enable Huawei HV-SCP" ON)

option(FASTCHG_ENABLE_SCANNER          "Enable Protocol Auto-Detector" ON)
option(FASTCHG_ENABLE_POLICY           "Enable Central Policy Arbitrator" ON)
option(FASTCHG_ENABLE_WIRE_OBSERVER    "Enable all-bus TX/RX wire observer" ON)
option(FASTCHG_ENABLE_PLUGIN_API       "Enable runtime custom protocol plugin API" ON)
option(FASTCHG_ENABLE_TRACE            "Enable zero-cost protocol trace hook" OFF)

option(FASTCHG_USE_HW_CRC              "Use STM32G0B1 hardware CRC peripheral" OFF)
option(FASTCHG_USE_DMA                 "Use STM32G0B1 DMA1/DMAMUX1 channels" ON)
option(FASTCHG_BUILD_TESTS             "Build host simulation test suite" ON)

# Parent-switch gating: disabling a parent option cleanly disables its children in CMake
if(NOT FASTCHG_ENABLE_PD)
    set(FASTCHG_ENABLE_PD_SINK OFF)
    set(FASTCHG_ENABLE_PD_SOURCE OFF)
    set(FASTCHG_ENABLE_PD_SWAP OFF)
    set(FASTCHG_ENABLE_PD_PPS OFF)
    set(FASTCHG_ENABLE_PD_AVS OFF)
    set(FASTCHG_ENABLE_PD_EPR OFF)
    set(FASTCHG_ENABLE_PD_BATTERY_PDO OFF)
    set(FASTCHG_ENABLE_PD_EMARKER OFF)
    set(FASTCHG_ENABLE_PD_BIST OFF)
    set(FASTCHG_ENABLE_PD_SVDM OFF)
    set(FASTCHG_ENABLE_PD_EXT_MSGS OFF)
    set(FASTCHG_ENABLE_XIAOMI OFF)
endif()
if(NOT FASTCHG_ENABLE_PD_EXT_MSGS)
    set(FASTCHG_ENABLE_PD_EPR OFF)
    set(FASTCHG_ENABLE_PD_EXT_BATTERY OFF)
    set(FASTCHG_ENABLE_PD_EXT_STATUS OFF)
    set(FASTCHG_ENABLE_PD_EXT_CAPS_INFO OFF)
    set(FASTCHG_ENABLE_PD_EXT_VDEDB OFF)
    set(FASTCHG_ENABLE_PD_EXT_SEC_FW OFF)
endif()
if(NOT FASTCHG_ENABLE_DPDM)
    set(FASTCHG_ENABLE_DPDM_SINK OFF)
    set(FASTCHG_ENABLE_DPDM_SOURCE OFF)
    set(FASTCHG_ENABLE_BC12_LEGACY OFF)
    set(FASTCHG_ENABLE_APPLE_SAMSUNG_2A OFF)
    set(FASTCHG_ENABLE_QC OFF)
    set(FASTCHG_ENABLE_UFCS OFF)
    set(FASTCHG_ENABLE_AFC_FCP OFF)
    set(FASTCHG_ENABLE_MTK_PE OFF)
    set(FASTCHG_ENABLE_VOOC OFF)
    set(FASTCHG_ENABLE_VIVO OFF)
    set(FASTCHG_ENABLE_SCP OFF)
endif()
if(NOT FASTCHG_ENABLE_BC12_LEGACY)
    set(FASTCHG_ENABLE_APPLE_SAMSUNG_2A OFF)
endif()
if(NOT FASTCHG_ENABLE_QC)
    set(FASTCHG_ENABLE_QC2 OFF)
    set(FASTCHG_ENABLE_QC3 OFF)
endif()
if(NOT FASTCHG_ENABLE_UFCS)
    set(FASTCHG_ENABLE_UFCS_AUTH OFF)
    set(FASTCHG_ENABLE_UFCS_INFO OFF)
    set(FASTCHG_ENABLE_UFCS_SOURCE OFF)
endif()
if(NOT FASTCHG_ENABLE_DPDM_SOURCE)
    set(FASTCHG_ENABLE_UFCS_SOURCE OFF)
endif()
if(NOT FASTCHG_ENABLE_AFC_FCP)
    set(FASTCHG_ENABLE_AFC OFF)
    set(FASTCHG_ENABLE_FCP OFF)
endif()
if(NOT FASTCHG_ENABLE_MTK_PE)
    set(FASTCHG_ENABLE_MTK_PE11 OFF)
    set(FASTCHG_ENABLE_MTK_PE20 OFF)
endif()
if(NOT FASTCHG_ENABLE_XIAOMI)
    set(FASTCHG_ENABLE_XIAOMI_AUTH OFF)
endif()
if(NOT FASTCHG_ENABLE_VOOC)
    set(FASTCHG_ENABLE_VOOC_SUPERVOOC OFF)
endif()
if(NOT FASTCHG_ENABLE_VIVO)
    set(FASTCHG_ENABLE_VIVO_AUTH OFF)
endif()
if(NOT FASTCHG_ENABLE_SCP)
    set(FASTCHG_ENABLE_SCP_HV OFF)
endif()

set(FASTCHG_CORE_SOURCES
    src/crc_sw.c
    src/interlock.c
    src/fastchg.c
    src/fastchg_api.c
)
if(FASTCHG_ENABLE_PD)
    list(APPEND FASTCHG_CORE_SOURCES src/pd/pd_prl.c src/pd/pd_typec.c src/pd/pd_ext_msgs.c src/pd/pd_pe.c)
endif()
if(FASTCHG_ENABLE_DPDM)
    list(APPEND FASTCHG_CORE_SOURCES src/dpdm/dpdm_engine.c)
endif()
if(FASTCHG_ENABLE_SCANNER)
    list(APPEND FASTCHG_CORE_SOURCES src/proto_scanner.c)
endif()
if(FASTCHG_ENABLE_POLICY)
    list(APPEND FASTCHG_CORE_SOURCES src/policy_arbiter.c)
endif()
if(FASTCHG_ENABLE_XIAOMI)
    list(APPEND FASTCHG_CORE_SOURCES src/vendor/vendor_xiaomi_vdm.c)
endif()
if(FASTCHG_ENABLE_VOOC)
    list(APPEND FASTCHG_CORE_SOURCES src/vendor/vendor_vooc.c)
endif()
if(FASTCHG_ENABLE_VIVO)
    list(APPEND FASTCHG_CORE_SOURCES src/vendor/vendor_vivo_fc.c)
endif()
if(FASTCHG_ENABLE_SCP)
    list(APPEND FASTCHG_CORE_SOURCES src/vendor/vendor_huawei_scp.c)
endif()

add_library(fastchg_core STATIC ${FASTCHG_CORE_SOURCES})
add_library(fastchg::core ALIAS fastchg_core)
target_include_directories(fastchg_core PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_include_directories(fastchg_core PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_compile_definitions(fastchg_core PUBLIC
    FASTCHG_ENABLE_PD=$<BOOL:${FASTCHG_ENABLE_PD}>
    FASTCHG_ENABLE_PD_SINK=$<BOOL:${FASTCHG_ENABLE_PD_SINK}>
    FASTCHG_ENABLE_PD_SOURCE=$<BOOL:${FASTCHG_ENABLE_PD_SOURCE}>
    FASTCHG_ENABLE_PD_SWAP=$<BOOL:${FASTCHG_ENABLE_PD_SWAP}>
    FASTCHG_ENABLE_PD_PPS=$<BOOL:${FASTCHG_ENABLE_PD_PPS}>
    FASTCHG_ENABLE_PD_AVS=$<BOOL:${FASTCHG_ENABLE_PD_AVS}>
    FASTCHG_ENABLE_PD_EPR=$<BOOL:${FASTCHG_ENABLE_PD_EPR}>
    FASTCHG_ENABLE_PD_BATTERY_PDO=$<BOOL:${FASTCHG_ENABLE_PD_BATTERY_PDO}>
    FASTCHG_ENABLE_PD_EMARKER=$<BOOL:${FASTCHG_ENABLE_PD_EMARKER}>
    FASTCHG_ENABLE_PD_BIST=$<BOOL:${FASTCHG_ENABLE_PD_BIST}>
    FASTCHG_ENABLE_PD_SVDM=$<BOOL:${FASTCHG_ENABLE_PD_SVDM}>
    FASTCHG_ENABLE_PD_EXT_MSGS=$<BOOL:${FASTCHG_ENABLE_PD_EXT_MSGS}>
    FASTCHG_ENABLE_PD_EXT_BATTERY=$<BOOL:${FASTCHG_ENABLE_PD_EXT_BATTERY}>
    FASTCHG_ENABLE_PD_EXT_STATUS=$<BOOL:${FASTCHG_ENABLE_PD_EXT_STATUS}>
    FASTCHG_ENABLE_PD_EXT_CAPS_INFO=$<BOOL:${FASTCHG_ENABLE_PD_EXT_CAPS_INFO}>
    FASTCHG_ENABLE_PD_EXT_VDEDB=$<BOOL:${FASTCHG_ENABLE_PD_EXT_VDEDB}>
    FASTCHG_ENABLE_PD_EXT_SEC_FW=$<BOOL:${FASTCHG_ENABLE_PD_EXT_SEC_FW}>
    FASTCHG_ENABLE_DPDM=$<BOOL:${FASTCHG_ENABLE_DPDM}>
    FASTCHG_ENABLE_DPDM_SINK=$<BOOL:${FASTCHG_ENABLE_DPDM_SINK}>
    FASTCHG_ENABLE_DPDM_SOURCE=$<BOOL:${FASTCHG_ENABLE_DPDM_SOURCE}>
    FASTCHG_ENABLE_BC12_LEGACY=$<BOOL:${FASTCHG_ENABLE_BC12_LEGACY}>
    FASTCHG_ENABLE_APPLE_SAMSUNG_2A=$<BOOL:${FASTCHG_ENABLE_APPLE_SAMSUNG_2A}>
    FASTCHG_ENABLE_QC=$<BOOL:${FASTCHG_ENABLE_QC}>
    FASTCHG_ENABLE_QC2=$<BOOL:${FASTCHG_ENABLE_QC2}>
    FASTCHG_ENABLE_QC3=$<BOOL:${FASTCHG_ENABLE_QC3}>
    FASTCHG_ENABLE_UFCS=$<BOOL:${FASTCHG_ENABLE_UFCS}>
    FASTCHG_ENABLE_UFCS_AUTH=$<BOOL:${FASTCHG_ENABLE_UFCS_AUTH}>
    FASTCHG_ENABLE_UFCS_INFO=$<BOOL:${FASTCHG_ENABLE_UFCS_INFO}>
    FASTCHG_ENABLE_UFCS_SOURCE=$<BOOL:${FASTCHG_ENABLE_UFCS_SOURCE}>
    FASTCHG_ENABLE_AFC_FCP=$<BOOL:${FASTCHG_ENABLE_AFC_FCP}>
    FASTCHG_ENABLE_AFC=$<BOOL:${FASTCHG_ENABLE_AFC}>
    FASTCHG_ENABLE_FCP=$<BOOL:${FASTCHG_ENABLE_FCP}>
    FASTCHG_ENABLE_MTK_PE=$<BOOL:${FASTCHG_ENABLE_MTK_PE}>
    FASTCHG_ENABLE_MTK_PE11=$<BOOL:${FASTCHG_ENABLE_MTK_PE11}>
    FASTCHG_ENABLE_MTK_PE20=$<BOOL:${FASTCHG_ENABLE_MTK_PE20}>
    FASTCHG_ENABLE_XIAOMI=$<BOOL:${FASTCHG_ENABLE_XIAOMI}>
    FASTCHG_ENABLE_XIAOMI_AUTH=$<BOOL:${FASTCHG_ENABLE_XIAOMI_AUTH}>
    FASTCHG_ENABLE_VOOC=$<BOOL:${FASTCHG_ENABLE_VOOC}>
    FASTCHG_ENABLE_VOOC_SUPERVOOC=$<BOOL:${FASTCHG_ENABLE_VOOC_SUPERVOOC}>
    FASTCHG_ENABLE_VIVO=$<BOOL:${FASTCHG_ENABLE_VIVO}>
    FASTCHG_ENABLE_VIVO_AUTH=$<BOOL:${FASTCHG_ENABLE_VIVO_AUTH}>
    FASTCHG_ENABLE_SCP=$<BOOL:${FASTCHG_ENABLE_SCP}>
    FASTCHG_ENABLE_SCP_HV=$<BOOL:${FASTCHG_ENABLE_SCP_HV}>
    FASTCHG_ENABLE_SCANNER=$<BOOL:${FASTCHG_ENABLE_SCANNER}>
    FASTCHG_ENABLE_POLICY=$<BOOL:${FASTCHG_ENABLE_POLICY}>
    FASTCHG_ENABLE_WIRE_OBSERVER=$<BOOL:${FASTCHG_ENABLE_WIRE_OBSERVER}>
    FASTCHG_ENABLE_PLUGIN_API=$<BOOL:${FASTCHG_ENABLE_PLUGIN_API}>
    FASTCHG_ENABLE_TRACE=$<BOOL:${FASTCHG_ENABLE_TRACE}>
    FASTCHG_USE_HW_CRC=$<BOOL:${FASTCHG_USE_HW_CRC}>
    FASTCHG_USE_DMA=$<BOOL:${FASTCHG_USE_DMA}>
)
target_compile_options(fastchg_core PRIVATE -Wall -Wextra -Wpedantic -Werror -ffunction-sections -fdata-sections)

add_library(fastchg_stm32g0b1 STATIC
    port/stm32g0b1/crc_hw_g0b1.c
    port/stm32g0b1/pd_phy_g0b1.c
    port/stm32g0b1/dpdm_hw_g0b1.c
)
add_library(fastchg::stm32g0b1 ALIAS fastchg_stm32g0b1)
target_link_libraries(fastchg_stm32g0b1 PUBLIC fastchg::core)
target_include_directories(fastchg_stm32g0b1 PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/port/stm32g0b1>
)
target_compile_options(fastchg_stm32g0b1 PRIVATE -Wall -Wextra -Wpedantic -Werror -ffunction-sections -fdata-sections)

if(FASTCHG_BUILD_TESTS)
    enable_testing()
    add_executable(fastchg_test_suite
        tests/sim_env.c
        tests/test_suite.c
        port/stm32g0b1/pd_phy_g0b1.c
        port/stm32g0b1/dpdm_hw_g0b1.c
        port/stm32g0b1/crc_hw_g0b1.c
    )
    target_link_libraries(fastchg_test_suite PRIVATE fastchg::core)
    target_include_directories(fastchg_test_suite PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/port/stm32g0b1
        ${CMAKE_CURRENT_SOURCE_DIR}/tests
    )
    target_compile_definitions(fastchg_test_suite PRIVATE FASTCHG_STM32G0B1_SIM_MMIO=1)
    target_compile_options(fastchg_test_suite PRIVATE -Wall -Wextra -Wpedantic -Werror)
    add_test(NAME full_protocol_and_fault_suite COMMAND fastchg_test_suite)
    add_executable(fastchg_fuzz_pd_ufcs
        tests/sim_env.c
        tests/fuzz_pd_ufcs.c
        port/stm32g0b1/pd_phy_g0b1.c
        port/stm32g0b1/dpdm_hw_g0b1.c
        port/stm32g0b1/crc_hw_g0b1.c
    )
    target_link_libraries(fastchg_fuzz_pd_ufcs PRIVATE fastchg::core)
    target_include_directories(fastchg_fuzz_pd_ufcs PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/port/stm32g0b1 ${CMAKE_CURRENT_SOURCE_DIR}/tests)
    target_compile_definitions(fastchg_fuzz_pd_ufcs PRIVATE FASTCHG_STM32G0B1_SIM_MMIO=1)
    target_compile_options(fastchg_fuzz_pd_ufcs PRIVATE -Wall -Wextra -Wpedantic -Werror)
    add_test(NAME fuzz_pd_ufcs_suite COMMAND fastchg_fuzz_pd_ufcs)
    add_executable(fastchg_test_extended_coverage
        tests/test_extended_coverage.c
        tests/sim_env.c
        port/stm32g0b1/pd_phy_g0b1.c
        port/stm32g0b1/dpdm_hw_g0b1.c
        port/stm32g0b1/crc_hw_g0b1.c
    )
    target_link_libraries(fastchg_test_extended_coverage PRIVATE fastchg::core)
    target_include_directories(fastchg_test_extended_coverage PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/tests
        ${CMAKE_CURRENT_SOURCE_DIR}/port/stm32g0b1
    )
    target_compile_definitions(fastchg_test_extended_coverage PRIVATE FASTCHG_STM32G0B1_SIM_MMIO=1)
    if(NOT MSVC)
        target_compile_options(fastchg_test_extended_coverage PRIVATE -Wall -Wextra -Wpedantic -Werror)
    endif()
    add_test(NAME fastchg_test_extended_coverage COMMAND fastchg_test_extended_coverage)

    add_executable(fastchg_test_scenarios
        tests/sim_env.c
        tests/test_scenarios.c
        port/stm32g0b1/pd_phy_g0b1.c
        port/stm32g0b1/dpdm_hw_g0b1.c
        port/stm32g0b1/crc_hw_g0b1.c
    )
    target_link_libraries(fastchg_test_scenarios PRIVATE fastchg::core)
    target_include_directories(fastchg_test_scenarios PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/port/stm32g0b1 ${CMAKE_CURRENT_SOURCE_DIR}/tests)
    target_compile_definitions(fastchg_test_scenarios PRIVATE FASTCHG_STM32G0B1_SIM_MMIO=1)
    target_compile_options(fastchg_test_scenarios PRIVATE -Wall -Wextra -Wpedantic -Werror)
    add_test(NAME real_world_scenarios_and_boundaries COMMAND fastchg_test_scenarios)
endif()

option(FASTCHG_BUILD_EXAMPLES "Build compilable example programs" ON)
if(FASTCHG_BUILD_EXAMPLES)
    add_executable(example_dual_slot_hub_full
        examples/dual_slot_hub_full/main.c
        port/stm32g0b1/pd_phy_g0b1.c
        port/stm32g0b1/dpdm_hw_g0b1.c
        port/stm32g0b1/crc_hw_g0b1.c
    )
    target_link_libraries(example_dual_slot_hub_full PRIVATE fastchg::core)
    target_include_directories(example_dual_slot_hub_full PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/port/stm32g0b1)
    target_compile_definitions(example_dual_slot_hub_full PRIVATE FASTCHG_STM32G0B1_SIM_MMIO=1)
    target_compile_options(example_dual_slot_hub_full PRIVATE -Wall -Wextra -Wpedantic -Werror)

    add_executable(example_proto_scanner
        examples/proto_scanner/main.c
    )
    target_link_libraries(example_proto_scanner PRIVATE fastchg::core)
    target_include_directories(example_proto_scanner PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include ${CMAKE_CURRENT_SOURCE_DIR}/src)
    target_compile_options(example_proto_scanner PRIVATE -Wall -Wextra -Wpedantic -Werror)

    add_executable(example_pd_sink_minimal
        examples/pd_sink_minimal/main.c
        src/crc_sw.c src/interlock.c src/pd/pd_prl.c src/pd/pd_typec.c src/pd/pd_ext_msgs.c src/pd/pd_pe.c src/fastchg.c src/fastchg_api.c
    )
    target_include_directories(example_pd_sink_minimal PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include ${CMAKE_CURRENT_SOURCE_DIR}/src)
    target_compile_definitions(example_pd_sink_minimal PRIVATE
        FASTCHG_ENABLE_PD=1 FASTCHG_ENABLE_PD_SINK=1 FASTCHG_ENABLE_PD_EMARKER=1
        FASTCHG_ENABLE_PD_SOURCE=0 FASTCHG_ENABLE_PD_SWAP=0 FASTCHG_ENABLE_PD_AVS=0
        FASTCHG_ENABLE_PD_PPS=0
            FASTCHG_ENABLE_PD_EPR=0 FASTCHG_ENABLE_PD_BATTERY_PDO=0 FASTCHG_ENABLE_PD_EXT_MSGS=0
        FASTCHG_ENABLE_PD_BIST=0 FASTCHG_ENABLE_PD_SVDM=0 FASTCHG_ENABLE_DPDM=0
        FASTCHG_ENABLE_XIAOMI=0 FASTCHG_ENABLE_SCANNER=0 FASTCHG_ENABLE_POLICY=0
        FASTCHG_ENABLE_WIRE_OBSERVER=0 FASTCHG_ENABLE_PLUGIN_API=0
    )
    target_compile_options(example_pd_sink_minimal PRIVATE -Wall -Wextra -Wpedantic -Werror)

    if(FASTCHG_BUILD_TESTS)
        add_test(NAME example_dual_slot_hub_full_run COMMAND example_dual_slot_hub_full)
        add_test(NAME example_proto_scanner_run COMMAND example_proto_scanner)
        add_test(NAME example_pd_sink_minimal_run COMMAND example_pd_sink_minimal)
    endif()
endif()
