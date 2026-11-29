#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include "fastchg/fastchg.h"
#include "fastchg/api.h"
#include "fastchg/crc.h"
#include "fastchg_port_g0b1.h"
#include "stm32g0b1_regs.h"
#include "sim_env.h"

static int g_pass = 0;
static int g_fail = 0;

#define CHECK(cond, msg) do { \
    if (cond) { g_pass++; } \
    else { g_fail++; printf("[FAIL] %s (line %d)\n", msg, __LINE__); } \
} while (0)

/* 1. uint32_t Timestamp Wraparound Stress (0xFFFFFF00 -> 0x00000800) */
static void test_timestamp_wraparound(void) {
    static sim_env_t env;
    static fastchg_ctx_t fc;
    fastchg_limits_t lim;

    sim_env_init(&env, &fc, TYPEC_PORT_DRP);
    fastchg_limits_default(&lim);
    lim.sink_max_mv = 48000u; lim.sink_max_ma = 5000u; lim.sink_max_mw = 240000u;
    lim.source_max_mv = 48000u; lim.source_max_ma = 5000u; lim.source_max_mw = 240000u;
    (void)fastchg_set_limits(&fc, &lim);

    /* Start near UINT32_MAX rollover */
    env.now_ms = 0xFFFFFF80u;
    env.cable_is_5a_epr = true;
    pd_pe_on_attach(&fc.pe, FASTCHG_ROLE_SINK, FASTCHG_CC1);
    (void)fastchg_api_pd_query_emarker(&fc, FASTCHG_SOP_PRIME);
    sim_peer_send_src_caps_pd33_epr(&env, true);
    CHECK(pd_pe_request_power(&fc.pe, 9000u, 2000u) == FASTCHG_OK, "Wrap: PD 9V/2A before rollover");

    /* Advance across 0xFFFFFFFF -> 0x00000000 boundary */
    sim_env_advance_ms(&env, &fc, 500u);
    CHECK(env.now_ms < 0x1000u, "Wrap: clock crossed UINT32_MAX");
    CHECK((fc.pe.flags & PE_FLAG_CONTRACT) != 0u && fc.pe.contract_mv == 9000u, "Wrap: PD contract survived rollover");

    /* Enter EPR across rollover & verify 300ms KeepAlive fires cleanly */
    env.now_ms = 0xFFFFFF00u;
    CHECK(pd_pe_enter_epr(&fc.pe) == FASTCHG_OK, "Wrap: Enter_EPR before rollover");
    sim_env_advance_ms(&env, &fc, 400u);
    CHECK((fc.pe.flags & PE_FLAG_EPR) != 0u, "Wrap: EPR active across rollover");

    /* Source EPR 900ms delayed entry regression (v0.1.5) across rollover */
    pd_pe_on_detach(&fc.pe);
    env.now_ms = 0xFFFFFE00u;
    env.vbus_mv = 5000u;
    pd_pe_on_attach(&fc.pe, FASTCHG_ROLE_SOURCE, FASTCHG_CC1);
    sim_env_advance_ms(&env, &fc, 950u); /* 950 ms > 750 ms watchdog, crosses rollover */
    CHECK(fastchg_api_pd_query_emarker(&fc, FASTCHG_SOP_PRIME) == FASTCHG_OK, "Wrap: Source cable probe");
    {
        uint32_t epr_enter = ((uint32_t)PD_EPRM_ACTION_ENTER << 24) | ((uint32_t)240u << 16);
        sim_peer_send_data(&env, FASTCHG_SOP, PD_DATA_EPR_MODE, &epr_enter, 1u);
        sim_env_advance_ms(&env, &fc, 100u);
        CHECK((fc.pe.flags & PE_FLAG_EPR) != 0u && fc.pe.state != PE_SRC_PREBUILD_5V,
              "Wrap+v0.1.5: Source 950ms delayed Enter_EPR does not false-trigger Hard Reset");
    }

    /* BC 1.2 & QC 1.25s hold across rollover */
    pd_pe_on_detach(&fc.pe);
    env.now_ms = 0xFFFFFD00u;
    env.peer_dp_mv = 600u; env.peer_dm_mv = 0u;
    CHECK(dpdm_sink_start_qc(&fc.dpdm) == FASTCHG_OK, "Wrap: QC hold start before rollover");
    sim_env_advance_ms(&env, &fc, 1300u);
    CHECK(fc.dpdm.state == DPDM_STATE_QC_READY, "Wrap: QC 1.25s hold completed across rollover");
}

/* 2. STM32G0B1 Hardware Register & ISR State-Machine Verification */
static void test_g0b1_mmio_and_isr(void) {
    static fastchg_g0b1_port_t port;
    static fastchg_ctx_t fc;
    fastchg_ucpd_hal_t ucpd;
    fastchg_dpdm_hal_t dpdm;
    fastchg_mux_ops_t mux;
    fastchg_time_ops_t tops;
    fastchg_init_t init;

    memset(&g_fastchg_g0b1_mmio, 0, sizeof(g_fastchg_g0b1_mmio));
    memset(&port, 0, sizeof(port));
    memset(&fc, 0, sizeof(fc));

    fastchg_g0b1_bind_ucpd(&port, &fc.pe.prl, &fc.pe.typec, &ucpd);
    fastchg_g0b1_bind_dpdm(&port, 3300u, &dpdm, &mux);
    fastchg_g0b1_bind_time(&port, &tops);
    fastchg_g0b1_adc_awd_init(&port, 3800u, 3500u);

    /* Check ADC1 + GPIOA + TIM1_BKIN register setup */
    CHECK((G0B1_RCC->IOPENR & 1u) != 0u, "G0B1: GPIOA clock enabled");
    CHECK((G0B1_GPIOA->MODER & ((3u << 0) | (3u << 4) | (3u << 8) | (3u << 10))) ==
          ((3u << 0) | (3u << 4) | (3u << 8) | (3u << 10)), "G0B1: PA0/PA2/PA4/PA5 configured as Analog");
    CHECK((G0B1_ADC1->CFGR2 & (1u << 30)) != 0u, "G0B1: ADC1 CKMODE=01b (PCLK/2 <= 35MHz)");
    CHECK(G0B1_ADC1->SMPR == 5u, "G0B1: ADC1 SMPR = 39.5 cycles");
    CHECK((G0B1_ADC1->IER & ((1u << 7) | (1u << 8))) == ((1u << 7) | (1u << 8)), "G0B1: AWD1IE & AWD2IE enabled");
    CHECK((G0B1_TIM1->BDTR & (1u << 12)) != 0u && (G0B1_TIM1->BDTR & (1u << 14)) == 0u,
          "G0B1: TIM1 BKE=1 & AOE=0 (fault latched)");

    /* Check COMP internal-only DAC routing vs external DAC_ADC restore */
    CHECK(dpdm.set_comp_thresh_mv(dpdm.ctx, 1200u) == FASTCHG_OK, "G0B1: COMP thresh set");
    CHECK((G0B1_DAC1->MCR & 7u) == 3u, "G0B1: DAC1_OUT1 internal-only MODE1=011b for COMP");
    CHECK(((G0B1_COMP->CSR1 >> 8) & 3u) == 2u && ((G0B1_COMP->CSR2 >> 8) & 3u) == 2u, "G0B1: COMP1/2 INPSEL=10b (bits [9:8] PA1/PA3)");
    CHECK(dpdm.set_mode(dpdm.ctx, FASTCHG_DPDM_MODE_DAC_ADC) == FASTCHG_OK, "G0B1: switch to DAC_ADC");
    CHECK((G0B1_DAC1->MCR & 7u) == 0u, "G0B1: DAC1_OUT1 restored to external pin MODE1=000b");

    /* Check UFCS UART AF4 open-drain on PA5 & HIZ restore to Analog */
    CHECK(dpdm.set_mode(dpdm.ctx, FASTCHG_DPDM_MODE_UFCS_UART) == FASTCHG_OK, "G0B1: switch to UFCS_UART");
    CHECK(((G0B1_GPIOA->MODER >> 10) & 3u) == 2u && (G0B1_GPIOA->OTYPER & (1u << 5)) != 0u &&
          ((G0B1_GPIOA->AFR[0] >> 20) & 0xFu) == 4u, "G0B1: PA5 AF4 Open-Drain for USART3 single-wire");
    CHECK(G0B1_USART3->BRR == 556u, "G0B1: USART3 BRR=556 (115200 bps @ 64MHz)");
    CHECK(dpdm.set_mode(dpdm.ctx, FASTCHG_DPDM_MODE_HIZ) == FASTCHG_OK, "G0B1: switch back to HIZ");
    CHECK(((G0B1_GPIOA->MODER >> 10) & 3u) == 3u, "G0B1: PA5 restored to Analog on HIZ");

    /* Check UCPD1 init + ISR fault paths */
    memset(&init, 0, sizeof(init));
    init.ucpd = &ucpd; init.dpdm_hw = &dpdm; init.mux = &mux; init.time_ops = &tops;
    init.port_mode = TYPEC_PORT_DRP;
    CHECK(fastchg_init(&fc, &init) == FASTCHG_OK, "G0B1: fastchg_init with G0B1 HAL");
    CHECK((G0B1_UCPD1->CFG1 & G0B1_UCPD_CFG1_UCPDEN) != 0u, "G0B1: UCPD1 enabled");

    /* TXMSGABT | TXMSGDISC disables TX DMA */
    G0B1_DMA1->CH[4].CCR = 1u;
    G0B1_UCPD1->SR = G0B1_UCPD_SR_TXMSGDISC;
    fastchg_g0b1_ucpd1_isr(&port);
    CHECK((G0B1_DMA1->CH[4].CCR & 1u) == 0u, "G0B1 ISR: TXMSGDISC disables TX DMA");

    /* TXUND ES0548 recovery re-arms RX DMA */
    G0B1_DMA1->CH[3].CCR = 0u;
    G0B1_UCPD1->SR = G0B1_UCPD_SR_TXUND;
    fastchg_g0b1_ucpd1_isr(&port);
    CHECK((G0B1_DMA1->CH[3].CCR & 1u) != 0u, "G0B1 ISR: TXUND re-arms RX DMA");

    /* RXMSGEND with Cable Reset (ord=5) must NOT trigger Port Hard Reset */
    fc.pe.flags |= PE_FLAG_CONTRACT;
    G0B1_UCPD1->RX_ORDSETR = 5u;
    G0B1_UCPD1->RX_PAYSZR = 0u;
    G0B1_UCPD1->SR = G0B1_UCPD_SR_RXMSGEND;
    fastchg_g0b1_ucpd1_isr(&port);
    CHECK((fc.pe.flags & PE_FLAG_CONTRACT) != 0u, "G0B1 ISR: Cable Reset ord=5 does not drop contract");

    /* enable_rx UCPDEN toggle re-arms RX DMA */
    G0B1_DMA1->CH[3].CCR = 0u;
    CHECK(ucpd.enable_rx(ucpd.ctx, true, false) == FASTCHG_OK, "G0B1: enable_rx toggle SOP'");
    CHECK((G0B1_DMA1->CH[3].CCR & 1u) != 0u, "G0B1: enable_rx re-arms RX DMA after UCPDEN toggle");
}

/* 3. Whitepaper & Spec Conformance Tests (PD 3.1/3.2 + UFCS TTAF 083-2022 + DPDM + Vendor) */

static void test_spec_conformance(void) {
    static sim_env_t env;
    static fastchg_ctx_t fc;
    fastchg_limits_t lim;
    fastchg_vendor_keys_t keys;
    uint8_t ufcs_frame[64];
    uint16_t flen;
    uint8_t addr, mnum, ver, mtype, cmd, plen;
    const uint8_t *pl;

    /* 3a. UFCS TTAF 083-2022 §5.3.2: Control frames = exact 5 bytes (no Length byte) */
    flen = dpdm_ufcs_encode_frame(ufcs_frame, (uint16_t)sizeof(ufcs_frame),
                                  UFCS_ADDR_SOURCE, 3u, UFCS_VER_2_0, UFCS_MTYPE_CTRL, UFCS_CTRL_PING, NULL, 0u);
    CHECK(flen == 5u, "UFCS: Control frame is exact 5 bytes (no Length byte)");
    CHECK(dpdm_ufcs_decode_frame(ufcs_frame, flen, &addr, &mnum, &ver, &mtype, &cmd, &pl, &plen) == FASTCHG_OK &&
          addr == UFCS_ADDR_SOURCE && mnum == 3u && mtype == UFCS_MTYPE_CTRL && cmd == UFCS_CTRL_PING && plen == 0u,
          "UFCS: 5-byte Control frame decodes cleanly");
    ufcs_frame[4] ^= 0x01u;
    CHECK(dpdm_ufcs_decode_frame(ufcs_frame, flen, NULL, NULL, NULL, NULL, NULL, NULL, NULL) == FASTCHG_ERR_CRC,
          "UFCS: 5-byte Control frame detects CRC-8 corruption");

    /* 3b. PD 3.1/3.2: SVDM ver=1u, compact EPR caps, PR_Swap rejected in EPR, AVS B10..B9 check, Battery & Variable PDO */
    sim_env_init(&env, &fc, TYPEC_PORT_DRP);
    fastchg_limits_default(&lim);
    lim.sink_max_mv = 48000u; lim.sink_max_ma = 5000u; lim.sink_max_mw = 240000u;
    lim.source_max_mv = 28000u; lim.source_max_ma = 5000u; lim.source_max_mw = 140000u;
    (void)fastchg_set_limits(&fc, &lim);

    /* Compact 140W EPR Source Caps: 7 SPR slots + 28V + EPR AVS = 9 PDOs (no zero holes in EPR range) */
    env.vbus_mv = 5000u;
    env.cable_is_5a_epr = true;
    pd_pe_on_attach(&fc.pe, FASTCHG_ROLE_SOURCE, FASTCHG_CC1);
    sim_env_advance_ms(&env, &fc, 20u);
    CHECK(fastchg_api_pd_query_emarker(&fc, FASTCHG_SOP_PRIME) == FASTCHG_OK, "Spec: Source E-Marker probe");
    {
        uint32_t epr_enter = ((uint32_t)PD_EPRM_ACTION_ENTER << 24) | ((uint32_t)140u << 16);
        sim_peer_send_data(&env, FASTCHG_SOP, PD_DATA_EPR_MODE, &epr_enter, 1u);
        CHECK((fc.pe.flags & PE_FLAG_EPR) != 0u && fc.pe.src_pdo_count == 9u &&
              fc.pe.src_pdos[7] != 0u && fc.pe.src_pdos[8] != 0u,
              "Spec: 140W EPR_Source_Capabilities packed contiguously (9 PDOs, no zero holes)");
    }

    /* PR_Swap MUST be rejected while in EPR mode (both initiator & responder) */
    CHECK(pd_pe_request_pr_swap(&fc.pe) == FASTCHG_ERR_INTERLOCK, "Spec: Initiator PR_Swap blocked in EPR");
    sim_peer_send_ctrl(&env, FASTCHG_SOP, PD_CTRL_PR_SWAP);
    CHECK(fc.pe.prl.prole == FASTCHG_ROLE_SOURCE && (fc.pe.flags & PE_FLAG_EPR) != 0u,
          "Spec: Responder PR_Swap rejected in EPR");

    /* AVS RDO with non-zero B10..B9 MUST be rejected by Source */
    {
        uint32_t bad_avs_rdo = pd_rdo_avs(9u, 20000u, 3000u, true) | (1u << 9);
        uint32_t epr_req[2] = { bad_avs_rdo, fc.pe.src_pdos[8] };
        uint16_t prev_mv = fc.pe.src_target_mv;
        sim_peer_send_data(&env, FASTCHG_SOP, PD_DATA_EPR_REQUEST, epr_req, 2u);
        CHECK(fc.pe.src_target_mv == prev_mv && fc.pe.state != PE_SRC_RAMP_VBUS,
              "Spec: Source rejects AVS RDO with non-zero B10..B9");
    }

    /* Source Battery PDO acceptance & overload rejection */
    {
        uint32_t spdos[3] = {
            pd_pdo_fixed(5000u, 3000u, 0u),
            pd_pdo_battery(5000u, 20000u, 45000u),
            pd_pdo_variable(9000u, 15000u, 3000u)
        };
        uint32_t bat_rdo_ok = pd_rdo_battery(2u, 20000u, 20000u, false);
        uint32_t bat_rdo_over = pd_rdo_battery(2u, 60000u, 60000u, false);
        CHECK(pd_pe_exit_epr(&fc.pe) == FASTCHG_OK, "Spec: Exit EPR cleanly");
        CHECK(pd_pe_source_set_pdos(&fc.pe, spdos, 3u) == FASTCHG_OK, "Spec: Source set Battery+Variable PDOs");
        sim_peer_send_data(&env, FASTCHG_SOP, PD_DATA_REQUEST, &bat_rdo_over, 1u);
        CHECK(fc.pe.state != PE_SRC_RAMP_VBUS, "Spec: Source rejects over-power Battery RDO");
        sim_peer_send_data(&env, FASTCHG_SOP, PD_DATA_REQUEST, &bat_rdo_ok, 1u);
        CHECK(fc.pe.state == PE_SRC_RAMP_VBUS, "Spec: Source accepts valid Battery RDO");
    }

    /* SECURITY_RESP & FW_UPDATE_RESP dispatch */
    {
        uint8_t dummy[4] = { 0xDEu, 0xADu, 0xBEu, 0xEFu };
        env.sec_req_count = 0u; env.fw_req_count = 0u;
        sim_peer_send_ext(&env, FASTCHG_SOP, PD_EXT_SECURITY_RESP, dummy, 4u);
        sim_peer_send_ext(&env, FASTCHG_SOP, PD_EXT_FW_UPDATE_RESP, dummy, 4u);
        CHECK(env.sec_req_count == 1u && env.fw_req_count == 1u, "Spec: SECURITY_RESP & FW_UPDATE_RESP dispatched");
    }

    /* BIST Carrier Mode 2 45 ms auto-exit timer */
    CHECK(fastchg_api_pd_bist_carrier(&fc, true) == FASTCHG_OK && fc.pe.bist_active, "Spec: BIST carrier started");
    sim_env_advance_ms(&env, &fc, 50u);
    CHECK(!fc.pe.bist_active, "Spec: BIST carrier auto-exited after 45ms tBISTContMode");

    /* Hard Reset via API resets PE state & contract */
    CHECK(fastchg_api_pd_hard_reset(&fc) == FASTCHG_OK && (fc.pe.flags & PE_FLAG_CONTRACT) == 0u,
          "Spec: fastchg_api_pd_hard_reset resets local PE contract");

    /* CCDB byte order round-trip ('C' at byte 2, 'N' at byte 3) */
    pd_pe_on_detach(&fc.pe);
    pd_pe_on_attach(&fc.pe, FASTCHG_ROLE_SINK, FASTCHG_CC1);
    {
        uint8_t ccdb[4] = { 1u, 0u, (uint8_t)'U', (uint8_t)'S' };
        sim_peer_send_ext(&env, FASTCHG_SOP, PD_EXT_COUNTRY_CODES, ccdb, 4u);
        CHECK(fc.pe.ext.peer_info.country_count == 1u &&
              fc.pe.ext.peer_info.country_codes[0] == (uint16_t)(((uint16_t)'U' << 8) | (uint16_t)'S'),
              "Spec: CCDB byte order matches USB PD 3.1 Table 6-61");
    }

    /* UFCS Source: VERIFY_REQ + CFG_WDT + Source WDT timeout drops VBUS to 5V */
    pd_pe_on_detach(&fc.pe);
    {
        static const uint8_t synth_ufcs_key[16] = { 1u,2u,3u,4u,5u,6u,7u,8u,9u,10u,11u,12u,13u,14u,15u,16u };
        fastchg_vendor_keys_init_placeholder(&keys);
        memcpy(keys.ufcs_key, synth_ufcs_key, 16u); keys.ufcs_key_loaded = true;
        fastchg_set_vendor_keys(&fc, &keys);
    }
    CHECK(dpdm_source_start(&fc.dpdm, FASTCHG_PROTO_UFCS_2_0) == FASTCHG_OK, "Spec: UFCS Source start");
    {
        uint8_t wdt_zero[2] = { 0u, 0u };
        uint8_t wdt_pl[2] = { 0x01u, 0xF4u }; /* 500 ms */
        uint8_t chal_bad[16] = { 1u,2u,3u,4u,5u,6u,7u,8u, 0u,0u,0u,0u,0u,0u,0u,0u };
        uint8_t chal_ok[16] = { 1u,2u,3u,4u,5u,6u,7u,8u, 0u,0u,0u,0u,0u,0u,0u,0u };
        uint8_t req_pl[8] = { 0u, (2u << 4), 0u, 0u,
                              (uint8_t)(1100u >> 8), (uint8_t)(1100u & 0xFFu),
                              (uint8_t)(500u >> 8), (uint8_t)(500u & 0xFFu) };
        /* WDT=0 MUST be clamped to 5000ms (remote Sink cannot disable Source WDT) */
        flen = dpdm_ufcs_encode_frame(ufcs_frame, sizeof(ufcs_frame), UFCS_ADDR_SOURCE, 0u, UFCS_VER_2_0,
                                      UFCS_MTYPE_DATA, UFCS_DATA_CFG_WDT, wdt_zero, 2u);
        CHECK(dpdm_source_handle_ufcs_rx(&fc.dpdm, ufcs_frame, flen) == FASTCHG_OK && fc.dpdm.ov.ufcs.wdt_ms == 5000u,
              "Spec: UFCS Source clamps CFG_WDT=0 to 5000ms");
        flen = dpdm_ufcs_encode_frame(ufcs_frame, sizeof(ufcs_frame), UFCS_ADDR_SOURCE, 1u, UFCS_VER_2_0,
                                      UFCS_MTYPE_DATA, UFCS_DATA_CFG_WDT, wdt_pl, 2u);
        CHECK(dpdm_source_handle_ufcs_rx(&fc.dpdm, ufcs_frame, flen) == FASTCHG_OK && fc.dpdm.ov.ufcs.wdt_ms == 500u,
              "Spec: UFCS Source handles CFG_WDT");
        /* Forged Sink proof MUST NOT authenticate */
        flen = dpdm_ufcs_encode_frame(ufcs_frame, sizeof(ufcs_frame), UFCS_ADDR_SOURCE, 2u, UFCS_VER_2_0,
                                      UFCS_MTYPE_DATA, UFCS_DATA_VERIFY_REQ, chal_bad, 16u);
        CHECK(dpdm_source_handle_ufcs_rx(&fc.dpdm, ufcs_frame, flen) == FASTCHG_OK && !fc.dpdm.ov.ufcs.authenticated,
              "Spec: UFCS Source rejects forged VERIFY_REQ");
        /* Valid mutual-auth Sink proof unlocks >40W */
        { uint8_t dom[9]; memcpy(dom, chal_ok, 8u); dom[8] = (uint8_t)'S'; (void)fastchg_vendor_default_mac(keys.ufcs_key, dom, 9u, &chal_ok[8], 8u); }
        flen = dpdm_ufcs_encode_frame(ufcs_frame, sizeof(ufcs_frame), UFCS_ADDR_SOURCE, 2u, UFCS_VER_2_0,
                                      UFCS_MTYPE_DATA, UFCS_DATA_VERIFY_REQ, chal_ok, 16u);
        CHECK(dpdm_source_handle_ufcs_rx(&fc.dpdm, ufcs_frame, flen) == FASTCHG_OK && fc.dpdm.ov.ufcs.authenticated,
              "Spec: UFCS Source verifies mutual VERIFY_REQ and sets authenticated");
        flen = dpdm_ufcs_encode_frame(ufcs_frame, sizeof(ufcs_frame), UFCS_ADDR_SOURCE, 3u, UFCS_VER_2_0,
                                      UFCS_MTYPE_DATA, UFCS_DATA_REQUEST, req_pl, 8u);
        CHECK(dpdm_source_handle_ufcs_rx(&fc.dpdm, ufcs_frame, flen) == FASTCHG_OK && fc.dpdm.current_mv == 11000u &&
              fc.dpdm.current_ma == 5000u, "Spec: UFCS Source unlocks 55W after auth");
        CHECK(dpdm_source_ufcs_push_power_change(&fc.dpdm, 9000u, 3000u) == FASTCHG_OK &&
              fc.dpdm.current_mv == 9000u && fc.dpdm.current_ma == 3000u &&
              env.vbus_mv == 9000u && env.ibus_ma == 3000,
              "Spec: UFCS Source power_change derating updates power stage VBUS target");
        sim_env_advance_ms(&env, &fc, 600u);
        CHECK(fc.dpdm.state == DPDM_STATE_IDLE && env.vbus_mv == 5000u,
              "Spec: UFCS Source WDT timeout drops VBUS to 5V and resets DPDM");
    }

    /* BC 1.2 SDP / CDP / Apple 2.4A / Samsung 2A Source modes push VBUS target & clamp limits */
    CHECK(dpdm_source_start(&fc.dpdm, FASTCHG_PROTO_BC12_SDP) == FASTCHG_OK &&
          fc.dpdm.current_mv == 5000u && fc.dpdm.current_ma == 500u &&
          env.vbus_mv == 5000u && env.ibus_ma == 500u,
          "Spec: BC 1.2 SDP Source mode programs 5V/500mA to power stage");
    CHECK(dpdm_source_start(&fc.dpdm, FASTCHG_PROTO_BC12_CDP) == FASTCHG_OK &&
          fc.dpdm.current_mv == 5000u && fc.dpdm.current_ma == 1500u &&
          env.vbus_mv == 5000u && env.ibus_ma == 1500u,
          "Spec: BC 1.2 CDP Source mode programs 5V/1500mA to power stage");
    CHECK(dpdm_source_start(&fc.dpdm, FASTCHG_PROTO_APPLE_2P4A) == FASTCHG_OK &&
          fc.dpdm.current_mv == 5000u && fc.dpdm.current_ma == 2400u &&
          env.vbus_mv == 5000u && env.ibus_ma == 2400u,
          "Spec: Apple 2.4A Source mode programs 5V/2400mA to power stage");
    CHECK(dpdm_source_start(&fc.dpdm, FASTCHG_PROTO_SAMSUNG_2A) == FASTCHG_OK &&
          fc.dpdm.current_mv == 5000u && fc.dpdm.current_ma == 2000u &&
          env.vbus_mv == 5000u && env.ibus_ma == 2000u,
          "Spec: Samsung 2A Source mode programs 5V/2000mA to power stage");
    {
        uint32_t saved_max_ma = fc.limits.source_max_ma;
        fc.limits.source_max_ma = 1200u;
        CHECK(dpdm_source_start(&fc.dpdm, FASTCHG_PROTO_APPLE_2P4A) == FASTCHG_OK &&
              fc.dpdm.current_ma == 1200u && env.ibus_ma == 1200u,
              "Spec: Legacy Source mode clamps power stage current to source_max_ma");
        fc.limits.source_max_ma = saved_max_ma;
    }

    /* MTK PE+ 1.1 step-down flag */
    dpdm_reset(&fc.dpdm);
    fc.dpdm.current_mv = 9000u;
    CHECK(dpdm_sink_mtk_pe_request(&fc.dpdm, 7000u, false) == FASTCHG_OK && fc.dpdm.ov.mtk_pe.step_down,
          "Spec: MTK PE+ 1.1 step-down sequence selected when target < current");
}

/* 4. Vendor Watchdog 3-Strike Fault Injection + Dual-Instance Isolation */
static fastchg_err_t fail_vooc_xfer(void *ctx, uint16_t tx, uint8_t bits, uint16_t *rx) {
    (void)ctx; (void)tx; (void)bits; (void)rx; return FASTCHG_ERR_TIMEOUT;
}
static fastchg_err_t fail_onewire_xfer(void *ctx, const uint8_t *tx, uint16_t tx_len,
                                       uint8_t *rx, uint16_t max_rx, uint16_t *out_rx, uint16_t ui_us) {
    (void)ctx; (void)tx; (void)tx_len; (void)rx; (void)max_rx; (void)out_rx; (void)ui_us;
    return FASTCHG_ERR_TIMEOUT;
}

static void test_vendor_wdt_and_dual_instance(void) {
    fastchg_dpdm_hal_t bad_hw;
    fastchg_vendor_keys_t keys;
    vendor_vooc_ctx_t vooc;
    vendor_vivo_ctx_t vivo;
    vendor_scp_ctx_t scp;
    static sim_env_t env_a, env_b;
    static fastchg_ctx_t fc_a, fc_b;

    memset(&bad_hw, 0, sizeof(bad_hw));
    bad_hw.vooc_xfer_word = fail_vooc_xfer;
    bad_hw.onewire_xfer = fail_onewire_xfer;
    fastchg_vendor_keys_init_placeholder(&keys);

    /* VOOC 3-strike WDT fault */
    vendor_vooc_init(&vooc, &bad_hw, &keys);
    vooc.state = VOOC_STATE_READY; vooc.authenticated = true; vooc.wdt_ts_ms = 0u;
    vendor_vooc_tick(&vooc, 1000u); vendor_vooc_tick(&vooc, 2000u);
    CHECK(vooc.state == VOOC_STATE_READY && vooc.wdt_fail_cnt == 2u, "VOOC: 2 WDT misses tolerated");
    vendor_vooc_tick(&vooc, 3000u);
    CHECK(vooc.state == VOOC_STATE_ERROR && !vooc.authenticated, "VOOC: 3rd WDT miss drops to ERROR + unauth");

    /* vivo 3-strike WDT fault */
    vendor_vivo_init(&vivo, &bad_hw, &keys);
    vivo.state = VIVO_STATE_READY; vivo.authenticated = true; vivo.hb_ts_ms = 0u;
    vendor_vivo_tick(&vivo, 1500u); vendor_vivo_tick(&vivo, 3000u); vendor_vivo_tick(&vivo, 4500u);
    CHECK(vivo.state == VIVO_STATE_ERROR && !vivo.authenticated, "vivo: 3rd HB miss drops to ERROR + unauth");

    /* SCP 3-strike WDT fault */
    vendor_scp_init(&scp, &bad_hw, &keys);
    scp.state = SCP_STATE_READY; scp.authenticated = true; scp.wdt_ts_ms = 0u;
    vendor_scp_tick(&scp, 1000u); vendor_scp_tick(&scp, 2000u); vendor_scp_tick(&scp, 3000u);
    CHECK(scp.state == SCP_STATE_ERROR && !scp.authenticated, "SCP: 3rd WDT miss drops to ERROR + unauth");

    /* Dual independent fastchg_ctx_t instances: zero cross-talk */
    sim_env_init(&env_a, &fc_a, TYPEC_PORT_SNK);
    sim_env_init(&env_b, &fc_b, TYPEC_PORT_SRC);
    env_a.cable_is_5a_epr = true;
    pd_pe_on_attach(&fc_a.pe, FASTCHG_ROLE_SINK, FASTCHG_CC1);
    sim_peer_send_src_caps_pd33_epr(&env_a, true);
    CHECK(pd_pe_request_power(&fc_a.pe, 20000u, 3000u) == FASTCHG_OK && fc_a.pe.contract_mv == 20000u,
          "DualInst: Port A Sink negotiated 20V/3A");
    env_b.vbus_mv = 5000u;
    pd_pe_on_attach(&fc_b.pe, FASTCHG_ROLE_SOURCE, FASTCHG_CC2);
    sim_env_advance_ms(&env_b, &fc_b, 20u);
    CHECK(fc_b.pe.prl.prole == FASTCHG_ROLE_SOURCE && fc_a.pe.prl.prole == FASTCHG_ROLE_SINK &&
          fc_a.pe.contract_mv == 20000u, "DualInst: Port B Source isolated from Port A Sink");
}

/* 5. Extended Adversarial Fuzz (Xiaomi UVDM + PRL Edge Lengths + UFCS Control/Data) */
static uint32_t xorshift32(uint32_t *st) {
    uint32_t x = *st;
    x ^= x << 13; x ^= x >> 17; x ^= x << 5;
    *st = x;
    return x;
}

static void test_extended_fuzz(void) {
    static sim_env_t env;
    static fastchg_ctx_t fc;
    fastchg_vendor_keys_t keys;
    uint32_t rng = 0xC0FFEE42u;
    uint32_t i;

    sim_env_init(&env, &fc, TYPEC_PORT_DRP);
    fastchg_vendor_keys_init_placeholder(&keys);
    fastchg_set_vendor_keys(&fc, &keys);
    pd_pe_on_attach(&fc.pe, FASTCHG_ROLE_SINK, FASTCHG_CC1);

    for (i = 0; i < 4096u; ++i) {
        uint8_t buf[64] = { 0u };
        uint32_t vdos[7];
        uint8_t len = (uint8_t)(xorshift32(&rng) % 64u);
        uint8_t j;
        for (j = 0; j < len; ++j) { buf[j] = (uint8_t)(xorshift32(&rng) & 0xFFu); }
        for (j = 0; j < 7u; ++j) { vdos[j] = xorshift32(&rng); }

        /* Fuzz PRL RX across all SOP types */
        pd_prl_on_phy_rx(&fc.pe.prl, (fastchg_sop_t)(i % 3u), buf, len);
        /* Fuzz UFCS decoder with both valid-sync and random inputs */
        if (len > 0u && (i & 1u) != 0u) { buf[0] = UFCS_SYNC_BYTE; }
        (void)dpdm_ufcs_decode_frame(buf, len, NULL, NULL, NULL, NULL, NULL, NULL, NULL);
        /* Fuzz Xiaomi UVDM RX */
        vendor_xiaomi_on_uvdm_rx(&fc.vendor_arena.xiaomi, (i & 1u) ? PD_SVID_XIAOMI : 0x1234u,
                                 vdos, (uint8_t)(i % 8u));
        if ((i & 0xFFu) == 0u) { fastchg_poll(&fc, env.now_ms + i); }
    }
    CHECK(fc.initialized, "ExtFuzz: 4,096 adversarial PD+UFCS+Xiaomi frames survived cleanly");
}


/* 6. Round 4 Regressions: Wakeup Timers, PE_SNK_WAIT_CAP Fallback, Chunk Timeout, MTK PE+ Delta, Xiaomi WDT */
static void test_round4_regressions(void) {
    static sim_env_t env;
    static fastchg_ctx_t fc;
    uint32_t wk;

    /* 6a. PE_SNK_WAIT_CAP timeout -> 2 Hard Resets -> Non-PD 5V PE_SNK_READY sleepable fallback */
    sim_env_init(&env, &fc, TYPEC_PORT_SNK);
    env.cc1_state = 2u; /* Attached Rp */
    pd_pe_on_attach(&fc.pe, FASTCHG_ROLE_SINK, FASTCHG_CC1);
    sim_env_advance_ms(&env, &fc, 1500u);
    CHECK(fc.pe.state == PE_SNK_READY && (fc.pe.flags & PE_FLAG_CONTRACT) == 0u,
          "R4: PE_SNK_WAIT_CAP falls back to Non-PD PE_SNK_READY after retries");
    wk = fastchg_next_wakeup_ms(&fc, env.now_ms);
    CHECK(wk == FASTCHG_WAIT_FOREVER, "R4: Non-PD 5V Sink enters deep sleep (WAIT_FOREVER)");

    /* 6b. BIST active & PRL chunk timeout reflected in fastchg_next_wakeup_ms */
    CHECK(fastchg_api_pd_bist_carrier(&fc, true) == FASTCHG_OK, "R4: start BIST");
    wk = fastchg_next_wakeup_ms(&fc, env.now_ms);
    CHECK(wk <= 45u, "R4: next_wakeup_ms tracks BIST 45ms timer");
    sim_env_advance_ms(&env, &fc, 50u);
    CHECK(!fc.pe.bist_active, "R4: BIST stopped cleanly");

    /* 6c. PRL chunked RX mid-transfer drop -> 25ms tChunkSenderResponse timeout aborts to IDLE */
    {
        uint8_t chunk0[30];
        uint16_t hdr = pd_hdr_make(PD_EXT_VDEDB, 1u, PD_SPEC_REV_3_X, 1u, 5u, 7u, 1u);
        uint16_t ehdr = pd_exthdr_make(1u, 0u, 0u, 60u);
        memset(chunk0, 0x5Au, sizeof(chunk0));
        pd_le16_write(&chunk0[0], hdr);
        pd_le16_write(&chunk0[2], ehdr);
        pd_prl_on_phy_rx(&fc.pe.prl, FASTCHG_SOP, chunk0, 30u);
        CHECK(fc.pe.prl.chunk_state != PRL_CHUNK_IDLE, "R4: PRL entered PRL_CHUNK_RX");
        wk = fastchg_next_wakeup_ms(&fc, env.now_ms);
        CHECK(wk <= PD_T_CHUNK_RESP_MS, "R4: next_wakeup_ms tracks PRL chunk deadline");
        sim_env_advance_ms(&env, &fc, 35u);
        CHECK(fc.pe.prl.chunk_state == PRL_CHUNK_IDLE, "R4: PRL chunk RX timed out cleanly to IDLE");
    }

    /* 6d. MTK PE+ 1.1 exact step delta (5V->5V = 0 pulses; 12V->5V = 18 down pulses) */
    dpdm_reset(&fc.dpdm);
    fc.dpdm.current_mv = 5000u;
    CHECK(dpdm_sink_mtk_pe_request(&fc.dpdm, 5000u, false) == FASTCHG_OK &&
          fc.dpdm.state == DPDM_STATE_MTK_PE_ACTIVE && fc.dpdm.ov.mtk_pe.pulse_total == 0u,
          "R4: MTK PE+ 1.1 5V->5V emits 0 pulses");
    fc.dpdm.current_mv = 12000u;
    CHECK(dpdm_sink_mtk_pe_request(&fc.dpdm, 5000u, false) == FASTCHG_OK &&
          fc.dpdm.ov.mtk_pe.step_down && fc.dpdm.ov.mtk_pe.pulse_total == 18u,
          "R4: MTK PE+ 1.1 12V->5V emits 18 step-down pulses");

    /* 6e. FR_Swap blocked in EPR mode */
    fc.pe.flags |= PE_FLAG_EPR;
    CHECK(pd_pe_trigger_frs(&fc.pe) == FASTCHG_ERR_INTERLOCK, "R4: FR_Swap blocked in EPR mode");
    fc.pe.flags &= (uint8_t)(~PE_FLAG_EPR);

    /* 6f. PPS_STATUS 0xFFFF / 0xFF Not Supported sentinel */
    {
        uint8_t pps_na[4] = { 0xFFu, 0xFFu, 0xFFu, 0x00u };
        sim_peer_send_ext(&env, FASTCHG_SOP, PD_EXT_PPS_STATUS, pps_na, 4u);
        CHECK(fc.pe.ext.peer_info.pps_out_mv == 0u && fc.pe.ext.peer_info.pps_out_ma == 0u,
              "R4: PPS_STATUS 0xFFFF/0xFF sentinel decoded as 0 (Not Supported)");
    }

    /* 6g. Xiaomi VDM 0V/0A rejection & 3-strike heartbeat fault */
    {
        fastchg_vendor_keys_t keys;
        static const uint8_t k[16] = { 9u,8u,7u,6u,5u,4u,3u,2u,1u,0u,1u,2u,3u,4u,5u,6u };
        fastchg_vendor_keys_init_placeholder(&keys);
        memcpy(keys.xiaomi_key, k, 16u); keys.xiaomi_key_loaded = true;
        fastchg_set_vendor_keys(&fc, &keys);
        vendor_xiaomi_init(&fc.vendor_arena.xiaomi, &fc.pe.prl, &fc.vendor_keys);
        fc.vendor_arena.xiaomi.authenticated = true;
        fc.vendor_arena.xiaomi.state = XIAOMI_STATE_READY;
        CHECK(vendor_xiaomi_request_vi(&fc.vendor_arena.xiaomi, 0u, 1000u) == FASTCHG_ERR_INVALID_ARG,
              "R4: Xiaomi rejects 0mV request");
        /* Force PRL busy/unattached failure by nulling ucpd->tx_packet */
        env.hal_ucpd.tx_packet = NULL;
        fc.vendor_arena.xiaomi.hb_ts_ms = 0u;
        vendor_xiaomi_tick(&fc.vendor_arena.xiaomi, 2000u);
        vendor_xiaomi_tick(&fc.vendor_arena.xiaomi, 4000u);
        vendor_xiaomi_tick(&fc.vendor_arena.xiaomi, 6000u);
        CHECK(fc.vendor_arena.xiaomi.state == XIAOMI_STATE_ERROR && !fc.vendor_arena.xiaomi.authenticated,
              "R4: Xiaomi 3-strike heartbeat failure drops to ERROR + unauth");
    }
}


/* 7. Round 5 Regressions: CRC Differential, Source nCapsCount->DISABLED, Swap Reject, CableReset, CC_CHANGE Edge */
static void test_round5_regressions(void) {
    static sim_env_t env;
    static fastchg_ctx_t fc;
    static const uint8_t vec9[9] = { '1','2','3','4','5','6','7','8','9' };
    static const uint8_t vec1[1] = { 0xA5u };
    static const uint8_t vec3[3] = { 0xAAu, 0x55u, 0x13u };

    /* 7a. CRC full-vector differential (works under both SW and HW_CRC=1) */
    CHECK(fastchg_crc32_pd(vec9, 9u) == 0xCBF43926u, "R5 CRC32: IEEE check vector 0xCBF43926");
    CHECK(fastchg_crc32_pd(NULL, 0u) == 0u && fastchg_crc32_pd(vec1, 0u) == 0u, "R5 CRC32: NULL/zero-len");
    CHECK(fastchg_crc16_ccitt(vec9, 9u) == 0x29B1u, "R5 CRC16-CCITT: check vector 0x29B1");
    CHECK(fastchg_crc16_ccitt(NULL, 0u) == 0xFFFFu, "R5 CRC16-CCITT: NULL returns init 0xFFFF");
    CHECK(fastchg_crc8_ufcs(vec3, 3u) == fastchg_crc8_custom(0x29u, 0x00u, vec3, 3u), "R5 CRC8-UFCS matches custom(0x29,0)");
    CHECK(fastchg_crc8_custom(0x32u, 0xFFu, vec3, 3u) != 0u || fastchg_crc8_custom(0x32u, 0xFFu, NULL, 0u) == 0xFFu,
          "R5 CRC8 even-poly SW fallback & NULL safety");

    /* 7b. Source nCapsCount=50 -> PE_SRC_DISABLED & deep sleep */
    sim_env_init(&env, &fc, TYPEC_PORT_SRC);
    env.vbus_mv = 5000u;
    env.cc1_state = 1u;
    pd_pe_on_attach(&fc.pe, FASTCHG_ROLE_SOURCE, FASTCHG_CC1);
    sim_env_advance_ms(&env, &fc, 8000u); /* > 50 * 150ms */
    CHECK(fc.pe.state == PE_SRC_DISABLED, "R5: Source converges to PE_SRC_DISABLED after 50 unacked caps");
    CHECK(fastchg_next_wakeup_ms(&fc, env.now_ms) == FASTCHG_WAIT_FOREVER,
          "R5: PE_SRC_DISABLED allows deep sleep (WAIT_FOREVER)");

    /* 7c. Swap Reject recovery (peer_reject_next = true) */
    sim_env_init(&env, &fc, TYPEC_PORT_DRP);
    pd_pe_on_attach(&fc.pe, FASTCHG_ROLE_SINK, FASTCHG_CC1);
    sim_peer_send_src_caps_pd33_epr(&env, false);
    env.peer_reject_next = true;
    CHECK(pd_pe_request_dr_swap(&fc.pe) == FASTCHG_OK, "R5: DR_Swap sent with peer Reject");
    CHECK(fc.pe.prl.drole == FASTCHG_DATA_UFP && fc.pe.state == PE_SNK_READY,
          "R5: DR_Swap Reject keeps UFP and returns to PE_SNK_READY");

    /* 7d. Cable Reset clears E-Marker cable cache */
    env.cable_is_5a_epr = true;
    CHECK(fastchg_api_pd_query_emarker(&fc, FASTCHG_SOP_PRIME) == FASTCHG_OK &&
          (fc.pe.cable.flags & FASTCHG_CBL_VERIFIED) != 0u, "R5: E-Marker verified before Cable Reset");
    CHECK(fastchg_api_pd_cable_reset(&fc) == FASTCHG_OK &&
          (fc.pe.cable.flags & FASTCHG_CBL_VERIFIED) == 0u && fc.pe.cable.max_ma == 3000u,
          "R5: Cable Reset clears E-Marker cache to safe 3A/20V default");

    /* 7e. MTK PE+ 1.1 same-level request respects OVP interlock */
    fastchg_interlock_set(&fc.interlock, FASTCHG_LOCK_FAULT_OVP);
    fc.dpdm.current_mv = 5000u;
    CHECK(dpdm_sink_mtk_pe_request(&fc.dpdm, 5000u, false) == FASTCHG_ERR_INTERLOCK,
          "R5: MTK PE+ 1.1 same-level 5V->5V still blocked by OVP interlock");
    fastchg_interlock_clear(&fc.interlock, FASTCHG_LOCK_FAULT_OVP);
}

/* ============================================================================
 * 8. Round 6 Regressions (PE_PRS_SRC_OFF Bleed, 2-Step EPR Enter, EPR SPR Guard)
 * ============================================================================ */
static void test_round6_regressions(void) {
    sim_env_t env;
    fastchg_ctx_t fc;
    uint32_t spr_pdo = ((5000u / 50u) << 10) | (3000u / 10u);
    uint32_t enter_eprmdo = ((uint32_t)PD_EPRM_ACTION_ENTER << 24);

    /* 8a. Source 2-step EPR_Mode: refused without E-Marker, ENTER -> ENTER_ACK -> ENTER_OK with 5A EPR cable */
    sim_env_init(&env, &fc, TYPEC_PORT_SRC);
    fc.limits.source_max_mv = 48000u;
    fc.limits.source_max_mw = 240000u;
    env.vbus_mv = 5000u;
    env.cc1_state = 1u;
    env.cable_is_5a_epr = true;
    pd_pe_on_attach(&fc.pe, FASTCHG_ROLE_SOURCE, FASTCHG_CC1);
    sim_env_advance_ms(&env, &fc, 20u);
    fc.pe.state = PE_SRC_READY;
    sim_peer_send_data(&env, FASTCHG_SOP, PD_DATA_EPR_MODE, &enter_eprmdo, 1u);
    CHECK((fc.pe.flags & PE_FLAG_EPR) == 0u,
          "R6: Source refuses EPR_Mode ENTER before 5A EPR cable is verified");
    CHECK(fastchg_api_pd_query_emarker(&fc, FASTCHG_SOP_PRIME) == FASTCHG_OK,
          "R6: Source verifies 5A EPR cable via SOP' Discover Identity");
    sim_peer_send_data(&env, FASTCHG_SOP, PD_DATA_EPR_MODE, &enter_eprmdo, 1u);
    sim_env_advance_ms(&env, &fc, 10u);
    CHECK((fc.pe.flags & PE_FLAG_EPR) != 0u,
          "R6: Source completes 2-step EPR_Mode ENTER -> ENTER_ACK -> ENTER_OK with 5A EPR cable");

    /* 8b. Updating SPR caps while in EPR does NOT broadcast SPR Source_Capabilities */
    env.peer_last_rx_type = 0u;
    CHECK(fastchg_api_pd_source_set_pdos(&fc, &spr_pdo, 1u) == FASTCHG_OK,
          "R6: fastchg_api_pd_source_set_pdos succeeds while in EPR");
    CHECK(env.peer_last_rx_type != PD_DATA_SRC_CAP,
          "R6: SPR Source_Capabilities NOT broadcast while active in EPR mode");

    /* 8c. Source->Sink PR_Swap waits for vSafe0V before role switch */
    sim_env_init(&env, &fc, TYPEC_PORT_DRP);
    pd_pe_on_attach(&fc.pe, FASTCHG_ROLE_SINK, FASTCHG_CC1);
    CHECK(fastchg_api_pd_pr_swap(&fc) == FASTCHG_OK, "R6: Sink->Source PR_Swap initiated");
    env.vbus_mv = 5000u;
    fastchg_poll(&fc, env.now_ms);
    CHECK(fastchg_api_pd_pr_swap(&fc) == FASTCHG_OK && fc.pe.state == PE_PRS_SRC_OFF &&
          fc.pe.prl.prole == FASTCHG_ROLE_SOURCE,
          "R6: Source->Sink PR_Swap holds Source role during PE_PRS_SRC_OFF vSafe0V bleed");
    sim_env_advance_ms(&env, &fc, 20u);
    CHECK(fc.pe.prl.prole == FASTCHG_ROLE_SINK && fc.pe.state == PE_SNK_WAIT_CAP,
          "R6: Source->Sink PR_Swap transitions to PE_SNK_WAIT_CAP after vSafe0V bleed");
}

/* ============================================================================
 * 9. Round 7 Regressions (REJECT Rollback, Detach Cleanup, Vendor Auto-Release, Plugin Isolation)
 * ============================================================================ */
static void test_round7_regressions(void) {
    sim_env_t env;
    fastchg_ctx_t fc;

    /* 9a. Sink REQUEST REJECT rolls back PE_FLAG_PPS and last_rdo */
    sim_env_init(&env, &fc, TYPEC_PORT_SNK);
    pd_pe_on_attach(&fc.pe, FASTCHG_ROLE_SINK, FASTCHG_CC1);
    sim_peer_send_src_caps_pd33_epr(&env, false);
    CHECK(fastchg_api_pd_request(&fc, 9000u, 2000u) == FASTCHG_OK &&
          (fc.pe.flags & PE_FLAG_PPS) == 0u,
          "R7: Fixed 9V contract established with PE_FLAG_PPS == 0");
    {
        uint32_t saved_rdo = fc.pe.last_rdo;
        env.peer_reject_next = true;
        CHECK(fastchg_api_pd_request(&fc, 8400u, 2000u) == FASTCHG_OK,
              "R7: PPS 8.4V request sent with peer Reject");
        CHECK((fc.pe.flags & PE_FLAG_PPS) == 0u && fc.pe.last_rdo == saved_rdo &&
              fc.pe.state == PE_SNK_READY,
              "R7: REJECT rolls back PE_FLAG_PPS & last_rdo cleanly to Fixed contract");
    }

    /* 9b. Detach clears FASTCHG_LOCK_USB_HUB & stale peer_info */
    fastchg_interlock_set(&fc.interlock, FASTCHG_LOCK_USB_HUB);
    fc.pe.ext.peer_info.pd_rev_minor = 3u;
    pd_pe_on_detach(&fc.pe);
    CHECK(!fastchg_interlock_has(&fc.interlock, FASTCHG_LOCK_USB_HUB) &&
          fc.pe.ext.peer_info.pd_rev_minor == 0u,
          "R7: Detach clears FASTCHG_LOCK_USB_HUB and stale peer_info");

    /* 9c. Vendor 3-strike ERROR auto-releases arena_owner & DPDM_BUS lock in fastchg_poll */
    sim_env_init(&env, &fc, TYPEC_PORT_SNK);
    CHECK(fastchg_vendor_acquire(&fc, FASTCHG_ARENA_VOOC) == FASTCHG_OK,
          "R7: VOOC arena acquired");
    fc.vendor_arena.vooc.state = VOOC_STATE_ERROR;
    fastchg_poll(&fc, env.now_ms);
    CHECK(fc.interlock.arena_owner == FASTCHG_ARENA_NONE &&
          !fastchg_interlock_has(&fc.interlock, FASTCHG_LOCK_DPDM_BUS),
          "R7: Vendor ERROR state auto-releases arena & DPDM_BUS lock in fastchg_poll");

    /* 9d. fastchg_api_vendor_set_vi rejects when no vendor active (no PD fallthrough) */
    CHECK(fastchg_api_vendor_set_vi(&fc, 9000u, 2000u) == FASTCHG_ERR_NOT_READY,
          "R7: vendor_set_vi returns NOT_READY when no vendor protocol is active");

    /* 9e. Reserved APDO subtype 3 does not break Fixed PDO fallback */
    sim_env_init(&env, &fc, TYPEC_PORT_SNK);
    pd_pe_on_attach(&fc.pe, FASTCHG_ROLE_SINK, FASTCHG_CC1);
    {
        uint32_t pdos[2];
        pdos[0] = ((5000u / 50u) << 10) | (3000u / 10u);
        pdos[1] = 0xF0000000u; /* Reserved APDO subtype 3 */
        sim_peer_send_data(&env, FASTCHG_SOP, PD_DATA_SRC_CAP, pdos, 2u);
        CHECK(fastchg_api_pd_request(&fc, 9000u, 2000u) == FASTCHG_OK &&
              fc.pe.contract_mv == 5000u,
              "R7: Reserved APDO subtype 3 ignored cleanly, falls back to 5V Fixed PDO");
    }
}

/* ============================================================================
 * 10. Round 8 Regressions (EPR KeepAlive ACK, UFCS HB Decode, QC3 Wakeup)
 * ============================================================================ */
static void test_round8_regressions(void) {
    sim_env_t env;
    fastchg_ctx_t fc;

    /* 10a. Healthy EPR Sink receiving EPR_KeepAlive_Ack across 5 cycles does NOT Hard Reset */
    sim_env_init(&env, &fc, TYPEC_PORT_SNK);
    env.cc1_state = 2u;
    env.cable_is_5a_epr = true;
    pd_pe_on_attach(&fc.pe, FASTCHG_ROLE_SINK, FASTCHG_CC1);
    sim_peer_send_src_caps_pd33_epr(&env, true);
    (void)fastchg_api_pd_request(&fc, 20000u, 3000u);
    (void)fastchg_api_pd_query_emarker(&fc, FASTCHG_SOP_PRIME);
    CHECK(fastchg_api_pd_enter_epr(&fc) == FASTCHG_OK && (fc.pe.flags & PE_FLAG_EPR) != 0u,
          "R8: Sink entered EPR mode");
    env.hard_reset_sent = false;
    sim_env_advance_ms(&env, &fc, 1600u); /* > 5 * 300ms KeepAlive periods */
    CHECK(!env.hard_reset_sent && (fc.pe.flags & PE_FLAG_EPR) != 0u && fc.pe.epr_ka_missed == 0u,
          "R8: Healthy EPR KeepAlive ACK clears epr_ka_missed with 0 false Hard Resets");

    /* 10b. Healthy UFCS Sink heartbeat across 5 periods does NOT falsely reset */
    sim_env_init(&env, &fc, TYPEC_PORT_SNK);
    CHECK(fastchg_api_ufcs_start(&fc) == FASTCHG_OK && fc.dpdm.state == DPDM_STATE_UFCS_ACTIVE,
          "R8: UFCS Sink handshake active");
    sim_env_advance_ms(&env, &fc, 3000u);
    CHECK(fc.dpdm.state == DPDM_STATE_UFCS_ACTIVE && fc.dpdm.ov.ufcs.hb_fail_cnt == 0u,
          "R8: Healthy UFCS Sink heartbeat keeps session active (hb_fail_cnt == 0)");

    /* 10c. QC3.0 pulses_pending in DPDM_STATE_QC_READY requests 2ms tickless wakeup */
    sim_env_init(&env, &fc, TYPEC_PORT_SNK);
    fc.dpdm.state = DPDM_STATE_QC_READY;
    fc.dpdm.ov.qc.pulses_pending = 3;
    CHECK(fastchg_next_wakeup_ms(&fc, env.now_ms) == 2u,
          "R8: QC_READY with pending pulses wakes up in 2ms");
    fc.dpdm.ov.qc.pulses_pending = 0;
    CHECK(fastchg_next_wakeup_ms(&fc, env.now_ms) == FASTCHG_WAIT_FOREVER,
          "R8: QC_READY with 0 pending pulses enters deep sleep (WAIT_FOREVER)");
}

/* ============================================================================
 * 11. Round 9 Regressions (PD 3.1 B17/B9/B22, UFCS Table 16/17, PD-Active Vendor Mutex)
 * ============================================================================ */
static void test_round9_regressions(void) {
    sim_env_t env;
    fastchg_ctx_t fc;

    /* 11a. SPR Sink Request RDO sets B22 EPR Mode Capable when PD_EPR=1 */
    sim_env_init(&env, &fc, TYPEC_PORT_SNK);
    pd_pe_on_attach(&fc.pe, FASTCHG_ROLE_SINK, FASTCHG_CC1);
    sim_peer_send_src_caps_pd33_epr(&env, true);
    CHECK(fastchg_api_pd_request(&fc, 20000u, 3000u) == FASTCHG_OK &&
          ((fc.pe.last_rdo >> 22) & 1u) == 1u,
          "R9: SPR Request RDO sets B22 EPR Mode Capable per USB PD 3.1 §6.4.2.2");

    /* 11b. VOOC/vivo/SCP vendor arena auto-releases when FASTCHG_LOCK_PD_ACTIVE is set */
    sim_env_init(&env, &fc, TYPEC_PORT_SNK);
    CHECK(fastchg_vendor_acquire(&fc, FASTCHG_ARENA_SCP) == FASTCHG_OK,
          "R9: SCP arena acquired");
    fastchg_interlock_set(&fc.interlock, FASTCHG_LOCK_PD_ACTIVE);
    fastchg_poll(&fc, env.now_ms);
    CHECK(fc.interlock.arena_owner == FASTCHG_ARENA_NONE,
          "R9: FASTCHG_LOCK_PD_ACTIVE auto-releases DPDM vendor arena (SCP/VOOC/vivo)");

    /* 11c. UFCS Table 17 Request (B31..16 V, B15..0 I) accepted by UFCS Source */
    sim_env_init(&env, &fc, TYPEC_PORT_SRC);
    CHECK(dpdm_source_start(&fc.dpdm, FASTCHG_PROTO_UFCS_2_0) == FASTCHG_OK,
          "R9: UFCS Source started");
    {
        uint8_t req_pl[8] = { 0u, (2u << 4), 0u, 0u,
                              (uint8_t)(1100u >> 8), (uint8_t)(1100u & 0xFFu),
                              (uint8_t)(300u >> 8), (uint8_t)(300u & 0xFFu) };
        uint8_t frame[32];
        uint16_t flen = dpdm_ufcs_encode_frame(frame, sizeof(frame), UFCS_ADDR_SOURCE, 1u, 2u,
                                               UFCS_MTYPE_DATA, UFCS_DATA_REQUEST, req_pl, 8u);
        CHECK(flen > 0u && dpdm_source_handle_ufcs_rx(&fc.dpdm, frame, flen) == FASTCHG_OK &&
              fc.dpdm.current_mv == 11000u && fc.dpdm.current_ma == 3000u,
              "R9: UFCS Source parses T/TAF 083-2022 Table 17 Request (11V/3A)");
    }
}

/* ============================================================================
 * 12. Round 11 Regressions (ATTACHED_SRC FRS timeout, SOP' lock, PR_Swap PS_RDY, BIST)
 * ============================================================================ */
static void test_round11_regressions(void) {
    sim_env_t env;
    fastchg_ctx_t fc;
    uint32_t i;

    /* 12a. ATTACHED_SRC swap_in_progress clears after 480ms even with 10ms periodic ticks */
    sim_env_init(&env, &fc, TYPEC_PORT_SRC);
    fc.pe.typec.state = TYPEC_STATE_ATTACHED_SNK;
    fc.pe.typec.attached = true;
    fc.pe.typec.polarity = FASTCHG_CC1;
    fc.pe.typec.state_ts_ms = env.now_ms;
    env.cc1_state = 1u; /* CC_SRC_RD */
    env.cc2_state = 0u;
    pd_typec_on_frs_rx(&fc.pe.typec);
    CHECK(fc.pe.typec.swap_in_progress == true, "R11: FRS sets swap_in_progress");
    for (i = 0u; i < 47u; ++i) {
        env.now_ms += 10u;
        pd_typec_tick(&fc.pe.typec, env.now_ms);
    }
    CHECK(fc.pe.typec.swap_in_progress == true, "R11: swap_in_progress still active at 470ms");
    env.now_ms += 20u;
    pd_typec_tick(&fc.pe.typec, env.now_ms);
    CHECK(fc.pe.typec.swap_in_progress == false, "R11: swap_in_progress expires at >=480ms despite 10ms ticks");
    /* Subsequent CC open detaches cleanly after PD_T_PD_DEBOUNCE_MS */
    env.cc1_state = 0u;
    env.now_ms += 10u;
    pd_typec_tick(&fc.pe.typec, env.now_ms);
    env.now_ms += 20u;
    pd_typec_tick(&fc.pe.typec, env.now_ms);
    CHECK(fc.pe.typec.state == TYPEC_STATE_UNATTACHED_SRC && !fc.pe.typec.attached,
          "R11: ATTACHED_SRC detaches cleanly after swap_in_progress expires");

    /* 12b. Source SOP' E-Marker probe does NOT set FASTCHG_LOCK_PD_ACTIVE */
    sim_env_init(&env, &fc, TYPEC_PORT_SRC);
    pd_pe_on_attach(&fc.pe, FASTCHG_ROLE_SOURCE, FASTCHG_CC1);
    fastchg_interlock_clear(&fc.interlock, FASTCHG_LOCK_PD_ACTIVE);
    CHECK(pd_pe_probe_emarker(&fc.pe, FASTCHG_SOP_PRIME) == FASTCHG_OK, "R11: Source SOP' cable probe sent");
    CHECK(!fastchg_interlock_has(&fc.interlock, FASTCHG_LOCK_PD_ACTIVE),
          "R11: SOP' GoodCRC does NOT set FASTCHG_LOCK_PD_ACTIVE");
    CHECK(dpdm_source_start(&fc.dpdm, FASTCHG_PROTO_QC3_0) == FASTCHG_OK,
          "R11: D+/D- QC3.0 Source remains unblocked after SOP' E-Marker probe");

    /* 12c. Source->Sink PR_Swap tolerates delayed PS_RDY (440ms) + Source_Cap (470ms) */
    sim_env_init(&env, &fc, TYPEC_PORT_DRP);
    pd_pe_on_attach(&fc.pe, FASTCHG_ROLE_SOURCE, FASTCHG_CC1);
    fc.pe.state = PE_PRS_SRC_OFF;
    fc.pe.typec.swap_in_progress = true;
    fc.pe.state_ts_ms = env.now_ms;
    env.vbus_mv = 500u;
    sim_env_advance_ms(&env, &fc, 10u);
    CHECK(fc.pe.state == PE_SNK_WAIT_CAP && fc.pe.prl.prole == FASTCHG_ROLE_SINK &&
          fc.pe.typec.swap_in_progress == true,
          "R11: PE_PRS_SRC_OFF transitions to Sink PE_SNK_WAIT_CAP with swap_in_progress");
    sim_env_advance_ms(&env, &fc, 440u);
    CHECK(fc.pe.state == PE_SNK_WAIT_CAP && fc.pe.snk_wait_cap_retries == 0u,
          "R11: No premature Hard Reset during 440ms tPSSourceOn wait");
    {
        uint16_t hdr = pd_hdr_make(PD_CTRL_PS_RDY, FASTCHG_DATA_DFP, 2u, FASTCHG_ROLE_SOURCE, 1u, 0u, false);
        uint8_t raw[2];
        pd_le16_write(raw, hdr);
        pd_prl_on_phy_rx(&fc.pe.prl, FASTCHG_SOP, raw, 2u);
    }
    CHECK(fc.pe.typec.swap_in_progress == false && fc.pe.state == PE_SNK_WAIT_CAP,
          "R11: PS_RDY in PE_SNK_WAIT_CAP clears swap_in_progress and refreshes tSinkWaitCap");
    sim_env_advance_ms(&env, &fc, 30u);
    sim_peer_send_src_caps_pd33_epr(&env, false);
    CHECK(fc.pe.state == PE_SNK_READY && fc.pe.snk_wait_cap_retries == 0u,
          "R11: Source_Capabilities accepted cleanly after delayed PR_Swap PS_RDY");

    /* 12d. fastchg_api_pd_bist_carrier(true) clears PRL tx_in_flight/waiting_goodcrc */
    sim_env_init(&env, &fc, TYPEC_PORT_SNK);
    pd_pe_on_attach(&fc.pe, FASTCHG_ROLE_SINK, FASTCHG_CC1);
    CHECK(fastchg_api_pd_bist_carrier(&fc, true) == FASTCHG_OK &&
          !fc.pe.prl.tx_in_flight && !fc.pe.prl.waiting_goodcrc,
          "R11: BIST carrier enable suppresses spurious PRL GoodCRC retries");
    CHECK(fastchg_api_pd_bist_carrier(&fc, false) == FASTCHG_OK,
          "R11: BIST carrier disable succeeds");
}

/* ============================================================================
 * 13. Round 12 Regressions (UFCS Source Single-Cap-Source, EPR 120W Exit, Sink->Src PR_Swap)
 * ============================================================================ */
static void test_round12_regressions(void) {
    sim_env_t env;
    fastchg_ctx_t fc;

    /* 13a. UFCS Source: 3.4-11V hardware limit rejects 20V REQUEST and keeps VBUS at 5V */
    sim_env_init(&env, &fc, TYPEC_PORT_SRC);
    fc.limits.source_max_mv = 11000u;
    fc.limits.source_max_ma = 3600u;
    fc.limits.source_max_mw = 40000u;
    CHECK(dpdm_source_start(&fc.dpdm, FASTCHG_PROTO_UFCS_2_0) == FASTCHG_OK,
          "R12: UFCS Source started (11V limit)");
    {
        uint8_t req20[8] = { 0u, (2u << 4), 0u, 0u,
                             (uint8_t)(2000u >> 8), (uint8_t)(2000u & 0xFFu),
                             (uint8_t)(200u >> 8), (uint8_t)(200u & 0xFFu) };
        uint8_t frame[32];
        uint16_t flen = dpdm_ufcs_encode_frame(frame, sizeof(frame), UFCS_ADDR_SOURCE, 1u, 2u,
                                               UFCS_MTYPE_DATA, UFCS_DATA_REQUEST, req20, 8u);
        fc.dpdm.current_mv = 5000u;
        env.vbus_mv = 5000u;
        CHECK(flen > 0u && dpdm_source_handle_ufcs_rx(&fc.dpdm, frame, flen) == FASTCHG_OK &&
              fc.dpdm.current_mv == 5000u && env.vbus_mv == 5000u,
              "R12: UFCS Source refuses out-of-range 20V REQUEST when only 3.4-11V advertised");
    }
    /* 13b. UFCS Source: 20V limit derives Mode 3 (11-20V / <=2A unauth 40W), accepts 20V/2A, refuses 20V/3A */
    fc.limits.source_max_mv = 20000u;
    fc.limits.source_max_ma = 5000u;
    fc.limits.source_max_mw = 100000u;
    {
        uint8_t req20_3a[8] = { 0u, (3u << 4), 0u, 0u,
                                (uint8_t)(2000u >> 8), (uint8_t)(2000u & 0xFFu),
                                (uint8_t)(300u >> 8), (uint8_t)(300u & 0xFFu) };
        uint8_t req20_2a[8] = { 0u, (3u << 4), 0u, 0u,
                                (uint8_t)(2000u >> 8), (uint8_t)(2000u & 0xFFu),
                                (uint8_t)(200u >> 8), (uint8_t)(200u & 0xFFu) };
        uint8_t frame[32];
        uint16_t flen = dpdm_ufcs_encode_frame(frame, sizeof(frame), UFCS_ADDR_SOURCE, 2u, 2u,
                                               UFCS_MTYPE_DATA, UFCS_DATA_REQUEST, req20_3a, 8u);
        CHECK(flen > 0u && dpdm_source_handle_ufcs_rx(&fc.dpdm, frame, flen) == FASTCHG_OK &&
              fc.dpdm.current_mv == 5000u,
              "R12: UFCS Source refuses unauthenticated 20V/3A (60W > 40W cap)");
        flen = dpdm_ufcs_encode_frame(frame, sizeof(frame), UFCS_ADDR_SOURCE, 3u, 2u,
                                      UFCS_MTYPE_DATA, UFCS_DATA_REQUEST, req20_2a, 8u);
        CHECK(flen > 0u && dpdm_source_handle_ufcs_rx(&fc.dpdm, frame, flen) == FASTCHG_OK &&
              fc.dpdm.current_mv == 20000u && fc.dpdm.current_ma == 2000u,
              "R12: UFCS Source accepts Mode 3 20V/2A derived from hardware limits");
    }

    /* 13c. EPR Source budget drop into 100W-140W (120W) cleanly exits EPR */
    sim_env_init(&env, &fc, TYPEC_PORT_SRC);
    pd_pe_on_attach(&fc.pe, FASTCHG_ROLE_SOURCE, FASTCHG_CC1);
    fc.pe.cable.flags = FASTCHG_CBL_VERIFIED | FASTCHG_CBL_EPR;
    fc.pe.cable.max_ma = 5000u;
    fc.pe.cable.max_mv = 50000u;
    fc.pe.flags |= PE_FLAG_EPR;
    CHECK(pd_pe_source_set_power_budget(&fc.pe, 120000u, 0u) == FASTCHG_OK &&
          (fc.pe.flags & PE_FLAG_EPR) == 0u,
          "R12: EPR Source cleanly exits EPR when power budget drops to 120W (<140W)");

    /* 13d. Sink->Source PR_Swap retains swap_in_progress to survive delayed peer Rp->Rd */
    sim_env_init(&env, &fc, TYPEC_PORT_DRP);
    pd_pe_on_attach(&fc.pe, FASTCHG_ROLE_SINK, FASTCHG_CC1);
    fc.pe.state = PE_PRS_SNK_WAIT_SRC_OFF;
    fc.pe.typec.swap_in_progress = true;
    {
        uint16_t hdr = pd_hdr_make(PD_CTRL_PS_RDY, FASTCHG_DATA_DFP, 2u, FASTCHG_ROLE_SOURCE, 2u, 0u, false);
        uint8_t raw[2];
        pd_le16_write(raw, hdr);
        pd_prl_on_phy_rx(&fc.pe.prl, FASTCHG_SOP, raw, 2u);
    }
    CHECK(fc.pe.typec.state == TYPEC_STATE_ATTACHED_SRC && fc.pe.typec.swap_in_progress == true,
          "R12: Sink->Source PR_Swap retains swap_in_progress on ATTACHED_SRC");
    env.cc1_state = 0u; /* Peer temporarily Open while switching Rp->Rd */
    sim_env_advance_ms(&env, &fc, 50u);
    CHECK(fc.pe.typec.state == TYPEC_STATE_ATTACHED_SRC && fc.pe.typec.attached == true,
          "R12: Delayed peer Rp->Rd (50ms) does NOT falsely detach during Sink->Source PR_Swap");
}

/* ============================================================================
 * 14. Round 13 Regressions (EPR AVS max_mv cap, EPR limit-first check, PPS max_mv clamp)
 * ============================================================================ */
static void test_round13_regressions(void) {
    sim_env_t env;
    fastchg_ctx_t fc;
    fastchg_pdo_info_t info;

    /* 14a. pd_pe_source_broadcast_epr_caps clamps budget_mw to source_max_mw BEFORE >=140W check */
    sim_env_init(&env, &fc, TYPEC_PORT_SRC);
    pd_pe_on_attach(&fc.pe, FASTCHG_ROLE_SOURCE, FASTCHG_CC1);
    fc.limits.source_max_mw = 100000u;
    fc.limits.source_max_mv = 20000u;
    CHECK(pd_pe_source_broadcast_epr_caps(&fc.pe, 140000u) == FASTCHG_ERR_INVALID_ARG,
          "R13: EPR caps rejected when hardware limits (<140W / <28V) cannot sustain EPR");

    /* 14b. 140W EPR Source caps EPR AVS max_mv to 28V (highest EPR Fixed PDO), not 48V */
    fc.limits.source_max_mw = 240000u;
    fc.limits.source_max_mv = 48000u;
    fc.limits.source_max_ma = 5000u;
    CHECK(pd_pe_source_broadcast_epr_caps(&fc.pe, 140000u) == FASTCHG_OK && fc.pe.src_pdo_count == 9u,
          "R13: 140W EPR Source broadcasts 28V Fixed + EPR AVS (9 PDO slots)");
    pd_decode_pdo(9u, fc.pe.src_pdos[8], &info);
    CHECK(info.kind == FASTCHG_PDO_EPR_AVS && info.max_mv == 28000u,
          "R13: 140W EPR AVS max_mv capped to 28000mV matching highest EPR Fixed PDO");

    /* 14c. pd_pe_source_update_power_budget clamps SPR PPS max_mv to source_max_mv */
    fc.limits.source_max_mv = 20000u;
    fc.limits.source_max_mw = 65000u;
    CHECK(pd_pe_source_update_power_budget(&fc.pe, 65000u, true, false) == FASTCHG_OK,
          "R13: 65W SPR budget with 20V hardware limit updates PDOs");
    pd_decode_pdo(fc.pe.src_pdo_count, fc.pe.src_pdos[fc.pe.src_pdo_count - 1u], &info);
    CHECK(info.kind == FASTCHG_PDO_SPR_PPS && info.max_mv == 20000u,
          "R13: SPR PPS max_mv clamped to source_max_mv (20000mV, not 21000mV)");
}

/* ============================================================================
 * 15. Round 14 Regression (ATTACHED_SRC tPDDebounce first-sample timestamp latch)
 * ============================================================================ */
static void test_round14_regressions(void) {
    sim_env_t env;
    fastchg_ctx_t fc;

    sim_env_init(&env, &fc, TYPEC_PORT_SRC);
    fc.pe.typec.state = TYPEC_STATE_ATTACHED_SRC;
    fc.pe.typec.attached = true;
    fc.pe.typec.polarity = FASTCHG_CC1;
    fc.pe.typec.state_ts_ms = env.now_ms;
    env.cc1_state = 1u; /* CC_SRC_RD */
    env.cc2_state = 0u;
    /* Simulate 5000ms tickless sleep followed by a single CC-open glitch */
    env.now_ms += 5000u;
    env.cc1_state = 0u;
    pd_typec_tick(&fc.pe.typec, env.now_ms);
    CHECK(fc.pe.typec.attached == true && fc.pe.typec.detach_debouncing == true &&
          fc.pe.typec.state == TYPEC_STATE_ATTACHED_SRC,
          "R14: First CC-open sample after 5s tickless sleep latches tPDDebounce without instant detach");
    /* Glitch recovers at +10ms -> stays attached */
    env.now_ms += 10u;
    env.cc1_state = 1u;
    pd_typec_tick(&fc.pe.typec, env.now_ms);
    CHECK(fc.pe.typec.attached == true && fc.pe.typec.detach_debouncing == false,
          "R14: Transient CC glitch <15ms recovers cleanly without detaching");
    /* Sustained CC-open >= 15ms detaches cleanly */
    env.now_ms += 5000u;
    env.cc1_state = 0u;
    pd_typec_tick(&fc.pe.typec, env.now_ms);
    env.now_ms += PD_T_PD_DEBOUNCE_MS;
    pd_typec_tick(&fc.pe.typec, env.now_ms);
    CHECK(fc.pe.typec.attached == false && fc.pe.typec.state == TYPEC_STATE_UNATTACHED_SRC,
          "R14: Sustained CC-open >=15ms detaches cleanly after tickless sleep");
}

/* ============================================================================
 * 16. Round 15 Regression (PR_Swap tickless state_ts_ms refresh)
 * ============================================================================ */
static void test_round15_regressions(void) {
    sim_env_t env;
    fastchg_ctx_t fc;

    sim_env_init(&env, &fc, TYPEC_PORT_DRP);
    pd_pe_on_attach(&fc.pe, FASTCHG_ROLE_SOURCE, FASTCHG_CC1);
    fc.pe.typec.state = TYPEC_STATE_ATTACHED_SRC;
    fc.pe.typec.attached = true;
    fc.pe.typec.polarity = FASTCHG_CC1;
    fc.pe.typec.state_ts_ms = env.now_ms;
    env.cc1_state = 1u; /* CC_SRC_RD */
    env.vbus_mv = 5000u;
    /* Simulate >480ms tickless sleep before receiving PR_Swap */
    env.now_ms += 600u;
    {
        uint16_t hdr = pd_hdr_make(PD_CTRL_PR_SWAP, FASTCHG_DATA_UFP, 2u, FASTCHG_ROLE_SINK, 3u, 0u, false);
        uint8_t raw[2];
        pd_le16_write(raw, hdr);
        pd_prl_on_phy_rx(&fc.pe.prl, FASTCHG_SOP, raw, 2u);
    }
    CHECK(fc.pe.state == PE_PRS_SRC_OFF && fc.pe.typec.swap_in_progress == true &&
          fc.pe.typec.state_ts_ms == env.now_ms,
          "R15: PR_Swap after >480ms tickless sleep refreshes typec.state_ts_ms");
    /* Next tick must NOT expire swap_in_progress prematurely */
    env.now_ms += 10u;
    pd_typec_tick(&fc.pe.typec, env.now_ms);
    CHECK(fc.pe.typec.swap_in_progress == true && fc.pe.typec.attached == true,
          "R15: swap_in_progress remains active during PE_PRS_SRC_OFF bleed window");
}

/* ============================================================================
 * 17. STM32G0B1 Hardware Port Upgrades (UCPD2, Configurable SysClk, USB SOF, Async UART)
 * ============================================================================ */
static void test_g0b1_port_upgrades(void) {
    fastchg_g0b1_port_t port2;
    fastchg_ucpd_hal_t ucpd2_hal;
    fastchg_dpdm_hal_t dpdm_hal;
    fastchg_mux_ops_t mux_ops;
    fastchg_time_ops_t time_ops;
    uint8_t rx_buf[16];
    uint16_t rx_len = 0u;
    const uint8_t tx_sample[4] = { 0xAAu, 0x01u, 0x02u, 0x55u };

    memset(&port2, 0, sizeof(port2));
    memset(&g_fastchg_g0b1_mmio, 0, sizeof(g_fastchg_g0b1_mmio));

    /* 17a. Multi-instance UCPD2 binding (PD0/PD2, DMA1 Ch6/Ch7, DMAMUX 60/61, SYSCFG bit 10) */
    fastchg_g0b1_bind_ucpd_ex(&port2, 2u, 5u, 6u, NULL, NULL, &ucpd2_hal);
    CHECK(ucpd2_hal.init(ucpd2_hal.ctx) == FASTCHG_OK &&
          (G0B1_UCPD2->CFG1 & G0B1_UCPD_CFG1_UCPDEN) != 0u &&
          (G0B1_UCPD1->CFG1 & G0B1_UCPD_CFG1_UCPDEN) == 0u &&
          G0B1_DMAMUX1->CCR[5] == G0B1_DMAMUX_REQ_UCPD2_RX &&
          G0B1_DMAMUX1->CCR[6] == G0B1_DMAMUX_REQ_UCPD2_TX &&
          (G0B1_SYSCFG->CFGR1 & G0B1_SYSCFG_CFGR1_UCPD2_STROBE) != 0u,
          "Port: UCPD2 multi-instance init isolates UCPD2/DMA1_Ch6-7/DMAMUX 60-61 from UCPD1");

    /* 17b. Configurable sysclk_hz (48 MHz) derives exact BRR=417, TIM3 PSC=47, TIM2 PSC=47999 */
    fastchg_g0b1_set_sysclk(&port2, 48000000u);
    fastchg_g0b1_bind_dpdm(&port2, 3300u, &dpdm_hal, &mux_ops);
    fastchg_g0b1_bind_time(&port2, &time_ops);
    CHECK(G0B1_TIM2->PSC == 47999u, "Port: TIM2 1ms PSC derived from 48 MHz sysclk_hz");
    CHECK(dpdm_hal.set_mode(dpdm_hal.ctx, FASTCHG_DPDM_MODE_UFCS_UART) == FASTCHG_OK &&
          G0B1_USART3->BRR == 417u,
          "Port: USART3 115200 BRR (417) derived from 48 MHz sysclk_hz");
    CHECK(dpdm_hal.set_mode(dpdm_hal.ctx, FASTCHG_DPDM_MODE_PULSE_1WIRE) == FASTCHG_OK &&
          G0B1_TIM3->PSC == 47u,
          "Port: TIM3 1us PSC (47) derived from 48 MHz sysclk_hz");

    /* 17c. USB_DRD_FS hardware SOF detection */
    CHECK(dpdm_hal.usb_sof_detected(dpdm_hal.ctx) == false, "Port: USB SOF false when USB clock off");
    G0B1_RCC->APBENR1 |= (1u << 13);
    G0B1_USB->ISTR |= (1u << 9);
    CHECK(dpdm_hal.usb_sof_detected(dpdm_hal.ctx) == true, "Port: USB_DRD_FS SOF flag detected");

    /* 17d. Non-blocking async USART3 DMA+IDLE ISR path */
    port2.uart_async_mode = true;
    CHECK(dpdm_hal.set_mode(dpdm_hal.ctx, FASTCHG_DPDM_MODE_UFCS_UART) == FASTCHG_OK &&
          (G0B1_DMA1->CH[1].CCR & 1u) != 0u && (G0B1_USART3->CR1 & (1u << 4)) != 0u,
          "Port: Async UFCS UART mode immediately arms RX DMA + IDLEIE");
    CHECK(dpdm_hal.uart_tx(dpdm_hal.ctx, tx_sample, 4u) == FASTCHG_OK && port2.uart_tx_busy == true,
          "Port: Async USART3 TX arms DMA and returns immediately");
    G0B1_USART3->ISR = (1u << 6); /* TC */
    fastchg_g0b1_usart3_isr(&port2);
    CHECK(port2.uart_tx_busy == false, "Port: USART3 TC ISR clears uart_tx_busy and arms RX DMA");
    memcpy(port2.uart_rx_dma_buf, tx_sample, 4u);
    G0B1_DMA1->CH[1].CNDTR = (uint32_t)(sizeof(port2.uart_rx_dma_buf) - 4u);
    G0B1_USART3->ISR = (1u << 4); /* IDLE */
    fastchg_g0b1_usart3_isr(&port2);
    CHECK(dpdm_hal.uart_rx(dpdm_hal.ctx, rx_buf, sizeof(rx_buf), &rx_len) == FASTCHG_OK &&
          rx_len == 4u && memcmp(rx_buf, tx_sample, 4u) == 0 &&
          (G0B1_DMA1->CH[1].CCR & 1u) != 0u && (G0B1_USART3->CR1 & (1u << 4)) != 0u,
          "Port: Async USART3 IDLE ISR delivers latched RX frame and re-arms RX DMA + IDLEIE");
}

/* 18. PRL TX livelock guard: a PHY that reports BUSY forever must still retry-limit & time out */

static int g_busy_tx_calls = 0;
static int g_busy_timeout_evts = 0;

static fastchg_err_t busy_first_ok_tx(void *ctx, fastchg_sop_t sop, const uint8_t *buf, uint16_t len) {
    (void)ctx; (void)sop; (void)buf; (void)len;
    g_busy_tx_calls++;
    return (g_busy_tx_calls == 1) ? FASTCHG_OK : FASTCHG_ERR_BUSY;
}

static void busy_timeout_evt(void *owner, fastchg_err_t status, bool hard_reset) {
    (void)owner; (void)hard_reset;
    if (status == FASTCHG_ERR_TIMEOUT) { g_busy_timeout_evts++; }
}

static void test_prl_busy_livelock_guard(void) {
    pd_prl_t prl;
    fastchg_ucpd_hal_t ucpd;
    uint32_t t;
    uint8_t wraps;

    memset(&ucpd, 0, sizeof(ucpd));
    ucpd.tx_packet = busy_first_ok_tx;
    g_busy_tx_calls = 0;
    g_busy_timeout_evts = 0;

    pd_prl_init(&prl, &ucpd, NULL, NULL, busy_timeout_evt, NULL);
    pd_prl_set_roles(&prl, FASTCHG_ROLE_SOURCE, FASTCHG_DATA_DFP, PD_SPEC_REV_3_X);

    CHECK(pd_prl_send_ctrl(&prl, FASTCHG_SOP, PD_CTRL_ACCEPT) == FASTCHG_OK,
          "R16: first TX accepted and awaiting GoodCRC");
    CHECK(prl.tx_in_flight && prl.waiting_goodcrc, "R16: PRL tracks in-flight TX");

    /* PHY stays BUSY for 3 s of 1 ms ticks: must not livelock */
    for (t = 1u; t <= 3000u; ++t) {
        pd_prl_tick(&prl, t);
    }
    CHECK(g_busy_timeout_evts == 1, "R16: persistent PHY BUSY still converges to one TX timeout");
    CHECK(!prl.waiting_goodcrc && !prl.tx_in_flight, "R16: PRL clears in-flight/waiting state on timeout");
    CHECK(prl.tx_retry_cnt == prl.tx_max_retries, "R16: retry budget fully consumed, no runaway retries");
    CHECK(g_busy_tx_calls <= (int)(prl.tx_max_retries + 1u),
          "R16: bounded PHY retry attempts (no unbounded re-send storm)");

    /* Wrapped 32-bit timestamps must not resurrect the timed-out exchange */
    wraps = 0u;
    for (t = 0xFFFFFF00u; wraps == 0u; ++t) {
        pd_prl_tick(&prl, t);
        if (t == 0u) { wraps = 1u; }
    }
    CHECK(g_busy_timeout_evts == 1, "R16: TX timeout not re-fired across uint32_t wrap");
}

int main(void) {
    test_timestamp_wraparound();
    test_g0b1_mmio_and_isr();
    test_spec_conformance();
    test_vendor_wdt_and_dual_instance();
    test_extended_fuzz();
    test_round4_regressions();
    test_round5_regressions();
    test_round6_regressions();
    test_round7_regressions();
    test_round8_regressions();
    test_round9_regressions();
    test_round11_regressions();
    test_round12_regressions();
    test_round13_regressions();
    test_round14_regressions();
    test_round15_regressions();
    test_g0b1_port_upgrades();
    test_prl_busy_livelock_guard();

    printf("==============================================\n");
    printf("libfastchg-g0 Extended Coverage Suite: %d PASSED, %d FAILED\n", g_pass, g_fail);
    printf("==============================================\n");
    return (g_fail == 0) ? 0 : 1;
}
