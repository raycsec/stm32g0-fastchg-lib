#include <stdio.h>
#include <string.h>
#include "sim_env.h"
#include "fastchg/api.h"
#include "fastchg_port_g0b1.h"
#include "stm32g0b1_regs.h"

static int g_pass = 0;
static int g_fail = 0;

#define CHECK(cond, msg) do { \
    if (cond) { g_pass++; } \
    else { g_fail++; printf("[FAIL] %s (line %d)\n", (msg), __LINE__); } \
} while (0)

static void test_typec_and_swaps(void) {
    static sim_env_t env;
    static fastchg_ctx_t fc;
    sim_env_init(&env, &fc, TYPEC_PORT_DRP);

    env.cc1_state = 3u; env.cc2_state = 0u;
    sim_env_advance_ms(&env, &fc, 130u);
    CHECK(fc.pe.typec.attached, "Type-C Sink attach debounced");
    CHECK(fc.pe.typec.polarity == FASTCHG_CC1, "Type-C CC1 polarity");
    CHECK(fc.pe.typec.rp_detected == FASTCHG_RP_3P0A, "Native Rp 3.0A detected");
    CHECK(pd_typec_rp_to_ma(fc.pe.typec.rp_detected) == 3000u, "Native Rp 3.0A = 3000 mA");
    CHECK(pd_pe_active_proto(&fc.pe) == FASTCHG_PROTO_TYPEC_3P0A, "Active proto native Rp 3.0A");

    env.cc1_state = 2u;
    sim_env_advance_ms(&env, &fc, 20u);
    CHECK(fc.pe.typec.rp_detected == FASTCHG_RP_1P5A, "Native Rp 1.5A updated");

    CHECK(pd_pe_request_dr_swap(&fc.pe) == FASTCHG_OK, "DR_Swap accepted");
    CHECK(fc.pe.prl.drole == FASTCHG_DATA_DFP, "Data role swapped to DFP");
    CHECK(pd_pe_request_vconn_swap(&fc.pe) == FASTCHG_OK, "VCONN_Swap accepted");
    CHECK((fc.pe.flags & PE_FLAG_VCONN) != 0u && env.vconn_on, "VCONN enabled after swap");
    CHECK(pd_pe_trigger_frs(&fc.pe) == FASTCHG_OK, "FRS triggered");
    CHECK(env.frs_sent && fc.pe.prl.prole == FASTCHG_ROLE_SOURCE, "FRS swapped to Source");
}

static void test_emarker_and_clamping(void) {
    static sim_env_t env;
    static fastchg_ctx_t fc;
    sim_env_init(&env, &fc, TYPEC_PORT_SNK);
    pd_pe_on_attach(&fc.pe, FASTCHG_ROLE_SINK, FASTCHG_CC1);
    sim_peer_send_src_caps_pd33_epr(&env, true);

    CHECK(pd_pe_request_power(&fc.pe, 20000u, 5000u) == FASTCHG_OK, "Unverified 20V request");
    CHECK(fc.pe.contract_ma == 3000u, "Unverified cable clamped to 3000 mA");
    CHECK(pd_pe_enter_epr(&fc.pe) == FASTCHG_ERR_CABLE_LIMIT, "Unverified cable blocks EPR");

    env.cable_is_5a_epr = true;
    env.cable_is_active = true;
    CHECK(pd_pe_probe_emarker(&fc.pe, FASTCHG_SOP_PRIME) == FASTCHG_OK, "SOP' Discover Identity");
    CHECK((fc.pe.cable.flags & FASTCHG_CBL_VERIFIED) != 0u &&
          fc.pe.cable.max_ma == 5000u && fc.pe.cable.max_mv == 50000u, "E-Marker 5A/50V decoded");
    CHECK((fc.pe.cable.flags & (FASTCHG_CBL_ACTIVE | FASTCHG_CBL_RETIMER | FASTCHG_CBL_EPR)) ==
          (FASTCHG_CBL_ACTIVE | FASTCHG_CBL_RETIMER | FASTCHG_CBL_EPR), "Active Retimer EPR cable decoded");

    CHECK(pd_ext_req_revision(&fc.pe.prl, FASTCHG_SOP_PRIME) == FASTCHG_OK, "SOP' Get_Revision");
    CHECK(fc.pe.cable.revision_rmdo == pd_rmdo_make(3u, 2u, 1u, 1u), "SOP' RMDO decoded");
    CHECK(pd_ext_req_manuf_info(&fc.pe.prl, FASTCHG_SOP_PRIME, 0u, 0u) == FASTCHG_OK, "SOP' MIDB");
    CHECK(strcmp(fc.pe.cable.manufacturer, "EPR240W-CBL") == 0, "SOP' cable manufacturer");

    CHECK(pd_pe_request_power(&fc.pe, 20000u, 5000u) == FASTCHG_OK && fc.pe.contract_ma == 5000u,
          "Verified 5A contract granted");
}

static void test_pd_full_gen_dynamic_avs_pps(void) {
    static sim_env_t env;
    static fastchg_ctx_t fc;
    sim_env_init(&env, &fc, TYPEC_PORT_SNK);
    pd_pe_on_attach(&fc.pe, FASTCHG_ROLE_SINK, FASTCHG_CC1);
    env.cable_is_5a_epr = true;
    (void)pd_pe_probe_emarker(&fc.pe, FASTCHG_SOP_PRIME);
    sim_peer_send_src_caps_pd33_epr(&env, true);

    /* Interrogation */
    CHECK(pd_pe_interrogate_peer(&fc.pe) == FASTCHG_OK, "Start peer interrogation");
    sim_env_advance_ms(&env, &fc, 60u);
    CHECK(fc.pe.ext.peer_info.pd_rev_major == 3u && fc.pe.ext.peer_info.pd_rev_minor == 3u, "RMDO PD 3.3");
    CHECK(fc.pe.ext.peer_info.vid == 0x2B01u && fc.pe.ext.peer_info.max_pdp_w == 240u, "SCEDB");
    CHECK(fc.pe.ext.peer_info.reported_pdp_w == 140u, "SIDO");
    CHECK(fc.pe.ext.peer_info.temp_deci_c == 420, "SDB temp");
    CHECK(strcmp(fc.pe.ext.peer_info.manufacturer, "GaN-PD33-240") == 0, "MIDB");
    CHECK(fc.pe.ext.peer_info.country_count == 1u, "CCDB");
    CHECK(pd_ext_req_country_info(&fc.pe.prl, fc.pe.ext.peer_info.country_codes[0]) == FASTCHG_OK &&
          fc.pe.ext.peer_info.country_info_len == 2u, "CIDB");
    CHECK(pd_ext_req_pps_status(&fc.pe.prl) == FASTCHG_OK && fc.pe.ext.peer_info.pps_out_ma == 3000u, "PPSSDB");

    /* PPS SFC 2.0 + Non-blocking smooth dynamic ramp (9.0V -> 10.6V in 400mV steps every 20ms) */
    CHECK(pd_pe_request_power(&fc.pe, 9000u, 4800u) == FASTCHG_OK, "Initial PPS 9.0V");
    CHECK(fastchg_dynamic_adjust(&fc, 10600u, 4800u, 400u, 20u) == FASTCHG_OK, "Start non-blocking PPS ramp");
    sim_env_advance_ms(&env, &fc, 25u);
    CHECK(fc.pe.contract_mv == 9400u, "PPS ramp step 1 (9.4V)");
    sim_env_advance_ms(&env, &fc, 80u);
    CHECK(fc.pe.contract_mv == 10600u && !fc.pe.dyn_ramp.active, "PPS ramp reached 10.6V smoothly");
    CHECK(pd_pe_active_proto(&fc.pe) == FASTCHG_PROTO_SAMSUNG_SFC2, "SFC 2.0 active");

    /* PPS 6s heartbeat */
    env.pps_hb_rx_count = 0u;
    sim_env_advance_ms(&env, &fc, 6100u);
    CHECK(env.pps_hb_rx_count >= 1u, "PPS 6s keep-alive transmitted");

    /* EPR Entry + EPR AVS non-blocking dynamic ramp (28V -> 36V in 2V steps) + 300ms KeepAlive */
    CHECK(pd_pe_enter_epr(&fc.pe) == FASTCHG_OK && (fc.pe.flags & PE_FLAG_EPR) != 0u, "EPR entered");
    CHECK(pd_pe_request_power(&fc.pe, 28000u, 5000u) == FASTCHG_OK, "EPR 28V/5A");
    CHECK(fastchg_dynamic_adjust(&fc, 36000u, 5000u, 2000u, 20u) == FASTCHG_OK, "Start EPR AVS ramp");
    sim_env_advance_ms(&env, &fc, 100u);
    CHECK(fc.pe.contract_mv == 36000u && !fc.pe.dyn_ramp.active, "EPR AVS dynamic ramp reached 36V");
    env.epr_ka_rx_count = 0u;
    sim_env_advance_ms(&env, &fc, 650u);
    CHECK(env.epr_ka_rx_count >= 2u, "EPR 300ms KeepAlive active");
}

static void test_pd_source_dynamic_broadcast_and_bleed(void) {
    static sim_env_t env;
    static fastchg_ctx_t fc;
    sim_env_init(&env, &fc, TYPEC_PORT_SRC);

    env.vbus_mv = 5000u;
    pd_pe_on_attach(&fc.pe, FASTCHG_ROLE_SOURCE, FASTCHG_CC1);
    sim_env_advance_ms(&env, &fc, 20u);
    CHECK(env.fet_on && fc.pe.state == PE_SRC_WAIT_REQ, "Source pre-build 5V & initial broadcast");

    /* Peer Sink requests 15V/3A */
    {
        uint32_t rdo = pd_rdo_fixed(4u, 3000u, 3000u, false);
        sim_peer_send_data(&env, FASTCHG_SOP, PD_DATA_REQUEST, &rdo, 1u);
        sim_env_advance_ms(&env, &fc, 20u);
        CHECK(fc.pe.state == PE_SRC_READY && fc.pe.contract_mv == 15000u, "Source 15V PS_RDY");
    }

    /* Dynamic Source_Capabilities Re-Advertisement (DPS budget drop 65W -> 30W with PPS + SPR AVS) */
    {
        uint32_t prev_adv = fc.pe.src_re_adv_count;
        CHECK(pd_pe_source_update_power_budget(&fc.pe, 30000u, true, true) == FASTCHG_OK,
              "Dynamic DPS Source budget 30W re-broadcast");
        CHECK(fc.pe.src_re_adv_count == prev_adv + 1u, "Source_Capabilities dynamically re-broadcast");
        CHECK(fc.pe.ext.active_source_pdp_w == 30u && fc.pe.ext.local_shared_capacity, "SIDO PDP updated to 30W");
        CHECK(fc.pe.src_pdo_count == 5u, "20V PDO pruned at 30W budget (5/9/15V + PPS + SPR AVS kept)");
    }

    /* Detach -> FET open + <=275ms bleed */
    pd_pe_on_detach(&fc.pe);
    sim_env_advance_ms(&env, &fc, 50u);
    CHECK(!env.fet_on && (fc.pe.flags & PE_FLAG_BLEED_OK) != 0u && env.vbus_mv <= 800u,
          "Source detach FET open + <=275ms vSafe0V bleed");
}

static void test_bidirectional_ext_messages(void) {
    static sim_env_t env;
    static fastchg_ctx_t fc;
    uint8_t big_vdedb[260];
    uint16_t i;

    sim_env_init(&env, &fc, TYPEC_PORT_SRC);
    pd_pe_on_attach(&fc.pe, FASTCHG_ROLE_SOURCE, FASTCHG_CC1);

    sim_peer_send_ctrl(&env, FASTCHG_SOP, PD_CTRL_GET_SRC_CAP_EXT);
    CHECK(env.peer_last_ext_len == 25u, "Responder SCEDB");
    sim_peer_send_ctrl(&env, FASTCHG_SOP, PD_CTRL_GET_SNK_CAP_EXT);
    CHECK(env.peer_last_ext_len == 24u, "Responder SKEDB");
    sim_peer_send_ctrl(&env, FASTCHG_SOP, PD_CTRL_GET_STATUS);
    CHECK(env.peer_last_ext_len == 7u, "Responder SDB");
    {
        uint8_t ref0 = 0u;
        sim_peer_send_ext(&env, FASTCHG_SOP, PD_EXT_GET_BAT_CAP, &ref0, 1u);
        CHECK(env.peer_last_ext_len == 9u, "Responder BCDB");
        sim_peer_send_ext(&env, FASTCHG_SOP, PD_EXT_GET_BAT_STATUS, &ref0, 1u);
        CHECK(env.peer_last_rx_type == PD_DATA_BAT_STATUS, "Responder BSDO");
    }
    {
        uint8_t mreq[2] = { 1u, 0u };
        sim_peer_send_ext(&env, FASTCHG_SOP, PD_EXT_GET_MANUF_INFO, mreq, 2u);
        CHECK(env.peer_last_ext_len >= 12u, "Responder per-battery MIDB");
    }
    sim_peer_send_ctrl(&env, FASTCHG_SOP, PD_CTRL_GET_PPS_STATUS);
    CHECK(env.peer_last_ext_len == 4u, "Responder PPSSDB");
    sim_peer_send_ctrl(&env, FASTCHG_SOP, PD_CTRL_GET_COUNTRY_CODES);
    CHECK(env.peer_last_ext_len == 4u, "Responder CCDB");
    {
        uint32_t ccdo = ((uint32_t)'C' << 24) | ((uint32_t)'N' << 16);
        sim_peer_send_data(&env, FASTCHG_SOP, PD_DATA_GET_COUNTRY_INFO, &ccdo, 1u);
        CHECK(env.peer_last_ext_len == 6u, "Responder CIDB");
    }
    sim_peer_send_ctrl(&env, FASTCHG_SOP, PD_CTRL_GET_SRC_INFO);
    CHECK(env.peer_last_rx_type == PD_DATA_SRC_INFO, "Responder SIDO");
    sim_peer_send_ctrl(&env, FASTCHG_SOP, PD_CTRL_GET_REVISION);
    CHECK(env.peer_last_rx_type == PD_DATA_REVISION, "Responder RMDO");
    CHECK(pd_ext_send_alert(&fc.pe.ext, &fc.pe.prl, PD_ADO_BAT_STATUS_CHANGE, 0x01u, 0u) == FASTCHG_OK, "ADO push");

    for (i = 0; i < 256u; ++i) { big_vdedb[i] = (uint8_t)(i ^ 0x3Cu); }
    CHECK(pd_ext_send_vdedb(&fc.pe.prl, 0x04830002u, big_vdedb, 256u) == FASTCHG_OK, "260B Chunked VDEDB TX");
    CHECK(env.peer_last_ext_len == 260u && memcmp(&env.peer_last_ext_buf[4], big_vdedb, 256u) == 0, "260B VDEDB TX exact");
    {
        uint8_t rx_vdedb[260];
        pd_le32_write(rx_vdedb, 0x04830000u);
        memcpy(&rx_vdedb[4], big_vdedb, 256u);
        sim_peer_send_ext(&env, FASTCHG_SOP, PD_EXT_VDEDB, rx_vdedb, 260u);
        CHECK(fc.pe.ext.last_vdedb_len == 256u && fc.pe.ext.last_vdedb_ptr != NULL &&
              memcmp(fc.pe.ext.last_vdedb_ptr, big_vdedb, 256u) == 0, "260B VDEDB RX zero-copy shared buf");
    }
}

static void test_interlock_matrix(void) {
    static sim_env_t env;
    static fastchg_ctx_t fc;
    sim_env_init(&env, &fc, TYPEC_PORT_SNK);

    /* 1. CH442E USB Hub Ch1 active -> blocks QC / UFCS / Vendor D+/D- */
    CHECK(fastchg_switch_mux_to_hub(&fc) == FASTCHG_OK && env.mux_ch == FASTCHG_MUX_CH1_USB_HUB, "Switch CH442E to Hub Ch1");
    CHECK(dpdm_sink_start_qc(&fc.dpdm) == FASTCHG_ERR_INTERLOCK, "Interlock: Hub Ch1 blocks QC");
    CHECK(dpdm_sink_ufcs_handshake(&fc.dpdm) == FASTCHG_ERR_INTERLOCK, "Interlock: Hub Ch1 blocks UFCS");
    CHECK(fastchg_vendor_acquire(&fc, FASTCHG_ARENA_VOOC) == FASTCHG_ERR_INTERLOCK, "Interlock: Hub Ch1 blocks VOOC");

    /* 2. Switch back to Ch0 -> start QC -> blocks UFCS & blocks switching Mux to Hub & blocks PD boost */
    env.mux_ch = FASTCHG_MUX_CH0_MCU;
    fastchg_interlock_clear(&fc.interlock, FASTCHG_LOCK_USB_HUB);
    CHECK(dpdm_sink_start_qc(&fc.dpdm) == FASTCHG_OK, "QC acquires D+/D- lock");
    CHECK(dpdm_sink_ufcs_handshake(&fc.dpdm) == FASTCHG_ERR_INTERLOCK, "Interlock: QC blocks concurrent UFCS");
    CHECK(fastchg_switch_mux_to_hub(&fc) == FASTCHG_ERR_INTERLOCK, "Interlock: Active QC blocks Mux->Hub switch");
    pd_pe_on_attach(&fc.pe, FASTCHG_ROLE_SINK, FASTCHG_CC1);
    sim_peer_send_src_caps_pd33_epr(&env, false);
    CHECK(pd_pe_request_power(&fc.pe, 9000u, 2000u) == FASTCHG_ERR_INTERLOCK, "Interlock: Active QC blocks PD 9V boost");

    /* 3. Release D+/D- -> establish PD contract -> PD blocks D+/D- fast-charge & MTK PE+ */
    dpdm_reset(&fc.dpdm);
    CHECK(pd_pe_request_power(&fc.pe, 9000u, 2000u) == FASTCHG_OK, "PD 9V succeeds after D+/D- release");
    CHECK(dpdm_sink_start_qc(&fc.dpdm) == FASTCHG_ERR_INTERLOCK, "Interlock: Active PD blocks QC");
    CHECK(dpdm_sink_mtk_pe_request(&fc.dpdm, 9000u, false) == FASTCHG_ERR_INTERLOCK, "Interlock: Active PD blocks MTK PE+");

    /* 4. OVP/OTP hardware fault latch blocks all voltage boosts */
    fastchg_interlock_set(&fc.interlock, FASTCHG_LOCK_FAULT_OVP);
    CHECK(pd_pe_request_power(&fc.pe, 15000u, 2000u) == FASTCHG_ERR_INTERLOCK, "Interlock: OVP fault blocks PD boost");
    CHECK(fc.interlock.violation_count >= 7u, "Interlock violation telemetry counted");
}

static void test_dpdm_nonblocking_and_ufcs_broadcast(void) {
    static sim_env_t env;
    static fastchg_ctx_t fc;
    sim_env_init(&env, &fc, TYPEC_PORT_SNK);

    /* Non-blocking MTK PE+ 1.1 & 2.0 pulse sequencer */
    env.load_pulse_count = 0u;
    CHECK(dpdm_sink_mtk_pe_request(&fc.dpdm, 9000u, false) == FASTCHG_OK, "Start non-blocking MTK PE+ 1.1");
    CHECK(fc.dpdm.state == DPDM_STATE_MTK_PE_PULSING && env.load_pulse_count == 0u, "MTK PE+ returns immediately (non-blocking)");
    sim_env_advance_ms(&env, &fc, 4000u);
    CHECK(fc.dpdm.state == DPDM_STATE_MTK_PE_ACTIVE && env.load_pulse_count == 12u, "MTK PE+ 1.1 emitted 12 pulses in tick");

    dpdm_reset(&fc.dpdm);
    env.load_pulse_count = 0u;
    CHECK(dpdm_sink_mtk_pe_request(&fc.dpdm, 12000u, true) == FASTCHG_OK, "Start non-blocking MTK PE+ 2.0");
    sim_env_advance_ms(&env, &fc, 1000u);
    CHECK(fc.dpdm.state == DPDM_STATE_MTK_PE_ACTIVE && env.load_pulse_count == 5u, "MTK PE+ 2.0 emitted 5-bit code in tick");

    /* UFCS 2.0 Sink + Source dynamic PowerChange push */
    dpdm_reset(&fc.dpdm);
    env.ufcs_ver = UFCS_VER_2_0;
    CHECK(dpdm_sink_ufcs_handshake(&fc.dpdm) == FASTCHG_OK && fc.dpdm.ov.ufcs.cap_count == 2u, "UFCS 2.0 handshake");
    CHECK(dpdm_sink_ufcs_request(&fc.dpdm, 10000u, 5000u) == FASTCHG_OK && fc.dpdm.current_ma == 4000u, "UFCS 2.0 40W cap");
    CHECK(dpdm_source_start(&fc.dpdm, FASTCHG_PROTO_UFCS_2_0) == FASTCHG_OK, "UFCS 2.0 Source start");
    CHECK(dpdm_source_ufcs_push_power_change(&fc.dpdm, 9000u, 3000u) == FASTCHG_OK && fc.dpdm.current_mv == 9000u,
          "UFCS 2.0 Source dynamic PowerChange pushed");
}

static void test_vendor_overlay_arena(void) {
    static sim_env_t env;
    static fastchg_ctx_t fc;
    static const uint8_t synth_key[16] = {
        0x01,0x23,0x45,0x67,0x89,0xAB,0xCD,0xEF,0x10,0x32,0x54,0x76,0x98,0xBA,0xDC,0xFE
    };
    fastchg_vendor_keys_t keys;

    sim_env_init(&env, &fc, TYPEC_PORT_SNK);
    memcpy(env.mock_vendor_key, synth_key, 16u);

    /* Verify Overlay Arena RAM optimization: arena size == max(4 vendors), NOT sum(4 vendors) */
    CHECK(sizeof(fastchg_vendor_arena_t) <= 48u, "Vendor Overlay Arena <= 48B (shared union)");
    CHECK(sizeof(fastchg_ctx_t) <= 1920u, "Full fastchg_ctx_t <= 1920B (incl. 16-entry SPSC ISR queue)");

    /* Acquire Xiaomi -> unconfigured key returns KEY_NOT_SET */
    CHECK(fastchg_vendor_acquire(&fc, FASTCHG_ARENA_XIAOMI) == FASTCHG_OK, "Acquire Xiaomi overlay");
    CHECK(vendor_xiaomi_start(&fc.vendor_arena.xiaomi, env.now_ms) == FASTCHG_ERR_KEY_NOT_SET, "Xiaomi unconfigured key guard");
    /* Cannot acquire VOOC while Xiaomi holds arena */
    CHECK(fastchg_vendor_acquire(&fc, FASTCHG_ARENA_VOOC) == FASTCHG_ERR_INTERLOCK, "Arena interlock blocks concurrent vendor");

    /* Load synthetic keys -> Xiaomi end-to-end */
    fastchg_vendor_keys_init_placeholder(&keys);
    memcpy(keys.xiaomi_key, synth_key, 16u); keys.xiaomi_key_loaded = true;
    memcpy(keys.vooc_key, synth_key, 16u); keys.vooc_key_loaded = true;
    memcpy(keys.vivo_key, synth_key, 16u); keys.vivo_key_loaded = true;
    memcpy(keys.huawei_scp_key, synth_key, 16u); keys.huawei_scp_key_loaded = true;
    fastchg_set_vendor_keys(&fc, &keys);

    CHECK(vendor_xiaomi_start(&fc.vendor_arena.xiaomi, env.now_ms) == FASTCHG_OK &&
          fc.vendor_arena.xiaomi.authenticated, "Xiaomi 120W VDM authenticated");
    CHECK(vendor_xiaomi_request_vi(&fc.vendor_arena.xiaomi, 20000u, 6000u) == FASTCHG_OK, "Xiaomi 20V/6A set");
    fastchg_vendor_release(&fc);

    /* Acquire VOOC on SAME shared arena memory */
    CHECK(fastchg_vendor_acquire(&fc, FASTCHG_ARENA_VOOC) == FASTCHG_OK, "Acquire VOOC on shared arena");
    CHECK(vendor_vooc_handshake(&fc.vendor_arena.vooc, env.now_ms) == FASTCHG_OK &&
          fc.vendor_arena.vooc.is_supervooc, "SuperVOOC authenticated");
    fastchg_vendor_release(&fc);

    /* Acquire vivo on SAME shared arena */
    env.vendor_mode_vivo = true;
    CHECK(fastchg_vendor_acquire(&fc, FASTCHG_ARENA_VIVO) == FASTCHG_OK, "Acquire vivo on shared arena");
    CHECK(vendor_vivo_handshake(&fc.vendor_arena.vivo, env.now_ms) == FASTCHG_OK &&
          fc.vendor_arena.vivo.authenticated, "vivo FlashCharge authenticated");
    fastchg_vendor_release(&fc);
    env.vendor_mode_vivo = false;

    /* Acquire Huawei SCP on SAME shared arena */
    env.vendor_mode_scp = true;
    CHECK(fastchg_vendor_acquire(&fc, FASTCHG_ARENA_SCP) == FASTCHG_OK, "Acquire SCP on shared arena");
    CHECK(vendor_scp_handshake(&fc.vendor_arena.scp, env.now_ms) == FASTCHG_OK &&
          fc.vendor_arena.scp.authenticated, "Huawei HV-SCP authenticated");
    fastchg_vendor_release(&fc);
    env.vendor_mode_scp = false;
}

static void test_crc_and_fault_injection(void) {
    static sim_env_t env;
    static fastchg_ctx_t fc;
    static fastchg_g0b1_port_t g0;
    fastchg_ucpd_hal_t uhal;
    static const uint8_t vec[9] = { '1','2','3','4','5','6','7','8','9' };
    uint8_t bad_chunk[10];

    CHECK(fastchg_crc8_ufcs(vec, 9u) == fastchg_crc8_sw(0x29u, 0x00u, vec, 9u), "UFCS CRC-8");
    CHECK(fastchg_crc16_ccitt(vec, 9u) == 0x29B1u, "CRC-16/CCITT");
    CHECK(fastchg_crc32_pd(vec, 9u) == 0xCBF43926u, "USB-PD CRC-32");

    sim_env_init(&env, &fc, TYPEC_PORT_SNK);
    pd_pe_on_attach(&fc.pe, FASTCHG_ROLE_SINK, FASTCHG_CC1);

    pd_le16_write(&bad_chunk[0], pd_hdr_make(PD_EXT_VDEDB, 1u, PD_SPEC_REV_3_X, 1u, 1u, 2u, 1u));
    pd_le16_write(&bad_chunk[2], pd_exthdr_make(1u, 3u, 0u, 100u));
    pd_prl_on_phy_rx(&fc.pe.prl, FASTCHG_SOP, bad_chunk, 10u);
    CHECK(fc.pe.prl.chunk_state == PRL_CHUNK_IDLE && fc.pe.prl.stat_rx_err >= 1u, "Malformed chunk rejected");

    env.drop_goodcrc = true;
    (void)pd_prl_send_ctrl(&fc.pe.prl, FASTCHG_SOP, PD_CTRL_GET_STATUS);
    sim_env_advance_ms(&env, &fc, 20u);
    CHECK(!fc.pe.prl.tx_in_flight && fc.pe.prl.stat_tx_retry == 2u, "GoodCRC timeout retried 2x");
    env.drop_goodcrc = false;

    pd_prl_on_phy_hard_reset(&fc.pe.prl);
    CHECK((fc.pe.flags & PE_FLAG_CONTRACT) == 0u && fc.pe.contract_mv == 5000u, "Hard Reset recovered to 5V");

    memset(&g_fastchg_g0b1_mmio, 0, sizeof(g_fastchg_g0b1_mmio));
    memset(&g0, 0, sizeof(g0));
    fastchg_g0b1_bind_ucpd(&g0, &fc.pe.prl, &fc.pe.typec, &uhal);
    CHECK(uhal.init(uhal.ctx) == FASTCHG_OK, "STM32G0B1 UCPD1 init");
    G0B1_UCPD1->SR = G0B1_UCPD_SR_TXUND;
    fastchg_g0b1_ucpd1_isr(&g0);
    CHECK((G0B1_UCPD1->ICR & G0B1_UCPD_SR_TXUND) != 0u, "ES0548 §2.17.1 TXUND ISR recovery");
}

static void test_publish_regressions(void) {
    static sim_env_t env;
    static fastchg_ctx_t fc;
    static const char long_manuf[23] = "ABCDEFGHIJKLMNOPQRSTUV";
    fastchg_cfg_ops_t cfg_copy;
    const fastchg_cfg_ops_t *cfg_orig;
    uint8_t unchunked_long[32];
    uint8_t mreq[2] = { 0u, 0u };
    uint32_t i;

    sim_env_init(&env, &fc, TYPEC_PORT_SRC);
    pd_pe_on_attach(&fc.pe, FASTCHG_ROLE_SOURCE, FASTCHG_CC1);

    /* NULL must be rejected before any dereference. */
    CHECK(pd_prl_send_ctrl(NULL, FASTCHG_SOP, PD_CTRL_GET_STATUS) == FASTCHG_ERR_INVALID_ARG,
          "pd_prl_send_ctrl rejects NULL PRL");
    CHECK(pd_prl_send_data(NULL, FASTCHG_SOP, PD_DATA_SRC_CAP, NULL, 1u) == FASTCHG_ERR_INVALID_ARG,
          "pd_prl_send_data rejects NULL PRL");
    CHECK(pd_pe_source_broadcast_epr_caps(NULL, 100000u) == FASTCHG_ERR_INVALID_ARG,
          "pd_pe_source_broadcast_epr_caps rejects NULL PE");

    /* Zero-length extended message must transmit a defined zero-filled header. */
    env.peer_last_ext_len = 0xFFFFu;
    CHECK(pd_prl_send_ext(&fc.pe.prl, FASTCHG_SOP, PD_EXT_VDEDB, NULL, 0u) == FASTCHG_OK,
          "zero-length extended message accepted");
    CHECK(env.peer_last_ext_len == 0u, "zero-length extended message has empty payload");

    /* An unchunked extended message cannot exceed the single-chunk payload budget. */
    {
        uint16_t err_before = fc.pe.prl.stat_rx_err;
        memset(unchunked_long, 0, sizeof(unchunked_long));
        pd_le16_write(&unchunked_long[0],
                      pd_hdr_make(PD_EXT_VDEDB, 1u, PD_SPEC_REV_3_X, 1u, 3u, 7u, 1u));
        pd_le16_write(&unchunked_long[2], pd_exthdr_make(0u, 0u, 0u, 27u));
        pd_prl_on_phy_rx(&fc.pe.prl, FASTCHG_SOP, unchunked_long, sizeof(unchunked_long));
        CHECK(fc.pe.prl.stat_rx_err > err_before && fc.pe.prl.chunk_state == PRL_CHUNK_IDLE,
              "oversized unchunked extended message rejected");
    }

    /* Exactly 22 non-NUL bytes must be copied without reading past the string. */
    cfg_orig = fc.pe.ext.cfg;
    cfg_copy = *cfg_orig;
    cfg_copy.manufacturer_str = long_manuf;
    fc.pe.ext.cfg = &cfg_copy;
    sim_peer_send_ext(&env, FASTCHG_SOP, PD_EXT_GET_MANUF_INFO, mreq, 2u);
    CHECK(env.peer_last_ext_len == 26u, "manufacturer info length clamps at 22 bytes");
    for (i = 0u; i < 22u; ++i) {
        CHECK(env.peer_last_ext_buf[4u + i] == (uint8_t)long_manuf[i],
              "manufacturer info payload byte preserved");
    }
    fc.pe.ext.cfg = cfg_orig;
}

static void test_scanner_scp_mask_regression(void) {
    static sim_env_t env;
    static fastchg_ctx_t fc;
    static const uint8_t synth_key[16] = {
        0x01,0x23,0x45,0x67,0x89,0xAB,0xCD,0xEF,0x10,0x32,0x54,0x76,0x98,0xBA,0xDC,0xFE
    };
    fastchg_vendor_keys_t keys;
    fastchg_charger_report_t report;
    uint32_t i;
    bool found_scp_bit = false;

    sim_env_init(&env, &fc, TYPEC_PORT_SNK);
    fastchg_vendor_keys_init_placeholder(&keys);
    memcpy(keys.huawei_scp_key, synth_key, sizeof(synth_key));
    keys.huawei_scp_key_loaded = true;
    fastchg_set_vendor_keys(&fc, &keys);
    memcpy(env.mock_vendor_key, synth_key, sizeof(synth_key));
    env.vendor_mode_scp = true;
    CHECK(fastchg_vendor_acquire(&fc, FASTCHG_ARENA_SCP) == FASTCHG_OK, "SCP owner acquired");
    CHECK(vendor_scp_handshake(&fc.vendor_arena.scp, env.now_ms) == FASTCHG_OK &&
          fc.vendor_arena.scp.authenticated, "SCP authenticated for scanner");

    memset(&report, 0, sizeof(report));
    CHECK(fastchg_scan_charger(&fc, &report) == FASTCHG_OK, "scanner runs with authenticated SCP");
    CHECK((report.proto_mask & FASTCHG_PROTO_BIT(FASTCHG_PROTO_HUAWEI_SCP)) != 0u,
          "SCP bit 32 is retained in 64-bit proto_mask");
    CHECK(report.best_proto != (uint8_t)FASTCHG_PROTO_HUAWEI_SCP ||
          (report.proto_mask & FASTCHG_PROTO_BIT(FASTCHG_PROTO_HUAWEI_SCP)) != 0u,
          "SCP result and mask stay consistent");
    for (i = 0u; i < 64u; ++i) {
        if ((report.proto_mask & ((uint64_t)1u << i)) != 0u) {
            CHECK(i <= (uint32_t)FASTCHG_PROTO_HUAWEI_SCP, "no protocol bit above enum range");
            if (i == (uint32_t)FASTCHG_PROTO_HUAWEI_SCP) { found_scp_bit = true; }
        }
    }
    CHECK(found_scp_bit, "SCP bit present without undefined 32-bit shift");
    fastchg_vendor_release(&fc);
    env.vendor_mode_scp = false;
}


static void test_full_feature_parity_and_limits(void) {
    static sim_env_t env;
    static fastchg_ctx_t fc;
    static const uint8_t synth_key[16] = {
        0x01,0x23,0x45,0x67,0x89,0xAB,0xCD,0xEF,0x10,0x32,0x54,0x76,0x98,0xBA,0xDC,0xFE
    };
    fastchg_limits_t lim;
    fastchg_vendor_keys_t keys;

    sim_env_init(&env, &fc, TYPEC_PORT_DRP);
    memcpy(env.mock_vendor_key, synth_key, 16u);

    /* 1. Global Voltage/Current/Power Limits enforcement on PD Sink */
    fastchg_limits_default(&lim);
    lim.sink_max_mv = 12000u;
    lim.sink_max_ma = 2500u;
    lim.sink_max_mw = 25000u;
    lim.source_max_mv = 48000u;
    lim.source_max_ma = 5000u;
    lim.source_max_mw = 240000u;
    CHECK(fastchg_set_limits(&fc, &lim) == FASTCHG_OK, "Set global V/I/W limits");

    pd_pe_on_attach(&fc.pe, FASTCHG_ROLE_SINK, FASTCHG_CC1);
    sim_peer_send_src_caps_pd33_epr(&env, true);
    /* Request 20V/5A -> must clamp to <=12V, <=25W (e.g. 12V/2.08A or 9V/2.5A) */
    CHECK(pd_pe_request_power(&fc.pe, 20000u, 5000u) == FASTCHG_OK, "Clamped PD request");
    CHECK(fc.pe.contract_mv <= 12000u && fc.pe.contract_ma <= 2500u, "Global limits clamped PD V/I");
    CHECK(((uint32_t)fc.pe.contract_mv * fc.pe.contract_ma) / 1000u <= 25500u, "Global limits clamped PD power");

    /* 2. PD Enter_USB, Data_Reset, GotoMin, Sink PDOs */
    {
        uint32_t spdos[2] = { pd_pdo_fixed(5000u, 3000u, 0u), pd_pdo_fixed(9000u, 2000u, 0u) };
        CHECK(pd_pe_sink_set_pdos(&fc.pe, spdos, 2u) == FASTCHG_OK, "Custom Sink PDOs set");
    }
    CHECK(pd_pe_send_enter_usb(&fc.pe, 0x20000000u) == FASTCHG_OK && fc.pe.last_enter_usb_eudo == 0x20000000u,
          "Enter_USB (USB4) sent");
    CHECK(pd_pe_send_data_reset(&fc.pe) == FASTCHG_OK, "Data_Reset sent");
    sim_peer_send_ctrl(&env, FASTCHG_SOP, PD_CTRL_GOTOMIN);
    CHECK(fc.pe.contract_ma == 500u, "GotoMin reduced current to 500mA");

    /* 3. Source EPR 240W Broadcast (EPR_Mode Enter -> 11 PDO EPR_Source_Capabilities) */
    pd_pe_on_detach(&fc.pe);
    env.vbus_mv = 5000u;
    pd_pe_on_attach(&fc.pe, FASTCHG_ROLE_SOURCE, FASTCHG_CC1);
    sim_env_advance_ms(&env, &fc, 20u);
    {
        uint32_t epr_enter = ((uint32_t)PD_EPRM_ACTION_ENTER << 24) | ((uint32_t)240u << 16);
        sim_peer_send_data(&env, FASTCHG_SOP, PD_DATA_EPR_MODE, &epr_enter, 1u);
        CHECK((fc.pe.flags & PE_FLAG_EPR) != 0u && fc.pe.src_pdo_count == 11u, "Source EPR 240W 11-PDO broadcast");
    }

    /* 4. QC 3.0 / 3+ Source Continuous Mode Pulse Responder + source_max_mv limit */
    pd_pe_on_detach(&fc.pe);
    lim.source_max_mv = 12000u;
    (void)fastchg_set_limits(&fc, &lim);
    CHECK(dpdm_source_start(&fc.dpdm, FASTCHG_PROTO_QC3_0) == FASTCHG_OK, "Source QC3 start");
    CHECK(dpdm_source_on_qc_pulse(&fc.dpdm, true, false) == FASTCHG_OK && fc.dpdm.current_mv == 5200u,
          "Source QC3 +200mV pulse");
    CHECK(dpdm_source_on_qc_pulse(&fc.dpdm, true, true) == FASTCHG_OK && fc.dpdm.current_mv == 5220u,
          "Source QC3+ +20mV pulse");

    /* 5. UFCS >40W Runtime-Key Authentication + Unified Dynamic Adjust + Clean Exit */
    dpdm_reset(&fc.dpdm);
    lim.sink_max_mv = 20000u; lim.sink_max_ma = 5000u; lim.sink_max_mw = 100000u;
    (void)fastchg_set_limits(&fc, &lim);
    fastchg_vendor_keys_init_placeholder(&keys);
    memcpy(keys.ufcs_key, synth_key, 16u); keys.ufcs_key_loaded = true;
    memcpy(keys.xiaomi_key, synth_key, 16u); keys.xiaomi_key_loaded = true;
    fastchg_set_vendor_keys(&fc, &keys);

    env.ufcs_ver = UFCS_VER_2_0;
    CHECK(dpdm_sink_ufcs_handshake(&fc.dpdm) == FASTCHG_OK, "UFCS handshake for auth");
    CHECK(dpdm_sink_ufcs_authenticate(&fc.dpdm) == FASTCHG_OK && fc.dpdm.ov.ufcs.authenticated,
          "UFCS >40W runtime-key auth succeeded");
    CHECK(fastchg_dynamic_adjust(&fc, 11000u, 4000u, 0u, 0u) == FASTCHG_OK && fc.dpdm.current_mv == 11000u,
          "Unified dynamic_adjust on UFCS (44W unlocked)");
    CHECK(dpdm_sink_ufcs_exit(&fc.dpdm) == FASTCHG_OK && fc.dpdm.state == DPDM_STATE_IDLE,
          "UFCS clean ExitUFCS");

    /* 6. Unified fastchg_dynamic_adjust on Vendor Protocol (Xiaomi VDM) clamped by limits */
    lim.sink_max_mv = 15000u; lim.sink_max_ma = 4000u;
    (void)fastchg_set_limits(&fc, &lim);
    CHECK(fastchg_vendor_acquire(&fc, FASTCHG_ARENA_XIAOMI) == FASTCHG_OK, "Acquire Xiaomi");
    CHECK(vendor_xiaomi_start(&fc.vendor_arena.xiaomi, env.now_ms) == FASTCHG_OK, "Xiaomi auth");
    CHECK(fastchg_dynamic_adjust(&fc, 20000u, 6000u, 0u, 0u) == FASTCHG_OK &&
          env.xiaomi_set_mv == 15000u && env.xiaomi_set_ma == 4000u,
          "Unified dynamic_adjust on Xiaomi clamped by global limits (15V/4A)");
    fastchg_vendor_release(&fc);
}


typedef struct {
    uint32_t tx_cnt;
    uint32_t rx_cnt;
    uint8_t last_tx_type;
    uint8_t last_rx_type;
} obs_log_t;

static void test_wire_obs_cb(void *u, const fastchg_wire_msg_t *m) {
    obs_log_t *log = (obs_log_t *)u;
    if (m->dir == FASTCHG_DIR_TX) { log->tx_cnt++; log->last_tx_type = m->msg_type; }
    else { log->rx_cnt++; log->last_rx_type = m->msg_type; }
}

static void test_upper_api_and_wire_observer(void) {
    static sim_env_t env;
    static fastchg_ctx_t fc;
    static const uint8_t synth_key[16] = {
        0x01,0x23,0x45,0x67,0x89,0xAB,0xCD,0xEF,0x10,0x32,0x54,0x76,0x98,0xBA,0xDC,0xFE
    };
    obs_log_t log = { 0u, 0u, 0u, 0u };
    fastchg_observer_t obs = { test_wire_obs_cb, &log };
    fastchg_session_info_t info;
    fastchg_txrx_stats_t stats;
    fastchg_vendor_keys_t keys;

    sim_env_init(&env, &fc, TYPEC_PORT_DRP);
    memcpy(env.mock_vendor_key, synth_key, 16u);
    fastchg_api_set_observer(&fc, &obs);

    /* PD session + wire TX/RX capture + Battery PDO RDO + Ping + BIST */
    pd_pe_on_attach(&fc.pe, FASTCHG_ROLE_SINK, FASTCHG_CC1);
    {
        uint32_t pdos[3];
        pdos[0] = pd_pdo_fixed(5000u, 3000u, 0u);
        pdos[1] = pd_pdo_battery(5000u, 15000u, 30000u);
        pdos[2] = pd_pdo_variable(5000u, 20000u, 3000u);
        sim_peer_send_data(&env, FASTCHG_SOP, PD_DATA_SRC_CAP, pdos, 3u);
    }
    CHECK(fastchg_api_pd_request_battery_mw(&fc, 2u, 20000u, 25000u) == FASTCHG_OK, "Upper API Battery PDO RDO");
    CHECK(fastchg_api_pd_ping(&fc) == FASTCHG_OK, "Upper API PD Ping");
    CHECK(fastchg_api_pd_bist_carrier(&fc, true) == FASTCHG_OK && env.bist_active, "Upper API BIST Carrier");
    CHECK(fastchg_api_pd_bist_carrier(&fc, false) == FASTCHG_OK && !env.bist_active, "Upper API BIST Carrier off");

    CHECK(fastchg_api_get_session_info(&fc, &info) == FASTCHG_OK, "Upper API get_session_info");
    CHECK(info.attached && info.explicit_contract && info.active_pdo_pos == 2u && info.last_rdo_sent != 0u,
          "Session snapshot carries active contract & RDO");
    CHECK(fastchg_api_get_txrx_stats(&fc, &stats) == FASTCHG_OK, "Upper API get_txrx_stats");
    CHECK(log.tx_cnt >= 3u && log.rx_cnt >= 3u && stats.last_tx_len >= 2u && stats.last_rx_len >= 2u,
          "Wire observer captured all TX/RX frames & stats");

    /* Unified upper-layer vendor start/set/stop */
    fastchg_vendor_keys_init_placeholder(&keys);
    memcpy(keys.xiaomi_key, synth_key, 16u); keys.xiaomi_key_loaded = true;
    fastchg_set_vendor_keys(&fc, &keys);
    CHECK(fastchg_api_vendor_start(&fc, FASTCHG_PROTO_XIAOMI_VDM) == FASTCHG_OK, "Upper API vendor_start Xiaomi");
    CHECK(fastchg_api_vendor_set_vi(&fc, 11000u, 5000u) == FASTCHG_OK, "Upper API vendor_set_vi");
    CHECK(fastchg_api_get_session_info(&fc, &info) == FASTCHG_OK &&
          info.active_proto == FASTCHG_PROTO_XIAOMI_VDM && info.contract_mv == 11000u,
          "Session snapshot reflects active vendor protocol & requested VI");
    fastchg_api_vendor_stop(&fc);
    CHECK(fastchg_api_get_session_info(&fc, &info) == FASTCHG_OK && info.active_arena_owner == FASTCHG_ARENA_NONE,
          "Upper API vendor_stop released Overlay Arena");
}


typedef struct {
    bool started;
    uint32_t mv;
    uint32_t ma;
    uint32_t ticks;
} mock_plugin_state_t;

static fastchg_err_t mock_pl_start(void *pctx, fastchg_ctx_t *fc, uint32_t now_ms) {
    mock_plugin_state_t *s = (mock_plugin_state_t *)pctx;
    (void)fc; (void)now_ms;
    s->started = true;
    return FASTCHG_OK;
}
static fastchg_err_t mock_pl_set_vi(void *pctx, fastchg_ctx_t *fc, uint32_t mv, uint32_t ma) {
    mock_plugin_state_t *s = (mock_plugin_state_t *)pctx;
    (void)fc;
    s->mv = mv; s->ma = ma;
    return FASTCHG_OK;
}
static void mock_pl_tick(void *pctx, fastchg_ctx_t *fc, uint32_t now_ms) {
    mock_plugin_state_t *s = (mock_plugin_state_t *)pctx;
    (void)fc; (void)now_ms;
    if (s->started) { s->ticks++; }
}
static void mock_pl_stop(void *pctx, fastchg_ctx_t *fc) {
    mock_plugin_state_t *s = (mock_plugin_state_t *)pctx;
    (void)fc;
    s->started = false;
}

static void test_unified_profiles_broadcast_and_plugins(void) {
    static sim_env_t env;
    static fastchg_ctx_t fc;
    obs_log_t log = { 0u, 0u, 0u, 0u };
    fastchg_observer_t obs = { test_wire_obs_cb, &log };
    fastchg_power_profile_t profs[16];
    uint8_t cnt = 0u;
    fastchg_txrx_stats_t stats;
    fastchg_broadcast_cfg_t bcfg;
    mock_plugin_state_t pl_st = { false, 0u, 0u, 0u };
    fastchg_plugin_t pl = {
        "custom-proto", FASTCHG_PROTO_VIVO_FC,
        mock_pl_start, mock_pl_set_vi, mock_pl_tick, mock_pl_stop, &pl_st
    };

    /* 1. Unified Peer Profile Query (Fixed + PPS + SPR AVS + EPR AVS) & Unified Request */
    sim_env_init(&env, &fc, TYPEC_PORT_DRP);
    fastchg_api_set_observer(&fc, &obs);
    pd_pe_on_attach(&fc.pe, FASTCHG_ROLE_SINK, FASTCHG_CC1);
    {
        uint32_t pdos[5];
        pdos[0] = pd_pdo_fixed(5000u, 3000u, 0u);
        pdos[1] = pd_pdo_fixed(9000u, 3000u, 0u);
        pdos[2] = pd_pdo_fixed(20000u, 5000u, 0u);
        pdos[3] = pd_pdo_spr_pps(3300u, 21000u, 5000u, false);
        pdos[4] = pd_pdo_spr_avs(3000u, 5000u);
        sim_peer_send_data(&env, FASTCHG_SOP, PD_DATA_SRC_CAP, pdos, 5u);
    }
    CHECK(fastchg_api_get_peer_profiles(&fc, profs, 16u, &cnt) == FASTCHG_OK && cnt == 5u,
          "Unified peer profile query returns all 5 PD rails");
    CHECK(profs[0].kind == FASTCHG_PROF_FIXED && profs[0].max_mv == 5000u &&
          profs[3].kind == FASTCHG_PROF_PPS && profs[3].step_mv == 20u &&
          profs[4].kind == FASTCHG_PROF_SPR_AVS && profs[4].step_mv == 100u,
          "Unified profiles decode Fixed/PPS/SPR-AVS metadata accurately");
    CHECK(fastchg_api_request_profile(&fc, &profs[2], 20000u, 4000u) == FASTCHG_OK &&
          fc.pe.contract_mv == 20000u,
          "Unified request_profile negotiates Fixed 20V rail");
    CHECK(fastchg_api_request_profile(&fc, &profs[3], 11000u, 4500u) == FASTCHG_OK &&
          fc.pe.contract_mv == 11000u && (fc.pe.flags & PE_FLAG_PPS) != 0u,
          "Unified request_profile negotiates PPS 11V/4.5A");

    /* 2. Unified Source Broadcast (Explicit Fixed Rails + EPR 240W + UFCS Source + DPDM Legacy) */
    sim_env_init(&env, &fc, TYPEC_PORT_DRP);
    fastchg_api_set_observer(&fc, &obs);
    pd_pe_on_attach(&fc.pe, FASTCHG_ROLE_SOURCE, FASTCHG_CC1);
    memset(&bcfg, 0, sizeof(bcfg));
    bcfg.budget_mw = 240000u;
    bcfg.fixed_count = 3u;
    bcfg.fixed_mv[0] = 5000u;  bcfg.fixed_ma[0] = 3000u;
    bcfg.fixed_mv[1] = 15000u; bcfg.fixed_ma[1] = 3000u;
    bcfg.fixed_mv[2] = 20000u; bcfg.fixed_ma[2] = 5000u;
    bcfg.enable_pps = true;
    bcfg.enable_spr_avs = true;
    bcfg.enable_epr = true;
    bcfg.enable_ufcs_src = true;
    bcfg.dpdm_adv = FASTCHG_PROTO_UFCS_2_0;
    CHECK(fastchg_api_source_advertise(&fc, &bcfg) == FASTCHG_OK,
          "Unified source_advertise broadcasts PD SPR+EPR+UFCS+DPDM");
    CHECK(fastchg_api_get_local_profiles(&fc, profs, 16u, &cnt) == FASTCHG_OK && cnt >= 5u,
          "Unified get_local_profiles reflects advertised SPR+PPS+AVS+EPR rails");
    CHECK(fastchg_api_get_txrx_stats(&fc, &stats) == FASTCHG_OK &&
          stats.dpdm_tx_cnt >= 1u && stats.src_re_adv_count >= 1u,
          "TX/RX stats record both PD re-advertisement and DPDM/UFCS TX");

    /* 3. Custom Extensible Protocol Plugin Registration & Lifecycle */
    CHECK(fastchg_api_register_plugin(&fc, &pl) == FASTCHG_OK, "Register custom protocol plugin");
    CHECK(fastchg_api_plugin_start(&fc) == FASTCHG_OK && pl_st.started, "Start custom plugin");
    CHECK(fastchg_api_dynamic_adjust(&fc, 12000u, 3500u, 0u, 0u) == FASTCHG_OK &&
          pl_st.mv == 12000u && pl_st.ma == 3500u,
          "fastchg_dynamic_adjust routes to registered custom plugin");
    fastchg_tick(&fc);
    fastchg_tick(&fc);
    CHECK(pl_st.ticks == 2u, "fastchg_tick drives registered custom plugin");
    fastchg_api_plugin_stop(&fc);
    CHECK(!pl_st.started && fc.ext_plugin == NULL, "Stop custom plugin detaches cleanly");
}


static void test_nonblocking_and_antibackfeed(void) {
    static sim_env_t env;
    static fastchg_ctx_t fc;
    uint32_t t0;

    sim_env_init(&env, &fc, TYPEC_PORT_DRP);

    /* Anti-backfeed vSafe0V & Sink/Source mutual exclusion interlock */
    CHECK(fastchg_interlock_check_source_fet_enable(&fc.interlock, 5000u, false) == FASTCHG_ERR_INTERLOCK,
          "Anti-backfeed blocks Source FET when port VBUS > 800mV (vSafe0V not met)");
    CHECK(fastchg_interlock_check_source_fet_enable(&fc.interlock, 400u, true) == FASTCHG_ERR_INTERLOCK,
          "Sink/Source mutual exclusion blocks Source FET while Sink path active");
    fastchg_interlock_set(&fc.interlock, FASTCHG_LOCK_FAULT_OVP);
    CHECK(fastchg_interlock_check_source_fet_enable(&fc.interlock, 200u, false) == FASTCHG_ERR_INTERLOCK,
          "Fault latch blocks Source FET enable");
    fastchg_interlock_clear(&fc.interlock, FASTCHG_LOCK_FAULT_OVP);
    CHECK(fastchg_interlock_check_source_fet_enable(&fc.interlock, 400u, false) == FASTCHG_OK,
          "Source FET permitted when port VBUS <= 800mV and Sink path inactive");

    /* Non-blocking fastchg_poll() proof: 0ms elapsed inside poll() across active state machines */
    pd_pe_on_attach(&fc.pe, FASTCHG_ROLE_SOURCE, FASTCHG_CC1);
    t0 = env.now_ms;
    fastchg_poll(&fc, t0);
    CHECK(env.now_ms == t0, "fastchg_poll() returns immediately without sleeping (Source prebuild)");
    pd_pe_on_detach(&fc.pe);
    t0 = env.now_ms;
    fastchg_poll(&fc, t0);
    CHECK(env.now_ms == t0, "fastchg_poll() returns immediately without sleeping (vSafe0V bleed)");
}


static void test_lowpower_wakeup_and_spsc_isr(void) {
    static sim_env_t env;
    static fastchg_ctx_t fc;
    uint32_t i;

    sim_env_init(&env, &fc, TYPEC_PORT_DRP);

    /* 1. Idle/detached returns FASTCHG_WAIT_FOREVER for STM32G0B1 STOP mode */
    CHECK(fastchg_next_wakeup_ms(&fc, env.now_ms) == FASTCHG_WAIT_FOREVER,
          "fastchg_next_wakeup_ms returns FASTCHG_WAIT_FOREVER when idle/detached");

    /* 2. Active Source bleed returns bounded remaining ms <= 275ms */
    pd_pe_on_attach(&fc.pe, FASTCHG_ROLE_SOURCE, FASTCHG_CC1);
    CHECK(fastchg_next_wakeup_ms(&fc, env.now_ms) <= 5u,
          "fastchg_next_wakeup_ms returns <= 5ms during Source prebuild");
    pd_pe_on_detach(&fc.pe);
    CHECK(fastchg_next_wakeup_ms(&fc, env.now_ms) <= PD_T_SAFE0V_MS,
          "fastchg_next_wakeup_ms returns <= 275ms during vSafe0V bleed");

    /* 3. Lock-free SPSC ISR ring stress: capacity-1 fill, overflow backpressure, wrap-around & AWD fault */
    for (i = 0u; i < (FASTCHG_ISR_QUEUE_SIZE - 1u); ++i) {
        CHECK(fastchg_isr_push(&fc, FASTCHG_ISR_EV_CC_CHANGE, (uint16_t)i, 0u, env.now_ms),
              "SPSC ISR push succeeds until capacity-1");
    }
    CHECK(!fastchg_isr_push(&fc, FASTCHG_ISR_EV_CC_CHANGE, 99u, 0u, env.now_ms) &&
          fc.isr_q.overflow_cnt == 1u,
          "SPSC ISR push rejects full queue and increments overflow_cnt");
    CHECK(fastchg_next_wakeup_ms(&fc, env.now_ms) == 0u,
          "Pending ISR event forces immediate 0ms wakeup");
    fastchg_poll(&fc, env.now_ms);
    CHECK(fc.isr_q.head == fc.isr_q.tail, "fastchg_poll drains entire SPSC ISR queue");

    /* Wrap-around stress + AWD fault latch */
    for (i = 0u; i < 64u; ++i) {
        (void)fastchg_isr_push(&fc, FASTCHG_ISR_EV_PD_TX_DONE, (uint16_t)i, 0u, env.now_ms);
        fastchg_poll(&fc, env.now_ms);
    }
    CHECK(fc.isr_q.head == fc.isr_q.tail && fc.isr_q.overflow_cnt == 1u,
          "SPSC ring handles 64 wrap-around cycles cleanly");

    CHECK(fastchg_isr_push(&fc, FASTCHG_ISR_EV_AWD_FAULT, 25000u, 0u, env.now_ms),
          "Push AWD overvoltage fault event from ISR");
    fastchg_poll(&fc, env.now_ms);
    CHECK(fastchg_interlock_has(&fc.interlock, FASTCHG_LOCK_FAULT_OVP),
          "AWD fault event from SPSC queue latches FASTCHG_LOCK_FAULT_OVP");
}

int main(void) {
    test_typec_and_swaps();
    test_emarker_and_clamping();
    test_pd_full_gen_dynamic_avs_pps();
    test_pd_source_dynamic_broadcast_and_bleed();
    test_bidirectional_ext_messages();
    test_interlock_matrix();
    test_dpdm_nonblocking_and_ufcs_broadcast();
    test_vendor_overlay_arena();
    test_crc_and_fault_injection();
    test_full_feature_parity_and_limits();
    test_upper_api_and_wire_observer();
    test_unified_profiles_broadcast_and_plugins();
    test_nonblocking_and_antibackfeed();
    test_lowpower_wakeup_and_spsc_isr();
    test_publish_regressions();
    test_scanner_scp_mask_regression();

    printf("==============================================\n");
    printf("libfastchg-g0 Verification Suite: %d PASSED, %d FAILED\n", g_pass, g_fail);
    printf("sizeof(fastchg_ctx_t) = %zu B (vendor_arena = %zu B, dpdm_ov = %zu B)\n",
           sizeof(fastchg_ctx_t), sizeof(fastchg_vendor_arena_t), sizeof(dpdm_proto_overlay_t));
    printf("==============================================\n");
    return (g_fail == 0) ? 0 : 1;
}
