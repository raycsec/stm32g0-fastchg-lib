#include <stdio.h>
#include <string.h>
#include "fastchg/fastchg.h"
#include "fastchg/api.h"
#include "sim_env.h"

static int g_pass = 0;
static int g_fail = 0;

#define CHECK(cond, msg) do { \
    if (cond) { g_pass++; } \
    else { g_fail++; printf("[FAIL] %s (line %d)\n", (msg), __LINE__); } \
} while (0)

/* Scenario 1: Dual-Slot Power Bank Hot-Unplug & Mid-Discharge 140W->50W Derating */
static void scenario_dual_slot_hot_unplug(void) {
    static sim_env_t env;
    static fastchg_ctx_t fc;
    uint8_t ref4 = 4u;

    sim_env_init(&env, &fc, TYPEC_PORT_DRP);
    fc.limits.source_max_mw = 240000u; fc.limits.source_max_mv = 48000u; fc.limits.source_max_ma = 5000u;
    env.vbus_mv = 400u;
    pd_pe_on_attach(&fc.pe, FASTCHG_ROLE_SOURCE, FASTCHG_CC1);
    CHECK(env.local_power_locked, "S1: Anti-loop lock active before vSafe5V");
    env.vbus_mv = 5000u;
    fastchg_poll(&fc, env.now_ms);
    CHECK(env.fet_on, "S1: VBUS FET enabled after vSafe5V");

    fc.pe.cable.flags = FASTCHG_CBL_VERIFIED | FASTCHG_CBL_EPR;
    fc.pe.cable.max_ma = 5000u; fc.pe.cable.max_mv = 50000u;
    fc.pe.flags |= PE_FLAG_EPR;
    CHECK(fastchg_source_set_power_budget(&fc, 140000u, 0x03u) == FASTCHG_OK &&
          fc.pe.ext.active_source_pdp_w == 140u, "S1: 140W EPR active with 2 battery slots");

    /* Hot-unplug Slot 1 mid-discharge: 140W -> 50W */
    env.bats[0].flags = FASTCHG_BAT_PRESENT | FASTCHG_BAT_DISCHARGING;
    env.bats[1].flags = 0u;
    CHECK(fastchg_source_set_power_budget(&fc, 50000u, 0x01u) == FASTCHG_OK &&
          (fc.pe.flags & PE_FLAG_EPR) == 0u && env.fet_on &&
          fc.pe.ext.active_source_pdp_w == 50u,
          "S1: Mid-discharge hot-unplug exits EPR cleanly without dropping VBUS");

    sim_peer_send_ext(&env, FASTCHG_SOP, PD_EXT_GET_BAT_STATUS, &ref4, 1u);
    CHECK(env.peer_last_rx_type == PD_DATA_BAT_STATUS, "S1: Remaining Slot 0 (Ref 4) reports live BSDO");

    pd_pe_on_detach(&fc.pe);
    env.now_ms += 200u; env.vbus_mv = 500u;
    fastchg_poll(&fc, env.now_ms);
    CHECK(!env.fet_on && !env.bleed_on && !env.local_power_locked && (fc.pe.flags & PE_FLAG_BLEED_OK) != 0u,
          "S1: Detach completes vSafe0V bleed <=275ms and unlocks local power");
}

/* Scenario 2: Legacy QC3+ Phone vs. PD Laptop on Same OTG Port (PD-Priority Mutex) */
static void scenario_qc_vs_pd_mutex(void) {
    static sim_env_t env;
    static fastchg_ctx_t fc;

    sim_env_init(&env, &fc, TYPEC_PORT_DRP);
    CHECK(dpdm_source_start(&fc.dpdm, FASTCHG_PROTO_QC3_PLUS) == FASTCHG_OK &&
          env.dut_dp_mv == 600 && env.dut_dm_mv == 600,
          "S2: DCP Source drives both D+=600mV and D-=600mV on entry");
    env.peer_dp_mv = 600u; env.peer_dm_mv = 0u;
    fastchg_poll(&fc, env.now_ms);
    env.now_ms += 1260u;
    fastchg_poll(&fc, env.now_ms);
    CHECK(env.dut_dp_mv == -1 && env.dut_dm_mv == 0 && fc.dpdm.state == DPDM_STATE_SRC_QC_READY,
          "S2: After 1.25s hold, D+ released Hi-Z and D- pulled to 0V");

    env.peer_dp_mv = 3300u; env.peer_dm_mv = 600u;
    fastchg_poll(&fc, env.now_ms);
    CHECK(fc.dpdm.current_mv == 9000u, "S2: QC 2.0 phone negotiates 9V");

    /* Now PD GoodCRC arrives on CC -> QC Source locked out immediately */
    fastchg_interlock_set(&fc.interlock, FASTCHG_LOCK_PD_ACTIVE);
    CHECK(dpdm_source_on_qc_pulse(&fc.dpdm, true, true) == FASTCHG_ERR_INTERLOCK,
          "S2: PD active rejects QC 3+ pulses");
    CHECK(dpdm_source_start(&fc.dpdm, FASTCHG_PROTO_QC2_0) == FASTCHG_ERR_INTERLOCK,
          "S2: PD active rejects new QC Source start");
    fastchg_poll(&fc, env.now_ms);
    CHECK(fc.dpdm.state == DPDM_STATE_IDLE, "S2: QC Source state machine torn down cleanly");
}

/* Scenario 3: Live Role Reversal Under Load (Sink 20V -> PR_Swap -> Source -> PR_Swap -> Sink) */
static void scenario_live_role_reversal(void) {
    static sim_env_t env;
    static fastchg_ctx_t fc;

    sim_env_init(&env, &fc, TYPEC_PORT_DRP);
    pd_pe_on_attach(&fc.pe, FASTCHG_ROLE_SINK, FASTCHG_CC1);
    sim_peer_send_src_caps_pd33_epr(&env, false);
    CHECK(fastchg_api_pd_request(&fc, 20000u, 3000u) == FASTCHG_OK && fc.pe.contract_mv == 20000u,
          "S3: Initial 20V/3A Sink contract established");

    CHECK(fastchg_api_pd_pr_swap(&fc) == FASTCHG_OK &&
          fc.pe.prl.prole == FASTCHG_ROLE_SOURCE && env.local_power_locked,
          "S3: PR_Swap Sink->Source locks local power and enters Source prebuild");
    env.vbus_mv = 5000u; fastchg_poll(&fc, env.now_ms);
    CHECK(env.fet_on, "S3: Source FET closed at vSafe5V");

    CHECK(fastchg_api_pd_pr_swap(&fc) == FASTCHG_OK && !env.fet_on && fc.pe.state == PE_PRS_SRC_OFF,
          "S3: PR_Swap Source->Sink opens FET and begins vSafe0V bleed");
    sim_env_advance_ms(&env, &fc, 20u);
    CHECK(fc.pe.prl.prole == FASTCHG_ROLE_SINK && !env.fet_on && !env.local_power_locked,
          "S3: PR_Swap Source->Sink completes vSafe0V bleed and restores external power priority");
}

/* Scenario 4: USB 2.0 Data Enumeration + CH442E Mux Interlock */
static void scenario_ch442e_usb_mux_interlock(void) {
    static sim_env_t env;
    static fastchg_ctx_t fc;

    sim_env_init(&env, &fc, TYPEC_PORT_SNK);
    env.usb_sof = true;
    CHECK(dpdm_sink_start_qc(&fc.dpdm) == FASTCHG_ERR_INTERLOCK,
          "S4: Active USB SOF blocks QC Sink handshake");
    CHECK(dpdm_sink_ufcs_handshake(&fc.dpdm) == FASTCHG_ERR_INTERLOCK,
          "S4: Active USB SOF blocks UFCS handshake");
    CHECK(fastchg_api_switch_mux_to_hub(&fc) == FASTCHG_OK && env.mux_ch == FASTCHG_MUX_CH1_USB_HUB,
          "S4: CH442E switches cleanly to USB Hub when DPDM idle");

    /* Reverse: UFCS active blocks Hub switch until ExitUFCS */
    sim_env_init(&env, &fc, TYPEC_PORT_SNK);
    CHECK(fastchg_api_ufcs_start(&fc) == FASTCHG_OK, "S4: UFCS handshake succeeds on CH0");
    CHECK(fastchg_api_switch_mux_to_hub(&fc) == FASTCHG_ERR_INTERLOCK,
          "S4: Active UFCS blocks CH442E switch to Hub");
    CHECK(fastchg_api_ufcs_exit(&fc) == FASTCHG_OK, "S4: ExitUFCS releases D+/D- bus");
    CHECK(fastchg_api_switch_mux_to_hub(&fc) == FASTCHG_OK && env.mux_ch == FASTCHG_MUX_CH1_USB_HUB,
          "S4: After ExitUFCS, CH442E switches cleanly to Hub");
}

/* Scenario 5: ISR AWD OVP Fault Injection -> Immediate Cutoff -> Recovery */
static void scenario_isr_awd_fault_and_recovery(void) {
    static sim_env_t env;
    static fastchg_ctx_t fc;

    sim_env_init(&env, &fc, TYPEC_PORT_DRP);
    pd_pe_on_attach(&fc.pe, FASTCHG_ROLE_SOURCE, FASTCHG_CC1);
    env.vbus_mv = 5000u; fastchg_poll(&fc, env.now_ms);
    CHECK(env.fet_on, "S5: Source FET initially ON");

    CHECK(fastchg_isr_push(&fc, FASTCHG_ISR_EV_AWD_FAULT, 26000u, 0u, env.now_ms),
          "S5: ADC AWD ISR pushes OVP fault into lock-free SPSC queue");
    CHECK(fastchg_next_wakeup_ms(&fc, env.now_ms) == 0u,
          "S5: Pending ISR fault forces 0ms immediate wakeup");
    fastchg_poll(&fc, env.now_ms);
    CHECK(!env.fet_on && fastchg_interlock_has(&fc.interlock, FASTCHG_LOCK_FAULT_OVP),
          "S5: fastchg_poll drains AWD fault, opens FET, latches OVP interlock");
    CHECK(fastchg_interlock_check_source_fet_enable(&fc.interlock, 400u, false) == FASTCHG_ERR_INTERLOCK,
          "S5: Fault latch blocks Source FET re-enable");
    CHECK(fastchg_api_set_fault_latch(&fc, false) == FASTCHG_OK &&
          fastchg_interlock_check_source_fet_enable(&fc.interlock, 400u, false) == FASTCHG_OK,
          "S5: Clearing fault latch restores safe operation");
}

/* Scenario 6: Boundary Conditions & 32-bit Tick Wrap-Around */
static void scenario_boundaries_and_tick_wraparound(void) {
    static sim_env_t env;
    static fastchg_ctx_t fc;
    fastchg_broadcast_cfg_t bcfg;
    fastchg_session_info_t info;
    fastchg_power_profile_t profs[4];
    uint8_t cnt = 0u;

    /* 6a. NULL / Zero / Out-of-range API boundary guards */
    CHECK(fastchg_init(NULL, NULL) == FASTCHG_ERR_INVALID_ARG, "S6: fastchg_init(NULL) safe");
    CHECK(fastchg_api_get_session_info(NULL, &info) == FASTCHG_ERR_INVALID_ARG, "S6: get_session_info(NULL) safe");
    CHECK(fastchg_api_get_peer_profiles(NULL, profs, 4u, &cnt) == FASTCHG_ERR_INVALID_ARG, "S6: get_peer_profiles(NULL) safe");
    CHECK(fastchg_source_set_power_budget(NULL, 50000u, 1u) == FASTCHG_ERR_NOT_READY, "S6: source_set_power_budget(NULL) safe");

    sim_env_init(&env, &fc, TYPEC_PORT_DRP);
    CHECK(fastchg_source_set_power_budget(&fc, 0u, 0u) == FASTCHG_ERR_INVALID_ARG, "S6: 0mW budget rejected");
    CHECK(fastchg_api_ufcs_start(&fc) == FASTCHG_OK, "S6: UFCS start for mv=0 guard");
    CHECK(dpdm_sink_ufcs_request(&fc.dpdm, 0u, 3000u) == FASTCHG_ERR_INVALID_ARG, "S6: UFCS mv=0 divide-by-zero guarded");
    CHECK(dpdm_sink_ufcs_request(&fc.dpdm, 20000u, 3000u) == FASTCHG_OK && fc.dpdm.current_ma <= 2000u,
          "S6: UFCS 2.0 unauthenticated 60W clamped to 40W ceiling (<=2000mA @ 20V)");
    (void)fastchg_api_ufcs_exit(&fc);

    /* Huge budget_mw overflow guard in fastchg_api_source_advertise */
    memset(&bcfg, 0, sizeof(bcfg));
    bcfg.budget_mw = 10000000u; /* > 4.29M would overflow 32-bit * 1000 without uint64_t */
    bcfg.enable_ufcs_src = true; bcfg.dpdm_adv = FASTCHG_PROTO_UFCS_2_0;
    CHECK(fastchg_api_source_advertise(&fc, &bcfg) == FASTCHG_OK, "S6: 64-bit safe UFCS Source current calc");

    /* 6b. 32-bit millisecond tick wrap-around (0xFFFFFFF0 -> 0x00000010) */
    sim_env_init(&env, &fc, TYPEC_PORT_DRP);
    env.now_ms = 0xFFFFFFF0u;
    pd_pe_on_attach(&fc.pe, FASTCHG_ROLE_SOURCE, FASTCHG_CC1);
    env.vbus_mv = 5000u; fastchg_poll(&fc, env.now_ms);
    pd_pe_on_detach(&fc.pe); /* bleed_start_ms = 0xFFFFFFF0 */
    env.now_ms = 0x00000050u; /* +96ms across 32-bit wrap (< 275ms) */
    env.vbus_mv = 400u;
    fastchg_poll(&fc, env.now_ms);
    CHECK((fc.pe.flags & PE_FLAG_BLEED_OK) != 0u && !env.bleed_on,
          "S6: 32-bit tick wrap-around computes 96ms <= 275ms bleed accurately");

    /* 6c. 3A unverified cable hard-clamps >3A and rejects >20V EPR */
    sim_env_init(&env, &fc, TYPEC_PORT_SNK);
    env.cable_is_5a_epr = false;
    pd_pe_on_attach(&fc.pe, FASTCHG_ROLE_SINK, FASTCHG_CC1);
    CHECK(fastchg_interlock_check_pd_voltage(&fc.interlock, 28000u, 5000u, &fc.pe.cable) == FASTCHG_ERR_INTERLOCK,
          "S6: Unverified cable blocks 28V EPR");
    CHECK(fastchg_interlock_check_pd_voltage(&fc.interlock, 20000u, 5000u, &fc.pe.cable) == FASTCHG_ERR_CABLE_LIMIT,
          "S6: Unverified cable blocks 5A (>3A)");

    /* 6d. QC 3.0/3+ upper & lower bounds clamping */
    sim_env_init(&env, &fc, TYPEC_PORT_DRP);
    (void)dpdm_source_start(&fc.dpdm, FASTCHG_PROTO_QC3_PLUS);
    fc.dpdm.current_mv = 20000u;
    CHECK(dpdm_source_on_qc_pulse(&fc.dpdm, true, false) == FASTCHG_OK && fc.dpdm.current_mv == 20000u,
          "S6: QC 3.0 upper bound clamped at 20000mV");
    fc.dpdm.current_mv = 3600u;
    CHECK(dpdm_source_on_qc_pulse(&fc.dpdm, false, false) == FASTCHG_OK && fc.dpdm.current_mv == 3600u,
          "S6: QC 3.0 lower bound clamped at 3600mV");
    fc.dpdm.current_mv = 3300u;
    CHECK(dpdm_source_on_qc_pulse(&fc.dpdm, false, true) == FASTCHG_OK && fc.dpdm.current_mv == 3300u,
          "S6: QC 3+ lower bound clamped at 3300mV");
}


/* Scenario 7: Multi-agent audit hardening regressions (security, interlocks, PD/Type-C/DPDM) */
static void scenario_audit_hardening_regressions(void) {
    static sim_env_t env;
    static fastchg_ctx_t fc;

    /* 7a. BC 1.2 DCP-only Source port MUST NOT escalate to QC 2.0/3.0 after 1.25s hold */
    sim_env_init(&env, &fc, TYPEC_PORT_DRP);
    CHECK(dpdm_source_start(&fc.dpdm, FASTCHG_PROTO_BC12_DCP) == FASTCHG_OK,
          "S7: BC1.2 DCP-only source start succeeds");
    env.peer_dp_mv = 600u; env.peer_dm_mv = 0u;
    fastchg_poll(&fc, env.now_ms);
    env.now_ms += 1500u;
    fastchg_poll(&fc, env.now_ms);
    CHECK(fc.dpdm.state == DPDM_STATE_SRC_BC12_DCP && fc.dpdm.active_proto == FASTCHG_PROTO_BC12_DCP,
          "S7: DCP-only port never escalates to QC after >1.25s hold");
    CHECK(dpdm_source_on_qc_pulse(&fc.dpdm, true, false) == FASTCHG_ERR_NO_SUPPORT,
          "S7: DCP-only port rejects QC 3.0 pulses");

    /* 7b. dpdm_sink_start_bc12 & dpdm_source_start blocked when USB Hub owns CH442E */
    sim_env_init(&env, &fc, TYPEC_PORT_DRP);
    CHECK(fastchg_switch_mux_to_hub(&fc) == FASTCHG_OK, "S7: Switch mux to USB Hub");
    CHECK(dpdm_sink_start_bc12(&fc.dpdm) == FASTCHG_ERR_INTERLOCK,
          "S7: BC1.2 sink detect blocked while USB Hub holds CH442E");
    CHECK(dpdm_source_start(&fc.dpdm, FASTCHG_PROTO_BC12_DCP) == FASTCHG_ERR_INTERLOCK,
          "S7: DPDM source start blocked while USB Hub holds CH442E");

    /* 7c. Xiaomi UVDM auth bypass rejected (forged VERIFY in IDLE/DISCOVER state) */
    sim_env_init(&env, &fc, TYPEC_PORT_SNK);
    {
        fastchg_vendor_keys_t keys;
        uint32_t forged_verify[2];
        memset(&keys, 0, sizeof(keys));
        keys.xiaomi_key_loaded = true;
        fastchg_set_vendor_keys(&fc, &keys);
        CHECK(fastchg_vendor_acquire(&fc, FASTCHG_ARENA_XIAOMI) == FASTCHG_OK,
              "S7: Acquire Xiaomi arena");
        forged_verify[0] = ((uint32_t)PD_SVID_XIAOMI << 16) | 0x03u;
        forged_verify[1] = 1u;
        vendor_xiaomi_on_uvdm_rx(&fc.vendor_arena.xiaomi, PD_SVID_XIAOMI, forged_verify, 2u);
        CHECK(!fc.vendor_arena.xiaomi.authenticated && fc.vendor_arena.xiaomi.state == XIAOMI_STATE_IDLE,
              "S7: Forged Xiaomi VERIFY in IDLE state rejected (no auth bypass)");
    }

    /* 7d. PR_Swap updates Type-C state (ATTACHED_SRC <-> ATTACHED_SNK) without false detach */
    sim_env_init(&env, &fc, TYPEC_PORT_DRP);
    env.cc1_state = 3u;
    pd_pe_on_attach(&fc.pe, FASTCHG_ROLE_SINK, FASTCHG_CC1);
    CHECK(fastchg_api_pd_pr_swap(&fc) == FASTCHG_OK && fc.pe.typec.state == TYPEC_STATE_ATTACHED_SRC,
          "S7: PR_Swap Sink->Source updates Type-C state to ATTACHED_SRC");
    env.cc1_state = 1u; env.vbus_mv = 5000u;
    env.now_ms += 50u;
    fastchg_poll(&fc, env.now_ms);
    CHECK(fc.pe.typec.attached && fc.pe.typec.state == TYPEC_STATE_ATTACHED_SRC,
          "S7: Source stays attached across pd_typec_tick after PR_Swap");

    /* 7e. FASTCHG_ISR_EV_PD_HARD_RESET clears PE contract & PD_ACTIVE lock */
    sim_env_init(&env, &fc, TYPEC_PORT_SNK);
    pd_pe_on_attach(&fc.pe, FASTCHG_ROLE_SINK, FASTCHG_CC1);
    fc.pe.flags |= (PE_FLAG_CONTRACT | PE_FLAG_EPR);
    fastchg_interlock_set(&fc.interlock, FASTCHG_LOCK_PD_ACTIVE);
    CHECK(fastchg_isr_push(&fc, FASTCHG_ISR_EV_PD_HARD_RESET, 0u, 0u, env.now_ms),
          "S7: Push ISR Hard Reset event");
    fastchg_poll(&fc, env.now_ms);
    CHECK((fc.pe.flags & (PE_FLAG_CONTRACT | PE_FLAG_EPR)) == 0u &&
          !fastchg_interlock_has(&fc.interlock, FASTCHG_LOCK_PD_ACTIVE),
          "S7: ISR Hard Reset clears PE contract/EPR and PD_ACTIVE lock");

    /* 7f. AFC rejected when sink_max_mv < 9000mV; Battery RDO rejected on non-Battery PDO */
    sim_env_init(&env, &fc, TYPEC_PORT_SNK);
    {
        fastchg_limits_t lim;
        fastchg_limits_default(&lim);
        lim.sink_max_mv = 5000u;
        (void)fastchg_set_limits(&fc, &lim);
        CHECK(dpdm_sink_afc_request(&fc.dpdm, 9000u) == FASTCHG_ERR_INVALID_ARG,
              "S7: AFC 9V rejected when sink_max_mv < 9000mV");
        fc.pe.peer_pdo_count = 1u;
        pd_decode_pdo(1u, pd_pdo_fixed(5000u, 3000u, 0u), &fc.pe.peer_pdos[0]);
        CHECK(fastchg_api_pd_request_battery_mw(&fc, 1u, 15000u, 15000u) == FASTCHG_ERR_INVALID_ARG,
              "S7: Battery RDO rejected when target PDO is Fixed");
    }
}

int main(void) {
    scenario_dual_slot_hot_unplug();
    scenario_qc_vs_pd_mutex();
    scenario_live_role_reversal();
    scenario_ch442e_usb_mux_interlock();
    scenario_isr_awd_fault_and_recovery();
    scenario_boundaries_and_tick_wraparound();
    scenario_audit_hardening_regressions();

    printf("==============================================\n");
    printf("libfastchg-g0 Scenario & Boundary Suite: %d PASSED, %d FAILED\n", g_pass, g_fail);
    printf("==============================================\n");
    return (g_fail == 0) ? 0 : 1;
}
