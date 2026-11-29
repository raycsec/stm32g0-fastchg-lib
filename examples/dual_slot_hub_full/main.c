#include <stdio.h>
#include <string.h>
#include "fastchg/fastchg.h"
#include "fastchg/api.h"
#include "fastchg_port_g0b1.h"

typedef struct {
    uint32_t vbus_mv;
    int32_t  ibus_ma;
    int16_t  temp_deci_c;
    bool     vbus_fet_on;
    bool     vbus_bleed_on;
    fastchg_mux_channel_t mux_ch;
    fastchg_battery_info_t slots[2];
} hub_hw_t;

static fastchg_err_t hub_set_vbus(void *c, uint32_t mv, uint32_t ma, uint16_t slew) {
    hub_hw_t *h = (hub_hw_t *)c; (void)slew; h->vbus_mv = mv; h->ibus_ma = (int32_t)ma; return FASTCHG_OK;
}
static fastchg_err_t hub_set_fet(void *c, bool en) { ((hub_hw_t *)c)->vbus_fet_on = en; return FASTCHG_OK; }
static fastchg_err_t hub_set_vconn(void *c, fastchg_cc_pin_t p, bool en) { (void)c; (void)p; (void)en; return FASTCHG_OK; }
static fastchg_err_t hub_set_bleed(void *c, bool en) {
    hub_hw_t *h = (hub_hw_t *)c; h->vbus_bleed_on = en; if (en) { h->vbus_mv = 400u; } return FASTCHG_OK;
}
static fastchg_err_t hub_pulse_load(void *c, uint32_t ma, uint16_t ms) { (void)c; (void)ma; (void)ms; return FASTCHG_OK; }
static fastchg_err_t hub_read_telem(void *c, uint32_t *mv, int32_t *ma, int16_t *dc) {
    const hub_hw_t *h = (const hub_hw_t *)c;
    if (mv) { *mv = h->vbus_mv; } if (ma) { *ma = h->ibus_ma; } if (dc) { *dc = h->temp_deci_c; }
    return FASTCHG_OK;
}
static uint8_t hub_bat_count(void *c) { (void)c; return 2u; }
static fastchg_err_t hub_bat_info(void *c, uint8_t slot, fastchg_battery_info_t *out) {
    const hub_hw_t *h = (const hub_hw_t *)c;
    if (slot >= 2u || !out) { return FASTCHG_ERR_INVALID_ARG; }
    *out = h->slots[slot];
    return FASTCHG_OK;
}
static fastchg_err_t hub_vdedb_get(void *c, uint32_t hdr, uint8_t *buf, uint16_t max_len, uint16_t *out_len) {
    const hub_hw_t *h = (const hub_hw_t *)c;
    (void)hdr;
    if (max_len < 16u) { return FASTCHG_ERR_OVERFLOW; }
    memset(buf, 0, 16u);
    buf[0] = (uint8_t)(h->slots[0].voltage_mv >> 8); buf[1] = (uint8_t)h->slots[0].voltage_mv;
    buf[2] = (uint8_t)(h->slots[1].voltage_mv >> 8); buf[3] = (uint8_t)h->slots[1].voltage_mv;
    *out_len = 16u;
    return FASTCHG_OK;
}
static fastchg_err_t hub_mux_set(void *c, fastchg_mux_channel_t ch) { ((hub_hw_t *)c)->mux_ch = ch; return FASTCHG_OK; }
static fastchg_mux_channel_t hub_mux_get(void *c) { return ((const hub_hw_t *)c)->mux_ch; }

int main(void) {
    static fastchg_g0b1_port_t g0_port;
    static fastchg_ctx_t fc;
    static hub_hw_t hw;
    fastchg_ucpd_hal_t ucpd_hal;
    fastchg_dpdm_hal_t dpdm_hal;
    fastchg_mux_ops_t g0_mux_unused;
    fastchg_time_ops_t time_ops;
    fastchg_power_ops_t pwr = { hub_set_vbus, hub_set_fet, hub_set_vconn, hub_set_bleed, hub_pulse_load, hub_read_telem, NULL, &hw };
    fastchg_bms_ops_t bms = { hub_bat_count, hub_bat_info, hub_vdedb_get, NULL, &hw };
    fastchg_cfg_ops_t cfg = { 0x0483u, 0x5740u, 0x20260001u, 0x15u, 0x10u, 100u, 240u,
                              (uint16_t)(((uint16_t)'C' << 8) | (uint16_t)'N'), "libfastchg-g0-hub", NULL, 0u, NULL, NULL, NULL };
    fastchg_mux_ops_t mux = { hub_mux_set, hub_mux_get, &hw };
    fastchg_init_t init;
    fastchg_vendor_keys_t keys;
    fastchg_broadcast_cfg_t bcfg;
    fastchg_policy_decision_t dec;
    fastchg_limits_t lim;

    memset(&hw, 0, sizeof(hw));
    hw.vbus_mv = 400u; hw.temp_deci_c = 290; hw.mux_ch = FASTCHG_MUX_CH0_MCU;
    hw.slots[0].flags = FASTCHG_BAT_PRESENT | FASTCHG_BAT_CHARGING;
    hw.slots[0].design_cap_dwh = 770u; hw.slots[0].full_cap_dwh = 755u; hw.slots[0].rem_cap_dwh = 420u;
    hw.slots[0].voltage_mv = 15200u; hw.slots[0].temp_deci_c = 310;
    hw.slots[1].flags = FASTCHG_BAT_PRESENT | FASTCHG_BAT_CHARGING;
    hw.slots[1].design_cap_dwh = 770u; hw.slots[1].full_cap_dwh = 750u; hw.slots[1].rem_cap_dwh = 390u;
    hw.slots[1].voltage_mv = 14800u; hw.slots[1].temp_deci_c = 305;

    memset(&g0_port, 0, sizeof(g0_port));
    fastchg_g0b1_bind_ucpd(&g0_port, &fc.pe.prl, &fc.pe.typec, &ucpd_hal);
    fastchg_g0b1_bind_dpdm(&g0_port, 3300u, &dpdm_hal, &g0_mux_unused);
    fastchg_g0b1_bind_time(&g0_port, &time_ops);
    fastchg_g0b1_adc_awd_init(&g0_port, 3800u, 3500u);

    memset(&init, 0, sizeof(init));
    init.ucpd = &ucpd_hal; init.dpdm_hw = &dpdm_hal;
    init.pwr = &pwr; init.bms = &bms; init.cfg = &cfg; init.mux = &mux;
    init.time_ops = &time_ops; init.port_mode = TYPEC_PORT_DRP;
    if (fastchg_init(&fc, &init) != FASTCHG_OK) { return 1; }

    /* Inject placeholder vendor keys at runtime (zero hardcoded OEM secrets) */
    fastchg_vendor_keys_init_placeholder(&keys);
    fastchg_set_vendor_keys(&fc, &keys);

    /* Configure global Sink/Source limits */
    if (fastchg_api_get_limits(&fc, &lim) != FASTCHG_OK) { return 1; }
    lim.sink_max_mv = 48000u; lim.sink_max_ma = 5000u; lim.sink_max_mw = 240000u;
    lim.source_max_mv = 48000u; lim.source_max_ma = 5000u; lim.source_max_mw = 240000u;
    if (fastchg_api_set_limits(&fc, &lim) != FASTCHG_OK) { return 1; }

    /* Verify anti-backfeed vSafe0V gate, then broadcast PD SPR+EPR 240W + UFCS 2.0 */
    if (fastchg_interlock_check_source_fet_enable(&fc.interlock, hw.vbus_mv, false) == FASTCHG_OK) {
        memset(&bcfg, 0, sizeof(bcfg));
        bcfg.budget_mw = 240000u; bcfg.enable_pps = true; bcfg.enable_spr_avs = true;
        bcfg.enable_epr = true; bcfg.enable_ufcs_src = true; bcfg.dpdm_adv = FASTCHG_PROTO_UFCS_2_0;
        if (fastchg_api_source_advertise(&fc, &bcfg) != FASTCHG_OK) { return 1; }
    }

    /* Release D+/D- bus, switch CH442E to USB Hub, run efficiency-optimal policy */
    if (fastchg_api_dpdm_reset(&fc) != FASTCHG_OK) { return 1; }
    if (fastchg_api_switch_mux_to_hub(&fc) != FASTCHG_OK) { return 1; }
    fastchg_poll(&fc, 10u);
    {
        fastchg_err_t perr = fastchg_run_policy(&fc, &dec);
        if (perr != FASTCHG_OK && perr != FASTCHG_ERR_NOT_READY && perr != FASTCHG_ERR_NO_SUPPORT) { return 1; }
    }

    printf("dual_slot_hub_full: opt_target=%u mV / %u mA, dual=%d, mux=%u, ctx=%zu B\n",
           (unsigned)dec.desired_vbus_mv, (unsigned)dec.desired_ibus_ma,
           (int)((dec.flags & POLICY_DEC_DUAL_SLOT) != 0u), (unsigned)hw.mux_ch, sizeof(fastchg_ctx_t));
    return (hw.mux_ch == FASTCHG_MUX_CH1_USB_HUB) ? 0 : 1;
}
