#include <stdio.h>
#include <string.h>
#include "fastchg/fastchg.h"
#include "fastchg/api.h"
#include "sim_env.h"

/* Non-destructive charger & E-Marker cable auto-detector example */
int main(void) {
    static sim_env_t env;
    static fastchg_ctx_t fc;
    fastchg_charger_report_t report;
    uint32_t pdos[5];

    sim_env_init(&env, &fc, TYPEC_PORT_DRP);
    pd_pe_on_attach(&fc.pe, FASTCHG_ROLE_SINK, FASTCHG_CC1);

    /* Interrogate SOP' E-Marker cable */
    (void)fastchg_api_pd_query_emarker(&fc, FASTCHG_SOP_PRIME);

    /* Receive multi-rail Source_Capabilities (Fixed + PPS + SPR AVS) */
    pdos[0] = pd_pdo_fixed(5000u, 3000u, 0u);
    pdos[1] = pd_pdo_fixed(9000u, 3000u, 0u);
    pdos[2] = pd_pdo_fixed(20000u, 5000u, 0u);
    pdos[3] = pd_pdo_spr_pps(3300u, 21000u, 5000u, false);
    pdos[4] = pd_pdo_spr_avs(3000u, 5000u);
    sim_peer_send_data(&env, FASTCHG_SOP, PD_DATA_SRC_CAP, pdos, 5u);

    fastchg_poll(&fc, env.now_ms);
    memset(&report, 0, sizeof(report));
    (void)fastchg_scan_charger(&fc, &report);

    printf("proto_scanner: best_proto=%u, max_power=%u mW, pdos=%u, cable_max=%u mA / %u mV\n",
           (unsigned)report.best_proto, (unsigned)report.max_power_mw,
           (unsigned)report.pdo_count, (unsigned)report.cable.max_ma, (unsigned)report.cable.max_mv);
    return (report.pdo_count == 5u && report.max_power_mw >= 100000u) ? 0 : 1;
}
