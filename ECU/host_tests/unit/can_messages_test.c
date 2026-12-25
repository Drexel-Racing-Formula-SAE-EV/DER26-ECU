/*
 * can_messages_test.c
 * Author: Mahad Faisal* (2026)
 * can/messages.toml against the receiver of the ECU: random messages, and every field
 * has to be what the receiver takes out of the same bytes.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "drivers/ams_link/ams.h"
#include "shared/can/ams_ecu_messages.h"

#define SAME(a, b) do { if((a) != (b)) { printf("%s:%d: %s is not %s\n", __FILE__, __LINE__, #a, #b); exit(1); } } while(0)

static uint32_t state = 1u;
static uint32_t rnd(void) { state ^= state << 13; state ^= state >> 17; state ^= state << 5; return state; }
static void any(uint8_t d[8]) { for(int i = 0; i < 8; i++) d[i] = (uint8_t)rnd(); }

static ams_t ams;
static bool receive(uint32_t id, const uint8_t d[8]) { return ams_parse_can_frame(&ams, id, true, 8u, d, 100u); }

static void summary(void)
{
    uint8_t d[8], back[8];
    any(d);
    can_status_t s;
    can_status_unpack(d, &s);
    can_status_pack(&s, back);
    d[4] &= (uint8_t)~8u;                /* the bit nobody uses */
    SAME(memcmp(d, back, 8u), 0);
    SAME(receive(CAN_ID_STATUS, d), true);
    SAME(ams.compact_protocol_version, s.version); SAME(ams.compact_sequence, s.sequence); SAME(ams.compact_state, s.state);
    SAME(ams.bms_ok, s.bms_ok); SAME(ams.bms_inhibited, s.bms_inhibited); SAME(ams.ams_hard_fault, s.hard_fault);
    SAME(ams.ams_soft_fault, s.soft_fault); SAME(ams.voltage_valid, s.voltage_valid); SAME(ams.current_valid, s.current_valid);
    SAME(ams.temp_valid, s.temp_valid); SAME(ams.ams_can_fault, s.can_fault); SAME(ams.voltage_fault, s.voltage_fault);
    SAME(ams.temp_fault, s.temp_fault); SAME(ams.current_fault, s.current_fault); SAME(ams.charger_fault, s.charger_fault);
    SAME(ams.adbms_diag_fault, s.adbms_diag_fault); SAME(ams.task_heartbeat_fault, s.task_heartbeat_fault);
    SAME(ams.logger_heartbeat_fault, s.log_heartbeat_fault); SAME(ams.voltage_fault_reason, s.voltage_reason);
    SAME(ams.temp_fault_reason, s.temp_reason); SAME(ams.current_fault_reason, s.current_reason);

    any(d);
    can_electrical_t e;
    can_electrical_unpack(d, &e);
    can_electrical_pack(&e, back);
    SAME(memcmp(d, back, 8u), 0);
    SAME(receive(CAN_ID_ELECTRICAL, d), true);
    SAME(ams.pack_voltage_0p1v, e.pack_voltage); SAME(ams.pack_current_0p1a, e.pack_current);
    SAME(ams.min_cell_mv, e.min_cell); SAME(ams.max_cell_mv, e.max_cell);

    any(d);
    can_thermal_t t;
    can_thermal_unpack(d, &t);
    can_thermal_pack(&t, back);
    SAME(memcmp(d, back, 8u), 0);
    SAME(receive(CAN_ID_THERMAL, d), true);
    SAME(ams.max_temp_0p1c, t.max_temp); SAME(ams.min_temp_0p1c, t.min_temp); SAME(ams.avg_temp_0p1c, t.avg_temp);
    SAME(ams.max_fan_percent, t.max_fan); SAME(ams.thermal_flags, d[7]);

    any(d);
    can_health_t h;
    can_health_unpack(d, &h);
    can_health_pack(&h, back);
    SAME(memcmp(d, back, 8u), 0);
    SAME(receive(CAN_ID_HEALTH, d), true);
    SAME(ams.max_voltage_segment, h.max_cell_segment); SAME(ams.max_voltage_cell, h.max_cell_index);
    SAME(ams.min_voltage_segment, h.min_cell_segment); SAME(ams.min_voltage_cell, h.min_cell_index);
    SAME(ams.max_temp_segment, h.max_temp_segment); SAME(ams.max_temp_sensor, h.max_temp_index);
    SAME(ams.usable_cell_count, h.usable_cells); SAME(ams.usable_temp_count, h.usable_temps);

    any(d);
    can_current_source_t c;
    can_current_source_unpack(d, &c);
    can_current_source_pack(&c, back);
    SAME(memcmp(d, back, 8u), 0);
    SAME(receive(CAN_ID_CURRENT_SOURCE, d), true);
    SAME(ams.current_source, c.source); SAME(ams.current_quality, c.quality); SAME(ams.current_boundary, c.boundary);
    SAME(ams.current_source_epoch, c.epoch); SAME(ams.current_sample_sequence_low, c.sequence); SAME(ams.current_sample_age_ms, c.sample_age);

    any(d);
    d[2] &= 3u;
    can_fast_current_t f;
    can_fast_current_unpack(d, &f);
    can_fast_current_pack(&f, back);
    SAME(memcmp(d, back, 8u), 0);
    SAME(receive(CAN_ID_FAST_CURRENT, d), true);
    SAME(ams.fast_current_0p1a, f.current); SAME(ams.fast_current_sequence, f.sequence);
    SAME(ams.fast_current_valid, f.valid && (f.current >= AMS_CURRENT_VALID_MIN_0P1A) && (f.current <= AMS_CURRENT_VALID_MAX_0P1A));
}

static can_discharge_limit_t limit(uint8_t counter, uint16_t most_current, uint16_t most_power)
{
    return (can_discharge_limit_t){ .version = DER26_POWER_PROTOCOL_VERSION, .counter = counter,
        .valid = true, .authority_valid = true, .capacity_prior = rnd() & 1u, .resistance_prior = rnd() & 1u,
        .ambient_proxy = rnd() & 1u, .slewed = rnd() & 1u, .current = (uint16_t)(rnd() % (most_current + 1u)),
        .power = (uint16_t)(rnd() % (most_power + 1u)), .binding = (uint8_t)(rnd() % (DER26_POWER_BINDING_MAX + 1u)), .segment = 15u };
}

/* Built with the description, read by the receiver, for two groups in a row. */
static void power(void)
{
    der26_power_consumer_t *p = &ams.power_consumer;
    ams_init(&ams);
    const uint8_t first = (uint8_t)(rnd() % 16u);
    for(uint8_t i = 0u; i < 2u; i++)
    {
        const uint8_t n = (uint8_t)((first + i) & 15u);
        uint8_t d[8];
        const can_discharge_limit_t dis = limit(n, DER26_POWER_DCL_MAX_DA, DER26_POWER_DPL_MAX_10W);
        const can_charge_limit_t chg = limit(n, DER26_POWER_CCL_MAX_DA, DER26_POWER_CPL_MAX_10W);
        const can_health_estimate_t soh = { .version = 2u, .counter = n, .capacity = (uint8_t)(80u + rnd() % 31u),
            .capacity_lower = (uint8_t)(50u + rnd() % 31u), .resistance_growth = (uint8_t)(100u + rnd() % 156u), .combined = (uint8_t)(rnd() % 101u),
            .capacity_valid = rnd() & 1u, .capacity_confidence = (uint8_t)(rnd() % 101u), .resistance_valid = rnd() & 1u, .resistance_confidence = (uint8_t)(rnd() % 101u) };
        const can_envelope_t env = { .version = 2u, .counter = n, .discharge_100ms = DER26_POWER_DCL_MAX_DA / 10u, .discharge_10s = (uint8_t)(dis.current / 10u),
            .discharge_30s = (uint8_t)(dis.current / 20u), .charge_100ms = DER26_POWER_CCL_MAX_DA / 10u, .charge_10s = (uint8_t)(chg.current / 10u), .charge_30s = (uint8_t)(chg.current / 20u) };
        can_strategy_t str;
        can_bindings_t bin;
        any(d); can_strategy_unpack(d, &str); str.version = 2u; str.mission_profile %= 3u; str.r0_progress %= 101u;
        any(d); for(int k = 1; k < 7; k++) d[k] = (uint8_t)((rnd() % 4u) << 4 | rnd() % 4u);
        can_bindings_unpack(d, &bin); bin.version = 2u;

        can_discharge_limit_pack(&dis, d);
        d[7] = can_checksum(CAN_ID_DISCHARGE_LIMIT, d); SAME(d[7], der26_power_crc8(DER26_POWER_DCL_ID, d)); SAME(receive(CAN_ID_DISCHARGE_LIMIT, d), true);
        can_charge_limit_pack(&chg, d); SAME(receive(CAN_ID_CHARGE_LIMIT, d), true);
        can_health_estimate_pack(&soh, d); SAME(receive(CAN_ID_HEALTH_ESTIMATE, d), true);
        can_envelope_pack(&env, d); SAME(receive(CAN_ID_ENVELOPE, d), true);
        can_strategy_pack(&str, d); SAME(receive(CAN_ID_STRATEGY, d), true);
        can_bindings_pack(&bin, d); SAME(receive(CAN_ID_BINDINGS, d), true);

        const der26_power_immediate_authority_t *a = &p->active_immediate;
        SAME(a->counter, n); SAME(a->discharge.authorized, 1u);
        SAME(a->discharge.current_limit_a, (float)dis.current / 10.0f); SAME(a->discharge.power_limit_w, (float)dis.power * 10.0f);
        SAME(a->discharge.binding, dis.binding); SAME(a->discharge.limiting_segment, dis.segment);
        SAME((a->discharge.flags & DER26_POWER_FLAG_VALID) != 0u, dis.valid); SAME((a->discharge.flags & DER26_POWER_FLAG_FALLBACK) != 0u, dis.fallback);
        SAME((a->discharge.flags & DER26_POWER_FLAG_AUTHORITY_VALID) != 0u, dis.authority_valid);
        SAME(a->charge_regen.current_limit_a, (float)chg.current / 10.0f); SAME(a->charge_regen.power_limit_w, (float)chg.power * 10.0f);
        SAME(p->active_soh.capacity_soh, (float)soh.capacity / 100.0f); SAME(p->active_soh.capacity_soh_lower, (float)soh.capacity_lower / 100.0f);
        SAME(p->active_soh.resistance_growth_upper, (float)soh.resistance_growth / 100.0f); SAME(p->active_soh.combined_soh, (float)soh.combined / 100.0f);
        SAME(p->active_soh.capacity_confidence_pct, soh.capacity_confidence); SAME(p->active_soh.resistance_confidence_pct, soh.resistance_confidence);
        SAME(p->active_soh.capacity_valid, soh.capacity_valid); SAME(p->active_soh.resistance_valid, soh.resistance_valid);
        const float *f = p->active_envelope.discharge_constant_current_feasible_a, *g = p->active_envelope.charge_constant_current_feasible_a;
        SAME(f[0], env.discharge_100ms); SAME(f[1], env.discharge_10s); SAME(f[2], env.discharge_30s);
        SAME(g[0], env.charge_100ms); SAME(g[1], env.charge_10s); SAME(g[2], env.charge_30s);
        const der26_power_resource_state_t *r = &p->resource;
        SAME(r->counter, str.counter); SAME(r->mission_profile, str.mission_profile); SAME(r->mission_horizon_index, str.mission_horizon);
        SAME(r->thermal_ready, str.thermal_ready); SAME(r->fuse_authority_valid, str.fuse_authority_valid); SAME(r->limp_latched, str.limp);
        SAME(r->mission_fallback, str.mission_fallback); SAME(r->fuse_utilization, (float)str.fuse_use / 100.0f);
        SAME(r->minimum_core_temp_c, (float)str.min_core_temp - 40.0f); SAME(r->thermal_energy_to_target_wh, (float)str.energy_to_target / 10.0f);
        SAME(r->r0_bootstrap_progress_pct, str.r0_progress);
        const der26_power_binding_metadata_t *b = &p->binding_metadata;
        SAME(b->discharge_binding[0], bin.discharge_100ms); SAME(b->discharge_binding[1], bin.discharge_10s); SAME(b->discharge_binding[2], bin.discharge_30s);
        SAME(b->charge_binding[0], bin.charge_100ms); SAME(b->charge_binding[1], bin.charge_10s); SAME(b->charge_binding[2], bin.charge_30s);
        SAME(b->discharge_limiting_segment[0], bin.discharge_segment_100ms); SAME(b->discharge_limiting_segment[1], bin.discharge_segment_10s);
        SAME(b->discharge_limiting_segment[2], bin.discharge_segment_30s); SAME(b->charge_limiting_segment[0], bin.charge_segment_100ms);
        SAME(b->charge_limiting_segment[1], bin.charge_segment_10s); SAME(b->charge_limiting_segment[2], bin.charge_segment_30s);
    }
    uint8_t d[8], own[8];
    const can_mission_request_t m = { .version = DER26_MISSION_PROTOCOL_VERSION, .counter = first, .profile = (uint8_t)(rnd() % 3u), .stationary = rnd() & 1u };
    can_mission_request_pack(&m, d);
    SAME(der26_mission_request_encode(m.profile, m.counter, m.stationary, own), true);
    SAME(memcmp(d, own, 8u), 0);
}

int main(void)
{
    ams_init(&ams);
    for(int i = 0; i < 200000; i++) summary();
    for(int i = 0; i < 100000; i++) power();
    printf("CAN description: the ECU reads the same from 200000 random messages of each kind\n");
    return 0;
}
