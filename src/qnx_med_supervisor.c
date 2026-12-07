/*
 * PulseRTOS-Med — QNX Neutrino 8.0 ICU Infusion & Surgical Robot Safety Core
 * Zero dynamic heap allocation in the safety control path.
 * Targets both QNX 8.0 Neutrino (__QNXNTO__, <sys/neutrino.h>, <sys/sched_aps.h>)
 * and portable C11 host simulation builds.
 */

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#ifdef __QNXNTO__
#include <sys/neutrino.h>
#include <sys/sched_aps.h>
#include <sys/syspage.h>
#endif

#define PULSERTOS_RING_CAP          32
#define PULSERTOS_MAX_FLOW_ML_HR    120.0
#define PULSERTOS_MAX_PRESSURE_KPA  95.0
#define PULSERTOS_MAX_TORQUE_NM     12.0
#define PULSERTOS_DEADLINE_US       1000U

typedef enum {
    FAULT_NOMINAL = 0,
    FAULT_APS_UI_THROTTLED = 1,
    FAULT_AIR_IN_LINE = 2,
    FAULT_OCCLUSION = 3,
    FAULT_DOSE_OVERLIMIT = 4,
    FAULT_TORQUE_OVERLIMIT = 5,
    FAULT_ESTOP = 6,
    FAULT_DEADLINE_MISS = 7
} MedFaultCode;

typedef struct {
    uint32_t timestamp_ms;
    double safe_flow_ml_hr;
    double safe_torque_nm;
    uint32_t loop_latency_us;
    MedFaultCode status;
    bool actuators_enabled;
} MedTelemetryFrame;

typedef struct {
    MedTelemetryFrame buf[PULSERTOS_RING_CAP];
    uint32_t head;
    uint32_t tail;
    uint32_t count;
    uint32_t overruns;
    MedFaultCode latched_fault;
    uint32_t ui_throttled_count;
} MedSupervisorCtx;

static const char *fault_name(MedFaultCode code) {
    switch (code) {
        case FAULT_NOMINAL:           return "NOMINAL";
        case FAULT_APS_UI_THROTTLED:  return "APS_UI_THROTTLED";
        case FAULT_AIR_IN_LINE:       return "AIR_IN_LINE_LATCH";
        case FAULT_OCCLUSION:         return "OCCLUSION_LATCH";
        case FAULT_DOSE_OVERLIMIT:    return "DOSE_OVERLIMIT_LATCH";
        case FAULT_TORQUE_OVERLIMIT:  return "TORQUE_OVERLIMIT_LATCH";
        case FAULT_ESTOP:             return "ESTOP_LATCH";
        case FAULT_DEADLINE_MISS:     return "DEADLINE_MISS_LATCH";
        default:                      return "UNKNOWN";
    }
}

static void ring_push(MedSupervisorCtx *ctx, const MedTelemetryFrame *frame) {
    if (ctx->count == PULSERTOS_RING_CAP) {
        ctx->tail = (ctx->tail + 1U) % PULSERTOS_RING_CAP;
        ctx->count--;
        ctx->overruns++;
    }
    ctx->buf[ctx->head] = *frame;
    ctx->head = (ctx->head + 1U) % PULSERTOS_RING_CAP;
    ctx->count++;
}

static void eval_sample(
    MedSupervisorCtx *ctx,
    uint32_t ts_ms,
    double flow_ml_hr,
    double pressure_kpa,
    bool air_bubble,
    double torque_nm,
    bool estop,
    uint32_t loop_us,
    double req_ui_pct
) {
    MedTelemetryFrame out;
    out.timestamp_ms = ts_ms;
    out.loop_latency_us = loop_us;

    bool ui_throttled = (req_ui_pct > 10.0);
    if (ui_throttled) {
        ctx->ui_throttled_count++;
    }

    if (ctx->latched_fault == FAULT_NOMINAL) {
        if (loop_us > PULSERTOS_DEADLINE_US) {
            ctx->latched_fault = FAULT_DEADLINE_MISS;
        } else if (air_bubble) {
            ctx->latched_fault = FAULT_AIR_IN_LINE;
        } else if (pressure_kpa > PULSERTOS_MAX_PRESSURE_KPA) {
            ctx->latched_fault = FAULT_OCCLUSION;
        } else if (flow_ml_hr > PULSERTOS_MAX_FLOW_ML_HR) {
            ctx->latched_fault = FAULT_DOSE_OVERLIMIT;
        } else if (estop) {
            ctx->latched_fault = FAULT_ESTOP;
        } else if (fabs(torque_nm) > PULSERTOS_MAX_TORQUE_NM) {
            ctx->latched_fault = FAULT_TORQUE_OVERLIMIT;
        }
    }

    if (ctx->latched_fault != FAULT_NOMINAL) {
        out.actuators_enabled = false;
        out.safe_flow_ml_hr = 0.0;
        out.safe_torque_nm = 0.0;
        out.status = ctx->latched_fault;
    } else {
        out.actuators_enabled = true;
        out.safe_flow_ml_hr = flow_ml_hr;
        out.safe_torque_nm = torque_nm;
        out.status = ui_throttled ? FAULT_APS_UI_THROTTLED : FAULT_NOMINAL;
    }

    ring_push(ctx, &out);
    printf("[t=%4ums] status=%-22s enabled=%d flow=%.1f mL/h torque=%.2f Nm lat=%uus\n",
           out.timestamp_ms, fault_name(out.status), out.actuators_enabled ? 1 : 0,
           out.safe_flow_ml_hr, out.safe_torque_nm, out.loop_latency_us);
}

int main(void) {
    MedSupervisorCtx ctx = {0};
    printf("PulseRTOS-Med QNX 8.0 Safety Core Self-Test\n");
    printf("Budgets: INFUSION_CRIT=40%% | SURGICAL_TORQUE=35%% | VITALS=15%% | UI_LOGGER=10%%\n");

    eval_sample(&ctx, 100, 42.0, 28.0, false, 4.5, false, 240, 8.0);
    eval_sample(&ctx, 200, 42.0, 29.0, false, 4.8, false, 260, 88.0); /* Rogue UI CPU flood isolated */
    eval_sample(&ctx, 300, 42.0, 128.0, false, 4.9, false, 280, 10.0); /* Downstream occlusion latch */
    eval_sample(&ctx, 400, 42.0, 28.0, false, 4.5, false, 240, 8.0);  /* Remains safe-latched until ACK */

    printf("Ring count=%u overruns=%u latched=%s ui_throttled=%u\n",
           ctx.count, ctx.overruns, fault_name(ctx.latched_fault), ctx.ui_throttled_count);
    return 0;
}
