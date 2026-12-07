"""Replay ICU & surgical robot telemetry trace through PulseRTOS-Med supervisor."""

from __future__ import annotations

import csv
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from src.med_rtos_engine import PulseRTOSMedSupervisor, TelemetrySample


def replay_csv(csv_path: Path) -> dict:
    supervisor = PulseRTOSMedSupervisor(ring_capacity=32)
    transitions: list[dict] = []
    last_status = None

    with csv_path.open("r", encoding="utf-8", newline="") as handle:
        reader = csv.DictReader(handle)
        for row in reader:
            sample = TelemetrySample(
                timestamp_ms=int(row["timestamp_ms"]),
                flow_rate_ml_hr=float(row["flow_rate_ml_hr"]),
                pressure_kpa=float(row["pressure_kpa"]),
                air_bubble=row["air_bubble"].strip().lower() in ("1", "true", "yes"),
                torque_nm=float(row["torque_nm"]),
                estop=row["estop"].strip().lower() in ("1", "true", "yes"),
                loop_latency_us=int(row["loop_latency_us"]),
                req_infusion_pct=float(row["req_infusion_pct"]),
                req_torque_pct=float(row["req_torque_pct"]),
                req_vitals_pct=float(row["req_vitals_pct"]),
                req_ui_pct=float(row["req_ui_pct"]),
            )
            res = supervisor.step(sample)
            if res["status"] != last_status:
                transitions.append(
                    {
                        "timestamp_ms": res["timestamp_ms"],
                        "status": res["status"],
                        "actuators_enabled": res["actuators_enabled"],
                        "safe_flow_ml_hr": res["safe_flow_ml_hr"],
                        "safe_torque_nm": res["safe_torque_nm"],
                    }
                )
                last_status = res["status"]

    return {
        "frames_processed": supervisor.frames_processed,
        "max_latency_us": supervisor.max_latency_us,
        "ui_throttle_events": supervisor.ui_throttle_events,
        "fault_events": supervisor.fault_events,
        "final_latched_fault": supervisor.latched_fault.value if supervisor.latched_fault else None,
        "transitions": transitions,
    }


if __name__ == "__main__":
    summary = replay_csv(ROOT / "data" / "icu_surgical_trace.csv")
    print(json.dumps(summary, indent=2))
