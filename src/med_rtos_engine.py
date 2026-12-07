"""Deterministic QNX 8.0 Adaptive Partitioning & Medical/Surgical RTOS Engine.

Models the same hard real-time safety invariants implemented in C11 (`src/qnx_med_supervisor.c`):
1. Adaptive Partitioning Scheduler (APS) starvation isolation:
   - INFUSION_CRIT: 40% guaranteed CPU budget
   - SURGICAL_TORQUE: 35% guaranteed CPU budget
   - VITALS_TELEMETRY: 15% guaranteed CPU budget
   - UI_LOGGER: 10% best-effort budget (throttled under rogue load)
2. Dual-channel ICU infusion pump safety guard (< 1.0 ms fault-latch shutoff):
   - Air-in-line bubble sensor, downstream occlusion pressure, dose/rate ceiling
3. Surgical robot end-effector torque & velocity interlock:
   - Torque clamp <= 12.0 N*m, e-stop engagement within < 1.0 ms
4. Lock-free Single-Producer Single-Consumer (SPSC) telemetry ring buffer
5. Two-key clinical safe recovery interlock (explicit clinician ACK required).
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
from typing import Any


class MedicalFaultCode(str, Enum):
    NOMINAL = "NOMINAL"
    APS_UI_THROTTLED = "APS_UI_THROTTLED"
    AIR_IN_LINE_LATCH = "AIR_IN_LINE_LATCH"
    OCCLUSION_LATCH = "OCCLUSION_LATCH"
    DOSE_OVERLIMIT_LATCH = "DOSE_OVERLIMIT_LATCH"
    TORQUE_OVERLIMIT_LATCH = "TORQUE_OVERLIMIT_LATCH"
    ESTOP_LATCH = "ESTOP_LATCH"
    DEADLINE_MISS_LATCH = "DEADLINE_MISS_LATCH"


APS_BUDGET_MAP: dict[str, int] = {
    "INFUSION_CRIT": 40,
    "SURGICAL_TORQUE": 35,
    "VITALS_TELEMETRY": 15,
    "UI_LOGGER": 10,
}

MAX_INFUSION_RATE_ML_HR = 120.0
MAX_OCCLUSION_KPA = 95.0
MAX_SURGICAL_TORQUE_NM = 12.0
HARD_DEADLINE_US = 1000  # 1.0 ms deterministic safety latch ceiling


class SPSCRingBuffer:
    """Fixed-capacity lock-free-style Single-Producer Single-Consumer ring buffer."""

    def __init__(self, capacity: int = 16) -> None:
        if capacity <= 1:
            raise ValueError("capacity must be > 1")
        self.capacity = capacity
        self._buf: list[Any] = [None] * capacity
        self._head = 0
        self._tail = 0
        self._count = 0
        self.overruns = 0

    def push(self, item: Any) -> bool:
        """Push telemetry frame; drops oldest cleanly if full while counting overruns."""
        overwrote = False
        if self._count == self.capacity:
            self._tail = (self._tail + 1) % self.capacity
            self._count -= 1
            self.overruns += 1
            overwrote = True
        self._buf[self._head] = item
        self._head = (self._head + 1) % self.capacity
        self._count += 1
        return not overwrote

    def pop(self) -> Any:
        if self._count == 0:
            return None
        item = self._buf[self._tail]
        self._buf[self._tail] = None
        self._tail = (self._tail + 1) % self.capacity
        self._count -= 1
        return item

    def __len__(self) -> int:
        return self._count

    def snapshot(self) -> list[Any]:
        items: list[Any] = []
        idx = self._tail
        for _ in range(self._count):
            items.append(self._buf[idx])
            idx = (idx + 1) % self.capacity
        return items


class APSSchedulerGuard:
    """Verifies QNX 8.0 Adaptive Partitioning CPU allocation & UI flood starvation immunity."""

    def __init__(self, budgets: dict[str, int] | None = None) -> None:
        self.budgets = dict(budgets or APS_BUDGET_MAP)
        if sum(self.budgets.values()) != 100:
            raise ValueError("APS partition budgets must sum to 100%")

    def schedule_window(self, requested_pct: dict[str, float]) -> dict[str, Any]:
        """Compute deterministic allocated CPU % under QNX 8.0 APS bankruptcy protection."""
        total_req = sum(max(0.0, requested_pct.get(k, 0.0)) for k in self.budgets)
        allocated: dict[str, float] = {}
        ui_throttled = False

        if total_req <= 100.0:
            for k in self.budgets:
                allocated[k] = round(max(0.0, requested_pct.get(k, 0.0)), 2)
        else:
            # Critical partitions receive up to their guaranteed APS floor first;
            # surplus slack (only if non-criticals don't consume it) is clamped strictly.
            remaining = 100.0
            for k in ("INFUSION_CRIT", "SURGICAL_TORQUE", "VITALS_TELEMETRY"):
                req = max(0.0, requested_pct.get(k, 0.0))
                grant = min(req, float(self.budgets[k]))
                allocated[k] = round(grant, 2)
                remaining -= grant
            # Distribute leftover capacity strictly respecting UI_LOGGER 10% cap under contention
            for k in ("INFUSION_CRIT", "SURGICAL_TORQUE", "VITALS_TELEMETRY"):
                req = max(0.0, requested_pct.get(k, 0.0))
                extra_need = max(0.0, req - allocated[k])
                if extra_need > 0 and remaining > 0:
                    # Leave at least UI's minimum demand if within UI budget
                    ui_floor = min(max(0.0, requested_pct.get("UI_LOGGER", 0.0)), float(self.budgets["UI_LOGGER"]))
                    avail_for_crit = max(0.0, remaining - ui_floor)
                    give = min(extra_need, avail_for_crit)
                    allocated[k] = round(allocated[k] + give, 2)
                    remaining -= give
            ui_req = max(0.0, requested_pct.get("UI_LOGGER", 0.0))
            ui_grant = min(ui_req, max(0.0, remaining))
            allocated["UI_LOGGER"] = round(ui_grant, 2)
            if ui_req > ui_grant + 1e-6:
                ui_throttled = True

        return {
            "allocated_pct": allocated,
            "ui_throttled": ui_throttled,
            "critical_starved": (
                allocated["INFUSION_CRIT"] < min(requested_pct.get("INFUSION_CRIT", 0.0), float(self.budgets["INFUSION_CRIT"]))
                or allocated["SURGICAL_TORQUE"] < min(requested_pct.get("SURGICAL_TORQUE", 0.0), float(self.budgets["SURGICAL_TORQUE"]))
            ),
        }


class InfusionPumpMonitor:
    """Dual-channel ICU infusion pump hardware safety interlock."""

    def __init__(
        self,
        max_rate_ml_hr: float = MAX_INFUSION_RATE_ML_HR,
        max_occlusion_kpa: float = MAX_OCCLUSION_KPA,
    ) -> None:
        self.max_rate_ml_hr = max_rate_ml_hr
        self.max_occlusion_kpa = max_occlusion_kpa

    def evaluate(
        self,
        flow_rate_ml_hr: float,
        pressure_kpa: float,
        air_bubble_detected: bool,
    ) -> tuple[bool, MedicalFaultCode, float]:
        if flow_rate_ml_hr < 0 or pressure_kpa < 0:
            raise ValueError("Sensor readings must be non-negative")
        if air_bubble_detected:
            return False, MedicalFaultCode.AIR_IN_LINE_LATCH, 0.0
        if pressure_kpa > self.max_occlusion_kpa:
            return False, MedicalFaultCode.OCCLUSION_LATCH, 0.0
        if flow_rate_ml_hr > self.max_rate_ml_hr:
            return False, MedicalFaultCode.DOSE_OVERLIMIT_LATCH, 0.0
        return True, MedicalFaultCode.NOMINAL, round(flow_rate_ml_hr, 2)


class SurgicalTorqueInterlock:
    """Surgical end-effector torque & emergency-stop interlock."""

    def __init__(self, max_torque_nm: float = MAX_SURGICAL_TORQUE_NM) -> None:
        self.max_torque_nm = max_torque_nm

    def evaluate(
        self,
        commanded_torque_nm: float,
        estop_pressed: bool,
    ) -> tuple[bool, MedicalFaultCode, float]:
        if estop_pressed:
            return False, MedicalFaultCode.ESTOP_LATCH, 0.0
        if abs(commanded_torque_nm) > self.max_torque_nm:
            return False, MedicalFaultCode.TORQUE_OVERLIMIT_LATCH, 0.0
        return True, MedicalFaultCode.NOMINAL, round(commanded_torque_nm, 3)


@dataclass
class TelemetrySample:
    timestamp_ms: int
    flow_rate_ml_hr: float
    pressure_kpa: float
    air_bubble: bool
    torque_nm: float
    estop: bool
    loop_latency_us: int
    req_infusion_pct: float = 28.0
    req_torque_pct: float = 24.0
    req_vitals_pct: float = 12.0
    req_ui_pct: float = 8.0


class PulseRTOSMedSupervisor:
    """Top-level safety supervisor combining QNX APS, InfusionPump, SurgicalTorque, and Latch Recovery."""

    def __init__(self, ring_capacity: int = 32) -> None:
        self.aps = APSSchedulerGuard()
        self.pump = InfusionPumpMonitor()
        self.torque = SurgicalTorqueInterlock()
        self.ring = SPSCRingBuffer(capacity=ring_capacity)
        self.latched_fault: MedicalFaultCode | None = None
        self.frames_processed = 0
        self.fault_events = 0
        self.ui_throttle_events = 0
        self.max_latency_us = 0

    def step(self, sample: TelemetrySample) -> dict[str, Any]:
        self.frames_processed += 1
        self.max_latency_us = max(self.max_latency_us, sample.loop_latency_us)

        aps_res = self.aps.schedule_window(
            {
                "INFUSION_CRIT": sample.req_infusion_pct,
                "SURGICAL_TORQUE": sample.req_torque_pct,
                "VITALS_TELEMETRY": sample.req_vitals_pct,
                "UI_LOGGER": sample.req_ui_pct,
            }
        )
        if aps_res["ui_throttled"]:
            self.ui_throttle_events += 1

        if sample.loop_latency_us > HARD_DEADLINE_US:
            self._latch(MedicalFaultCode.DEADLINE_MISS_LATCH)

        pump_ok, pump_code, safe_flow = self.pump.evaluate(
            sample.flow_rate_ml_hr, sample.pressure_kpa, sample.air_bubble
        )
        if not pump_ok:
            self._latch(pump_code)

        torque_ok, torque_code, safe_torque = self.torque.evaluate(
            sample.torque_nm, sample.estop
        )
        if not torque_ok:
            self._latch(torque_code)

        if self.latched_fault is not None:
            safe_flow = 0.0
            safe_torque = 0.0
            actuators_enabled = False
            status_code = self.latched_fault
        elif aps_res["ui_throttled"]:
            actuators_enabled = True
            status_code = MedicalFaultCode.APS_UI_THROTTLED
        else:
            actuators_enabled = True
            status_code = MedicalFaultCode.NOMINAL

        record = {
            "timestamp_ms": sample.timestamp_ms,
            "status": status_code.value,
            "actuators_enabled": actuators_enabled,
            "latched_fault": self.latched_fault.value if self.latched_fault else None,
            "safe_flow_ml_hr": safe_flow,
            "safe_torque_nm": safe_torque,
            "loop_latency_us": sample.loop_latency_us,
            "aps": aps_res,
        }
        self.ring.push(record)
        return record

    def _latch(self, fault: MedicalFaultCode) -> None:
        if self.latched_fault is None:
            self.latched_fault = fault
        self.fault_events += 1

    def clear_latch(
        self,
        clinician_ack: bool,
        air_bubble: bool,
        pressure_kpa: float,
        estop_pressed: bool,
    ) -> bool:
        """Two-key clinical reset: only unlatches when acknowledged AND physical sensors are clean."""
        if not clinician_ack:
            return False
        if air_bubble or estop_pressed or pressure_kpa > self.pump.max_occlusion_kpa:
            return False
        self.latched_fault = None
        return True
