"""15 deterministic unit & trace integration tests for PulseRTOS-Med (QNX 8.0)."""

from __future__ import annotations

import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from src.med_rtos_engine import (
    APS_BUDGET_MAP,
    HARD_DEADLINE_US,
    MAX_INFUSION_RATE_ML_HR,
    MAX_OCCLUSION_KPA,
    MAX_SURGICAL_TORQUE_NM,
    APSSchedulerGuard,
    InfusionPumpMonitor,
    MedicalFaultCode,
    PulseRTOSMedSupervisor,
    SPSCRingBuffer,
    SurgicalTorqueInterlock,
    TelemetrySample,
)
from src.surgical_replay import replay_csv


class TestPulseRTOSMed(unittest.TestCase):
    def test_01_aps_budget_map_sums_to_100(self) -> None:
        self.assertEqual(sum(APS_BUDGET_MAP.values()), 100)
        self.assertEqual(APS_BUDGET_MAP["INFUSION_CRIT"], 40)
        self.assertEqual(APS_BUDGET_MAP["SURGICAL_TORQUE"], 35)

    def test_02_aps_invalid_budgets_rejected(self) -> None:
        with self.assertRaises(ValueError):
            APSSchedulerGuard({"INFUSION_CRIT": 50, "SURGICAL_TORQUE": 50, "UI_LOGGER": 10})

    def test_03_aps_isolates_rogue_ui_cpu_flood(self) -> None:
        aps = APSSchedulerGuard()
        res = aps.schedule_window(
            {
                "INFUSION_CRIT": 38.0,
                "SURGICAL_TORQUE": 33.0,
                "VITALS_TELEMETRY": 14.0,
                "UI_LOGGER": 95.0,
            }
        )
        self.assertTrue(res["ui_throttled"])
        self.assertFalse(res["critical_starved"])
        self.assertGreaterEqual(res["allocated_pct"]["INFUSION_CRIT"], 38.0)
        self.assertGreaterEqual(res["allocated_pct"]["SURGICAL_TORQUE"], 33.0)
        self.assertLessEqual(res["allocated_pct"]["UI_LOGGER"], 15.0)

    def test_04_infusion_nominal_flow_passes(self) -> None:
        pump = InfusionPumpMonitor()
        ok, code, safe = pump.evaluate(45.5, 28.0, False)
        self.assertTrue(ok)
        self.assertEqual(code, MedicalFaultCode.NOMINAL)
        self.assertEqual(safe, 45.5)

    def test_05_infusion_air_in_line_latches_zero_flow(self) -> None:
        pump = InfusionPumpMonitor()
        ok, code, safe = pump.evaluate(45.5, 28.0, True)
        self.assertFalse(ok)
        self.assertEqual(code, MedicalFaultCode.AIR_IN_LINE_LATCH)
        self.assertEqual(safe, 0.0)

    def test_06_infusion_occlusion_overpressure_latches(self) -> None:
        pump = InfusionPumpMonitor()
        ok, code, safe = pump.evaluate(45.5, MAX_OCCLUSION_KPA + 5.0, False)
        self.assertFalse(ok)
        self.assertEqual(code, MedicalFaultCode.OCCLUSION_LATCH)
        self.assertEqual(safe, 0.0)

    def test_07_infusion_dose_overlimit_latches(self) -> None:
        pump = InfusionPumpMonitor()
        ok, code, safe = pump.evaluate(MAX_INFUSION_RATE_ML_HR + 1.0, 28.0, False)
        self.assertFalse(ok)
        self.assertEqual(code, MedicalFaultCode.DOSE_OVERLIMIT_LATCH)
        self.assertEqual(safe, 0.0)

    def test_08_negative_sensor_reading_raises(self) -> None:
        pump = InfusionPumpMonitor()
        with self.assertRaises(ValueError):
            pump.evaluate(-1.0, 20.0, False)

    def test_09_surgical_torque_limit_and_estop(self) -> None:
        interlock = SurgicalTorqueInterlock()
        ok1, code1, val1 = interlock.evaluate(6.25, False)
        self.assertTrue(ok1)
        self.assertEqual(code1, MedicalFaultCode.NOMINAL)
        self.assertEqual(val1, 6.25)

        ok2, code2, val2 = interlock.evaluate(-(MAX_SURGICAL_TORQUE_NM + 0.5), False)
        self.assertFalse(ok2)
        self.assertEqual(code2, MedicalFaultCode.TORQUE_OVERLIMIT_LATCH)
        self.assertEqual(val2, 0.0)

        ok3, code3, val3 = interlock.evaluate(2.0, True)
        self.assertFalse(ok3)
        self.assertEqual(code3, MedicalFaultCode.ESTOP_LATCH)
        self.assertEqual(val3, 0.0)

    def test_10_spsc_ring_buffer_fifo_and_overrun_tracking(self) -> None:
        ring = SPSCRingBuffer(capacity=3)
        self.assertTrue(ring.push("A"))
        self.assertTrue(ring.push("B"))
        self.assertTrue(ring.push("C"))
        self.assertFalse(ring.push("D"))
        self.assertEqual(ring.overruns, 1)
        self.assertEqual(len(ring), 3)
        self.assertEqual(ring.pop(), "B")
        self.assertEqual(ring.snapshot(), ["C", "D"])

    def test_11_deadline_miss_triggers_safety_latch(self) -> None:
        sup = PulseRTOSMedSupervisor()
        res = sup.step(
            TelemetrySample(
                timestamp_ms=100,
                flow_rate_ml_hr=40.0,
                pressure_kpa=25.0,
                air_bubble=False,
                torque_nm=3.5,
                estop=False,
                loop_latency_us=HARD_DEADLINE_US + 250,
            )
        )
        self.assertFalse(res["actuators_enabled"])
        self.assertEqual(res["status"], MedicalFaultCode.DEADLINE_MISS_LATCH.value)
        self.assertEqual(res["safe_flow_ml_hr"], 0.0)
        self.assertEqual(res["safe_torque_nm"], 0.0)

    def test_12_latch_stays_engaged_on_transient_recovery_until_clinician_ack(self) -> None:
        sup = PulseRTOSMedSupervisor()
        sup.step(TelemetrySample(100, 40.0, 130.0, False, 3.0, False, 220))
        # Subsequent clean telemetry must NOT auto-restart pump or surgical arm!
        r2 = sup.step(TelemetrySample(200, 40.0, 26.0, False, 3.0, False, 200))
        self.assertFalse(r2["actuators_enabled"])
        self.assertEqual(r2["safe_flow_ml_hr"], 0.0)
        # Missing ACK cannot clear
        self.assertFalse(sup.clear_latch(False, False, 26.0, False))
        # Physical fault still active cannot clear even with ACK
        self.assertFalse(sup.clear_latch(True, True, 26.0, False))
        # Two-key valid reset clears
        self.assertTrue(sup.clear_latch(True, False, 26.0, False))
        r3 = sup.step(TelemetrySample(300, 40.0, 26.0, False, 3.0, False, 200))
        self.assertTrue(r3["actuators_enabled"])
        self.assertEqual(r3["status"], MedicalFaultCode.NOMINAL.value)

    def test_13_ui_cpu_flood_keeps_actuators_enabled(self) -> None:
        sup = PulseRTOSMedSupervisor()
        res = sup.step(
            TelemetrySample(
                timestamp_ms=150,
                flow_rate_ml_hr=50.0,
                pressure_kpa=30.0,
                air_bubble=False,
                torque_nm=5.0,
                estop=False,
                loop_latency_us=250,
                req_infusion_pct=38.0,
                req_torque_pct=32.0,
                req_vitals_pct=14.0,
                req_ui_pct=95.0,
            )
        )
        self.assertTrue(res["actuators_enabled"])
        self.assertEqual(res["status"], MedicalFaultCode.APS_UI_THROTTLED.value)
        self.assertEqual(res["safe_flow_ml_hr"], 50.0)
        self.assertEqual(res["safe_torque_nm"], 5.0)

    def test_14_csv_trace_replay_parity(self) -> None:
        summary = replay_csv(ROOT / "data" / "icu_surgical_trace.csv")
        self.assertEqual(summary["frames_processed"], 8)
        self.assertLessEqual(summary["max_latency_us"], HARD_DEADLINE_US)
        self.assertGreaterEqual(summary["ui_throttle_events"], 2)
        self.assertEqual(summary["final_latched_fault"], MedicalFaultCode.OCCLUSION_LATCH.value)

    def test_15_c_source_contains_qnx_guards_and_budgets(self) -> None:
        c_text = (ROOT / "src" / "qnx_med_supervisor.c").read_text(encoding="utf-8")
        self.assertIn("__QNXNTO__", c_text)
        self.assertIn("sys/sched_aps.h", c_text)
        self.assertIn("PULSERTOS_MAX_TORQUE_NM", c_text)
        self.assertIn("FAULT_AIR_IN_LINE", c_text)


if __name__ == "__main__":
    unittest.main()
