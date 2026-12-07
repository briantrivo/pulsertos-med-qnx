# PulseRTOS-Med — QNX 8.0 Neutrino ICU Infusion & Surgical Robot Safety Supervisor

Built for **QNX Global Hackathon** (`https://qnx.devpost.com/`, **$50,000 USD**, Category: **Robotics & Medical**, deadline `2026-12-15`).

- **Live Playable RTOS Cockpit (GitHub Pages):** https://briantrivo.github.io/pulsertos-med-qnx/
- **Public 1080p Demo Video (YouTube):** https://youtu.be/aSNfeAx9u6Y
- **GitHub Repository:** https://github.com/briantrivo/pulsertos-med-qnx
- **License:** MIT

## Architecture & Real-Time Invariants
1. **QNX 8.0 Adaptive Partitioning Scheduler (APS) Guard:** Enforces deterministic CPU floors (`INFUSION_CRIT 40%`, `SURGICAL_TORQUE 35%`, `VITALS_TELEMETRY 15%`, `UI_LOGGER 10%`) so rogue UI/logging bursts cannot starve safety actuators.
2. **Dual-Channel ICU Infusion Interlock (`< 1.0 ms` Latch):** Immediately halts pump flow (`0.0 mL/h`) on air-in-line detection, downstream occlusion pressure (`> 95.0 kPa`), or infusion rate overlimit (`> 120.0 mL/h`).
3. **Surgical End-Effector Torque Clamp:** Enforces hard `<= 12.0 N*m` torque boundary and physical hardware `E-STOP` latching in `src/qnx_med_supervisor.c` (zero heap allocation, `__QNXNTO__` + portable C11 host target) and `src/med_rtos_engine.py`.
4. **Two-Key Clinician Safety Recovery:** Latched actuators stay disabled across transient sensor clears until explicit clinician acknowledgment AND clean hardware verification.

## Verification
```bash
python -m unittest discover -s tests -v   # 15/15 unit & trace tests PASS
python src/surgical_replay.py             # Replay clinical + rogue UI trace
make                                      # Build C11 safety core (host)
make qnx8                                 # Cross-compile for QNX 8.0 x86_64
```
