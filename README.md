# Neutralisation of Swarm Drones

Simulation, guidance, and optimization codebase for swarm drone neutralization.

## Structure

- `src/low_fidelity/` — Low-fidelity mission models (`code1.py`, `code2b.py`, `codeD1.py`).
- `src/sitl/` — SITL simulation stack split into `perception/`, `guidance/`, `runners/`, `config/`, and `live_view.rviz`.
- `src/optimizer/` — Parameter optimization, cost/metric evaluation, scenario generation, and telemetry analysis scripts.
- `src/legacy/` — Earlier formation and Wi-Fi scripts (`formation_val.py`, `wifi_formation_sec_test.py`, `wifi_sender_receiver.py`).
- `tests/` — Verification and smoke tests.
