# LAST_RUN — KLIPPY-074 hardware validation

Template / initial state.  `scripts/run_hardware_tests.sh` regenerates
this file on each campaign run; `results/*.json` holds per-check detail.

| Group | Script | Transport | Result |
|---|---|---|---|
| mcu-firmware | scenario_mcu_firmware.py | — | not yet run |
| device-backend | scenario_device_backend.py | — | not yet run |
| homing-probe | scenario_homing_probe.py | — | not yet run |
| multi-mcu | scenario_multi_mcu.py | — | not yet run |
| motion-soak | scenario_motion_soak.py | — | not yet run |
| io-validation | scenario_io_validation.py | — | not yet run |
| fault-injection | scenario_fault_injection.py | — | not yet run |

Notes for the first run:

- Group 1 needs a board flashed with pinned Klipper MCU firmware —
  see README "Required hardware".
- Group 2 needs `klipper_posdrive_sim` (or a future standalone
  `tether_klipper` device binary) listening on TCP.
- Groups with SKIP rows are expected until the master gaps in README
  "Known gaps" are closed; record accepted SKIPs here.
