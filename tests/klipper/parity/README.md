# Klipper parity fixtures

These fixtures are the executable acceptance corpus for the master klippy
reimplementation described in `KLIPPER-PLAN.md`.

Pinned upstream baseline: `dependencies/reference/klipper-upstream.VERSION`.
Do not treat a fixture as passing because a command or object name exists; a
matrix row passes only when startup/config/object/command/output/error/status
behavior matches the recorded expectations.

## Files

- `fixtures/*.cfg`: minimal and feature-focused `printer.cfg` inputs.
- `../../../tools/klipper_parity/validate_upstream.py`: development-time
  check that every fixture passes upstream `Printer._read_config()`.
- `../../../docs/KlipperParityMatrix.md`: per-fixture result matrix.
- `../../../tools/klipper_parity/generate_inventory.cpp`: small inventory
  helper used to seed matrix rows.

## Fixture coverage

| Fixture | Intended coverage |
| --- | --- |
| `minimal_cartesian.cfg` | smallest loadable Cartesian machine: printer/mcu/rails/extruder/bed/fan/virtual SD. |
| `corexy.cfg` | CoreXY kinematics and shared rails. |
| `delta.cfg` | Delta kinematics naming and tower layout. |
| `bed_mesh_probe.cfg` | probe, bed mesh, safe Z home, mesh generation inputs. |
| `macros.cfg` | Jinja macros, variables, actions, branches/loops. |
| `multi_extruder.cfg` | multiple extruders and toolchange-style macro usage. |
| `input_shaper_adxl.cfg` | accelerometer/input shaping status and tuning inputs. |
| `full_featured.cfg` | broad long-tail object/command inventory fixture. |

## Matrix rules

For every fixture record, when available:

- config parse/load result and error category;
- loaded object names;
- registered command names and mux registrations;
- status keys/types for each object;
- scripted G-code output lines;
- invalid-command error lines;
- scripted motion constraint decisions.

A development-time Python script may regenerate expectations from upstream,
but generated files must be committed and CI must not require upstream Python.
