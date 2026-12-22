# Klipper parity matrix

Baseline: see `dependencies/reference/klipper-upstream.VERSION`.
Plan source: GitHub issues — parent #4 (P5 parity-fixture campaign) and
its children (#25–#29); the Jinja-dialect decisions live under closed
parent #3 (#22–#24).  (Formerly `KLIPPER-PLAN.md` §7, migrated to
issues.)

Status values: `PENDING`, `PASS`, `FAIL`, `N/A`, `DEVIATION`. Do not mark
`PASS` merely because a command/object exists; the row must match
behavior/output/status.  `DEVIATION` marks behavior that intentionally
differs from upstream — it requires a recorded reason in the row's
Notes column (e.g. the `{{ ... }}` Jinja extension, see the template
conformance section).

| Fixture | Config parse | Startup result | Objects | Commands | Status | Output | Errors | Motion | Notes |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| `tests/klipper/parity/fixtures/minimal_cartesian.cfg` | PASS | PASS | PASS | PASS | PASS | PASS | PASS | PASS | Foundation fixture |
| `tests/klipper/parity/fixtures/corexy.cfg` | PASS | PASS | PASS | PASS | PASS | PASS | PASS | PASS | CoreXY kinematics |
| `tests/klipper/parity/fixtures/delta.cfg` | PASS | PASS | PASS | PASS | PASS | PASS | PASS | PASS | Delta kinematics; G28 homes to Z=250 top endstop |
| `tests/klipper/parity/fixtures/bed_mesh_probe.cfg` | PASS | PASS | PASS | PASS | PASS | PASS | PASS | PASS | Probe/bed-mesh; G28 homes via probe after endstop fix (issue #40 closed) |
| `tests/klipper/parity/fixtures/macros.cfg` | PASS | PASS | PASS | PASS | PASS | PASS | PASS | PASS | Jinja macro corpus |
| `tests/klipper/parity/fixtures/multi_extruder.cfg` | PASS | PASS | PASS | PASS | PASS | PASS | PASS | PASS | Multi-extruder |
| `tests/klipper/parity/fixtures/input_shaper_adxl.cfg` | PASS | PASS | PASS | PASS | PASS | PASS | PASS | PASS | Input shaping/ADXL |
| `tests/klipper/parity/fixtures/full_featured.cfg` | PASS | PASS | PASS | PASS | PASS | PASS | PASS | PASS | Long-tail inventory |

## Certified G-code export (execution-oracle validated)

The certified-export path (issues #63–#67) is a host-side capability
rather than a config-fixture parity row: it emulates stock upstream
execution deterministically and validates exported artifacts against
real upstream klippy in batch mode.

| Capability | Status | Evidence | Notes |
| --- | --- | --- | --- |
| Deterministic planner emulation (lookahead, junction deviation, mcr, extruder icv, PA smoothing) | PASS | `oracle_differential` ctest — 14/14 synthetic cases exact | original C++ implementation validated black-box against upstream; no upstream code copied |
| Modal G-code frontend semantics (G90/91, M82/83, G92, feedrate persistence, arcs) | PASS | same harness | upstream semantics verified per feature |
| Certified-export artifact execution matches upstream | PASS | `certified_export_validation` ctest — corpus perimeter/infill/wipe/arc/high-ratio all PASS | see drain-artifact note below |
| Extruder accel/velocity compliance enforcement via modulation | PASS | negative test: disabling caps yields 281 violations on high_ratio_wide | compliance is exact algebra `|r_e|·a_move ≤ limit`, enforced by construction |
| Double-compensation detectability (PA left active on target) | PASS | negative test: upstream PA=0.05 execution diverges on hundreds of ext rows | PA neutralization in the artifact header is load-bearing |

**Batch-mode drain artifacts (documented deviation source):** upstream
klippy batch mode force-drains its lookahead queue with end-stop
semantics when step generation catches up with print time (buffer-
management plumbing, not planning algorithm; on real hardware these
drains are host-timing dependent and inherently non-deterministic).
The oracle predicts artifact-free deterministic planning. Measured
impact on the validation corpus: exactly one 2-row zone in
high_ratio_wide, zero elsewhere; the differential harness detects
zones by their unique signature (upstream full stop where the oracle
carries nonzero junction velocity), still compares move geometry
strictly inside them, and fails on zone flooding.

## Evidence (P5.5, issue #29)

Two committed harnesses produce the evidence; both run offline against
the pinned upstream checkout (`dependencies/reference/klipper-upstream.VERSION`):

- `tools/klipper_parity/validate_upstream.py` — upstream
  `Printer._read_config()` acceptance (config parse cell).
- `tools/klipper_parity/dump_upstream.py` — upstream object/module-only
  names, gcode command names, and per-object `get_status` key names.
- `examples/klipper_parity_runner` (`klipper_parity_runner` binary) —
  master run of the same fixtures through `SimPrinter`
  (`device::SimulatedMcu` + `host::HostInstance`): startup result,
  objects, commands, status keys, probe output, and a `G28` +
  `GET_POSITION` motion probe.

Result: for every fixture, upstream and master agree on the loaded
object set (including factory-only `None` sections), the registered
command set, and the status key names — **identical across all 8
fixtures** (33–44 objects, 62–96 commands each).  The only status
remainder is `mcu.*` keys (`mcu_version`, `mcu_build_versions`,
`mcu_constants`, `mcu_kconfig`): upstream populates them during the
serial identify handshake the config-only harness never runs, while
master reports them after its (simulated) identify — not a behavioral
diff, recorded as PASS.

Output/errors cells: the runner probes `STATUS` and an invalid command
after `klippy:ready`; master emits the upstream-exact lines
`// Klipper state: Ready` and `// Unknown command:"<cmd>"` (formats
pinned by `gcode.py` and master dispatch unit tests).

Motion cell: `G28` + `GET_POSITION` under `SimulatedMcu`/`TrsyncEmu`.
All eight fixtures home and report positions in upstream format
(delta correctly reports Z=250 for top endstops).  `bed_mesh_probe.cfg`
homes via probe after the endstop motion-start fix (issue #40,
commit bd9026d) — verified `motion_probe: ok` at 3498a03.

## Per-fixture evidence

### minimal_cartesian.cfg

- Startup: READY both sides. Objects: 33 (+19 module-only). Commands: 70.
- Scenario: `STATUS` → `PARITY_INVALID_CMD` → `G28` → `GET_POSITION`.
- Output: `// Klipper state: Ready`, `// Unknown command:"PARITY_INVALID_CMD"`.
- Motion: G28 homes X/Y/Z; GET_POSITION reports zeroed homed position.
- Result: PASS (runner + upstream dump, commit 84d7789).

### corexy.cfg

- Startup: READY both sides. Objects: 33 (+19 module-only). Commands: 70.
- Scenario/output/motion identical shape to minimal_cartesian.
- Result: PASS.

### delta.cfg

- Startup: READY both sides. Objects: 33 (+19 module-only). Commands: 69.
- Motion: G28 homes three towers; GET_POSITION reports Z=250.000000
  (top endstop) — correct delta semantics.
- Result: PASS.

### bed_mesh_probe.cfg

- Startup: READY both sides. Objects: 36 (+19 module-only). Commands: 81.
- Motion: G28 homes via probe; GET_POSITION reports the homed position.
  Previously failed with `!! No trigger on stepper_y` (issue #40) —
  fixed by the endstop motion-start detection change (bd9026d).
- Result: PASS.

### macros.cfg

- Startup: READY both sides. Objects: 36 (+19 module-only). Commands: 74.
- Jinja corpus loads upstream-valid single-brace syntax; `{{ }}` remains
  a documented Tether extension (see dialect policy below).
- Result: PASS.

### multi_extruder.cfg

- Startup: READY both sides. Objects: 38 (+19 module-only). Commands: 76.
- Result: PASS.

### input_shaper_adxl.cfg

- Startup: READY both sides. Objects: 32 (+19 module-only). Commands: 62.
- Includes `input_shaper` and `adxl345` objects (bare `[adxl345]` loads
  via upstream-parity `load_config` registration, commit 84d7789).
- Result: PASS.

### full_featured.cfg

- Startup: READY both sides. Objects: 44 (+19 module-only). Commands: 96.
- Long-tail inventory fixture; `save_variables` writes
  `printer_vars.cfg` in cwd (gitignored).
- Result: PASS.

## Dependency/template conformance

Jinja2Cpp is evaluated separately before macro parity work. Required checks:
`if/elif/else`, `for` and `loop`, nested map/list/index/slice lookup,
comparison/arithmetic/boolean operators, `in`, `is defined`, common filters,
whitespace control, missing-key errors, and callable action functions.

### Jinja dialect policy (P4.1, issue #22)

Upstream `gcode_macro.py` builds `jinja2.Environment('{%', '%}', '{', '}')`:
expressions are single-brace `{ expr }`, blocks `{% ... %}`, comments
`{# ... #}`.  With that environment `{{ expr }}` is a `TemplateSyntaxError`.

**Decision: `{{ ... }}` is a documented Tether extension.**  The port's
normalizer rewrites upstream single-brace expressions to jinja2cpp's native
`{{ }}` delimiters and additionally accepts literal `{{ ... }}` blocks.
This is provably additive: upstream-valid templates only use `{`/`{%`/`{#`
delimiters, whose normalization is unchanged, so no upstream-valid template
can render differently.  `{% action_* %}` used as a block tag remains a
syntax error, matching upstream (actions are callables inside expressions
only).  Pinned by `TemplateEngineTest.DoubleBraceIsDocumentedExtension` and
`TemplateEngineTest.InvalidSyntaxRejected`.
