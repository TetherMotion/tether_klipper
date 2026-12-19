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
| `tests/klipper/parity/fixtures/minimal_cartesian.cfg` | PENDING | PENDING | PENDING | PENDING | PENDING | PENDING | PENDING | PENDING | Foundation fixture |
| `tests/klipper/parity/fixtures/corexy.cfg` | PENDING | PENDING | PENDING | PENDING | PENDING | PENDING | PENDING | PENDING | CoreXY kinematics |
| `tests/klipper/parity/fixtures/delta.cfg` | PENDING | PENDING | PENDING | PENDING | PENDING | PENDING | PENDING | PENDING | Delta kinematics |
| `tests/klipper/parity/fixtures/bed_mesh_probe.cfg` | PENDING | PENDING | PENDING | PENDING | PENDING | PENDING | PENDING | PENDING | Probe/bed-mesh |
| `tests/klipper/parity/fixtures/macros.cfg` | PENDING | PENDING | PENDING | PENDING | PENDING | PENDING | PENDING | N/A | Jinja macro corpus |
| `tests/klipper/parity/fixtures/multi_extruder.cfg` | PENDING | PENDING | PENDING | PENDING | PENDING | PENDING | PENDING | PENDING | Multi-extruder |
| `tests/klipper/parity/fixtures/input_shaper_adxl.cfg` | PENDING | PENDING | PENDING | PENDING | PENDING | PENDING | PENDING | PENDING | Input shaping/ADXL |
| `tests/klipper/parity/fixtures/full_featured.cfg` | PENDING | PENDING | PENDING | PENDING | PENDING | PENDING | PENDING | PENDING | Long-tail inventory |

## Per-fixture evidence format

For each fixture append sub-sections only after host2 can load it:

```markdown
### minimal_cartesian.cfg

- Objects: `mcu`, `toolhead`, `extruder`, ...
- Commands: `M104`, `G1`, `M400`, ...
- Scenario: `G28` → `G1 X10 Y10 E1` → `M400`
- Expected output: ...
- Expected errors: ...
- Motion decisions: ...
- Result: PASS/FAIL with commit/test evidence
```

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
