# AGENTS.md - Project Guide for AI Agents

## Project Overview

TetherKlipper is the Klipper-compatible protocol stack for the
[Tether](https://github.com/TetherMotion/tether) motion framework, extracted
from the Tether monorepo (full git history preserved). It implements the
Klipper wire protocol, the klippy host object model, G-code execution, the
Moonraker-compatible UDS/HTTP APIs, and the native HTTP/WebSocket server for
Mainsail/Fluidd — so stock Klipper frontends work against Tether-driven
machines, and Klipper MCU firmware (incl. master) can be hosted/emulated.

Tether provides the motion kernel, fieldbus stacks (EtherCAT/CiA/Modbus/FSoE),
g-code pipeline, and export components via `find_package(Tether)`.

## Build Commands

> **Parallelism limit:** Always use `-j8` max when invoking `cmake --build`.

```bash
# Fetch submodules first (jinja2cpp + *-lite deps, fmt, glaze, eigen,
# magic_enum, argparse, atomic_queue, expected, rapidjson)
git submodule update --init --recursive

# Configure — auto-detects ../Tether/build (sibling checkout)
cmake --preset default
cmake --build build -j8

# Library + examples only (faster iteration)
cmake --preset no-tests && cmake --build build-notests -j8

# Explicit Tether package selection
cmake --preset tether-build       # ../Tether/build
cmake --preset tether-install     # ~/.local/tether
```

Requires a configured Tether build or installed Tether package
(`-DTether_DIR=`). Tether exports its targets into its build tree
(`build/TetherTargets.cmake`) and shared libs carry `$ORIGIN` RUNPATH, so no
`cmake --install` is needed for sibling development.

## Test Commands

```bash
# All tests (per-domain binaries; ~2500 tests)
cd build && ctest -j8

# Exclude the slow real-time thermal suite (~6 min)
ctest -j8 -E 'ThermalIntegration'

# A specific suite/binary
./build/bin/tests/tether_klipper_features_tests --gtest_filter='KlippyUdsTest.*'
./build/bin/tests/tether_klipper_core_tests --gtest_filter='*Fuzz*:*Property*'
./build/bin/tests/tether_klipper_master_tests --gtest_print_time=0
./build/bin/tests/tether_klipper_http_tests
```

The suite is split into per-domain binaries so a header edit only rebuilds
the affected quarter:

| Binary | Contents |
|--------|----------|
| `tether_klipper_core_tests` | protocol/dict/config/transport/parsers + unmatched files |
| `tether_klipper_master_tests` | all `test_klipper_master_*` MCU-emulation e2e tests |
| `tether_klipper_motion_tests` | steppersync/stepcompress/trapq/toolhead/extruder/thermal/tmc/calibration |
| `tether_klipper_features_tests` | e2e/tier/feature, reliability, uds/service, display/led, misc |
| `tether_klipper_http_tests` | Drogon HTTP/WebSocket server tests |
| `tether_klipper_modbus_tests` | klp Modbus-object bridge (needs Tether modbus) |

Grouping lives in `tests/CMakeLists.txt` (`_klipper_test_groups`); unmatched
test files land in `core` automatically.

## Architecture

See `docs/KlipperArchitecture.md` for the module dependency diagram,
threading model, and performance characteristics.

### Key Layers (top to bottom)

1. **host::Printer / HostInstance** — Production host: loads printer.cfg,
   wires modules, runs the `Reactor` loop, owns `GCodeDispatch` + `get_status()`
2. **KlippyServer + KlippyServerMaster** — Moonraker service layer; the
   bridge mirrors master state into the server object registry (temporary)
3. **KlippyUdsServer** — Thin UDS transport (delegates to KlippyServer)
4. **KlippyHttpServer** — Thin HTTP/WebSocket transport for Mainsail/Fluidd (delegates to KlippyServer)
5. **KlippyHost** — MCU communication client
6. **MotionTranslator** — MotionPlan to queue_step translation
7. **KlipperDevice** — Device-side protocol handler (implements `IKlipperDevice`)
8. **Transport** — Byte-stream abstraction (loopback, pipe, TCP)

### Native HTTP/WebSocket Server (tether_klipper_http)

The `tether_klipper_http` component implements the full Moonraker HTTP +
WebSocket API directly in C++, eliminating the need for a separate Moonraker
process between Tether and Mainsail/Fluidd frontends.

**Key design:**
- Uses Drogon as the HTTP/WebSocket framework and Glaze for JSON serialization
- Delegates all 120+ endpoint handlers to the shared `KlippyServer` via `callEndpoint()`
- `GlazeAdapter` converts between `JsonValue` (KlippyServer) and `glz::generic` (Glaze JSON)
- `JsonRpcDispatcher` maps dotted JSON-RPC method names (e.g. `server.info`) to
  slash-style UDS method names (e.g. `server/info`)
- `WsSessionManager` tracks WebSocket client sessions and subscriptions
- `NotificationBridge` implements `NotificationSink` to fan out events to WS clients
- `KlippyWsController` is a Drogon WebSocketController for the `/websocket` endpoint

**Build:** Requires Drogon **and** jsoncpp system-wide
(`apt install libdrogon-dev libjsoncpp-dev`). Auto-enabled when both are
found (`TETHER_KLIPPER_HTTP=OFF` to disable). Stub CMake find modules for
Drogon's optional DB dependencies live in `cmake/drogon_compat/`.

### Interface Boundaries

- `IKlipperDevice` — Abstract device interface (breaks klippy->device coupling)
- `IByteStreamTransport` — Abstract transport interface
- `MotionBlockSink` — Abstract motion block consumer

### Transport-Agnostic Server Architecture

`KlippyServer` holds all business logic (endpoint handlers, state management,
data stores). Transport layers are thin wrappers:

- `KlippyUdsServer` — UDS transport (socket lifecycle, frame parsing, UDS subscriptions)
- `KlippyHttpServer` — HTTP/WebSocket transport (Drogon routes, JSON-RPC, WS sessions)

Both transports share a single `KlippyServer` instance. See
`examples/matrix_teststand_host.cpp` + `WebUiHelpers.*` for a complete example
running both transports and serving Mainsail/Fluidd static assets directly.

## Code Conventions

- C++23 (`-std=c++23`)
- Use `std::format` instead of string concatenation or `std::to_string`
- Use `std::ranges` algorithms where applicable
- Error handling: `std::expected<T, KlipperError>` for recoverable errors
- Logging: `KLIPPER_LOG_ERROR`, `KLIPPER_LOG_WARN`, `KLIPPER_LOG_INFO` macros
- Tests: Google Test (gtest), use `ASSERT_*` for setup, `EXPECT_*` for checks
- Header guards: `#pragma once`
- Namespaces: `tether::klipper::{layer}` (e.g., `device`, `klippy`, `motion`)

## Test File Organization

Tests are in `tests/klipper/` and use `file(GLOB)` to collect `*.cpp` files.
New test files are automatically picked up by CMake on re-configure.

### Test Categories

- `test_klipper_*.cpp` — Unit and integration tests
- `test_klipper_master_*.cpp` — master MCU-emulation end-to-end tests
- `test_klipper_error_paths.cpp` — Error-path and failure injection tests
- `test_klipper_fuzz.cpp` — Fuzz/property-based tests (VLQ, MessageBlock, JSON)
- `test_helpers.hpp`, `master_mcu_fixture.hpp`, `test_klipper_fake_clock.hpp` — shared fixtures
- `klipper/http/` — HTTP server unit tests (GlazeAdapter, JsonRpcDispatcher, WsSessionManager)
- `hardware/scripts/*.py` — hardware test scripts
- `modbus/test_klp.cpp` — Klipper-object Modbus bridge (`TETHER_MODBUS_KLIPPER`)

## Known Issues / Gotchas

- `ThermalIntegrationTest` tests take ~6 minutes total (real-time simulation)
- `test_klipper_tier_features.cpp` is the largest test file and could be
  split for better parallelization
- `LinuxCanHal.VcanLoopbackTest` (Tether side) is skipped when `vcan0` is
  not available
- jinja2cpp is pinned to a TetherMotion fork revision — `TemplateEngine.cpp`
  uses `jinja2::NoneValue`, which newer upstream revisions dropped. Do not
  bump the submodule casually; `dependencies/rapidjson` is pinned to 1.1.0
  for the same binding.
- `tether_klipper` links Tether components as PUBLIC deps, so consumers get
  the whole motion stack transitively — intended for this module.

## Synchronized multi-extrusion (#71)

The `motion_executor = tether` backend implements synchronized
multi-extrusion for an arbitrary number of extruders through a
**slot-per-extruder axis model**:

- Extruder `<n>` permanently owns axis slot `3+<n>` (extruder = 3,
  extruder1 = 4, ...) in the ceiling-12 executor — up to 9 extruders.
- Positions are continuous machine coordinates **per slot** — independent
  across extruders. There is no shared logical E and no rebase anywhere:
  ACTIVATE_EXTRUDER only retargets which slot receives unmixed E deposits
  (host-level routing in `gcode_move`), so switching needs no drained
  state and never disturbs filament positions.
- `machineDim` grows dynamically (`MotionExecutor::setMachineDim`) as
  extruders register; cost scales with the machine's real axis count, not
  the ceiling.
- Extruders register as stable extra axes at config load
  (`ToolHead::addExtraAxis`, index = declared extruder number — never
  registration order, so fixture/config construction sequences converge).
- Per-extruder hardware limits: each slot carries its own extruder's
  `max_extrude_only_velocity/accel` (`allExtruderLimits` in ToolHead).
- Per-slot pressure advance: independent cross-window PA chain per
  extruder (`paChains_[slot]`), per-slot planner feedforward coupling —
  synchronized extrusion constrains and compensates every extruder by its
  own live config.

### Mixing interface

`SET_EXTRUDER_MIX WEIGHTS=w0,w1,...` (extension, no upstream equivalent):
commanded E deltas distribute across extruder slots scaled by weight.
Weights are multipliers, NOT normalized fractions (unlike Marlin M163,
which normalizes internally) — `WEIGHTS=1,1` extrudes the full commanded
distance on both extruders (total = E x sum(weights)); use
`WEIGHTS=0.5,0.5` for a conserving 50/50 mix. Bare `SET_EXTRUDER_MIX` resets to
upstream-exact active-only behavior. Mix state is saved/restored with
`SAVE_GCODE_STATE`/`RESTORE_GCODE_STATE`.

### Implementation notes / traps

- The angle-sync correction for extruding arcs must iterate the full
  ceiling width — slots beyond index 3 participate in synchronization
  (`TetherBackendSyncedPlan::positionAt`/`velocityAt`).
- Test fixture trap: absolute extrusion coordinates make repeated
  identical E values zero-delta moves — mixing tests must use M83
  (relative) or monotonically increasing absolute coordinates.
- Test fixture trap: `ASSERT_NO_THROW` inside a value-returning lambda
  silently deduces void and the lambda never compiles — the stale binary
  then masquerades as implementation bugs.
- `removeExtraAxis` reorders slots and is incompatible with the stable
  model; extruders are never removed in practice.

## Pressure advance and feedforward-coupled velocity planning

Pressure advance (PA) offsets the extruder position by `PA·v_e`, so the
physical extruder demand is the nominal kinematics amplified by the PA
derivative chain: velocity demand `v + c·a`, accel demand `a + c·j`, jerk
demand `j + c·s`. PA is applied post-planning in all application paths
(host trapq port, `MotionTranslator` analytical/sampled), so without
planner coupling the physical demand can exceed configured extruder
limits invisibly (measured +13% velocity / +32% accel at PA=0.1).

Tether implements planner-side **coupled constraints** in the Pareto
analytical planner (`AxisLimits::velocityFeedforward[i]` per axis +
`feedforwardRequiresOtherAxes[i]` gate reproducing the classic PA-on-print-
moves-only semantics). Any axis can couple — multiple extruders, A/B/C
axes — stationary axes self-exempt on pieces they don't move. The
constraint evaluation applies physical-demand algebra in
`accelBoundsFromCoeffs`/`etaBoundsFromCoeffs`/`coupledVelocityFeasible`:
the accel constraint's effective tangent coefficient becomes
`T + 3c·κ·v`, the uncontrolled jerk term is worst-cased by the
**pulse-realizable jerk** `min(j, √(a·snap))` (NOT the raw jerk limit —
that makes realistic configs infeasible), jerk constraints are tightened
by `|c·T|·snapBudget` (geometric snap neglected — needs 4th-order path
derivatives, same limitation as per-axis snap generally). Sound but
conservative (worst-case sign alignment) — measured ~1.5× duration cost
where 5% would physically suffice; use the certifier for exact feedback.

`PhysicalDemandCertifier.hpp` (`certifyPhysicalDemand(plan, limits)`)
evaluates the FINISHED profile exactly — instantaneous v/a/j per axis —
and reports physical peaks, utilization, violations. Complements the
conservative planning with exact measurement; regression-tests its
soundness.

CRITICAL structural fix that came with this: degree-1 (straight) pieces
previously had NO interior authority evaluation points (envelope
candidates are endpoints only, excluded from the interior pass), so
per-axis accel/jerk limits were never enforced on straight moves at all.
`ExactEnvelope` now emits a midpoint authority probe for degree-1 pieces
(coefficients are position-invariant there — one probe exactly represents
the piece).

**Non-linear laws** (power-law, Cross-WLF) couple exactly through the
`FeedforwardLaw` interface (`motion_planner/FeedforwardLaw.hpp`) — the
mathematical interface between compensation and planning. All PA models
are velocity-dependent position offsets `f(v)`; the demand chain
generalizes to `v+f′a` / `a+f′j+f″a²` / `j+f′s+3f″aj+f‴a³`. The accel
constraint stays analytically solvable as a quadratic inequality in the
control variable a (`quadraticSlackInterval`; verified against
brute-force numerics). `AxisLimits::feedforwardLaws[i]` holds the law
object; `buildFeedforwardLaw` (MotionTranslator.hpp) converts PA configs
— power-law algebraic, Cross-WLF as a spline of the exact pressure
inversion with the grid truncated at the exact clamp-entry point
(fitting the flat clamp region rings — phantom h dominates h·a²).
CRITICAL coverage design: piece-uniform bounds transit a VELOCITY RANGE,
so instantaneous-evaluation-at-probe provably escapes (the clamp zeroes
derivatives at cruise — the whole amplification once vanished). Laws
must implement worst-case queries: `evalAtMaxGain`, `maxAbsSecondDeriv`,
`maxAbsThirdDeriv` over (0, vMax]; the accel constraint evaluates both
±hmax sign extremes — rigorous since coefficients are linear in h.
Power-law low-end regularization (secant continuation below vReg=1mm/s)
is the physical zero-shear Newtonian continuation — raw power gain
diverges for n<1 and is unconstrainable by definition. Pitfall:
`evalAtMaxGain` for shear-thinning must evaluate INSIDE the linearized
region — the power-side derivative at vReg is n× smaller than the frozen
secant gain (regression pinned). The application side applies the RAW
power law — the planner law is a regularized model of it; residual
mismatch bounded at very low flow, documented in the full docs.

Limitations: coupling only in the Pareto planner (SCurve is path-level
only). Full docs: `docs/extrusion/PressureAdvance.md` (Tether repo).
Tests: `CoupledFeedforwardConstraintTests.cpp` (Tether side),
`KlipperDispatcherCoupling.*` in `test_klipper_extrusion_compensation.cpp`
(PA-gated — needs `TETHER_ENABLE_PRESSURE_ADVANCE=ON`, which is the
default).

### Klippy-side PA integration

`max_extrude_only_velocity`/`max_extrude_only_accel` wire as real E-axis
per-axis limits (upstream applies them to extrusion-only moves only and
leaves printing moves unconstrained; Tether treats them as the hardware
limits they physically are). `MotionDispatcher::setPressureAdvanceConfig`
centralizes the coupling sync — while PA is active it sets
`velocityFeedforward[3]` + the gate AND switches the profiler to
ParetoTimeEnergy (SCurve is path-level only and would silently ignore
coupling); disabling PA restores the caller-configured profiler. Applies
at construction AND runtime SET_PRESSURE_ADVANCE — each move builds its
MotionPlanBuilder from the live config, so sync takes effect next move.
Inspect via `activeProfilerType()`/`activeLimits()`. Cross-WLF LUT
provisioning: `MotionTranslator::setPressureAdvanceConfig` lazily builds
the {Q,T}→P table from the configured rheology when the caller supplied
none (flow axis 0.5–60 mm³/s geometric, temp 170–260°C) so application
and law share one instance; the klipper config keys cross_wlf_* +
nozzle_diameter feed it. In the klippy host, `[extruder]` parses the same
keys through `ExtruderStepper::pressureAdvanceConfig()`. Non-linear
models require `motion_executor = tether` (the trapq kinematics are
linear-only); the tether backend captures immutable per-window
compensation snapshots, uses the nonlinear feedforward law as its
continuous application-side offset model, and flushes already emitted
windows before runtime model/coefficient changes take effect.

## Non-Newtonian Extrusion Compensation

Tether extends Klipper's pressure advance with non-Newtonian rheology models
(power-law, Cross-WLF) and flow-adaptive heater control. The flow-adaptive
heater controller uses a **three-state thermal model** (heater block → sensor →
melt zone) with a Luenberger observer that corrects the state estimate from
the real thermistor reading. See `docs/extrusion/` in the Tether repo for
full documentation.

### Key source files

- Tether `include/tether/control/extrusion/` — Rheology models, PA models, thermal observer, flow-adaptive heater, deconvolution controllers
- `include/tether/klipper/motion/ExtrusionFlowTracker.hpp` — Shared flow tap
- `include/tether/klipper/motion/MotionTranslator.hpp` — PA offset application (3 models)
- `include/tether/klipper/objects/Thermal.hpp` — Heater flow-compensation hook

## LTI and LPV Deconvolution Controllers

Four deconvolution controllers for extrusion feedforward compensation
(implemented in Tether's `include/tether/control/extrusion/`):

- `LTIFrequencyDomainDeconvolver` — Baseline regularized spectral deconvolution (Tikhonov/Wiener)
- `OverlapAddLPVDeconvolver` — Gain-scheduled overlap-add for host-side planning
- `ARXLPVInverseFilter` — Time-domain IIR inverse for bare-metal MCU streaming
- `StateSpaceLPVInputEstimator` — State-space input estimation with Tikhonov-regularized matrix inversion

See `docs/extrusion/DeconvolutionControllers.md` and
`docs/extrusion/LPVDeconvolution.md` in the Tether repo.

### Klipper integration

`pressure_advance_model = lti_deconv` (with `deconv_dt`,
`deconv_impulse_response`, `deconv_lambda` in `[extruder]`) runs the
LTI frequency-domain deconvolver in the tether executor's extrusion
path: the Tikhonov-regularized inverse filter is computed once at
config time, normalized to unit DC gain (exact rest-to-rest filament
conservation), and applied as a continuous position convolution over
the committed trajectory — structurally the input-shaping machinery on
the E axis, with the same generation-frontier discipline (starved
regions regenerate once input commits; scan margins carry the kernel
reach). The compensation model selector makes deconvolution mutually
exclusive with classic PA by construction — exactly one algorithm is
active at a time. Runtime `SET_PRESSURE_ADVANCE MODEL=lti_deconv`
requires the impulse response in the configuration (identification
data is not runtime-supplied) and fails loudly otherwise. Known
limitation: deconvolution is not planner-coupled in this slice — its
demand amplification is time-domain pre-actuation, not a velocity-
dependent position offset, so neither the scalar coefficient nor the
feedforward-law algebra models it; conservative planner-side demand
bounding is future work. The LPV controllers (OverlapAdd/ARX/state-
space) are not yet integrated — they need a pressure/flow observer
story that does not exist yet.

## Native transformed geometry in the Tether executor (issue #75)

With `motion_executor = tether`, bed-mesh moves no longer rasterize the
transformed path into upstream compatibility chords. `BedMesh` compiles
the full XYZE transform directly into kernel NURBS and `ToolHead` queues
it through `MotionBackend::moveNurbs` / `MotionExecutor::moveNurbs`:

- Straight lines are analytically exact piecewise-quadratic non-rational
  NURBS. Inside one bilinear mesh cell z(x,y) is quadratic along the
  line; mesh-cell crossings are full-multiplicity knots because the
  bilinear surface is only C0 there.
- Arcs are adaptive cubic Hermite NURBS in normalized angular progress.
  Mesh-cell circle/grid intersections are exact derivative breakpoints.
  Logical Z and E remain exactly linear in circular angle; mesh Z is
  fitted adaptively. The certificate is the scalar cubic-Hermite
  remainder `max|f^(4)| h^4/384`, using the exact trigonometric
  coefficients of bilinear mesh height composed with the circle. Thus
  the bound covers every parameter value rather than being a dense-sample
  maximum. Configure it with `[bed_mesh] transformed_geometry_tolerance`
  (default `0.0001` mm; must be > 0).
- Native transformed arcs are XY-plane only and require a constant
  bed-mesh fade factor over the move. Native geometry is used only when
  the transformed start is continuous with the physical executor chain;
  upstream fade transitions can be discontinuous at move boundaries and
  deliberately remain on the compatibility path. Otherwise the
  compatibility path is used/rejected exactly as upstream. Non-native
  backends keep the upstream MoveSplitter/chord fallbacks.
- `ToolHead::moveNurbs` keeps the upstream `checkMove` contract by
  validating dense invisible proxy moves, but queues only the continuous
  curve. Feed conversion preserves Klipper spatial XYZ feed semantics
  while the executor geometry remains full-dimensional XYZE.
- `TetherMotionBackend::rawPositionAtPrintTime` is public diagnostic
  access to the nominal continuous trajectory (before MCU step
  quantization); regression tests use it to prove planned transformed
  arcs stay on the certified circle/mesh geometry.

## Runtime extruder switching (issue #71 phase A)

`ACTIVATE_EXTRUDER` works on the tether executor path with upstream
`toolhead.set_extruder` semantics: the logical E axis adopts the newly
active extruder's own filament position (`extrudePos`, continuous
machine coordinates — G92 is a user-space offset layer in
`GCodeMove::basePosition`, so machine E coordinates never rebase
mid-motion). Implementation in
`TetherMotionBackend::activateExtruderStepper`:

- Every extruder stepper gets its own `AxisStepSource` binding; exactly
  one is the active E-axis consumer. Inactive extruders consume the
  window timeline WITHOUT emitting steps (idle-consume) — otherwise
  window expiry would block forever and reactivation would replay
  history.
- Switching is a rest-state operation: buffered lookahead is finalized
  transparently, and activation throws unless step generation has
  completed (upstream `ACTIVATE_EXTRUDER` flushes step generation
  first; toolchanges only ever happen while idle — mid-motion switches
  are physically meaningless since two filaments share one melt zone).
- Position continuity is invariant-based, not synced: a stepper's
  commanded mm always equals its physical filament position, which
  never changes while inactive, so rebasing logical E to the extruder's
  `lastPosition` is exact.
- Late-bound steppers (first activation mid-print) fast-forward their
  window cursor and clock past the drained history.
- PA coupling follows the ACTIVE extruder: `ToolHead::setExtruder`
  updates the extra-axes bookkeeping BEFORE backend activation because
  the PA provider reads `getExtruder()` dynamically; different per-
  extruder PA configs take effect on the next move. Regression tests:
  `RuntimeExtruderSwitchIsolatesAndRebases`,
  `ExtruderSwitchAppliesActiveExtruderPressureAdvance`.

## Corner dynamics at interior C0 knots (issue #76)

The bilinear bed mesh is genuinely tangent-discontinuous at cell
boundaries, so exact transformed geometry has hard interior corners.
The planner canonicalizes every multi-span NURBS input piece by
splitting it at interior tangent discontinuities (exact Bézier
control-net surgery in `NurbsCurve::splitAtTangentDiscontinuities` —
no fitting, no approximation; genuinely C1 multi-span curves such as
circular arcs pass through bitwise unchanged). The corner contract at
the resulting junctions is then uniform for piece boundaries and
interior knots alike:

- `exact_stop` (default): zero vector velocity at every genuine tangent
  discontinuity, including mesh-cell crossings. CNC-correct: any
  nonzero corner speed would be an instantaneous velocity-vector jump.
  This can be slow over steep meshes — that is the honest cost of exact
  geometry, not a bug.
- `junction_deviation`: the geometric Klipper model
  v² = a·δ·sin(θ/2)/(1−sin(θ/2)) with θ the INTERIOR angle (π straight,
  π/2 quarter turn, 0 reversal). Shallow corners admit large-radius
  blends within the deviation, so bed-mesh micro-corners pass at nearly
  unrestricted speed while true geometric corners slow appropriately and
  reversals stop. (The pre-#76 implementation used the complementary
  angle — micro-corners crawled at ~1 mm/s while near-reversals passed
  at full speed. Fixed; the executor regression suite pins both ends.)
- `path_blend_tolerance` > 0: corners are rounded geometrically within
  the certified tolerance — the defined escape from exact-stop cost for
  users who accept a bounded path deviation.

## Klipper↔Modbus bridge

`include/tether/modbus/klp/ModbusObjects.hpp` exposes klippy printer objects
as Modbus registers/coils (`ModbusSensorObject`, `ModbusOutputObject`,
`ModbusGcodes`). Header-only; enabled per-consumer via
`TETHER_MODBUS_KLIPPER=1`. Test: `tests/modbus/test_klp.cpp`
(`tether_klipper_modbus_tests`, built when Tether exports `tether_modbus`).

## Execution oracle and certified export (issues #63–#67)

`src/klipper/oracle/` implements a deterministic emulation of stock
upstream Klipper motion planning (lookahead, junction deviation, mcr,
extruder instant-corner-velocity, extrude-only classification, PA
smoothing), validated black-box against real upstream klippy batch
mode — original C++ from observed behavior, no upstream code copied.

- `tools/oracle_exec` — CLI: G-code → resolved trapezoid timeline CSV.
  `--phys-e DT` emits the PA-applied physical extruder timeline (the
  only channel where pressure advance is observable — trapq rows are
  nominal on upstream and oracle alike, since chelper applies PA at
  step generation).
- `tools/oracle_diff/run_differential.py` — differential harness;
  upstream checkout + venv required (see ctest vars below).
- `tools/certified_export` — integration driver: input G-code →
  baked-compensation artifact + embedded compliance certificate.
- `tools/certified_export_validate.py` — end-to-end suite (#67):
  compliance, fidelity pins, cost regression pins, upstream
  differential of artifacts, negative tests.
- ctest wiring: `-DKLIPPY_UPSTREAM_DIR=… -DKLIPPY_PYTHON=…` enables
  `oracle_differential` and `certified_export_validation`; without
  them a `certified_export_smoke` test still runs.

**Batch-mode drain artifacts:** upstream batch mode force-drains its
lookahead queue with end-stop semantics when step generation catches
up with print time (buffer-management plumbing — NOT part of the
planning algorithm; on real hardware the drains are host-timing
dependent and inherently non-deterministic, so no oracle can predict
them). Measured impact: isolated stop-and-restart rows (one 2-row
zone in high_ratio_wide, zero elsewhere in the corpus). The harness
detects zones by their unique signature — upstream start_v == 0
mid-stream where the oracle carries nonzero junction velocity —
suppresses velocity/timing divergence inside, still compares move
geometry strictly, and fails on zone flooding. Key flush-timing fact:
upstream arms the lookahead accumulator to BUFFER_TIME_HIGH (1.0s) at
construction and after every full drain, and to LOOKAHEAD_FLUSH_TIME
(0.150s) inside flush() — batch composition depends on both.

**Negative-test design notes:** caps disabled → violations must appear
(281 on high_ratio_wide, proving modulation is load-bearing); bypassed
PA neutralization → p99 physical-E velocity divergence ~4.6mm/s
(proving double-compensation detectable). The realistic
misconfiguration model is a nonzero SET_PRESSURE_ADVANCE surviving in
the stream — the certified artifact defends itself with ADVANCE=0 in
its header, so the test bypasses that line explicitly.

## Multi-axis ceiling instantiation (#71)

`TetherMotionBackend` instantiates `MotionExecutor<12>` (capacity ceiling)
with `machineDim = 4` — runtime compression makes planning cost identical
to a native dim4 instantiation (measured parity in Tether's
`machineprobe`); positions/limits vectors are ceiling-wide but only the
machine axes carry meaning. GOTCHA: axis-limit arrays are aggregate
`std::array<double, 12>` — a 4-element initializer leaves zeros in slots
4+, and zero limits there are a poison pill: compile-time-wide planner
algebra reads them and the whole plan clamps to a crawl (moves generate
only fractions of a mm per pump window). `makeExecutorLimits` fills
phantom slots with spatial values and the backend constructor guards
zeroed phantom slots; do not remove either. The extruder remains axis
index 3 with upstream Klipper feed semantics (spatial XYZ speed, E
slaved); extra-axis slots are wired in later #71 phases.

## Upstream parity

`tools/klipper_parity/` holds the parity tooling; `docs/KlipperParityMatrix.md`
tracks upstream-Klipper feature coverage.
`dependencies/reference/klipper-upstream.VERSION` pins the read-only
behavioral baseline (upstream Klipper is GPL — master code is implemented
from observed behavior, not copied; see `KLIPPER-PLAN.md` notes in history).
