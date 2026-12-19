# AGENTS.md - Project Guide for AI Agents

## Project Overview

TetherKlipper is the Klipper-compatible protocol stack for the
[Tether](https://github.com/TetherMotion/tether) motion framework, extracted
from the Tether monorepo (full git history preserved). It implements the
Klipper wire protocol, the klippy host object model, G-code execution, the
Moonraker-compatible UDS/HTTP APIs, and the native HTTP/WebSocket server for
Mainsail/Fluidd — so stock Klipper frontends work against Tether-driven
machines, and Klipper MCU firmware (incl. host2) can be hosted/emulated.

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
./build/bin/tests/tether_klipper_host2_tests --gtest_print_time=0
./build/bin/tests/tether_klipper_http_tests
```

The suite is split into per-domain binaries so a header edit only rebuilds
the affected quarter:

| Binary | Contents |
|--------|----------|
| `tether_klipper_core_tests` | protocol/dict/config/transport/parsers + unmatched files |
| `tether_klipper_host2_tests` | all `test_klipper_host2_*` MCU-emulation e2e tests |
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

1. **KlippyInstance** — Top-level orchestrator (header-only)
2. **KlippyServer** — Business logic: endpoints, state, data stores (transport-agnostic)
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
- `test_klipper_host2_*.cpp` — host2 MCU-emulation end-to-end tests
- `test_klipper_error_paths.cpp` — Error-path and failure injection tests
- `test_klipper_fuzz.cpp` — Fuzz/property-based tests (VLQ, MessageBlock, JSON)
- `test_helpers.hpp`, `host2_mcu_fixture.hpp`, `test_klipper_fake_clock.hpp` — shared fixtures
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
nozzle_diameter feed it.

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

- **Config**: `[extruder]` keys `deconvolution_controller`, `deconvolution_enabled`,
  `deconvolution_lambda`, `lti_pad_to_power_of_two`, `overlap_add_block_size`,
  `overlap_add_overlap_ratio`, `arx_na`, `arx_nb`, `state_space_state_dim`,
  `state_space_input_dim`, `state_space_output_dim`
- **G-code**: `SET_DECONVOLUTION_CONTROLLER ENABLE=1 CONTROLLER=lti_freq LAMBDA=0.001`
- **Status object**: `deconvolution` exposes `controller`, `enabled`, `lambda`
- **Accessors**: `KlippyInstance::ltiDeconvolver()`, `overlapAddDeconvolver()`,
  `arxInverseFilter()`, `stateSpaceEstimator()`, `applyDeconvolutionSettings()`

## Klipper↔Modbus bridge

`include/tether/modbus/klp/ModbusObjects.hpp` exposes klippy printer objects
as Modbus registers/coils (`ModbusSensorObject`, `ModbusOutputObject`,
`ModbusGcodes`). Header-only; enabled per-consumer via
`TETHER_MODBUS_KLIPPER=1`. Test: `tests/modbus/test_klp.cpp`
(`tether_klipper_modbus_tests`, built when Tether exports `tether_modbus`).

## Upstream parity

`tools/klipper_parity/` holds the parity tooling; `docs/KlipperParityMatrix.md`
tracks upstream-Klipper feature coverage.
`dependencies/reference/klipper-upstream.VERSION` pins the read-only
behavioral baseline (upstream Klipper is GPL — host2 code is implemented
from observed behavior, not copied; see `KLIPPER-PLAN.md` notes in history).
