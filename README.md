# TetherKlipper

Klipper-compatible protocol stack for the
[Tether](https://github.com/TetherMotion/tether) motion framework — extracted
from the Tether monorepo. Implements the Klipper wire protocol, the klippy
host object model, G-code execution, the Moonraker-compatible UDS/HTTP APIs,
and the native HTTP/WebSocket server for Mainsail/Fluidd frontends.

## What it provides

- **Klipper wire protocol** — MCU message encoding, VLQ, command dispatch,
  multi-MCU management, clock synchronization
- **Printer objects** — the full klippy object model: heaters, fans,
  extruders, bed mesh/leveling, probes, TMC drivers, LEDs, input shaper,
  firmware retraction, virtual sdcard, g-code macros, and more
- **G-code execution** — `GCodeDispatch` coroutine dispatcher, macro
  expansion, extended commands
- **klippy host emulation** — master `Printer`/`HostInstance`/`Reactor`
  stack running against `SimulatedMcu` or real Klipper MCU firmware
  (serial/PTY/file transports)
- **Servers** — `KlippyServer` (transport-agnostic business logic),
  `KlippyUdsServer` (Moonraker-compatible UDS), `KlippyHttpServer`
  (Drogon HTTP/WebSocket, 120+ endpoints)
- **Motion bridge** — `MotionTranslator`, IR motion dispatch, posdrive
  EtherCAT bridge example

## Dependencies

- **Tether** — consumed via `find_package(Tether)`; auto-detects a sibling
  `../Tether/build` tree (no install needed) or an installed package
  (`~/.local/tether`). See `cmake/TetherModule.cmake` in Tether.
- Vendored submodules: `jinja2cpp` (+ `*-lite` deps), `fmt`, `glaze`,
  `eigen`, `magic_enum`, `argparse`, `atomic_queue`, `expected`,
  `rapidjson`.
- System: zlib, libusb-1.0 (optional), Drogon + jsoncpp (optional, HTTP).

## Build

```bash
git submodule update --init --recursive
cmake --preset default        # auto-detects ../Tether/build
cmake --build build -j8

# Examples + tests only, or library-only iteration:
cmake --preset no-tests && cmake --build build-notests -j8
```

Presets: `default` (auto), `tether-build` (explicit sibling build tree),
`tether-install` (`~/.local/tether`), `no-tests`.

Test binaries land in `build/bin/tests/` (`tether_klipper_{core,master,
motion,features,http}_tests`); examples in `build/bin/`.

## Layout

```
include/tether/klipper/   Public headers (protocol, transport, klippy, host,
                          motion, objects, http, ...)
include/tether/modbus/klp/  Klipper-object Modbus bridge (header-only)
src/klipper/              Implementation (~175 TUs)
tests/klipper/            gtest suite (per-domain binaries)
tests/modbus/             klp bridge test
examples/                 klipper_* examples + gcode_motion_export +
                          matrix_teststand_host
tools/klipper_parity/     Upstream-parity tooling
docs/                     Klipper*.md design/parity docs
python_bindings/          _klipper pybind11 module + tether.klipper
```
