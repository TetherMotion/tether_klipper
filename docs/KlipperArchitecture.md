# Klipper Module Architecture

This document describes the architecture of the `tether_klipper` component,
which implements a Klipper-compatible host for Tether.

## Production topology

The production path is **master-native**: a `tether::klipper::host::Printer`
loads `printer.cfg`, wires MCU transports and host modules, and runs the
`Reactor` event loop.  Two service surfaces sit on top:

- `tether::klipper::http::KlippyHttpServer` — Moonraker-compatible HTTP +
  WebSocket API (Mainsail/Fluidd), served directly from master state.
- `klippy::KlippyServer` / `KlippyServerMaster` — the legacy UDS + service
  layer.  `KlippyServer` is printer-agnostic (objects registry, file roots,
  job history, auth); `KlippyServerMaster` is a **temporary bridge** that
  mirrors master `get_status()` snapshots into the server's object registry
  and routes gcode/print-control endpoints through master `GCodeDispatch`.
  It exists only so the full Moonraker surface keeps working while the
  HTTP-native path matures; new work should target `KlippyHttpServer`.

The legacy `KlippyInstance` facade (header-only orchestrator that owned a
`GCodeExecutor`, `PrinterObjectRegistry`, `KlippyState` and the whole
`PrinterObjects*` object graph) has been **removed**.  What remains in
`include/tether/klipper/klippy/` is the service/Moonraker layer
(`KlippyServer*`, `KlippyUdsServer*`, `JsonValue`, `PrinterObject` SPI,
`PrinterState(Machine)`, `GCodeParser`, `MultiMcuManager`) plus a few
standalone helpers (`FileSystemProvider`, `GCodeExportBridge`,
`BedMeshPrinterObject`).

## Module dependency diagram

```
        ┌────────────────────────────────────────────┐
        │           KlippyHttpServer (http/)         │  Moonraker HTTP/WS
        │         served from master get_status()     │
        └─────────────────────┬──────────────────────┘
                              │
   ┌──────────────────────────┼───────────────────────────┐
   │            KlippyServer + KlippyServerMaster          │  UDS/Moonraker bridge
   │   (objects registry ⇐ mirrored master snapshots)     │
   └──────────────────────────┬───────────────────────────┘
                              │
        ┌─────────────────────▼──────────────────────┐
        │      host::Printer / HostInstance           │  production host
        │   config load → modules → Reactor loop      │
        │   GCodeDispatch, get_status, gcode/script   │
        └───────┬───────────────────────┬────────────┘
                │                       │
     ┌──────────▼──────────┐   ┌────────▼───────────────┐
     │  host modules       │   │  MCU transports        │
     │  (kinematics,       │   │  (serial, CAN, file,   │
     │   toolhead, heaters,│   │   simulated, PTY)      │
     │   bed mesh, probes…)│   └────────┬───────────────┘
     └─────────────────────┘            │
                          ┌─────────────▼──────────────┐
                          │  KlipperDevice / protocol  │  MCU-side protocol
                          │  (data dict, command       │  handler + step
                          │   blocks, VLQ, CRC16)      │  generation
                          └────────────────────────────┘
```

### Layer dependencies (top to bottom)

1. **host::Printer / HostInstance** — top-level orchestrator. Loads the
   config (`host/ConfigFile`, `ConfigWrapper`), registers modules
   (`host/AllModules` + per-module files), and runs the `Reactor` loop.
   Owns `GCodeDispatch` for `gcode/script` and the `get_status()` object
   tree consumed by both HTTP and the UDS bridge.
2. **KlippyServerMaster** — temporary bridge attaching master state to the
   klippy service layer (see header doc for the full contract).
3. **KlippyServer / KlippyUdsServer** — Moonraker-oriented service layer.
   Printer-agnostic; all printer state arrives through registered
   `klippy::PrinterObject` adapters or the master bridge.
4. **KlipperDevice** — device-side protocol handler serving the data
   dictionary, command blocks and step generation to MCUs.
5. **Transport** — byte-stream abstraction (serial, pipe, file, PTY,
   loopback for tests).

### Key interface boundaries

- `klippy::PrinterObject` — SPI for objects exposed via UDS `objects/*`.
  Master objects are adapted through `MasterStatusObject`; builtin objects
  (webhooks, gcode_move, toolhead, configfile, pause_resume,
  virtual_sdcard, display_status) live in `PrinterObjectsBuiltin.hpp`.
- `klippy::JsonValue` — Moonraker/UDS protocol JSON type (~1400 uses in
  the service layer). Not a general JSON library.
- `host::Reactor` — single-threaded event loop; all master callbacks and
  timers run on it. UDS/HTTP endpoints post work back via
  `Reactor::post`.

## Threading model

```
┌─────────────────────────────────────────────────────┐
│              Reactor thread (master)                  │
│   Printer event loop: transports, timers, gcode     │
│   dispatch, get_status snapshots                     │
├─────────────────────────────────────────────────────┤
│              UDS event thread                        │
│   KlippyUdsServer: accept/read/dispatch/write        │
│   (recursive_mutex guards server state)              │
├─────────────────────────────────────────────────────┤
│              HTTP/Drogon threads                     │
│   KlippyHttpServer: Moonraker REST + WebSocket       │
└─────────────────────────────────────────────────────┘
```

- **Reactor** is single-threaded; all master objects are only touched from
  it. Cross-thread access goes through `Reactor::post` or the
  `KlippyServerMaster` alive-guarded callbacks.
- **KlippyUdsServer** uses `std::recursive_mutex`; endpoint handlers may
  call back into server methods.
- **KlippyServerMaster** status reads happen on the calling (UDS/HTTP)
  thread — the same cross-thread read profile the old facade objects had.
  Actions that touch master coroutines are posted to the reactor.

## Performance characteristics

- **Protocol**: VLQ-encoded message blocks, CRC-16 CCITT. Data-dictionary
  and command-table lookups are `O(log n)`.
- **master gcode dispatch**: coroutine-based; long-running commands
  (homing, mesh calibration) yield on the reactor.
- **UDS server**: hand-written JSON parser/serializer, single-threaded
  `poll()` loop, ~64KB read buffer per client.
- **HTTP server**: Drogon; JSON via glaze.

## Key design decisions

### 1. master is the production path

`host::Printer` + `Reactor` is the only supported runtime. The
`KlippyInstance` facade was removed once `KlippyServerMaster` could mirror
master state into the Moonraker service layer — no second object graph
exists anymore.

### 2. KlippyServerMaster is a temporary bridge

It exists to keep the full Moonraker surface (UDS objects/*, file
endpoints, job queue, users) working while `KlippyHttpServer` coverage
catches up. New endpoints should be implemented master-natively in the
HTTP layer; the bridge should shrink, not grow.

### 3. Printer-agnostic service layer

`KlippyServer` never sees `host::Printer`. It consumes `PrinterObject`
status snapshots and gcode callbacks — which is what made the facade
removal possible without touching the endpoint code.

### 4. Single-threaded reactor

All master state mutations happen on the reactor thread. This avoids
locking in the hot path; cross-thread service calls are marshalled
through posted callbacks with an alive-flag guard so the bridge can be
torn down in any order.

### 5. VLQ + CRC16 wire protocol

Unchanged from upstream Klipper: variable-length quantities minimize
wire overhead; CRC-16 CCITT detects corruption. MCU-facing behavior is
parity-tested against `dependencies/reference/klipper`.
