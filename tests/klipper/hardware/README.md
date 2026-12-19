# Hardware validation campaign (klippy parity P7)

This directory contains the scaffolding for the hardware validation
campaign tracked by GitHub issue #6 (formerly `KLIPPER-PLAN.md` §25.7 /
ticket KLIPPY-074) before the master klippy reimplementation can be
declared parity-complete.  The campaign is executed by issue #39
(P7.3).

> **Opt-in only.** Nothing here is registered with ctest, CMake, or CI.
> The runner is a shell script invoked manually against real hardware.

## Campaign groups

| # | Group | Script | What it verifies |
|---|-------|--------|------------------|
| 1 | Upstream MCU firmware control | `scripts/scenario_mcu_firmware.py` | identify, config, clock sync, stepping, endstop, ADC, PWM, shutdown, restart against a real board running pinned Klipper MCU firmware |
| 2 | Tether device backend | `scripts/scenario_device_backend.py` | same scenarios against `KlipperDevice`/Tether motion backends over TCP |
| 3 | Homing / probing | `scripts/scenario_homing_probe.py` | endstop trigger, query state, timing — with real or electrically simulated endstops |
| 4 | Multi-MCU | `scripts/scenario_multi_mcu.py` | two MCU endpoints, independent clocks, per-MCU clock sync |
| 5 | Motion soak | `scripts/scenario_motion_soak.py` | sustained stepping, retransmit/buffer monitoring |
| 6 | I/O validation | `scripts/scenario_io_validation.py` | heater/fan PWM, ADC temp, servos, output pins, SPI/UART peripheral |
| 7 | Fault injection | `scripts/scenario_fault_injection.py` | packet loss/delay/corruption, unplug/replug, shutdown under faults |
| 8 | Host path | `scripts/scenario_host_path.py` | drives `tether_klippy` (`HostInstance` + reactor) end-to-end: startup→`klippy:ready`, M115/M114/G4/status polling, G28 homing + FORCE_MOVE over g-code |

Each script prints `PASS` / `FAIL` / `SKIP` per check and writes
`results/<group>.json`.  `SKIP` means the check could not run in the
current rig — it is not a pass, and the campaign is not green until every
row is PASS or an accepted SKIP documented below.

## Required hardware

Minimum viable rig (groups 1, 3, 5, 7):

- 1× STM32F103-class board ("blue pill") **or** RP2040 (Pi Pico),
  running Klipper MCU firmware built from the pinned commit
  `ce7002bedf37e938bb483572949f3703ac6476cb` (see
  `dependencies/reference/klipper-upstream.VERSION`).
- USB cable (USB-CDC, 250000 baud) or UART adapter (115200 baud).
- 3× microswitches (or jumpered GPIO) for X/Y/Z endstops.
- Optional: probe (inductive/microswitch), NTC 100k thermistors +
  ~4.7k–10k series resistors, LEDs/resistors on heater/fan pins instead
  of real heaters for bench safety.

Extended rig (groups 2, 4, 6):

- Second identical MCU board for multi-MCU (dual-MCU rig).
- TMC2209 drivers (optional variant `printer_tmc2209.cfg`).
- SPI or UART peripheral device for the SPI/UART check (e.g. an
  MCP2515, AS5048, or the TMC UART itself).
- For the Tether device backend: a host running
  `klipper_posdrive_sim` (see below).

## Board configurations (`configs/`)

| File | Rig |
|------|-----|
| `printer_single_mcu_stm32.cfg` | Single STM32F103, bare steppers, endstops, NTC sensors, fan, probe |
| `printer_single_mcu_rp2040.cfg` | Same on RP2040 (`gpioN` pins) |
| `printer_dual_mcu.cfg` | Two MCUs: motion+hotend on `[mcu]`, bed/fans/extras on `[mcu1]` |
| `printer_tmc2209.cfg` | Single MCU + TMC2209 UART drivers (8 µstep, sense resistors per datasheet) |
| `printer_motion_only.cfg` | Steppers + endstops only — safe infinite soak/fault rig |

All files follow stock klipper `printer.cfg` syntax and are intended to
be loadable by **both** upstream `klippy -i <cfg>` and (once the gap in
"Known gaps" is closed) master.  They are based on
`tests/klipper/parity/fixtures/minimal_cartesian.cfg` with real pin
names.

## Wiring notes

### Single-MCU rig (STM32F103)

- Step/dir/enable: PB0–PB9 per `printer_single_mcu_stm32.cfg`.
  Enable is active-low (`!PB2` etc.) — wire driver EN to the pin.
- Endstops: PC13/PC14/PC15, MCU pull-ups enabled (`^PC13`); switch
  between pin and GND.  For "electrically simulated" endstops, a GPIO
  jig or a wire moved by hand works — the scenario only needs pin_value
  transitions.
- Thermistors: 100k NTC from ADC pin (PC1/PC3) to 3.3 V, ~4.7k–10k
  resistor to GND (klipper default pull-up topology; verify against your
  board's ADC reference).
- Heater/fan pins (PC0/PC2/PC4): **do not connect mains heaters on the
  bench.**  Use an LED + ~1k resistor or a low-voltage resistive load.
  The io-validation scenario only needs the pin to toggle.
- Probe (PC6): optional; omit the `[probe]` section if absent.

### RP2040 rig

Same topology; pins are `gpio0`–`gpio29` per
`printer_single_mcu_rp2040.cfg`.  Only gpio26–29 are ADC-capable.

### Dual-MCU rig

Two independent boards (see `printer_dual_mcu.cfg`).  The secondary MCU
owns bed heater, part fan, case light.  Both connect to the host over
their own USB-CDC/serial endpoints.  Wiring between the MCUs is not
required — synchronization is host-mediated via clock sync.

### TMC2209 rig

Per-driver UART: `RX`/`TX` through 1k series resistors to the MCU UART
pins (PC7–PC10), `STEP`/`DIR`/`EN` to the stepper pins, `MS1/MS2` to GND
for 8 µstep, `DIAG` optional to a free MCU pin, `VREF` per datasheet for
the desired current (0.7–0.8 A run / 0.3–0.4 A hold in the config).

## How to run

Prerequisites: `python3` (stdlib only — no pyserial, no deps) and `bash`.

```bash
# List groups and effective transports
scripts/run_hardware_tests.sh --list

# Full campaign (defaults: MCU=/dev/ttyACM0 @250000, device=tcp:3777)
scripts/run_hardware_tests.sh all

# Single group against a specific board
scripts/run_hardware_tests.sh mcu-firmware --mcu serial:/dev/ttyACM0:250000
scripts/run_hardware_tests.sh homing-probe --mcu serial:/dev/ttyACM0:250000 \
    --set pin=PC13 --set pull_up=1 --seconds 15

# Device backend (needs klipper_posdrive_sim running)
cmake --build build --target klipper_posdrive_sim -j8
./build/bin/examples/klipper_posdrive_sim --port 3777 &
scripts/run_hardware_tests.sh device-backend --device tcp:127.0.0.1:3777
scripts/run_hardware_tests.sh io-validation --device tcp:127.0.0.1:3777 \
    --set pin=3 --set cycle_ticks=50000000

# Multi-MCU
scripts/run_hardware_tests.sh multi-mcu \
    --mcu serial:/dev/ttyACM0:250000 --mcu2 serial:/dev/ttyACM1:250000

# Motion soak (default 60 s)
scripts/run_hardware_tests.sh motion-soak --duration 300

# Fault injection (loss/delay/corruption probabilities tunable)
scripts/run_hardware_tests.sh fault-injection --mcu serial:/dev/ttyACM0:250000
#   script-level: scenario_fault_injection.py --loss 0.3 --delay 0.2 --corrupt 0.2

# Host path (tether_klippy end-to-end; builds the host itself)
cmake --build build -j8   # needs build/bin/tether_klippy
scripts/run_hardware_tests.sh host-path                # device backend (posdrive sim)
scripts/run_hardware_tests.sh host-path --backend upstream  # real linux MCU firmware
```

Per-scenario scripts can also be run directly, e.g.
`python3 scripts/scenario_mcu_firmware.py --serial /dev/ttyACM0`.
Use `--set K=V` (repeatable) to supply board-specific command params the
scripts cannot guess (pin names/numbers, cycle ticks, sample counts).

### The wire client (`scripts/klippy_wire.py`)

A minimal stdlib-only klippy wire-protocol peer: block framing
(0x7e-synced, CRC-16/CCITT), signed-VLQ msgids/params, zlib+JSON data
dictionary, identify handshake, enumerate-aware command encode/decode,
and a reliable sender porting upstream serialqueue send semantics (send
window, cumulative ack/NAK, adaptive RTO, reqclock/minclock gating —
see "Known gaps" item 2 for the remaining deltas).  It is **not**
master and **not** klippy — it exists so the campaign can exercise the
wire protocol against both real firmware and `KlipperDevice` today.

Transports: `serial:PATH[:BAUD]` (termios, incl. BOTHER for 250000),
`tcp:HOST:PORT`, `file:PATH`.

## Expected results

Per-check expectations are encoded in each scenario script; the summary
is:

- **mcu-firmware**: identify returns the firmware dictionary
  (version ≈ `ce7002b...`, `CLOCK_FREQ` = crystal freq); clock-sync
  estimate within 10 % of `CLOCK_FREQ`; `allocate_oids`/`get_config`/
  `get_status` respond; peripheral probes PASS when `--set` supplies the
  board's pins, else SKIP; `shutdown` followed by transport reopen +
  re-identify proves restart recovery.
- **device-backend**: same lifecycle checks against `KlipperDevice`;
  additionally `config_stepper → queue_step → stepper_get_position`
  round-trip.  Peripheral commands SKIP until a device binary registers
  them (see gaps).
- **homing-probe**: `endstop_query_state` returns `pin_value`
  transitions when the switch is toggled during the polling window.
- **multi-mcu**: both endpoints identify and clock-sync independently;
  distinct `CLOCK_FREQ` constants reported.
- **motion-soak**: continuous `queue_step` bursts for `--duration` with
  zero transport errors and nonzero stepper position progress; wire
  stats (retries/dropped/bad_crc) reported.
- **io-validation**: PWM updates accepted, ADC query returns
  `analog_in_state` values, digital-out/SPI/UART commands accepted or
  SKIPped per dictionary.
- **fault-injection**: queries still succeed under loss/delay/corrupt
  (via retransmit), re-identify after transport reopen, clean shutdown
  under loss.
- **host-path**: `tether_klippy` reaches `klippy:ready` against the
  chosen MCU peer; M115 reports `FIRMWARE_NAME:Klipper`, M114/G4/
  repeated M114 polls answer; `G28 X` homes when the peer can model an
  endstop (posdrive sim `TrsyncEmu`) and `FORCE_MOVE` is accepted by the
  host motion pipeline.  `--backend device` (default) runs
  `klipper_posdrive_sim` over a script-local PTY↔TCP bridge against the
  host's `/tmp/klipper_host_*` no-termios pipe transport.
  `--backend upstream` runs the pinned linux-process MCU firmware
  directly; its step/dir/endstop pins are real host GPIO lines, so
  FORCE_MOVE only runs when 9 free `/dev/gpiochip*` lines are
  accessible (root or udev), and G28 homing SKIPs because the test
  cannot toggle a physical endstop input.

Last-run results are recorded in `LAST_RUN.md` (regenerated by the
runner) and `results/*.json` (per-check detail).

## Known gaps (read before declaring parity)

These are honest limitations discovered while building this campaign.
They are **documented, not fixed**.  (The host-path group did surface
and fix one real host bug — `McuClockSync` uptime decode — and one
simulator gap — `klipper_posdrive_sim` lacked `TrsyncEmu`.)

1. **Scenario scripts drive `tether_klippy` — partially closed.**  The
   production klippy host executable exists (`tools/tether_klippy.cpp`,
   built as `tether_klippy` — `HostInstance` + reactor, an upstream
   `klippy.py` main() port).  Group 8 (`scenario_host_path.py`) now
   drives it end-to-end against both the `klipper_posdrive_sim` device
   backend (homing + FORCE_MOVE included) and upstream linux-process
   MCU firmware (startup/M115/M114/G4/polling + FORCE_MOVE when host
   GPIO lines are accessible).  Still open: probe/trsync deadline
   semantics on real hardware, multi-MCU host configs, g-code soak via
   the host path, and endstop-driven homing against the upstream
   linux-process firmware (needs a way to toggle its GPIO inputs).

2. **Reliable sender: serialqueue send semantics ported, host-side
   scheduling still absent.**  `klippy_wire.py` now implements upstream
   `serialqueue.c` send-side behavior: a 12-block unacked send window
   plus the `RECEIVE_WINDOW` byte gate, cumulative acks with duplicate-
   ack NAK fast retransmit, RFC6298 adaptive RTO (`srtt + 4*rttvar`,
   clamped [25 ms, 5 s]) with timeout backoff, and reqclock/minclock
   gating driven by `clock_sync()`/`set_clock_est()` (degrades to
   send-immediately when no clock estimate is known).  Remaining
   divergences: no trsync deadline scheduling, no notify_id completion
   tracking, no CAN bittime model, single FIFO (no command_queue
   priorities), no packing of multiple messages per wire block, and
   fault-injected drops still occupy window slots.  Motion soak
   (group 5) remains a wire-level approximation; true g-code soak with
   planner-side timing needs the host path in gap 1.

3. **KlipperDevice peripheral coverage.**  `KlipperDevice` core handles
   identify/clock/oids/config/shutdown/stepper commands;
   `klipper_posdrive_sim` adds posdrive.  Endstop/ADC/PWM/digital-out
   peripherals require `registerPeripheral` + custom handlers that no
   standalone device binary wires up yet (`klipper_gpio_pwm` exercises
   the peripheral *objects* only, not the wire protocol) — group 2/6
   checks for those SKIP until a richer device binary exists.

4. **Restart coverage is transport-level.**  `shutdown` + close/reopen +
   re-identify proves the firmware comes back; it does not exercise
   master's `MCURestartHelper`/`Printer::requestRestart` paths.

> Resolved since the campaign scaffolding was written (kept here for
> provenance): the msgid VLQ divergence for msgids 96–127 is fixed —
> `protocol::encodeMsgId`/`decodeMsgId` now use the signed `PT_int32`
> parameter VLQ matching upstream `msgproto.py` — and the pin-parameter
> warning was incorrect: upstream MCU firmware `config_*` commands take
> pins as integer codes (`pin=%u`, see `src/gpiocmds.c` @ ce7002b), same
> as `StandardCommands`.

## Results log

`LAST_RUN.md` is regenerated by `run_hardware_tests.sh` on each run.
`results/<group>.json` holds per-check detail.  Commit both after a
campaign run (they are intentionally inside the repo — the campaign
plan requires "last-run results must live under
tests/klipper/hardware/").
