# KLIPPY-074 — Hardware validation campaign

This directory contains the scaffolding for the hardware validation
campaign required by `KLIPPER-PLAN.md` §25.7 before the host2 klippy
reimplementation can be declared parity-complete.

> **Opt-in only.** Nothing here is registered with ctest, CMake, or CI.
> The runner is a shell script invoked manually against real hardware.

## Campaign groups (§25.7)

| # | Group | Script | What it verifies |
|---|-------|--------|------------------|
| 1 | Upstream MCU firmware control | `scripts/scenario_mcu_firmware.py` | identify, config, clock sync, stepping, endstop, ADC, PWM, shutdown, restart against a real board running pinned Klipper MCU firmware |
| 2 | Tether device backend | `scripts/scenario_device_backend.py` | same scenarios against `KlipperDevice`/Tether motion backends over TCP |
| 3 | Homing / probing | `scripts/scenario_homing_probe.py` | endstop trigger, query state, timing — with real or electrically simulated endstops |
| 4 | Multi-MCU | `scripts/scenario_multi_mcu.py` | two MCU endpoints, independent clocks, per-MCU clock sync |
| 5 | Motion soak | `scripts/scenario_motion_soak.py` | sustained stepping, retransmit/buffer monitoring |
| 6 | I/O validation | `scripts/scenario_io_validation.py` | heater/fan PWM, ADC temp, servos, output pins, SPI/UART peripheral |
| 7 | Fault injection | `scripts/scenario_fault_injection.py` | packet loss/delay/corruption, unplug/replug, shutdown under faults |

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
"Known gaps" is closed) host2.  They are based on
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
```

Per-scenario scripts can also be run directly, e.g.
`python3 scripts/scenario_mcu_firmware.py --serial /dev/ttyACM0`.
Use `--set K=V` (repeatable) to supply board-specific command params the
scripts cannot guess (pin names/numbers, cycle ticks, sample counts).

### The wire client (`scripts/klippy_wire.py`)

A minimal stdlib-only klippy wire-protocol peer: block framing
(0x7e-synced, CRC-16/CCITT), signed-VLQ msgids/params, zlib+JSON data
dictionary, identify handshake, enumerate-aware command encode/decode,
and a simplified reliable sender (retransmit-until-ack).  It is **not**
host2 and **not** klippy — it exists so the campaign can exercise the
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

Last-run results are recorded in `LAST_RUN.md` (regenerated by the
runner) and `results/*.json` (per-check detail).

## Known gaps (read before declaring parity)

These are honest limitations discovered while building this campaign.
They are **documented, not fixed** — per ticket rules no `src/` or
`include/` changes were made.

1. **No production host2 binary.**  host2 (`src/klipper/host/`) is a
   library: `Printer::readConfig()` + reactor exist and are exercised by
   `tests/klipper/test_klipper_host2_*.cpp`, but there is no
   `klippy`-equivalent executable that loads `printer.cfg` and connects
   to a real serial/USB MCU.  Groups 3–7's *host-side* semantics
   (homing sequences, probe accuracy, secondary clock sync, g-code
   motion soak, trsync deadlines, endstop timeouts) therefore SKIP until
   such a binary lands.  The wire-level checks in groups 1–2, 5–7 run
   today.

2. **Msgid wire-format divergence for msgids 96–127.**  Upstream
   `msgproto.py` encodes msgids with the *signed* parameter VLQ
   (`PT_int32`): values ≥ 0x60 encode as two bytes, and a single byte
   0x60–0x7F decodes sign-extended (e.g. `0x64` → 68, not 100).
   Tether's `protocol::encodeMsgId`/`decodeMsgId`
   (`include/tether/klipper/protocol/Vlq.hpp`) uses an *unsigned* VLQ
   capped at 0x3FFF: it emits `0x64` for msgid 100, which real firmware
   decodes as 68.  Self-consistent inside Tether (host↔device tests
   pass), but **wire-incompatible with real klippy firmware for any
   dictionary containing msgids in [96,127]** — and real firmware
   dictionaries are larger than that.  `klippy_wire.py` implements the
   upstream encoding, so group-1 checks against real firmware are
   correct; host2 will need a fix before it can talk to real boards.
   *(Verify: `tests/klipper/hardware` was authored against upstream
   `msgproto.py` @ ce7002b; the divergence window is exactly
   msgids 0x60–0x7F.)*

3. **Pin parameter encoding may differ.**  Upstream firmware
   `config_*` commands take pins as *strings* (e.g. `pin=%*s` → "PC1");
   Tether's `StandardCommands` uses integer pin params (`pin=%c`/`%u`).
   The scripts are dictionary-driven and `--set` accepts either form,
   but host2's pin→wire resolution needs verification against real
   firmware dictionaries.

4. **Simplified reliable sender.**  `klippy_wire.py` retransmits
   unacked blocks on a fixed RTO and does not implement upstream's
   serialqueue windowing, adaptive RTO, or reqclock/minclock gating.
   Adequate for message-level validation; NOT adequate for timing-
   sensitive motion.  Motion soak (group 5) is therefore a wire-level
   approximation; true g-code soak needs host2.

5. **KlipperDevice peripheral coverage.**  `KlipperDevice` core handles
   identify/clock/oids/config/shutdown/stepper commands;
   `klipper_posdrive_sim` adds posdrive.  Endstop/ADC/PWM/digital-out
   peripherals require `registerPeripheral` + custom handlers that no
   standalone binary wires up yet — group 2/6 checks for those SKIP
   until a richer device binary exists.

6. **Restart coverage is transport-level.**  `shutdown` + close/reopen +
   re-identify proves the firmware comes back; it does not exercise
   host2's `MCURestartHelper`/`Printer::requestRestart` paths.

## Results log

`LAST_RUN.md` is regenerated by `run_hardware_tests.sh` on each run.
`results/<group>.json` holds per-check detail.  Commit both after a
campaign run (they are intentionally inside the repo per §25.7:
"last-run results must live under tests/klipper/hardware/").
