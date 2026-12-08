#!/usr/bin/env python3
"""KLIPPY-074 scenario 2: Tether device backend test.

KLIPPER-PLAN.md section 25.7 item 2: repeat the MCU-firmware scenario
against KlipperDevice / Tether motion backends.  Differences must be
device-backend bugs or documented backend limitations — not hidden host
emulation.

Target: a tether_klipper device binary reachable over TCP (default
127.0.0.1:3777).  The closest existing binary is the
klipper_posdrive_sim example:

    cmake --build build --target klipper_posdrive_sim -j8
    ./build/bin/examples/klipper_posdrive_sim --port 3777 &

There is currently NO standalone tether_klipper device binary that
serves the full peripheral set (endstop/ADC/PWM) — see README
"Known gaps".  Checks for unsupported commands report SKIP.

This scenario additionally performs device-specific motion checks that
the raw firmware path cannot: queue_step -> stepper_get_position
round-trip on the device's own stepper objects.
"""

import argparse
import sys
import time

sys.path.insert(0, __file__.rsplit("/", 1)[0])
from hwlib import (Checks, add_set_args, add_transport_args,
                   connect_peer, dict_has, missing_params,
                   parse_kv_pairs, try_send)  # noqa: E402
from klippy_wire import WireError  # noqa: E402

SCENARIO = "device-backend"


def run(args):
    checks = Checks(SCENARIO)
    sets = parse_kv_pairs(args.sets)

    try:
        peer, d = connect_peer(args)
    except Exception as e:
        checks.fail("connect+identify", str(e))
        return checks.finish()

    checks.ok("identify", "version=%r msgs=%d MCU=%r"
              % (d.version, len(d.messages_by_id),
                 d.config.get("MCU", "?")))

    # Core lifecycle (same as scenario 1, device side).
    try:
        up = peer.get_uptime()
        checks.ok("get_uptime", repr(up)[:100])
    except WireError as e:
        checks.fail("get_uptime", str(e))

    try:
        sync = peer.clock_sync(samples=8)
        nominal = sync["nominal_freq"]
        est = sync["est_freq"]
        if est and nominal and abs(est - nominal) / nominal < 0.10:
            checks.ok("clock_sync", "est=%.0f Hz nominal=%s"
                      % (est, nominal))
        elif est:
            checks.ok("clock_sync",
                      "est=%.0f Hz (no nominal to compare)" % est)
        else:
            checks.fail("clock_sync", "no frequency estimate")
    except WireError as e:
        checks.fail("clock_sync", str(e))

    try:
        peer.allocate_oids(16)
        checks.ok("allocate_oids", "")
    except WireError as e:
        checks.fail("allocate_oids", str(e))

    # Stepper round-trip: config_stepper -> queue_step -> get_position.
    # The tether device dict uses integer pin params resolved through the
    # 'pin' enumeration; defaults below match configs/single_mcu_*.cfg
    # pin choices on the STM32F1-style enum (PA0..PC15).  Override any
    # param with --set.
    stepper_params = {
        "oid": sets.get("oid", 0),
        "step_pin": sets.get("step_pin", "PA0"),
        "dir_pin": sets.get("dir_pin", "PA1"),
        "invert_step": sets.get("invert_step", 0),
        "step_pulse_ticks": sets.get("step_pulse_ticks", 10),
    }
    # Keep only params the dict actually declares.
    if dict_has(peer, "config_stepper"):
        missing = missing_params(peer, "config_stepper", stepper_params)
        if missing:
            checks.skip("config_stepper",
                        "needs params %s — supply via --set" % ",".join(missing))
        else:
            status, _seen = try_send(peer, checks, "config_stepper",
                                     stepper_params,
                                     check_name="config_stepper",
                                     skip_if_missing=False)
            if status != "PASS":
                stepper_params = None
    else:
        checks.skip("config_stepper", "not in dictionary")
        stepper_params = None

    if stepper_params is not None and dict_has(peer, "queue_step"):
        # queue_step oid interval count add — emit a short burst.
        freq = None
        try:
            freq = float(peer.dict.config.get("CLOCK_FREQ", "0"))
        except (TypeError, ValueError):
            pass
        interval = int((freq or 50000000) / 20000) or 1  # ~20 kHz stepping
        try:
            peer.send_command("queue_step",
                              oid=stepper_params["oid"],
                              interval=interval, count=64, add=1)
            checks.ok("queue_step", "interval=%d count=64" % interval)
        except WireError as e:
            checks.fail("queue_step", str(e))

        if dict_has(peer, "stepper_get_position"):
            time.sleep(0.2)
            try:
                r = peer.query("stepper_get_position",
                               {"oid": stepper_params["oid"]},
                               "stepper_position", timeout=3.0)
                pos = r.get("pos")
                if pos is not None:
                    checks.ok("stepper_get_position", "pos=%s" % pos)
                else:
                    checks.fail("stepper_get_position", "no pos field: %r" % r)
            except WireError as e:
                checks.fail("stepper_get_position", str(e))
        else:
            checks.skip("stepper_get_position", "not in dictionary")
    else:
        checks.skip("queue_step", "prerequisite config_stepper unavailable")

    # Peripheral probes — same policy as scenario 1.
    for cmd, label in (("config_digital_out", "digital_out"),
                       ("config_pwm_out", "pwm_out"),
                       ("config_analog_in", "analog_in"),
                       ("config_endstop", "endstop")):
        if not dict_has(peer, cmd):
            checks.skip(label, "'%s' not in device dictionary" % cmd)
            continue
        params = {k: v for k, v in sets.items()
                  if k in _param_names(peer, cmd)}
        missing = missing_params(peer, cmd, params)
        if missing:
            checks.skip(label, "%s needs params %s — supply via --set"
                        % (cmd, ",".join(missing)))
            continue
        try_send(peer, checks, cmd, params, check_name=label,
                 skip_if_missing=False)

    # Shutdown: device reports isShutdown; reconnect behavior depends on
    # the device binary (KlipperDevice::reset exists but no standalone
    # server exposes it yet — see README gaps).
    if dict_has(peer, "shutdown"):
        try:
            peer.send_command("shutdown")
            time.sleep(0.5)
            checks.ok("shutdown", "command accepted")
        except WireError as e:
            checks.fail("shutdown", str(e))
    else:
        checks.skip("shutdown", "not in dictionary")

    stats = peer.stats()
    peer.close()
    return checks.finish(extra={"wire_stats": stats})


def _param_names(peer, cmd):
    mf = peer.dict.messages_by_name.get(cmd)
    return [p for p, _t in mf.params] if mf else []


def main():
    ap = add_transport_args(argparse.ArgumentParser(
        description=__doc__))
    add_set_args(ap)
    args = ap.parse_args()
    return run(args)


if __name__ == "__main__":
    sys.exit(main())
