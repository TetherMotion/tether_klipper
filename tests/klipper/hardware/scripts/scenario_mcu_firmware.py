#!/usr/bin/env python3
"""KLIPPY-074 scenario 1: upstream MCU firmware control test.

KLIPPER-PLAN.md section 25.7 item 1: connect a host to a real board
running pinned Klipper MCU firmware (ce7002bedf37e938bb483572949f3703ac6476cb)
over serial/USB and verify identify, config, clock sync, stepping,
endstop triggering, ADC input, PWM output, shutdown, and restart recovery.

This script exercises the message-level subset that does not require
master's pin/rail resolution layer:

  * identify handshake + data dictionary download
  * get_uptime / get_clock clock sync sanity vs CLOCK_FREQ
  * allocate_oids / get_config
  * shutdown + transport reopen + re-identify (restart recovery)

Stepping / endstop / ADC / PWM need config_* commands whose pin
parameters are MCU/board specific.  The script attempts them when the
dictionary contains the commands AND all required params can be supplied
via --set K=V (repeatable).  Otherwise the check is SKIP with the missing
param list — see README "Known gaps" for why full coverage needs master.

Examples:
  # Real board on USB-CDC:
  python3 scenario_mcu_firmware.py --serial /dev/ttyACM0 --baud 250000

  # Same checks against a tether_klipper device backend over TCP:
  python3 scenario_mcu_firmware.py --tcp 127.0.0.1:3777
"""

import argparse
import sys
import time

sys.path.insert(0, __file__.rsplit("/", 1)[0])
from hwlib import (Checks, add_set_args, add_transport_args,
                   connect_peer, dict_has, missing_params,
                   parse_kv_pairs, try_send)  # noqa: E402
from klippy_wire import WireError  # noqa: E402

SCENARIO = "mcu-firmware"


def freq_ok(est, nominal):
    if not est or not nominal:
        return False
    return abs(est - nominal) / nominal < 0.10


def run(args):
    checks = Checks(SCENARIO)
    sets = parse_kv_pairs(args.sets)

    # -- connect / identify -------------------------------------------------
    try:
        peer, d = connect_peer(args)
    except Exception as e:
        checks.fail("connect+identify", str(e))
        return checks.finish()

    checks.ok("identify", "version=%r msgs=%d consts=%d"
              % (d.version, len(d.messages_by_id), len(d.config)))

    # -- uptime / clock sync ------------------------------------------------
    try:
        up = peer.get_uptime()
        checks.ok("get_uptime", "high=%s clock=%s" % (up.get("high"), up.get("clock")))
    except WireError as e:
        checks.fail("get_uptime", str(e))

    try:
        sync = peer.clock_sync(samples=8)
        nominal = sync["nominal_freq"]
        est = sync["est_freq"]
        if freq_ok(est, nominal):
            checks.ok("clock_sync", "est=%.0f Hz nominal=%s Hz"
                      % (est, nominal))
        else:
            checks.fail("clock_sync",
                        "est=%.0f Hz vs CLOCK_FREQ=%s (tol 10%%)"
                        % (est, nominal))
    except WireError as e:
        checks.fail("clock_sync", str(e))

    # -- allocate_oids -------------------------------------------------------
    if dict_has(peer, "allocate_oids"):
        try:
            r = peer.allocate_oids(16)
            checks.ok("allocate_oids", repr(r)[:120])
        except WireError as e:
            checks.fail("allocate_oids", str(e))
    else:
        checks.skip("allocate_oids", "not in dictionary")

    # -- config-phase commands ----------------------------------------------
    for cmd, resp in (("get_config", "config"), ("get_status", "status")):
        if dict_has(peer, cmd):
            try:
                r = peer.query(cmd, {}, resp, timeout=3.0)
                checks.ok(cmd, repr(r)[:120])
            except WireError as e:
                checks.fail(cmd, str(e))
        else:
            checks.skip(cmd, "not in dictionary")

    # -- peripheral probes (stepping / endstop / ADC / PWM) ------------------
    # These need pin parameters resolved for the specific board.  Each
    # probe lists its required dict params; values come from --set.
    probes = [
        # (check label, command, response, base params)
        ("digital_out_pwm", "config_digital_out", None, {}),
        ("pwm_out", "config_pwm_out", None, {}),
        ("analog_in", "config_analog_in", None, {}),
        ("endstop", "config_endstop", None, {}),
        ("stepper", "config_stepper", None, {}),
    ]
    for label, cmd, resp, base in probes:
        if not dict_has(peer, cmd):
            checks.skip(label, "'%s' not in dictionary" % cmd)
            continue
        params = dict(base)
        params.update({k: v for k, v in sets.items() if k in _param_names(peer, cmd)})
        missing = missing_params(peer, cmd, params)
        if missing:
            checks.skip(label,
                        "%s needs params %s — supply via --set (see README)"
                        % (cmd, ",".join(missing)))
            continue
        try_send(peer, checks, cmd, params, check_name=label,
                 skip_if_missing=False)

    # -- shutdown + restart recovery -----------------------------------------
    if dict_has(peer, "shutdown"):
        try:
            peer.send_command("shutdown")
            time.sleep(0.5)
            peer.close()
            time.sleep(1.0)
            # Reconnect: real firmware resets/re-enumerates; the transport
            # reopen + identify proves restart recovery.
            peer.connect(timeout=15.0)
            ver = peer.dict.version
            checks.ok("shutdown+restart", "re-identified, version=%r" % ver)
        except Exception as e:
            checks.fail("shutdown+restart", str(e))
            try:
                peer.close()
            except Exception:
                pass
    else:
        checks.skip("shutdown+restart", "'shutdown' not in dictionary")

    stats = peer.stats()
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
