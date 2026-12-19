#!/usr/bin/env python3
"""KLIPPY-074 scenario 3: homing / probing validation.

KLIPPER-PLAN.md section 25.7 item 3: use real or electrically simulated
endstop inputs; verify trigger time conversion, retract, second homing,
probe accuracy, and timeout behavior.

What this script can do at the wire level:

  * config_endstop on an allocated OID (pin supplied via --set pin=NAME)
  * endstop_query_state polling -> pin_value transitions with timing
    (this is the raw material for trigger-time conversion checks)
  * endstop_home command (firmware-side homing assist) if the dict has it

What it cannot do: the actual homing *sequence* (retract, second homing,
probe accuracy, timeout policy) lives in master's Homing/Probe objects —
that coverage requires the master binary (see README "Known gaps").
Those rows are reported SKIP with the reason, not silently dropped.

Wiring: see configs/*.cfg comments — endstop pins are pulled up and
shorted to GND by a microswitch (or a GPIO jig / jumper wire).  The
'pull_up' config param must match the board (most klipper configs use
pull_up: ^PIN i.e. pull-up enabled).

Example:
  python3 scenario_homing_probe.py --serial /dev/ttyACM0 \
      --set pin=PC1 --set pull_up=1 --seconds 10
"""

import argparse
import sys
import time

sys.path.insert(0, __file__.rsplit("/", 1)[0])
from hwlib import (Checks, add_set_args, add_transport_args,
                   connect_peer, dict_has, missing_params,
                   parse_kv_pairs, try_send)  # noqa: E402
from klippy_wire import WireError  # noqa: E402

SCENARIO = "homing-probe"


def run(args):
    checks = Checks(SCENARIO)
    sets = parse_kv_pairs(args.sets)

    try:
        peer, d = connect_peer(args)
    except Exception as e:
        checks.fail("connect+identify", str(e))
        return checks.finish()
    checks.ok("connect+identify", "msgs=%d" % len(d.messages_by_id))

    # Allocate OIDs for the endstop object.
    oid = sets.get("oid", 24)  # arbitrary free OID region
    try:
        peer.allocate_oids(32)
        checks.ok("allocate_oids", "")
    except WireError as e:
        checks.fail("allocate_oids", str(e))
        return checks.finish()

    # Configure the endstop.
    cfg_params = {"oid": oid}
    cfg_params.update({k: v for k, v in sets.items()
                       if k != "oid"})
    # Fill any missing params the dict declares with safe defaults.
    if dict_has(peer, "config_endstop"):
        names = _param_names(peer, "config_endstop")
        for p in names:
            if p == "oid":
                continue
            if p == "pull_up":
                cfg_params.setdefault("pull_up", 1)
            elif p == "pin":
                pass  # must come from --set
    missing = missing_params(peer, "config_endstop", cfg_params) \
        if dict_has(peer, "config_endstop") else ["config_endstop"]
    if missing:
        checks.skip("config_endstop",
                    "needs params %s — supply pin via --set (see README)"
                    % ",".join(missing))
    else:
        status, _ = try_send(peer, checks, "config_endstop", cfg_params,
                             check_name="config_endstop",
                             skip_if_missing=False)
        if status != "PASS":
            checks.skip("endstop_query_state", "config_endstop failed")
            return checks.finish()

    # Poll endstop state for --seconds; report transitions.
    if not dict_has(peer, "endstop_query_state") or \
            not dict_has(peer, "endstop_state"):
        checks.skip("endstop_query_state", "not in dictionary")
    else:
        transitions = []
        last = None
        t0 = time.monotonic()
        deadline = t0 + args.seconds
        queries = 0
        while time.monotonic() < deadline:
            try:
                r = peer.query("endstop_query_state", {"oid": oid},
                               "endstop_state", timeout=1.0)
                queries += 1
                pv = r.get("pin_value")
                hm = r.get("homing")
                if pv != last:
                    transitions.append((time.monotonic() - t0, pv))
                    last = pv
            except WireError as e:
                checks.fail("endstop_query_state", str(e))
                break
            time.sleep(0.05)
        if queries == 0:
            checks.fail("endstop_query_state", "no responses")
        else:
            detail = "%d queries, %d transitions %s" % (
                queries, len(transitions), transitions[:8])
            if transitions:
                checks.ok("endstop_trigger_observed", detail)
            else:
                checks.skip("endstop_trigger_observed",
                            "no trigger seen in %.0fs window — toggle the "
                            "switch during the run" % args.seconds)
            checks.ok("endstop_query_state", detail)

    # endstop_home: firmware-side homing assist (upstream
    # MCU_endstop.home).  Requires clock/sample params — attempt only when
    # supplied via --set; otherwise SKIP.
    if dict_has(peer, "endstop_home"):
        hp = {"oid": oid}
        hp.update({k: v for k, v in sets.items() if k != "oid"})
        missing = missing_params(peer, "endstop_home", hp)
        if missing:
            checks.skip("endstop_home",
                        "needs params %s (clock/sample_ticks/...) — "
                        "master owns this sequence" % ",".join(missing))
        else:
            try_send(peer, checks, "endstop_home", hp,
                     check_name="endstop_home", skip_if_missing=False)
    else:
        checks.skip("endstop_home", "not in dictionary")

    # Host-side homing/probing semantics — documented gap.
    checks.skip("homing_sequence",
                "retract/second-homing/probe-accuracy/timeout are master "
                "Homing+Probe logic; needs master binary (see README gaps)")
    checks.skip("trigger_time_conversion",
                "endstop->print-time conversion is master McuEndstop/"
                "EndstopPhase logic; wire level only exposes raw "
                "pin_value/next_clock")

    peer.close()
    return checks.finish()


def _param_names(peer, cmd):
    mf = peer.dict.messages_by_name.get(cmd)
    return [p for p, _t in mf.params] if mf else []


def main():
    ap = add_transport_args(argparse.ArgumentParser(description=__doc__))
    add_set_args(ap)
    ap.add_argument("--seconds", type=float, default=10.0,
                    help="endstop polling window")
    args = ap.parse_args()
    return run(args)


if __name__ == "__main__":
    sys.exit(main())
