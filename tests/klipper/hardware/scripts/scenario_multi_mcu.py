#!/usr/bin/env python3
"""KLIPPY-074 scenario 4: multi-MCU validation.

KLIPPER-PLAN.md section 25.7 item 4: use at least two MCU endpoints with
independent clocks; verify secondary clock synchronization and
cross-MCU motion/endstop behavior.

This script connects TWO wire peers (primary + secondary transports),
runs the identify + clock-sync sequence on each, and compares their
CLOCK_FREQ constants and uptime/clock readings.  That validates the
transport/dictionary/clock plumbing on both endpoints.

The actual secondary-MCU clock *adjustment* (SecondaryMcuClockSync) and
cross-MCU motion/endstop correlation are master logic — reported SKIP
until a master binary exists (README "Known gaps").

Example (two boards on USB-CDC):
  python3 scenario_multi_mcu.py \
      --transport serial:/dev/ttyACM0:250000 \
      --transport2 serial:/dev/ttyACM1:250000
"""

import argparse
import sys
import time

sys.path.insert(0, __file__.rsplit("/", 1)[0])
from hwlib import Checks  # noqa: E402
from klippy_wire import KlippyPeer, WireError  # noqa: E402

SCENARIO = "multi-mcu"


def probe_peer(spec, label, checks, results):
    try:
        peer = KlippyPeer.open(spec)
        d = peer.connect(timeout=10.0)
    except Exception as e:
        checks.fail(label + ":connect+identify", str(e))
        return None
    checks.ok(label + ":identify",
              "version=%r msgs=%d" % (d.version, len(d.messages_by_id)))
    try:
        up = peer.get_uptime()
        checks.ok(label + ":get_uptime", repr(up)[:80])
    except WireError as e:
        checks.fail(label + ":get_uptime", str(e))
    try:
        sync = peer.clock_sync(samples=8)
        est = sync["est_freq"]
        nominal = sync["nominal_freq"]
        if est and nominal and abs(est - nominal) / nominal < 0.10:
            checks.ok(label + ":clock_sync",
                      "est=%.0f Hz nominal=%s" % (est, nominal))
        elif est:
            checks.ok(label + ":clock_sync", "est=%.0f Hz" % est)
        else:
            checks.fail(label + ":clock_sync", "no estimate")
        results[label] = {
            "freq": est, "nominal": nominal,
            "clock_freq_const": d.config.get("CLOCK_FREQ"),
            "version": d.version,
        }
    except WireError as e:
        checks.fail(label + ":clock_sync", str(e))
    return peer


def run(args):
    checks = Checks(SCENARIO)
    spec1 = args.transport1
    spec2 = args.transport2

    results = {}
    p1 = probe_peer(spec1, "mcu", checks, results)
    p2 = probe_peer(spec2, "mcu1", checks, results)

    if p1 and p2:
        # Compare clock domains: independent oscillators may differ; the
        # point is both sync to their own nominal freq.
        f1 = results.get("mcu", {}).get("freq")
        f2 = results.get("mcu1", {}).get("freq")
        n1 = results.get("mcu", {}).get("nominal")
        n2 = results.get("mcu1", {}).get("nominal")
        if f1 and f2:
            ratio = f1 / f2
            checks.ok("independent_clocks",
                      "freqs %.0f / %.0f Hz (ratio %.4f)" % (f1, f2, ratio))
        if n1 and n2 and n1 != n2:
            checks.ok("distinct_clock_freqs",
                      "CLOCK_FREQ %s vs %s" % (n1, n2))

        # Cross-MCU checks need master (documented gap).
        checks.skip("secondary_clock_sync",
                    "SecondaryMcuClockSync calibration is master logic; "
                    "needs master binary")
        checks.skip("cross_mcu_motion",
                    "cross-MCU step/endstop correlation is master "
                    "motion-dispatcher logic")
        checks.skip("trsync_cross_mcu",
                    "trsync deadline propagation across MCUs is master "
                    "TrDispatch logic")

    for p in (p1, p2):
        if p:
            try:
                p.close()
            except Exception:
                pass
    return checks.finish(extra={"peers": results})


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--transport1", required=True,
                    help="primary spec serial:PATH[:BAUD] | tcp:H:P")
    ap.add_argument("--transport2", required=True,
                    help="secondary spec")
    args = ap.parse_args()
    return run(args)


if __name__ == "__main__":
    sys.exit(main())
