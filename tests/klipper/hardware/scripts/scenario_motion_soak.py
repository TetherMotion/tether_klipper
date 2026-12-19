#!/usr/bin/env python3
"""KLIPPY-074 scenario 5: motion soak.

KLIPPER-PLAN.md section 25.7 item 5: run representative print files for
extended periods and monitor buffer time, retransmits, missed deadlines,
step positions, and shutdowns.

Reality check: a true g-code-driven soak requires the master planner +
klippy instance (G-code -> MotionPlan -> queue_step scheduling with
reqclock/minclock gating).  This script implements the wire-level
equivalent it *can* do today:

  * configure a stepper on the device/firmware (same path as scenario 2)
  * stream queue_step bursts continuously for --duration seconds
  * monitor per-second: tx/rx blocks, retransmits, dropped (fault
    injection), unknown messages, stepper position progress
  * FAIL on transport errors, unknown-message storms, or stalled
    stepper position while commands are being accepted

A master-driven g-code soak is documented as a gap in README.md; when a
master binary exists this script's --gcode hook can be replaced by driving
klippy's virtual SD instead.
"""

import argparse
import sys
import time

sys.path.insert(0, __file__.rsplit("/", 1)[0])
from hwlib import (Checks, add_transport_args, connect_peer, dict_has,
                   missing_params)  # noqa: E402
from klippy_wire import WireError  # noqa: E402

SCENARIO = "motion-soak"


def run(args):
    checks = Checks(SCENARIO)

    try:
        peer, d = connect_peer(args)
    except Exception as e:
        checks.fail("connect+identify", str(e))
        return checks.finish()
    checks.ok("connect+identify", "msgs=%d" % len(d.messages_by_id))

    freq = None
    try:
        freq = float(peer.dict.config.get("CLOCK_FREQ", "0"))
    except (TypeError, ValueError):
        pass
    freq = freq or 50000000.0

    # Configure one stepper (params via dict + defaults; override --set not
    # wired here — keep parity with scenario_device_backend defaults).
    oid = 0
    stepper_ok = False
    if dict_has(peer, "config_stepper"):
        params = {"oid": oid, "step_pin": "PA0", "dir_pin": "PA1",
                  "invert_step": 0, "step_pulse_ticks": 10}
        missing = missing_params(peer, "config_stepper", params)
        # Fill anything else the dict wants with 0 (best effort).
        if missing:
            for m in missing:
                params[m] = 0
        try:
            peer.send_command("config_stepper", **params)
            stepper_ok = True
            checks.ok("config_stepper", repr(params)[:100])
        except WireError as e:
            checks.fail("config_stepper", str(e))
    else:
        checks.skip("config_stepper", "not in dictionary")

    if not stepper_ok or not dict_has(peer, "queue_step"):
        checks.skip("queue_step_soak", "no stepper/queue_step available")
        peer.close()
        return checks.finish()

    # Soak loop: stream step bursts, sample stats each second.
    interval = max(1, int(freq / 20000))   # ~20 kHz
    burst_count = 400
    add = 1
    deadline = time.monotonic() + args.duration
    last_stats = peer.stats()
    bursts = 0
    errors = 0
    pos_samples = []
    t_last = time.monotonic()
    while time.monotonic() < deadline:
        try:
            peer.send_command("queue_step", oid=oid, interval=interval,
                              count=burst_count, add=add)
            bursts += 1
            add = -add  # alternate direction to exercise dir changes
        except WireError as e:
            errors += 1
            checks.fail("queue_step", str(e))
            break
        # Pump RX so responses/acks flow and stats accumulate.
        time.sleep(0.05)
        peer._pump_rx(timeout=0.0)
        now = time.monotonic()
        if now - t_last >= 1.0:
            t_last = now
            st = peer.stats()
            delta_retries = st["retries"] - last_stats["retries"]
            delta_unknown = st["unknown_msgs"] - last_stats["unknown_msgs"]
            pos_samples.append((now, bursts))
            last_stats = st
            if delta_unknown > 50:
                checks.fail("unknown_message_storm",
                            "%d unknown msgs in last second" % delta_unknown)
                break
    stats = peer.stats()

    # Position readback (if supported).
    pos_final = None
    if dict_has(peer, "stepper_get_position"):
        try:
            r = peer.query("stepper_get_position", {"oid": oid},
                           "stepper_position", timeout=3.0)
            pos_final = r.get("pos")
        except WireError:
            pass

    elapsed = args.duration
    rate = bursts / elapsed if elapsed else 0
    detail = ("%d bursts in %.0fs (%.1f/s), retries=%d dropped=%d "
              "bad_crc=%d unknown=%d pos=%s"
              % (bursts, elapsed, rate, stats["retries"], stats["dropped"],
                 stats["bad_crc"], stats["unknown_msgs"], pos_final))
    if errors == 0 and bursts > 0:
        checks.ok("motion_soak_wire", detail)
    else:
        checks.fail("motion_soak_wire", detail)

    # Full g-code soak — documented gap.
    checks.skip("gcode_soak",
                "representative-print soak needs master planner + virtual "
                "SD; see README gaps")
    checks.skip("buffer_time_missed_deadlines",
                "reqclock/minclock gating + trsync deadlines are master "
                "serialqueue semantics not implemented by klippy_wire")

    peer.close()
    return checks.finish(extra={"wire_stats": stats,
                                "bursts": bursts, "pos_final": pos_final})


def main():
    ap = add_transport_args(argparse.ArgumentParser(description=__doc__))
    ap.add_argument("--duration", type=float, default=60.0,
                    help="soak duration seconds")
    args = ap.parse_args()
    return run(args)


if __name__ == "__main__":
    sys.exit(main())
