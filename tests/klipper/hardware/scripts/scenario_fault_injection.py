#!/usr/bin/env python3
"""KLIPPY-074 scenario 7: fault injection.

KLIPPER-PLAN.md section 25.7 item 7: unplug/reset an MCU, corrupt/drop
loopback packets, delay responses, force endstop timeout, and verify
correct shutdown/error behavior.

This script injects faults at the wire client (klippy_wire supports
--loss/--delay/--corrupt and transport reopen):

  1. baseline get_clock — link healthy
  2. packet loss (e.g. 30%) — retransmit must recover; query still PASSes
  3. response delay (e.g. 200 ms) — PASS but slower
  4. bit corruption (e.g. 20%) — CRC rejects, retransmit recovers
  5. transport reopen (close+open = simulated unplug/replug at the
     driver level) — re-identify must succeed
  6. shutdown under loss — device/firmware must still process or the
     link must fail *cleanly* (no hang, no crash)

A real USB unplug can't be simulated in software; reopen() is the
driver-level equivalent (port close/open).  Physically unplugging the
board mid-run is covered by the same code path plus OS-level disconnect
events — see README.

Endstop-timeout behavior is master EndstopPhase/Homing logic — SKIP.
"""

import argparse
import sys
import time

sys.path.insert(0, __file__.rsplit("/", 1)[0])
from hwlib import Checks  # noqa: E402
from klippy_wire import KlippyPeer, WireError, open_transport  # noqa: E402

SCENARIO = "fault-injection"


def timed_query(peer, timeout=5.0):
    t0 = time.monotonic()
    r = peer.query("get_clock", {}, "clock", timeout=timeout, retries=8)
    return r, time.monotonic() - t0


def run(args):
    checks = Checks(SCENARIO)

    spec = args.transport
    # Baseline peer (no faults).
    try:
        peer = KlippyPeer.open(spec)
        peer.connect(timeout=10.0)
    except Exception as e:
        checks.fail("baseline_connect", str(e))
        return checks.finish()
    checks.ok("baseline_connect", "msgs=%d" % len(peer.dict.messages_by_id))

    try:
        r, dt = timed_query(peer)
        checks.ok("baseline_get_clock", "%.1f ms" % (dt * 1000))
    except WireError as e:
        checks.fail("baseline_get_clock", str(e))
        peer.close()
        return checks.finish()

    # -- packet loss ---------------------------------------------------------
    peer.loss_rate = args.loss
    try:
        r, dt = timed_query(peer)
        st = peer.stats()
        checks.ok("packet_loss_recovery",
                  "loss=%.0f%% -> response in %.0f ms, retries=%d"
                  % (args.loss * 100, dt * 1000, st["retries"]))
    except WireError as e:
        checks.fail("packet_loss_recovery", str(e))
    peer.loss_rate = 0.0

    # -- delayed responses -----------------------------------------------------
    peer.delay_s = args.delay
    try:
        r, dt = timed_query(peer)
        if dt >= args.delay * 0.8:
            checks.ok("response_delay", "%.0f ms >= delay %.0f ms"
                      % (dt * 1000, args.delay * 1000))
        else:
            checks.fail("response_delay",
                        "response %.0f ms faster than injected %.0f ms — "
                        "delay hook may not be applied"
                        % (dt * 1000, args.delay * 1000))
    except WireError as e:
        checks.fail("response_delay", str(e))
    peer.delay_s = 0.0

    # -- bit corruption ---------------------------------------------------------
    peer.corrupt_rate = args.corrupt
    try:
        r, dt = timed_query(peer)
        st = peer.stats()
        checks.ok("corruption_recovery",
                  "corrupt=%.0f%% -> response in %.0f ms, bad_crc=%d"
                  % (args.corrupt * 100, dt * 1000, st["bad_crc"]))
    except WireError as e:
        checks.fail("corruption_recovery", str(e))
    peer.corrupt_rate = 0.0

    # -- transport reopen (simulated unplug/replug) ------------------------------
    try:
        peer.transport.reopen()
        peer.identify(timeout=10.0)
        checks.ok("unplug_replug_reidentify",
                  "msgs=%d version=%r" % (len(peer.dict.messages_by_id),
                                          peer.dict.version))
        r, dt = timed_query(peer)
        checks.ok("post_replug_get_clock", "%.0f ms" % (dt * 1000))
    except Exception as e:
        checks.fail("unplug_replug_reidentify", str(e))

    # -- shutdown under adverse conditions ----------------------------------------
    peer.loss_rate = min(args.loss, 0.2)
    if "shutdown" in peer.dict.messages_by_name:
        try:
            peer.send_command("shutdown")
            time.sleep(0.5)
            checks.ok("shutdown_under_loss", "command sent, no hang")
        except Exception as e:
            checks.fail("shutdown_under_loss", str(e))
    else:
        checks.skip("shutdown_under_loss", "shutdown not in dictionary")

    checks.skip("endstop_timeout",
                "forced endstop timeout is master EndstopPhase/Homing "
                "logic — needs master binary")
    checks.skip("mcu_reset_mid_motion",
                "reset during active stepping needs master motion "
                "dispatcher; wire level has no stepper state to corrupt")

    peer.close()
    st = peer.stats()
    return checks.finish(extra={"wire_stats": st})


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--transport", required=True,
                    help="serial:PATH[:BAUD] | tcp:H:P")
    ap.add_argument("--loss", type=float, default=0.30)
    ap.add_argument("--delay", type=float, default=0.20)
    ap.add_argument("--corrupt", type=float, default=0.20)
    args = ap.parse_args()
    return run(args)


if __name__ == "__main__":
    sys.exit(main())
