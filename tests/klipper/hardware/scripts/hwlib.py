#!/usr/bin/env python3
"""Shared helpers for the KLIPPY-074 hardware validation scenarios.

Each scenario_*.py script records PASS / FAIL / SKIP checks and prints a
machine-grepable summary.  The opt-in runner (run_hardware_tests.sh)
collects these summaries into tests/klipper/hardware/LAST_RUN.md.

A SKIP is a first-class result: it means "this check could not run in
the current rig" (missing hardware, unimplemented device-backend
peripheral, or a documented master gap).  SKIPs are not failures, but a
campaign is not "green" until every row is PASS or an explicitly
accepted SKIP documented in README.md.
"""

import argparse
import json
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from klippy_wire import KlippyPeer, WireError  # noqa: E402

RESULTS_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                           "..", "results")


class Checks:
    def __init__(self, scenario):
        self.scenario = scenario
        self.rows = []

    def record(self, name, status, detail=""):
        assert status in ("PASS", "FAIL", "SKIP")
        self.rows.append({"name": name, "status": status,
                          "detail": str(detail)})
        print("%-4s %-42s %s" % (status, name, detail))

    def ok(self, name, detail=""):
        self.record(name, "PASS", detail)

    def fail(self, name, detail=""):
        self.record(name, "FAIL", detail)

    def skip(self, name, detail=""):
        self.record(name, "SKIP", detail)

    @property
    def failed(self):
        return [r for r in self.rows if r["status"] == "FAIL"]

    def finish(self, extra=None):
        summary = {
            "scenario": self.scenario,
            "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
            "results": self.rows,
            "stats_extra": extra or {},
        }
        os.makedirs(RESULTS_DIR, exist_ok=True)
        out = os.path.join(RESULTS_DIR, self.scenario + ".json")
        with open(out, "w") as f:
            json.dump(summary, f, indent=2)
        n_pass = sum(1 for r in self.rows if r["status"] == "PASS")
        n_skip = sum(1 for r in self.rows if r["status"] == "SKIP")
        print("== %s: %d PASS, %d SKIP, %d FAIL =="
              % (self.scenario, n_pass, n_skip, len(self.failed)))
        return 1 if self.failed else 0


def add_transport_args(ap, default_spec=None):
    """Common --transport / fault-injection args for scenario scripts."""
    ap.add_argument("--transport", default=default_spec or "serial",
                    help="serial:PATH[:BAUD] | tcp:HOST:PORT | file:PATH")
    ap.add_argument("--serial", default=None,
                    help="alias for --transport serial:PATH")
    ap.add_argument("--tcp", default=None,
                    help="alias for --transport tcp:HOST:PORT")
    ap.add_argument("--baud", type=int, default=250000)
    ap.add_argument("--verbose", "-v", action="store_true")
    # Fault injection (scenario 7; harmless elsewhere).
    ap.add_argument("--loss", type=float, default=0.0,
                    help="TX block drop probability 0..1")
    ap.add_argument("--delay", type=float, default=0.0,
                    help="TX block delay seconds")
    ap.add_argument("--corrupt", type=float, default=0.0,
                    help="TX block corrupt probability 0..1")
    return ap


def resolve_spec(args):
    if args.transport and ":" in args.transport:
        spec = args.transport
    elif args.serial:
        spec = "serial:%s:%d" % (args.serial, args.baud)
    elif args.tcp:
        spec = "tcp:%s" % args.tcp
    elif args.transport == "serial":
        spec = "serial:%s:%d" % (os.environ.get("KLIPPY_HW_MCU_PORT",
                                              "/dev/ttyACM0"), args.baud)
    elif args.transport == "tcp":
        spec = "tcp:%s:%s" % (os.environ.get("KLIPPY_HW_TCP_HOST", "127.0.0.1"),
                              os.environ.get("KLIPPY_HW_TCP_PORT", "3777"))
    else:
        spec = args.transport
    return spec


def connect_peer(args):
    spec = resolve_spec(args)
    peer = KlippyPeer.open(
        spec, verbose=args.verbose,
        loss_rate=getattr(args, "loss", 0.0) or 0.0,
        delay_s=getattr(args, "delay", 0.0) or 0.0,
        corrupt_rate=getattr(args, "corrupt", 0.0) or 0.0)
    d = peer.connect(timeout=getattr(args, "timeout", 10.0) or 10.0)
    return peer, d


def dict_has(peer, name):
    return name in peer.dict.messages_by_name


def missing_params(peer, name, kwargs):
    """Return dict param names not supplied in kwargs."""
    mf = peer.dict.messages_by_name.get(name)
    if mf is None:
        return None
    return [p for p, _t in mf.params if p not in kwargs]


def try_command(peer, checks, name, params=None, response=None,
                timeout=3.0, check_name=None):
    """Send a dict command if present; record PASS/FAIL/SKIP."""
    label = check_name or name
    if not dict_has(peer, name):
        checks.skip(label, "command '%s' not in device dictionary" % name)
        return None
    try:
        resp = peer.query(name, params or {}, response or name,
                          timeout=timeout)
        checks.ok(label, "response: %s" % _short(resp))
        return resp
    except WireError as e:
        checks.fail(label, str(e))
        return None


def _short(d, n=160):
    s = repr(d)
    return s if len(s) <= n else s[:n] + "..."


def send_and_verify(peer, cmd, params=None, settle=0.3):
    """Send a fire-and-forget command, pump briefly, return seen messages.

    Config/command messages normally produce no response; the check is
    that the link stays alive and no '#unknown' message comes back.
    Returns (ok, detail, seen_messages).
    """
    params = params or {}
    before_unknown = peer.stats()["unknown_msgs"]
    before_pending = len(peer._pending)
    try:
        peer.send_command(cmd, **params)
    except WireError as e:
        return False, str(e), []
    deadline = time.monotonic() + settle
    seen = []
    while time.monotonic() < deadline:
        peer._pump_rx(timeout=0.05)
        while peer._pending:
            seen.append(peer._pending.pop(0))
    new_unknown = peer.stats()["unknown_msgs"] - before_unknown
    if new_unknown:
        return False, "device returned %d unknown message(s)" % new_unknown, seen
    return True, "accepted", seen


def try_send(peer, checks, cmd, params=None, check_name=None,
             skip_if_missing=True, settle=0.3):
    """Dict-aware fire-and-forget command check (config_*, set_*, etc.)."""
    label = check_name or cmd
    if not dict_has(peer, cmd):
        checks.skip(label, "'%s' not in dictionary" % cmd)
        return "SKIP", None
    if skip_if_missing:
        missing = missing_params(peer, cmd, params or {})
        if missing:
            checks.skip(label, "%s needs params %s — supply via --set"
                        % (cmd, ",".join(missing)))
            return "SKIP", None
    ok, detail, seen = send_and_verify(peer, cmd, params, settle=settle)
    if ok:
        extra = ""
        if seen:
            extra = " msgs=%s" % ",".join(str(s.get("#name")) for s in seen[:4])
        checks.ok(label, detail + extra)
        return "PASS", seen
    checks.fail(label, detail)
    return "FAIL", seen


def parse_kv_pairs(pairs):
    """Parse repeated 'k=v' CLI args into a dict of str/int values."""
    out = {}
    for tok in pairs or []:
        if "=" not in tok:
            raise SystemExit("bad --set token %r (want k=v)" % tok)
        k, v = tok.split("=", 1)
        try:
            out[k] = int(v, 0)
        except ValueError:
            out[k] = v
    return out


def add_set_args(ap):
    ap.add_argument("--set", dest="sets", action="append", default=[],
                    metavar="K=V",
                    help="extra command params, e.g. --set pin=PC1 (repeatable)")
    ap.add_argument("--timeout", type=float, default=10.0)
    return ap
