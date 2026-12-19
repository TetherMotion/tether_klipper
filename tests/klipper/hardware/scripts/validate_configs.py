#!/usr/bin/env python3
"""Validate tests/klipper/hardware/configs/*.cfg on both stacks.

Two checks per config, matching the campaign methodology (same config
must load under upstream klippy and master):

1. Upstream: tools/klipper_parity/validate_upstream.py runs each file
   through upstream Printer._read_config() at the pinned commit
   (dependencies/reference/klipper-upstream.VERSION).  Requires a
   KLIPPER_UPSTREAM checkout plus upstream's Python deps (jinja2,
   greenlet, cffi, pyserial) — e.g. a venv.  SKIPPED (not failed) when
   the checkout or deps are unavailable.

2. Master: build/bin/klipper_parity_runner (built from this repo)
   connects each config against SimPrinter's simulated MCU fleet and
   must report "startup: READY".

Usage:
    python3 scripts/validate_configs.py [--runner PATH]

Exit status: 0 when every runnable check passes, 1 otherwise.
"""
import argparse
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
HW_DIR = os.path.dirname(HERE)
REPO = os.path.dirname(os.path.dirname(os.path.dirname(HW_DIR)))
CONFIGS_DIR = os.path.join(HW_DIR, "configs")
VALIDATE_UPSTREAM = os.path.join(REPO, "tools", "klipper_parity",
                                 "validate_upstream.py")
DEFAULT_RUNNER = os.path.join(REPO, "build", "bin", "klipper_parity_runner")


def upstream_available():
    upstream = os.environ.get("KLIPPER_UPSTREAM", "/tmp/klipper-upstream")
    if not os.path.isdir(os.path.join(upstream, "klippy")):
        return None
    code = (
        "import sys; sys.path.insert(0, %r);"
        "import jinja2, greenlet, serial, cffi" %
        os.path.join(upstream, "klippy"))
    if subprocess.run([sys.executable, "-c", code],
                      capture_output=True).returncode != 0:
        return None
    return upstream


def check_upstream(configs):
    upstream = upstream_available()
    if upstream is None:
        print("upstream: SKIP (no KLIPPER_UPSTREAM checkout with deps)")
        return True
    print(f"upstream: KLIPPER_UPSTREAM={upstream}")
    env = dict(os.environ, KLIPPER_UPSTREAM=upstream)
    proc = subprocess.run(
        [sys.executable, VALIDATE_UPSTREAM] + configs, env=env)
    return proc.returncode == 0


def check_master(configs, runner):
    if not os.path.isfile(runner):
        print(f"master: FAIL runner not found: {runner} "
              "(build klipper_parity_runner first)")
        return False
    ok = True
    for cfg in configs:
        proc = subprocess.run(
            [runner, cfg], capture_output=True, text=True, timeout=300)
        ready = "startup: READY" in proc.stdout
        print(f"master {os.path.basename(cfg)}: "
              f"{'READY' if ready else 'FAIL'}")
        if not ready:
            ok = False
            for line in proc.stdout.splitlines():
                if "startup:" in line or "ERROR" in line:
                    print(f"    {line.strip()}")
    return ok


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--runner", default=DEFAULT_RUNNER)
    args = ap.parse_args()

    configs = sorted(
        os.path.join(CONFIGS_DIR, f)
        for f in os.listdir(CONFIGS_DIR) if f.endswith(".cfg"))
    if not configs:
        sys.exit("no configs found in " + CONFIGS_DIR)

    ok = check_upstream(configs)
    ok = check_master(configs, args.runner) and ok
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
