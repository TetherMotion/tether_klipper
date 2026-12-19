#!/usr/bin/env python3
"""Validate parity fixtures against upstream klippy Printer._read_config().

Development-time provenance check only — CI must not require an upstream
Python checkout (see tests/klipper/parity/README.md).

Usage:
    KLIPPER_UPSTREAM=/path/to/klipper python3 validate_upstream.py fixtures/*.cfg

Requires a Python environment with upstream's deps (jinja2, greenlet, cffi,
pyserial). The upstream checkout must match
dependencies/reference/klipper-upstream.VERSION.
"""
import os
import sys

UPSTREAM = os.environ.get("KLIPPER_UPSTREAM", "/tmp/klipper-upstream")
KIPPY = os.path.join(UPSTREAM, "klippy")
if not os.path.isdir(KIPPY):
    sys.exit(f"KLIPPER_UPSTREAM does not contain klippy/: {UPSTREAM}")
sys.path.insert(0, KIPPY)
ORIG_CWD = os.getcwd()
os.chdir(UPSTREAM)

import klippy as kp  # noqa: E402
import reactor as _reactor  # noqa: E402
import extras.aio_executor as _aio  # noqa: E402


# _read_config runs without a reactor event loop / greenlet, so aio_executor
# submissions would block forever on reactor.completion().wait(). Run them
# synchronously instead — config validation does not need the async path.
def _sync_submit(self, fn, *args, **kwargs):
    return fn(*args, **kwargs)


_aio.Executor.submit = _sync_submit


class FakeReactor(_reactor.Reactor):
    pass


class FakeLogger:
    def make_logger(self, verbose=False):
        import logging

        return logging.getLogger("fake")

    def set_rollover_info(self, *args, **kwargs):
        pass

    def clear_rollover_info(self):
        pass

    def stop(self):
        pass


def validate(cfg):
    import tempfile

    reactor = FakeReactor()
    logger = FakeLogger()
    with tempfile.TemporaryFile() as tf:
        args = {
            "config_file": cfg,
            "config_files": [cfg],
            "debuginput": tf,
            "debugoutput": None,
            "gcode_fd": tf.fileno(),
        }
        try:
            printer = kp.Printer(reactor, logger, args)
            printer._read_config()
            return None
        except Exception as e:  # noqa: BLE001 - report any config failure
            return f"{type(e).__name__}: {e}"


if __name__ == "__main__":
    if len(sys.argv) < 2:
        sys.exit("usage: validate_upstream.py <printer.cfg>...")
    failed = 0
    for cfg in [os.path.join(ORIG_CWD, c) for c in sys.argv[1:]]:
        err = validate(cfg)
        if err is not None:
            failed += 1
        print(f"=== {os.path.basename(cfg)}: {'OK' if err is None else err}",
              flush=True)
    # aio_executor worker threads are non-daemon and idle forever without a
    # running reactor; exit directly once results are printed.
    os._exit(1 if failed else 0)
