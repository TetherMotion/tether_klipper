#!/usr/bin/env python3
"""Dump upstream klippy evidence for parity fixtures (P5.5).

Runs each fixture through upstream Printer._read_config() and prints the
same evidence categories klipper_parity_runner records host-side:
startup result, object names (None-valued module entries split out),
registered gcode commands, per-object status keys, and probe output is
NOT exercised (no reactor loop).

Usage:
    KLIPPER_UPSTREAM=/path/to/klipper python3 dump_upstream.py fixtures/*.cfg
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


def dump(cfg):
    import tempfile

    print(f"=== fixture: {os.path.basename(cfg)}")
    with tempfile.TemporaryFile() as tf:
        args = {
            "config_file": cfg,
            "config_files": [cfg],
            "debuginput": tf,
            "debugoutput": None,
            "gcode_fd": tf.fileno(),
        }
        reactor = FakeReactor()
        printer = kp.Printer(reactor, FakeLogger(), args)
        try:
            printer._read_config()
        except Exception as e:  # noqa: BLE001
            print(f"startup: ERROR {type(e).__name__}: {e}")
            return
    print("startup: READY")

    objects = printer.objects
    names = [n for n, o in objects.items() if o is not None]
    module_only = [n for n, o in objects.items() if o is None]
    print("objects: " + ", ".join(names))
    if module_only:
        print("module_only: " + ", ".join(module_only))

    gcode = objects.get("gcode")
    if gcode is not None:
        cmds = set(gcode.base_gcode_handlers) | set(gcode.ready_gcode_handlers)
        cmds |= set(gcode.mux_commands)
        print("commands: " + ", ".join(sorted(cmds)))

    eventtime = reactor.monotonic()
    for name in names:
        obj = objects[name]
        if not hasattr(obj, "get_status"):
            # Moonraker/objects_query skip objects without get_status;
            # master models this as an empty status map.
            print(f"status {name}: <no get_status>")
            continue
        try:
            st = obj.get_status(eventtime)
        except Exception:  # noqa: BLE001
            print(f"status {name}: <get_status threw>")
            continue
        print(f"status {name}: " + " ".join(sorted(st.keys())))


if __name__ == "__main__":
    if len(sys.argv) < 2:
        sys.exit("usage: dump_upstream.py <printer.cfg>...")
    for cfg in [os.path.join(ORIG_CWD, c) for c in sys.argv[1:]]:
        try:
            dump(cfg)
        except Exception as e:  # noqa: BLE001
            print(f"startup: ERROR harness: {type(e).__name__}: {e}")
    sys.stdout.flush()
    os._exit(0)
