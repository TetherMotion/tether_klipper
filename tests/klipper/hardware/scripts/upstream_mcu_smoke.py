#!/usr/bin/env python3
"""master <-> upstream "linux process" MCU firmware smoke test (issue #6 / P7).

End-to-end check that the production host (``tether_klippy``, a
HostInstance + reactor port of upstream ``klippy/klippy.py``) can connect
to *real upstream MCU firmware* running as a Linux process, complete the
identify -> clocksync -> get_config sequence, reach ``klippy:ready``
("Printer is ready" / "Klipper state: Ready"), and answer a g-code
query (``M115``).

How upstream runs a Linux-process MCU
-------------------------------------
Upstream ships a "linux" MCU target (``src/linux`` in the Klipper tree).
The firmware binary (``out/klipper.elf``, installed as
``/usr/local/bin/klipper_mcu`` by ``scripts/flash-linux.sh``) creates a
pseudo-terminal pair and symlinks a well-known path
(default ``/tmp/klipper_host_mcu``) to the slave side::

    klipper_mcu -I /tmp/klipper_host_mcu
    # /tmp/klipper_host_mcu -> /dev/pts/N

On the host side, upstream ``klippy/mcu.py`` treats any ``[mcu] serial``
path starting with ``/dev/rpmsg_`` or ``/tmp/klipper_host_`` as a "pipe"
connection (``serialhdl.SerialReader.connect_pipe`` — plain
``O_RDWR|O_NOCTTY`` open, no termios/baud).  master mirrors this in
``Mcu``/``PipeTransport`` (``noTermios`` mode), so the same config works:

    [mcu]
    serial: /tmp/klipper_host_mcu

The wire protocol is identical to UART (msgproto blocks over the PTY).

Prerequisites
-------------
* A pinned upstream Klipper checkout containing the MCU sources
  (``klippy/``, ``src/``, ``lib/kconfiglib``, ``test/configs``).
  Point ``KLIPPER_UPSTREAM`` at it (default ``/tmp/klipper-upstream``).
* ``gcc``, ``make`` and ``python3`` (stdlib only — kconfiglib is pure
  python and lives in ``lib/kconfiglib``) to build the firmware.  The
  klippy Python venv is NOT needed: the smoke only runs the C firmware
  binary and the C++ host.
* A built ``tether_klippy`` (``build/bin/tether_klippy``).

The script builds ``out/klipper.elf`` for the ``linux`` board inside a
scratch copy of the checkout when ``KLIPPER_MCU_ELF`` / an existing
``out/klipper.elf`` is not provided, so the read-only reference checkout
is never modified.

Usage:
    tests/klipper/hardware/scripts/upstream_mcu_smoke.py
    KLIPPER_UPSTREAM=/path/to/klipper \
    KLIPPER_MCU_ELF=/path/to/klipper.elf \
        tests/klipper/hardware/scripts/upstream_mcu_smoke.py

Exit status: 0 on PASS or SKIP (missing prerequisites), 1 on FAIL.
"""

import argparse
import os
import select
import shutil
import subprocess
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.abspath(os.path.join(HERE, "..", "..", "..", ".."))

DEFAULT_UPSTREAM = "/tmp/klipper-upstream"
DEFAULT_TETHER_KLIPPY = os.path.join(REPO_ROOT, "build", "bin",
                                     "tether_klippy")

# The host only treats serial paths with this prefix as pipe/no-termios
# transports (mirrors upstream mcu.py and host Mcu.cpp).
HOST_MCU_PATH = "/tmp/klipper_host_tether_smoke"
GCODE_TTY_PATH = "/tmp/tether_klippy_smoke_gcode"

READY_TIMEOUT = 60.0       # seconds to reach "Klipper state: Ready"
POLL_INTERVAL = 1.0


def log(msg):
    print("[upstream-mcu-smoke] %s" % msg, flush=True)


def skip(reason):
    print("SKIP: %s" % reason)
    return 0


def fail(reason, log_path=None):
    print("FAIL: %s" % reason)
    if log_path and os.path.exists(log_path):
        try:
            with open(log_path, "r", errors="replace") as f:
                tail = f.read()[-4000:]
            print("---- host log tail (%s) ----" % log_path)
            print(tail)
        except OSError:
            pass
    return 1


def find_tool(name):
    return shutil.which(name)


def upstream_checkout():
    path = os.environ.get("KLIPPER_UPSTREAM", DEFAULT_UPSTREAM)
    need = ["klippy", "src/linux", "src/Kconfig", "lib/kconfiglib",
            "test/configs/linuxprocess.config", "Makefile"]
    missing = [n for n in need
               if not os.path.exists(os.path.join(path, n))]
    if missing:
        return None, ("upstream Klipper checkout at %r is missing %s "
                      "(set KLIPPER_UPSTREAM to a full checkout incl. "
                      "src/ and lib/kconfiglib)" % (path, ", ".join(missing)))
    return path, None


def firmware_binary(upstream):
    """Return path to a linux-process klipper.elf, building if needed."""
    env = os.environ.get("KLIPPER_MCU_ELF")
    candidates = []
    if env:
        candidates.append(env)
    candidates.append(os.path.join(upstream, "out", "klipper.elf"))
    for c in candidates:
        if c and os.path.isfile(c) and os.access(c, os.X_OK):
            return c, None

    for tool in ("gcc", "make", "python3"):
        if not find_tool(tool):
            return None, ("cannot build klipper.elf: '%s' not found "
                          "(or set KLIPPER_MCU_ELF)" % tool)

    # Build inside a scratch copy so the (possibly read-only) reference
    # checkout stays pristine.  test/configs/linuxprocess.config is the
    # kconfig snippet upstream's own test suite uses for this target.
    build_dir = os.environ.get(
        "KLIPPER_MCU_BUILD_DIR",
        os.path.join(tempfile.gettempdir(), "klipper-upstream-mcu-build"))
    elf = os.path.join(build_dir, "out", "klipper.elf")
    if os.path.isfile(elf):
        return elf, None

    log("building linux-process firmware in %s ..." % build_dir)
    if os.path.isdir(build_dir):
        shutil.rmtree(build_dir)
    shutil.copytree(upstream, build_dir, symlinks=True)
    shutil.copyfile(os.path.join(build_dir, "test", "configs",
                                 "linuxprocess.config"),
                    os.path.join(build_dir, ".config"))
    env = dict(os.environ)
    env["PYTHON"] = sys.executable if sys.executable else "python3"
    for args in (["make", "olddefconfig"], ["make", "-j8"]):
        res = subprocess.run(args, cwd=build_dir, env=env,
                             stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                             text=True)
        if res.returncode != 0:
            return None, ("firmware build failed at '%s':\n%s"
                          % (" ".join(args), res.stdout[-3000:]))
    if not os.path.isfile(elf):
        return None, "firmware build produced no %s" % elf
    return elf, None


def wait_for_symlink(path, timeout=10.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if os.path.islink(path) or os.path.exists(path):
            return True
        time.sleep(0.1)
    return False


def m115_once(gcode_tty):
    """Send M115 on the klippy gcode PTY slave; return decoded reply."""
    try:
        fd = os.open(gcode_tty, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    except OSError:
        return "", "open-failed"
    try:
        os.write(fd, b"M115\n")
        out = b""
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            r, _, _ = select.select([fd], [], [], 0.2)
            if not r:
                continue
            try:
                chunk = os.read(fd, 65536)
            except BlockingIOError:
                continue
            if not chunk:
                break
            out += chunk
            if b"ok " in out or b"Error" in out:
                break
        return out.decode("latin-1", "replace"), None
    finally:
        os.close(fd)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=
                                 argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--upstream", default=None,
                    help="upstream Klipper checkout "
                         "(env KLIPPER_UPSTREAM, default %s)"
                         % DEFAULT_UPSTREAM)
    ap.add_argument("--mcu-elf", default=None,
                    help="prebuilt linux-process klipper.elf "
                         "(env KLIPPER_MCU_ELF)")
    ap.add_argument("--tether-klippy", default=None,
                    help="tether_klippy binary (default %s)"
                         % DEFAULT_TETHER_KLIPPY)
    ap.add_argument("--timeout", type=float, default=READY_TIMEOUT,
                    help="seconds to wait for klippy:ready (default %.0f)"
                         % READY_TIMEOUT)
    ap.add_argument("--keep", action="store_true",
                    help="keep firmware/host processes and temp files")
    args = ap.parse_args()

    if args.upstream:
        os.environ["KLIPPER_UPSTREAM"] = args.upstream
    if args.mcu_elf:
        os.environ["KLIPPER_MCU_ELF"] = args.mcu_elf

    tether_klippy = args.tether_klippy or os.environ.get(
        "TETHER_KLIPPY", DEFAULT_TETHER_KLIPPY)

    # -- prerequisite checks -------------------------------------------------
    upstream, err = upstream_checkout()
    if err:
        return skip(err)
    if not (os.path.isfile(tether_klippy) and
            os.access(tether_klippy, os.X_OK)):
        return skip("tether_klippy not found at %r — build the repo first "
                    "(cmake --build build -j8)" % tether_klippy)

    elf, err = firmware_binary(upstream)
    if err:
        return skip(err)
    log("firmware: %s" % elf)
    log("host:     %s" % tether_klippy)

    # -- scratch config ------------------------------------------------------
    tmpdir = tempfile.mkdtemp(prefix="upstream-mcu-smoke-")
    cfg_path = os.path.join(tmpdir, "printer.cfg")
    host_log = os.path.join(tmpdir, "klippy_host.log")
    fw_log = os.path.join(tmpdir, "klipper_mcu.log")
    with open(cfg_path, "w") as f:
        f.write(
            "# Generated by upstream_mcu_smoke.py — minimal rig talking to\n"
            "# the upstream 'linux process' MCU firmware over its PTY.\n"
            "[printer]\n"
            "kinematics: none\n"
            "max_velocity: 300\n"
            "max_accel: 3000\n"
            "\n"
            "[mcu]\n"
            "serial: %s\n" % HOST_MCU_PATH)

    for p in (HOST_MCU_PATH, GCODE_TTY_PATH):
        try:
            os.unlink(p)
        except OSError:
            pass

    fw = host = None
    host_log_f = None
    fw_log_f = None
    result = 1
    try:
        # -- start upstream linux MCU firmware -------------------------------
        fw_log_f = open(fw_log, "wb")
        fw = subprocess.Popen([elf, "-I", HOST_MCU_PATH],
                              stdout=fw_log_f, stderr=subprocess.STDOUT)
        if not wait_for_symlink(HOST_MCU_PATH, timeout=10.0):
            return fail("firmware did not create %s" % HOST_MCU_PATH,
                        fw_log)
        log("firmware up: %s -> %s"
            % (HOST_MCU_PATH, os.readlink(HOST_MCU_PATH)))

        # -- start master ------------------------------------------------------
        host_log_f = open(host_log, "wb")
        host = subprocess.Popen(
            [tether_klippy, "-I", GCODE_TTY_PATH, cfg_path],
            stdout=host_log_f, stderr=subprocess.STDOUT)

        # -- wait for klippy:ready via M115 polling ---------------------------
        deadline = time.monotonic() + args.timeout
        reply = ""
        while time.monotonic() < deadline:
            if host.poll() is not None:
                return fail("tether_klippy exited early (rc=%d)"
                            % host.returncode, host_log)
            reply, _ = m115_once(GCODE_TTY_PATH)
            if "Klipper state: Ready" in reply and "FIRMWARE_NAME" in reply:
                break
            # Fail fast on a host-side exception instead of burning the
            # whole timeout.
            try:
                with open(host_log, "r", errors="replace") as f:
                    hlog = f.read()
            except OSError:
                hlog = ""
            if "exception" in hlog or "Unable to obtain" in hlog:
                return fail("host reported a connect exception", host_log)
            time.sleep(POLL_INTERVAL)
        else:
            return fail("timed out after %.0fs waiting for "
                        "'Klipper state: Ready'" % args.timeout, host_log)

        # -- verify the host log shows a completed MCU session ---------------
        with open(host_log, "r", errors="replace") as f:
            hlog = f.read()
        checks = []
        checks.append(("Loaded MCU (identify+dictionary)",
                       "Loaded MCU" in hlog))
        checks.append(("no connect exceptions",
                       "exception" not in hlog and
                       "Unable to obtain" not in hlog))
        checks.append(("MC115 ready + firmware id",
                       "Klipper state: Ready" in reply and
                       "FIRMWARE_NAME" in reply))
        bad = [name for name, ok in checks if not ok]
        if bad:
            return fail("checks failed: %s" % ", ".join(bad), host_log)

        # Extract the firmware version line for the report.
        ver = ""
        for line in hlog.splitlines():
            if line.startswith("Loaded MCU"):
                ver = line.strip()
                break
        print("PASS: master reached klippy:ready against upstream linux "
              "MCU firmware")
        print("      %s" % ver)
        print("      M115 -> %s" % " | ".join(reply.splitlines()))
        print("      logs: %s" % tmpdir)
        result = 0
        return result
    finally:
        # -- cleanup ----------------------------------------------------------
        if host and host.poll() is None:
            host.terminate()
            try:
                host.wait(timeout=5)
            except subprocess.TimeoutExpired:
                host.kill()
        if fw and fw.poll() is None:
            # Upstream klipper-mcu.service stops the firmware by writing
            # FORCE_SHUTDOWN to the host_mcu path; do that first, then
            # SIGTERM as a fallback.
            try:
                with open(HOST_MCU_PATH, "w") as f:
                    f.write("FORCE_SHUTDOWN\n")
            except OSError:
                pass
            try:
                fw.wait(timeout=3)
            except subprocess.TimeoutExpired:
                fw.terminate()
                try:
                    fw.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    fw.kill()
        for p in (HOST_MCU_PATH, GCODE_TTY_PATH):
            try:
                os.unlink(p)
            except OSError:
                pass
        for f in (host_log_f, fw_log_f):
            if f:
                try:
                    f.close()
                except OSError:
                    pass
        if args.keep:
            log("keeping temp dir %s and processes state" % tmpdir)
        else:
            shutil.rmtree(tmpdir, ignore_errors=True)


if __name__ == "__main__":
    sys.exit(main())
