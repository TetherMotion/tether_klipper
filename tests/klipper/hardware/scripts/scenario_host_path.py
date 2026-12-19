#!/usr/bin/env python3
"""KLIPPY-074 / issue #44 (P7.7): host-path scenario — drive the
production klippy host (``tether_klippy``, HostInstance + reactor, the
upstream ``klippy/klippy.py`` main() port) end-to-end and assert on
host-side semantics that the raw ``klippy_wire.py`` pokes cannot reach:

  * startup -> ``klippy:ready`` ("Klipper state: Ready" via M115 poll)
  * M115 firmware/capability query
  * M114 position report, G4 dwell, repeated status polling
  * a real motion command through the host motion pipeline:
      - ``--backend device`` (default rig): ``G28 X`` homing plus
        ``FORCE_MOVE`` against ``klipper_posdrive_sim`` (KlipperDevice +
        PeripheralEmu + TrsyncEmu) bridged to the host's
        ``/tmp/klipper_host_*`` pipe path over a raw PTY <-> TCP pump.
      - ``--backend upstream``: ``FORCE_MOVE`` against real upstream
        "linux process" MCU firmware, but only when the host GPIO lines
        the firmware needs for step/dir/endstop pins are free and
        accessible (the linux MCU drives real ``/dev/gpiochip*`` lines;
        upstream's own G28 cannot be driven because the test cannot
        toggle a physical endstop input).

This closes README "Known gaps" item 1 for the checks listed above;
host-side homing/probe/trsync semantics now have a driver.

Transports: the host only speaks serial device paths and
``/tmp/klipper_host_*``/``/dev/rpmsg_*`` no-termios pipes (see
``Mcu.cpp``), so the device backend is reached through a small
stdlib PTY<->TCP bridge created by this script — no external tools.

Prerequisites (SKIP, not FAIL, when absent):
  * ``build/bin/tether_klippy`` (build the repo first)
  * upstream backend: ``KLIPPER_UPSTREAM`` checkout + linux-process
    firmware ELF (``KLIPPER_MCU_ELF`` or built via the same recipe as
    ``upstream_mcu_smoke.py``); motion additionally needs accessible
    ``/dev/gpiochip*`` lines (root or udev rules).
  * device backend: ``build/bin/klipper_posdrive_sim``.

Usage:
    python3 scenario_host_path.py                    # device backend
    python3 scenario_host_path.py --backend upstream # upstream firmware
    python3 scenario_host_path.py --keep --timeout 90

Exit status: 0 on PASS or SKIP, 1 on FAIL (same convention as the
other scenario scripts).
"""

import argparse
import fcntl
import os
import pty
import select
import shutil
import socket
import struct
import subprocess
import sys
import tempfile
import termios
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import hwlib  # noqa: E402
import upstream_mcu_smoke as ums  # noqa: E402

SCENARIO = "host-path"
REPO_ROOT = ums.REPO_ROOT
DEFAULT_TETHER_KLIPPY = ums.DEFAULT_TETHER_KLIPPY
DEFAULT_POSDRIVE_SIM = os.path.join(REPO_ROOT, "build", "bin",
                                    "klipper_posdrive_sim")

READY_TIMEOUT = 60.0
CMD_TIMEOUT = 30.0


# ---------------------------------------------------------------------------
# g-code PTY client (klippy -I ttyname: host holds the master side, we hold
# the slave via the well-known symlink path).
# ---------------------------------------------------------------------------

class GcodeTty:
    def __init__(self, path):
        self.path = path
        self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        self._buf = b""

    def close(self):
        try:
            os.close(self.fd)
        except OSError:
            pass

    def _drain(self, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            r, _, _ = select.select([self.fd], [], [], 0.1)
            if not r:
                continue
            try:
                chunk = os.read(self.fd, 65536)
            except BlockingIOError:
                continue
            except OSError:
                break
            if not chunk:
                break
            self._buf += chunk

    def command(self, line, timeout=CMD_TIMEOUT):
        """Send one g-code line; return (ok, full_reply_text)."""
        self._buf = b""
        try:
            os.write(self.fd, (line + "\n").encode())
        except OSError as e:
            return False, "write failed: %s" % e
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self._drain(0.2)
            text = self._buf.decode("latin-1", "replace")
            for ln in text.splitlines():
                if ln.startswith("ok"):
                    return True, text
                if ln.startswith("Error") or "shutdown" in ln.lower():
                    return False, text
        return False, "TIMEOUT waiting for ok/Error: %r" % \
            self._buf[-400:]


# ---------------------------------------------------------------------------
# PTY <-> TCP bridge for the device backend (host opens the /tmp/
# klipper_host_* symlink -> pty slave; we pump slave<->TCP to the sim).
# ---------------------------------------------------------------------------

class TcpPtyBridge:
    """Pump bytes between a pty slave (host side) and a TCP socket."""

    def __init__(self, link_path, tcp_port):
        self.link_path = link_path
        self.master = None
        self.slave = None
        self.sock = None
        self.thread = None
        self._stop = threading.Event()
        self.error = None

        self.master, self.slave = pty.openpty()
        slave_name = os.ttyname(self.slave)
        # Raw mode so binary msgproto blocks are not mangled by the line
        # discipline (same reason upstream klipper_mcu sets raw on its
        # host_mcu PTY).
        attrs = termios.tcgetattr(self.slave)
        attrs[0] = 0                                  # iflag
        attrs[1] = 0                                  # oflag
        attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attrs[3] = 0                                  # lflag
        attrs[4] = termios.B0
        attrs[5] = termios.B0
        termios.tcsetattr(self.slave, termios.TCSANOW, attrs)
        try:
            os.unlink(link_path)
        except OSError:
            pass
        os.symlink(slave_name, link_path)
        self.slave_name = slave_name

        self.sock = socket.create_connection(("127.0.0.1", tcp_port))
        self.sock.setblocking(False)
        os.set_blocking(self.master, False)
        self.thread = threading.Thread(target=self._pump, daemon=True)
        self.thread.start()

    def _pump_once(self, fd, is_master):
        """Read one chunk from fd and forward it; returns False on EOF."""
        try:
            if is_master:
                data = os.read(self.master, 65536)
            else:
                data = self.sock.recv(65536)
        except BlockingIOError:
            return True
        except OSError:
            return False
        if not data:
            return False
        try:
            if is_master:
                self.sock.sendall(data)
            else:
                os.write(self.master, data)
        except OSError:
            return False
        return True

    def _pump(self):
        fds = {self.master: True, self.sock.fileno(): False}
        while not self._stop.is_set():
            try:
                r, _, _ = select.select(list(fds), [], [], 0.2)
            except (OSError, ValueError):
                break
            for fd in r:
                if not self._pump_once(fd, fds[fd]):
                    # Peer went away: drop the dead fd; when both are
                    # gone the bridge is finished.
                    if fd == self.sock.fileno():
                        fds.pop(fd, None)
                    else:
                        fds.pop(fd, None)
                        try:
                            self.sock.shutdown(socket.SHUT_RDWR)
                        except OSError:
                            pass
                    if not fds:
                        return
        # Normal teardown path also lands here.

    def close(self):
        self._stop.set()
        for fd in (self.master, self.slave):
            try:
                if fd is not None:
                    os.close(fd)
            except OSError:
                pass
        try:
            if self.sock is not None:
                self.sock.close()
        except OSError:
            pass
        if self.thread:
            self.thread.join(timeout=2.0)
        try:
            os.unlink(self.link_path)
        except OSError:
            pass


def free_tcp_port():
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    return port


# ---------------------------------------------------------------------------
# Host GPIO preflight for the upstream (real linux-process firmware) backend.
# The linux MCU's gpio.c drives real /dev/gpiochipN lines for every
# step/dir/endstop pin; config_stepper/config_endstop ioctl them at
# config time and shutdown the firmware if a line is busy or inaccessible.
# ---------------------------------------------------------------------------

_GPIO_V2_GET_LINEINFO = (3 << 30) | (0xB4 << 8) | 0x05 | (256 << 16)


def _gpio_v2_line_free(chip_path, offset):
    """True if gpio line `offset` on chip_path is unclaimed.

    Uses GPIO_V2_GET_LINEINFO_IOCTL; returns None when the ioctl is not
    supported (old kernel / no permission distinction impossible).
    """
    # struct gpio_v2_line_info is 256 bytes on this ABI:
    # name[32] consumer[32] offset u32 num_attrs u32 flags u64
    # attrs[10] (16B each) padding[4] u32
    buf = bytearray(256)
    struct.pack_into("<I", buf, 64, offset)  # offset field
    try:
        fd = os.open(chip_path, os.O_RDONLY | os.O_NONBLOCK)
    except OSError:
        return None
    try:
        fcntl.ioctl(fd, _GPIO_V2_GET_LINEINFO, buf, True)
    except OSError:
        return None
    finally:
        os.close(fd)
    # consumer[32] at offset 32; empty => no current user.
    consumer = bytes(buf[32:64]).split(b"\0", 1)[0]
    return consumer == b""


def free_host_gpio_lines(need):
    """Return [(chip, offset), ...] of `need` free GPIO lines, or None.

    Scans /dev/gpiochip0..15 offsets 0..23 (the linux firmware exposes
    gpiochipN/gpioM pin names for N<16, M<288; low offsets cover the
    small chips found on typical hosts).  None means 'cannot determine /
    no access' — callers should SKIP motion rather than fail.
    """
    found = []
    accessible = False
    for chip in range(16):
        path = "/dev/gpiochip%d" % chip
        if not os.path.exists(path):
            continue
        if not (os.access(path, os.R_OK) and os.access(path, os.W_OK)):
            continue
        accessible = True
        for off in range(24):
            free = _gpio_v2_line_free(path, off)
            if free is True:
                found.append((chip, off))
                if len(found) >= need:
                    return found
    if not accessible:
        return None
    return found if len(found) >= need else None


# ---------------------------------------------------------------------------
# printer.cfg generation (tmpdir only — committed configs/ stay untouched)
# ---------------------------------------------------------------------------

def write_cfg(path, mcu_serial, pins=None):
    """pins: list of 9 pin names (step_x,dir_x,end_x, step_y,dir_y,end_y,
    step_z,dir_z,end_z) for a cartesian rig; None -> kinematics:none."""
    with open(path, "w") as f:
        f.write("# Generated by scenario_host_path.py\n")
        f.write("[printer]\n")
        if pins is None:
            f.write("kinematics: none\n")
        else:
            f.write("kinematics: cartesian\n")
        f.write("max_velocity: 300\n")
        f.write("max_accel: 3000\n\n")
        f.write("[mcu]\n")
        f.write("serial: %s\n\n" % mcu_serial)
        if pins is not None:
            f.write("[force_move]\n")
            f.write("enable_force_move: True\n\n")
            names = ["x", "y", "z"]
            for i, ax in enumerate(names):
                step, dirp, end = pins[3 * i:3 * i + 3]
                f.write("[stepper_%s]\n" % ax)
                f.write("step_pin: %s\n" % step)
                f.write("dir_pin: %s\n" % dirp)
                f.write("endstop_pin: ^%s\n" % end)
                f.write("position_endstop: 0\n")
                f.write("position_min: 0\n")
                f.write("position_max: 300\n")
                f.write("rotation_distance: 40\n")
                f.write("microsteps: 16\n")
                f.write("homing_speed: 50\n\n")


# ---------------------------------------------------------------------------
# shared check sequence once klippy:ready is up
# ---------------------------------------------------------------------------

def run_ready_checks(checks, gcode, host_log_path):
    ok, reply = gcode.command("M115", timeout=10.0)
    if not ok:
        checks.fail("M115 info query", reply.strip().splitlines()[-1]
                    if reply else "no response")
        return False
    checks.ok("M115 info query",
              " | ".join(l for l in reply.splitlines()
                         if l.startswith("ok"))[:140])

    ok, reply = gcode.command("M114", timeout=10.0)
    if not ok:
        checks.fail("M114 position report", "no ok/Error: %r" % reply[-200:])
    else:
        pos = next((l for l in reply.splitlines()
                    if l and not l.startswith(("ok", "//", "Error"))), "")
        checks.ok("M114 position report", pos.strip()[:120])

    ok, reply = gcode.command("G4 P100", timeout=10.0)
    checks.ok("G4 dwell", "ok") if ok else checks.fail(
        "G4 dwell", "no ok/Error: %r" % reply[-200:])

    # status polling: a few spaced M114s must all answer.
    poll_ok = True
    detail = ""
    for _ in range(3):
        ok, reply = gcode.command("M114", timeout=10.0)
        if not ok:
            poll_ok = False
            detail = "poll failed: %r" % reply[-160:]
            break
        time.sleep(0.4)
    if poll_ok:
        checks.ok("status polling", "3x M114 ok")
    else:
        checks.fail("status polling", detail)
    return True


def _check_identify(checks, hlog):
    loaded = "Loaded MCU" in hlog
    cfg = "MCU 'mcu' config" in hlog
    if loaded and cfg:
        ver = next((l.strip() for l in hlog.splitlines()
                    if l.startswith("Loaded MCU")), "")
        checks.ok("mcu identify+config", ver[:140])
    else:
        checks.fail("mcu identify+config",
                    "Loaded MCU=%s config=%s" % (loaded, cfg))


def host_log_clean(checks, host_log_path):
    try:
        with open(host_log_path, "r", errors="replace") as f:
            hlog = f.read()
    except OSError:
        checks.skip("host log clean", "log unreadable")
        return
    bad = []
    for marker in ("exception", "Unable to obtain", "Config error"):
        if marker in hlog:
            bad.append(marker)
    if bad:
        checks.fail("host log clean", "markers: %s" % ", ".join(bad))
    else:
        checks.ok("host log clean", "no exception/config markers")


# ---------------------------------------------------------------------------
# upstream linux-process firmware backend
# ---------------------------------------------------------------------------

def run_upstream(args, checks, tmpdir, tether_klippy):
    upstream, err = ums.upstream_checkout()
    if err:
        checks.skip("upstream checkout", err)
        return
    elf, err = ums.firmware_binary(upstream)
    if err:
        checks.skip("upstream firmware ELF", err)
        return

    host_mcu = "/tmp/klipper_host_%s" % os.path.basename(tmpdir)
    gcode_tty = "/tmp/tether_klippy_%s_gcode" % os.path.basename(tmpdir)
    host_log = os.path.join(tmpdir, "klippy_host.log")
    fw_log = os.path.join(tmpdir, "klipper_mcu.log")
    for p in (host_mcu, gcode_tty):
        try:
            os.unlink(p)
        except OSError:
            pass

    # Decide whether the motion-capable config is viable: the linux MCU
    # needs 9 free, accessible host GPIO lines for step/dir/endstop pins.
    pins = None
    gpio_note = ""
    gpio_lines = free_host_gpio_lines(9)
    if gpio_lines is None:
        gpio_note = ("host GPIO unavailable/inaccessible "
                     "(/dev/gpiochip* root-only or no free lines) — "
                     "motion checks SKIP")
    else:
        pins = ["gpiochip%d/gpio%d" % (c, o) for c, o in gpio_lines]

    cfg = os.path.join(tmpdir, "printer.cfg")
    write_cfg(cfg, host_mcu, pins=pins)

    fw = host = None
    fw_log_f = host_log_f = None
    gcode = None
    try:
        fw_log_f = open(fw_log, "wb")
        fw = subprocess.Popen([elf, "-I", host_mcu],
                              stdout=fw_log_f, stderr=subprocess.STDOUT)
        if not ums.wait_for_symlink(host_mcu, timeout=10.0):
            checks.fail("firmware symlink", "no %s" % host_mcu)
            return

        host_log_f = open(host_log, "wb")
        host = subprocess.Popen(
            [tether_klippy, "-I", gcode_tty, cfg],
            stdout=host_log_f, stderr=subprocess.STDOUT)

        # Poll M115 (raw, like upstream_mcu_smoke) until Ready.
        deadline = time.monotonic() + args.timeout
        reply = ""
        while time.monotonic() < deadline:
            if host.poll() is not None:
                checks.fail("startup->ready",
                            "tether_klippy exited rc=%d" % host.returncode)
                return
            reply, _ = ums.m115_once(gcode_tty)
            if "Klipper state: Ready" in reply and "FIRMWARE_NAME" in reply:
                break
            try:
                with open(host_log, "r", errors="replace") as f:
                    hlog = f.read()
                if "exception" in hlog or "Unable to obtain" in hlog:
                    checks.fail("startup->ready",
                                "host connect exception")
                    return
            except OSError:
                pass
            time.sleep(1.0)
        else:
            checks.fail("startup->ready",
                        "timeout %.0fs waiting for Ready" % args.timeout)
            return
        checks.ok("startup->ready", "klippy:ready against %s" % elf)

        try:
            with open(host_log, "r", errors="replace") as f:
                hlog = f.read()
        except OSError:
            hlog = ""
        _check_identify(checks, hlog)

        gcode = GcodeTty(gcode_tty)
        if not run_ready_checks(checks, gcode, host_log):
            return

        # Motion: FORCE_MOVE needs no endstop trigger (the linux MCU's
        # endstop pins are real GPIO inputs the test cannot toggle, so
        # upstream G28 homing is not drivable here — documented in
        # README).  Requires the cartesian config (gpio_lines above).
        if pins is None:
            checks.skip("motion (FORCE_MOVE)", gpio_note)
        else:
            ok, reply = gcode.command(
                "FORCE_MOVE STEPPER=stepper_x DISTANCE=5 VELOCITY=10",
                timeout=CMD_TIMEOUT)
            if ok:
                checks.ok("motion (FORCE_MOVE stepper_x)",
                          "host queued steps to linux MCU")
            else:
                checks.fail("motion (FORCE_MOVE stepper_x)",
                            reply.strip().splitlines()[-1]
                            if reply else "no response")

        host_log_clean(checks, host_log)
    finally:
        if gcode:
            gcode.close()
        if host and host.poll() is None:
            host.terminate()
            try:
                host.wait(timeout=5)
            except subprocess.TimeoutExpired:
                host.kill()
        if fw and fw.poll() is None:
            try:
                with open(host_mcu, "w") as f:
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
        for p in (host_mcu, gcode_tty):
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
        if not args.keep:
            shutil.rmtree(tmpdir, ignore_errors=True)


# ---------------------------------------------------------------------------
# Tether device backend (klipper_posdrive_sim) via PTY<->TCP bridge
# ---------------------------------------------------------------------------

def run_device(args, checks, tmpdir, tether_klippy):
    sim = args.posdrive_sim or os.environ.get(
        "KLIPPY_HW_POSDRIVE_SIM", DEFAULT_POSDRIVE_SIM)
    if not (os.path.isfile(sim) and os.access(sim, os.X_OK)):
        checks.skip("device backend",
                    "klipper_posdrive_sim not found at %r — build it "
                    "(cmake --build build --target klipper_posdrive_sim)"
                    % sim)
        return

    port = free_tcp_port()
    host_mcu = "/tmp/klipper_host_%s" % os.path.basename(tmpdir)
    gcode_tty = "/tmp/tether_klippy_%s_gcode" % os.path.basename(tmpdir)
    host_log = os.path.join(tmpdir, "klippy_host.log")
    sim_log = os.path.join(tmpdir, "klipper_posdrive_sim.log")
    for p in (host_mcu, gcode_tty):
        try:
            os.unlink(p)
        except OSError:
            pass

    cfg = os.path.join(tmpdir, "printer.cfg")
    # Device dictionary pin enum: gpio0..gpio29 -> values 112..141.
    pins = []
    for i in range(9):
        pins.append("gpio%d" % i)
    write_cfg(cfg, host_mcu, pins=pins)

    sim_proc = host = None
    sim_log_f = host_log_f = None
    bridge = None
    gcode = None
    try:
        sim_log_f = open(sim_log, "wb")
        sim_proc = subprocess.Popen(
            [sim, "--port", str(port)],
            stdout=sim_log_f, stderr=subprocess.STDOUT)
        time.sleep(0.5)
        if sim_proc.poll() is not None:
            checks.fail("device backend", "klipper_posdrive_sim exited")
            return

        bridge = TcpPtyBridge(host_mcu, port)

        host_log_f = open(host_log, "wb")
        host = subprocess.Popen(
            [tether_klippy, "-I", gcode_tty, cfg],
            stdout=host_log_f, stderr=subprocess.STDOUT)

        deadline = time.monotonic() + args.timeout
        reply = ""
        while time.monotonic() < deadline:
            if host.poll() is not None:
                checks.fail("startup->ready",
                            "tether_klippy exited rc=%d" % host.returncode)
                return
            reply, _ = ums.m115_once(gcode_tty)
            if "Klipper state: Ready" in reply and "FIRMWARE_NAME" in reply:
                break
            try:
                with open(host_log, "r", errors="replace") as f:
                    hlog = f.read()
                if "exception" in hlog or "Unable to obtain" in hlog:
                    checks.fail("startup->ready",
                                "host connect exception")
                    return
            except OSError:
                pass
            time.sleep(1.0)
        else:
            checks.fail("startup->ready",
                        "timeout %.0fs waiting for Ready" % args.timeout)
            return
        checks.ok("startup->ready",
                  "klippy:ready against klipper_posdrive_sim:%d" % port)

        try:
            with open(host_log, "r", errors="replace") as f:
                hlog = f.read()
        except OSError:
            hlog = ""
        _check_identify(checks, hlog)

        gcode = GcodeTty(gcode_tty)
        if not run_ready_checks(checks, gcode, host_log):
            return

        # Homing: TrsyncEmu models the endstop switch firing on step
        # traffic, so G28 X exercises the full host homing path
        # (endstop_home arm, trsync reports, queue_step, position set).
        ok, reply = gcode.command("G28 X", timeout=CMD_TIMEOUT)
        if ok:
            checks.ok("homing G28 X", "endstop triggered, axis homed")
        else:
            checks.fail("homing G28 X",
                        reply.strip().splitlines()[-1]
                        if reply else "no response")

        ok, reply = gcode.command(
            "FORCE_MOVE STEPPER=stepper_x DISTANCE=5 VELOCITY=10",
            timeout=CMD_TIMEOUT)
        if ok:
            checks.ok("motion (FORCE_MOVE stepper_x)",
                      "host queued steps to device MCU")
        else:
            checks.fail("motion (FORCE_MOVE stepper_x)",
                        reply.strip().splitlines()[-1]
                        if reply else "no response")

        # Post-motion status: M114 must still answer (host not wedged).
        ok, reply = gcode.command("M114", timeout=10.0)
        if ok:
            checks.ok("post-motion status", "M114 ok after homing+move")
        else:
            checks.fail("post-motion status",
                        "no ok/Error: %r" % reply[-200:])

        host_log_clean(checks, host_log)
    finally:
        if gcode:
            gcode.close()
        if host and host.poll() is None:
            host.terminate()
            try:
                host.wait(timeout=5)
            except subprocess.TimeoutExpired:
                host.kill()
        if bridge:
            bridge.close()
        if sim_proc and sim_proc.poll() is None:
            sim_proc.terminate()
            try:
                sim_proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                sim_proc.kill()
        for p in (host_mcu, gcode_tty):
            try:
                os.unlink(p)
            except OSError:
                pass
        for f in (host_log_f, sim_log_f):
            if f:
                try:
                    f.close()
                except OSError:
                    pass
        if not args.keep:
            shutil.rmtree(tmpdir, ignore_errors=True)
        else:
            print("logs kept in %s" % tmpdir)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=
                                 argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--backend", choices=["upstream", "device"],
                    default="device",
                    help="MCU peer: 'device' = klipper_posdrive_sim "
                         "(default), 'upstream' = real linux-process "
                         "firmware")
    ap.add_argument("--tether-klippy", default=None,
                    help="tether_klippy binary (default %s)"
                         % DEFAULT_TETHER_KLIPPY)
    ap.add_argument("--posdrive-sim", default=None,
                    help="klipper_posdrive_sim binary (device backend)")
    ap.add_argument("--timeout", type=float, default=READY_TIMEOUT,
                    help="seconds to wait for klippy:ready")
    ap.add_argument("--keep", action="store_true",
                    help="keep temp dir and logs")
    args = ap.parse_args()

    tether_klippy = args.tether_klippy or os.environ.get(
        "TETHER_KLIPPY", DEFAULT_TETHER_KLIPPY)

    checks = hwlib.Checks(SCENARIO)
    if not (os.path.isfile(tether_klippy) and
            os.access(tether_klippy, os.X_OK)):
        checks.skip("tether_klippy binary",
                    "not found at %r — build the repo first "
                    "(cmake --build build -j8)" % tether_klippy)
        return checks.finish()

    tmpdir = tempfile.mkdtemp(prefix="host-path-scenario-")
    if args.backend == "upstream":
        run_upstream(args, checks, tmpdir, tether_klippy)
    else:
        run_device(args, checks, tmpdir, tether_klippy)
    return checks.finish()


if __name__ == "__main__":
    sys.exit(main())
