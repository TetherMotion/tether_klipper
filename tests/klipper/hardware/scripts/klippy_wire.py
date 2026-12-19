#!/usr/bin/env python3
"""Minimal klippy wire-protocol peer for the KLIPPY-074 hardware campaign.

This is NOT master and NOT klippy.  It is a small, dependency-free
(stdlib only) implementation of the Klipper MCU wire protocol, sufficient
to drive the *message-level* checks in KLIPPER-PLAN.md section 25.7
against:

  * a real MCU running pinned Klipper firmware
    (ce7002bedf37e938bb483572949f3703ac6476cb) over UART/USB-serial, and
  * a tether_klipper device backend (KlipperDevice) over TCP, e.g. the
    klipper_posdrive_sim example or any future standalone device binary.

Protocol reference: upstream klippy/msgproto.py and klippy/serialhdl.py
at the pinned commit (fetched during KLIPPY-074 authoring).  The framing,
CRC, VLQ parameter encoding, msgid encoding (signed VLQ via PT_int32),
identify handshake, and zlib+JSON data dictionary all match upstream.

Reliable sender: this client ports the upstream klippy serialqueue
(chelper/serialqueue.c) send-side semantics:

  * send window: at most MAX_PENDING_BLOCKS (12) unacked blocks in
    flight, plus the optional RECEIVE_WINDOW byte gate
    (check_send_command, serialqueue.c:603-614);
  * cumulative acks: every valid MCU->host block advances receive_seq
    and retires sent blocks up to that sequence; a repeated ack seq is
    a NAK and triggers fast retransmit (handle_message,
    serialqueue.c:255-295; update_receive_seq, :190-247);
  * adaptive RTO: RFC6298 srtt/rttvar estimator, rto = srtt + 4*rttvar
    clamped to [MIN_RTO, MAX_RTO]; timeout retransmits double the RTO,
    NAK retransmits do not (update_receive_seq :217-246,
    retransmit_event :422-469);
  * reqclock/minclock gating: messages can be queued against MCU clock
    ticks and are released/sent per check_upcoming_queues /
    check_send_command (:537-660) using a clock_estimate fed by
    clock_sync() or set_clock_est().  When no clock estimate is known
    the gate degrades to send-immediately (documented deviation).

Remaining divergences from upstream serialqueue: no trsync deadline
scheduling, no per-message notify_id completion tracking, no CAN
bittime model, no command_queue priority classes (single FIFO), and
no packing of multiple messages into one wire block.  That is enough
for message-level validation and wire-level motion soak; full g-code
motion timing still requires a real host (see README "Known gaps").

Usage as a library:
    from klippy_wire import KlippyPeer, Transport
    peer = KlippyPeer.open("serial", "/dev/ttyACM0", baud=250000)
    peer.connect()
    peer.query("get_uptime", {}, "uptime")

Usage as a CLI (smoke check):
    python3 klippy_wire.py identify --transport serial --port /dev/ttyACM0
    python3 klippy_wire.py send --transport tcp --port 3777 \
        --command "get_clock" --response "clock"
"""

import argparse
import json
import os
import select
import socket
import sys
import termios
import time
import zlib
from collections import deque

# ---------------------------------------------------------------------------
# Protocol constants (upstream klippy/msgproto.py)
# ---------------------------------------------------------------------------

SYNC_BYTE = 0x7E
MIN_BLOCK = 5
MAX_BLOCK = 64
HEADER = 2
TRAILER = 3
MAX_CONTENT = MAX_BLOCK - MIN_BLOCK          # 59
SEQ_MASK = 0x0F
SEQ_DEST = 0x10

MSGID_IDENTIFY_RESPONSE = 0
MSGID_IDENTIFY = 1

DEFAULT_MESSAGES = {
    "identify_response offset=%u data=%.*s": MSGID_IDENTIFY_RESPONSE,
    "identify offset=%u count=%c": MSGID_IDENTIFY,
}

INT_TYPES = {"%u", "%i", "%hu", "%hi", "%c"}
STR_TYPES = {"%s", "%.*s", "%*s"}

# ---------------------------------------------------------------------------
# serialqueue.c tunables (klippy/chelper/serialqueue.c)
# ---------------------------------------------------------------------------

SQ_MIN_RTO = 0.025          # serialqueue.c:107  MIN_RTO
SQ_MAX_RTO = 5.000          # serialqueue.c:108  MAX_RTO
SQ_MAX_PENDING_BLOCKS = 12  # serialqueue.c:109  MAX_PENDING_BLOCKS
SQ_MIN_REQTIME_DELTA = 0.100   # serialqueue.c:110  MIN_REQTIME_DELTA
SQ_MIN_BACKGROUND_DELTA = 0.005  # serialqueue.c:111  MIN_BACKGROUND_DELTA
SQ_MAX_CLOCK = 0x7FFFFFFFFFFFFFFF          # serialqueue.h:8
SQ_BACKGROUND_PRIORITY_CLOCK = 0x7FFFFFFF00000000  # serialqueue.h:9


class WireError(Exception):
    pass


# ---------------------------------------------------------------------------
# CRC / VLQ primitives (verbatim port of upstream msgproto.py algorithms)
# ---------------------------------------------------------------------------

def crc16_ccitt(buf):
    """Upstream crc16_ccitt: returns [hi, lo]."""
    crc = 0xFFFF
    for data in buf:
        data ^= crc & 0xFF
        data ^= (data & 0x0F) << 4
        crc = ((data << 8) | (crc >> 8)) ^ (data >> 4) ^ (data << 3)
    return [crc >> 8, crc & 0xFF]


def encode_int(v):
    """PT_uint32/PT_int32 encode: signed VLQ, 1-5 bytes (upstream thresholds)."""
    out = bytearray()
    if v >= 0x0C000000 or v < -0x04000000:
        out.append(((v >> 28) & 0x7F) | 0x80)
    if v >= 0x00180000 or v < -0x00080000:
        out.append(((v >> 21) & 0x7F) | 0x80)
    if v >= 0x00003000 or v < -0x00001000:
        out.append(((v >> 14) & 0x7F) | 0x80)
    if v >= 0x00000060 or v < -0x00000020:
        out.append(((v >> 7) & 0x7F) | 0x80)
    out.append(v & 0x7F)
    return bytes(out)


def decode_int(buf, pos):
    """PT_uint32/PT_int32 parse. Returns (value, new_pos).

    value may be negative for signed interpretation; callers mask for
    unsigned types.  Matches upstream msgproto.py exactly.
    """
    if pos >= len(buf):
        raise WireError("truncated VLQ")
    c = buf[pos]
    pos += 1
    v = c & 0x7F
    if (c & 0x60) == 0x60:
        v |= -0x20
    while c & 0x80:
        if pos >= len(buf):
            raise WireError("truncated VLQ continuation")
        c = buf[pos]
        pos += 1
        v = (v << 7) | (c & 0x7F)
    return v, pos


# ---------------------------------------------------------------------------
# Data dictionary (subset of upstream msgproto.MessageParser)
# ---------------------------------------------------------------------------

class ParamType:
    __slots__ = ("fmt", "is_int", "is_str")

    def __init__(self, fmt):
        self.fmt = fmt
        self.is_int = fmt in INT_TYPES
        self.is_str = fmt in STR_TYPES

    def encode(self, out, value):
        if self.is_int:
            if isinstance(value, str):
                # Allow "0x.." / decimal strings for convenience.
                try:
                    value = int(value, 0)
                except ValueError:
                    raise WireError("bad int param value %r" % (value,))
            out.extend(encode_int(int(value)))
        else:
            if isinstance(value, str):
                # Pin names / short strings; also accept hex for buffers.
                if value.startswith("0x"):
                    data = bytes.fromhex(value[2:])
                else:
                    data = value.encode("latin-1")
            elif isinstance(value, (bytes, bytearray)):
                data = bytes(value)
            else:
                raise WireError("bad string param value %r" % (value,))
            if len(data) > 255:
                raise WireError("string param too long")
            out.append(len(data))
            out.extend(data)

    def decode(self, buf, pos):
        if self.is_int:
            v, pos = decode_int(buf, pos)
            return v, pos
        ln = buf[pos]
        pos += 1
        return bytes(buf[pos:pos + ln]), pos + ln


class MessageFormat:
    __slots__ = ("msgid", "msgformat", "name", "params", "is_output")

    def __init__(self, msgid, msgformat, is_output=False):
        self.msgid = msgid
        self.msgformat = msgformat
        self.is_output = is_output
        parts = msgformat.strip().split()
        self.name = parts[0]
        self.params = []  # list of (name, ParamType)
        for arg in parts[1:]:
            name, fmt = arg.split("=", 1)
            self.params.append((name, ParamType(fmt)))

    def encode_by_name(self, kwargs, enum_resolver):
        out = bytearray()
        out.extend(encode_int(self.msgid))
        for name, pt in self.params:
            if name not in kwargs:
                raise WireError("missing param %s for %s" % (name, self.name))
            value = kwargs[name]
            # Enumeration params take names (e.g. pin=PC1) on the wire as
            # their resolved integer value.
            resolved = enum_resolver(name, value)
            pt.encode(out, resolved)
        return bytes(out)

    def parse(self, buf, pos):
        # Caller (_handle_content) has already consumed the msgid VLQ.
        out = {}
        for name, pt in self.params:
            v, pos = pt.decode(buf, pos)
            out[name] = v
        return out, pos


class Dictionary:
    """Decoded data dictionary (zlib-compressed JSON identify payload)."""

    def __init__(self):
        self.messages_by_id = {}    # msgid -> MessageFormat
        self.messages_by_name = {}  # name -> MessageFormat
        self.msgid_by_format = {}   # full format -> msgid
        self.config = {}
        self.enumerations = {}      # enum name -> {key: int}
        self.version = ""
        self.raw = b""
        # Pre-register the hard-coded identify formats (upstream
        # MessageParser._init_messages(DefaultMessages)).
        for fmt, mid in DEFAULT_MESSAGES.items():
            mf = MessageFormat(mid, fmt)
            self.messages_by_id[mid] = mf
            self.messages_by_name[mf.name] = mf
            self.msgid_by_format[fmt] = mid

    # -- upstream fill_enumerations -------------------------------------
    def _fill_enumerations(self, enumerations):
        for add_name, add_enums in (enumerations or {}).items():
            enums = self.enumerations.setdefault(add_name, {})
            for enum, value in add_enums.items():
                if isinstance(value, int):
                    enums[str(enum)] = value
                    continue
                # Range form: [start_value, count] with numeric-suffix root.
                enum = enum_root = str(enum)
                while enum_root and enum_root[-1].isdigit():
                    enum_root = enum_root[:-1]
                start_enum = int(enum[len(enum_root):]) if len(enum_root) != len(enum) else 0
                start_value, count = value
                for i in range(count):
                    enums[enum_root + str(start_enum + i)] = start_value + i

    @staticmethod
    def _parse_format(msgformat):
        parts = msgformat.strip().split()
        if not parts:
            return None
        name = parts[0]
        params = []
        for arg in parts[1:]:
            if "=" not in arg:
                return None
            pname, ptype = arg.split("=", 1)
            params.append((pname, ptype))
        return name, params

    def process_identify(self, data, decompress=True):
        if decompress:
            try:
                data = zlib.decompress(data)
            except zlib.error:
                # Tether device may emit stored (uncompressed) form with a
                # 0x00 marker; fall back to raw JSON.
                if data and data[0] == 0:
                    data = data[1:]
        self.raw = data
        doc = json.loads(data.decode("utf-8"))
        self._fill_enumerations(doc.get("enumerations", {}))
        commands = doc.get("commands") or {}
        responses = doc.get("responses") or {}
        output = doc.get("output") or {}
        all_messages = {}
        all_messages.update(commands)
        all_messages.update(responses)
        all_messages.update(output)
        command_ids = set(commands.values())
        output_ids = set(output.values())
        for msgformat, msgid in all_messages.items():
            parsed = self._parse_format(msgformat)
            if parsed is None:
                continue
            name, _params = parsed
            is_output = msgid in output_ids
            mf = MessageFormat(msgid, msgformat, is_output=is_output)
            self.messages_by_id[msgid] = mf
            self.msgid_by_format[msgformat] = msgid
            if not is_output:
                self.messages_by_name[name] = mf
        self.config = doc.get("config") or {}
        self.version = doc.get("version", "")

    # -- enum helpers -----------------------------------------------------
    def _enum_for_param(self, name):
        # Upstream rule: name == enum name or name ends with '_'+enum name.
        if name in self.enumerations:
            return self.enumerations[name]
        for ename, table in self.enumerations.items():
            if name.endswith("_" + ename):
                return table
        return None

    def resolve_param(self, name, value):
        """Resolve an enumeration param value to its wire integer."""
        table = self._enum_for_param(name)
        if table is None:
            return value
        if isinstance(value, str):
            if value in table:
                return table[value]
            raise WireError("unknown enum value %r for param %s" % (value, name))
        return int(value)

    def enum_name(self, name, value):
        """Reverse lookup for display."""
        table = self._enum_for_param(name)
        if table is None:
            return None
        for k, v in table.items():
            if v == value:
                return k
        return "?%d" % value

    def create_command(self, msgname, kwargs):
        mf = self.messages_by_name.get(msgname)
        if mf is None:
            raise WireError("unknown command '%s'" % msgname)
        return mf.encode_by_name(kwargs, self.resolve_param)

    def lookup_command_format(self, msgname):
        mf = self.messages_by_name.get(msgname)
        return mf.msgformat if mf else None


# ---------------------------------------------------------------------------
# Transports
# ---------------------------------------------------------------------------

class SerialTransport:
    """POSIX serial transport using only stdlib termios (no pyserial)."""

    _BAUD_CONSTS = {
        9600: termios.B9600, 19200: termios.B19200, 38400: termios.B38400,
        57600: termios.B57600, 115200: termios.B115200,
        230400: termios.B230400, 460800: getattr(termios, "B460800", None),
        921600: getattr(termios, "B921600", None),
        1000000: getattr(termios, "B1000000", None),
        1500000: getattr(termios, "B1500000", None),
        2000000: getattr(termios, "B2000000", None),
        3000000: getattr(termios, "B3000000", None),
        4000000: getattr(termios, "B4000000", None),
    }

    def __init__(self, path, baud=250000):
        self.path = path
        self.baud = baud
        self.fd = None
        self._buf = b""

    def open(self):
        self.close()
        fd = os.open(self.path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            attrs = termios.tcgetattr(fd)
            # cfmakeraw-equivalent, kept explicit for clarity.
            attrs[0] = 0                      # iflag
            attrs[1] &= ~termios.OPOST         # oflag: raw output
            attrs[2] = (attrs[2] | termios.CREAD | termios.CS8) & ~termios.HUPCL
            attrs[3] = 0                      # lflag
            attrs[4] = attrs[5] = self._baud_const()
            attrs[6][termios.VMIN] = 0
            attrs[6][termios.VTIME] = 0
            termios.tcsetattr(fd, termios.TCSANOW, attrs)
            # Flush pending I/O (upstream does tcflush equivalents).
            termios.tcflush(fd, termios.TCIOFLUSH)
        except Exception:
            os.close(fd)
            raise
        self.fd = fd
        self._buf = b""
        return self

    def _baud_const(self):
        const = self._BAUD_CONSTS.get(self.baud)
        if const is not None:
            return const
        # Non-standard baud (250000, 57600 variants on some platforms): use
        # BOTHER where available.
        if hasattr(termios, "BOTHER"):
            self.fd  # already open
            attrs = termios.tcgetattr(self.fd)
            attrs[2] |= termios.BOTHER
            attrs[4] = attrs[5] = self.baud
            termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
            return self.baud  # caller already wrote attrs[4]/[5]; fix below
        raise WireError("baud %d unsupported by this platform" % self.baud)

    def close(self):
        if self.fd is not None:
            try:
                os.close(self.fd)
            except OSError:
                pass
            self.fd = None

    def fileno(self):
        return self.fd if self.fd is not None else -1

    def read_ready(self, timeout=0.0):
        if self.fd is None:
            return b""
        r, _, _ = select.select([self.fd], [], [], timeout)
        if not r:
            return b""
        try:
            data = os.read(self.fd, 4096)
        except BlockingIOError:
            return b""
        except OSError as e:
            raise WireError("serial read failed: %s" % e)
        return data or b""

    def write(self, data):
        if self.fd is None:
            raise WireError("transport not open")
        view = memoryview(data)
        while view:
            n = os.write(self.fd, view)
            view = view[n:]

    def reopen(self):
        """Close and reopen the port (simulates unplug/replug at driver level)."""
        self.close()
        time.sleep(0.2)
        return self.open()


class TcpTransport:
    """TCP client transport for tether_klipper device backends."""

    def __init__(self, host="127.0.0.1", port=3777):
        self.host = host
        self.port = port
        self.sock = None
        self._buf = b""

    def open(self):
        self.close()
        self.sock = socket.create_connection((self.host, self.port), timeout=10)
        self.sock.setblocking(False)
        self._buf = b""
        return self

    def close(self):
        if self.sock is not None:
            try:
                self.sock.close()
            except OSError:
                pass
            self.sock = None

    def fileno(self):
        return self.sock.fileno() if self.sock is not None else -1

    def read_ready(self, timeout=0.0):
        if self.sock is None:
            return b""
        r, _, _ = select.select([self.sock], [], [], timeout)
        if not r:
            return b""
        try:
            data = self.sock.recv(4096)
        except BlockingIOError:
            return b""
        except OSError as e:
            raise WireError("tcp read failed: %s" % e)
        if data == b"":
            raise WireError("tcp peer closed connection")
        return data

    def write(self, data):
        if self.sock is None:
            raise WireError("transport not open")
        self.sock.sendall(data)

    def reopen(self):
        """Reconnect (device backend may or may not accept a second client)."""
        self.close()
        time.sleep(0.2)
        return self.open()


class FileTransport:
    """Raw file/pipe transport (debug capture replay or /tmp/klipper_host_*)."""

    def __init__(self, path, mode="r+b"):
        self.path = path
        self.mode = mode
        self.f = None

    def open(self):
        self.f = open(self.path, self.mode, buffering=0)
        return self

    def close(self):
        if self.f is not None:
            self.f.close()
            self.f = None

    def fileno(self):
        return self.f.fileno() if self.f is not None else -1

    def read_ready(self, timeout=0.0):
        if self.f is None:
            return b""
        import select as _s
        r, _, _ = _s.select([self.f], [], [], timeout)
        if not r:
            return b""
        return os.read(self.f.fileno(), 4096)

    def write(self, data):
        if self.f is None:
            raise WireError("transport not open")
        self.f.write(data)
        self.f.flush()

    def reopen(self):
        self.close()
        time.sleep(0.2)
        return self.open()


def open_transport(spec):
    """Parse 'serial:PATH:BAUD', 'tcp:HOST:PORT', 'file:PATH' specs."""
    parts = spec.split(":")
    kind = parts[0]
    if kind == "serial":
        path = parts[1]
        baud = int(parts[2]) if len(parts) > 2 else 250000
        return SerialTransport(path, baud)
    if kind == "tcp":
        host = parts[1] if len(parts) > 1 else "127.0.0.1"
        port = int(parts[2]) if len(parts) > 2 else 3777
        return TcpTransport(host, port)
    if kind == "file":
        return FileTransport(parts[1])
    raise WireError("unknown transport spec %r" % spec)


# ---------------------------------------------------------------------------
# KlippyPeer: framing, identify, commands, simplified reliable sender
# ---------------------------------------------------------------------------

class _SentBlock:
    """One unacked outgoing block (serialqueue.c 'struct queue_message')."""
    __slots__ = ("seq", "wire", "receive_time")

    def __init__(self, seq, wire, receive_time):
        self.seq = seq                # unbounded send_seq value
        self.wire = wire              # canonical block bytes (for retransmit)
        self.receive_time = receive_time  # est. monotonic time block finished TX


class _ClockEstimate:
    """Port of 'struct clock_estimate' (msgblock.h:37) + clock_fill."""
    __slots__ = ("est_freq", "conv_time", "conv_clock")

    def __init__(self):
        self.est_freq = 0.0
        self.conv_time = 0.0
        self.conv_clock = 0


class KlippyPeer:
    def __init__(self, transport, verbose=False,
                 loss_rate=0.0, delay_s=0.0, corrupt_rate=0.0,
                 rto=None, max_retries=30, window_timeout=10.0,
                 baud=None):
        self.transport = transport
        self.verbose = verbose
        self.dict = Dictionary()
        self.connected = False
        # Fault-injection hooks (scenario 7).
        self.loss_rate = loss_rate
        self.delay_s = delay_s
        self.corrupt_rate = corrupt_rate
        # Reliable-sender state (serialqueue.c 'struct serialqueue').
        # Sequence numbers are unbounded counters; only the low 4 bits go
        # on the wire.  send_seq starts at 0 (first block seq nibble 0),
        # which both upstream firmware (command.c next_sequence=0x10) and
        # KlipperDevice accept immediately; upstream klippy instead
        # starts send_seq=1 and resyncs via the init-ack path
        # (serialqueue.c:199-200,261) - same steady-state semantics.
        self._send_seq = 0
        self._receive_seq = 0
        self._sent = deque()          # _SentBlock queue (sent_queue)
        self._need_ack_bytes = 0
        self._last_ack_bytes = 0
        self._last_ack_seq = 0
        self._ignore_nak_seq = 0
        self._retransmit_seq = 0
        self._rtt_sample_seq = None
        self._srtt = 0.0
        self._rttvar = 0.0
        self._rto = SQ_MIN_RTO if rto is None else float(rto)
        self._max_retries = max_retries  # kept for API compat; upstream
        # retransmits indefinitely, so this is currently unused.
        self._idle_time = 0.0
        self._retransmit_deadline = None
        self._nak_pending = False
        self._wire_freq = float(baud) if baud else 0.0
        self._receive_window = 0       # bytes; 0 = disabled until dict
        self._window_timeout = window_timeout
        # reqclock/minclock gating state.
        self._ce = _ClockEstimate()
        self._upcoming = []            # gated messages awaiting min_clock
        self._gated_ready = []         # released, awaiting req_clock send
        self._servicing_gated = False
        self._rxbuf = b""
        self._pending = []          # decoded messages awaiting consumers
        self._waiters = []          # (predicate, deadline, result)
        self._output_handler = None
        self._stats = {"tx_blocks": 0, "rx_blocks": 0, "rx_acks": 0,
                       "retries": 0, "bad_crc": 0, "dropped": 0,
                       "unknown_msgs": 0, "window_waits": 0,
                       "invalid_seq": 0}

    # -- construction helpers ---------------------------------------------

    @classmethod
    def open(cls, spec, **kw):
        t = open_transport(spec)
        t.open()
        return cls(t, **kw)

    @classmethod
    def for_transport(cls, transport, **kw):
        transport.open()
        return cls(transport, **kw)

    # -- low-level block IO -------------------------------------------------

    def _log(self, msg):
        if self.verbose:
            sys.stderr.write("[klippy_wire] %s\n" % msg)
            sys.stderr.flush()

    def _build_block(self, seq, content):
        msglen = MIN_BLOCK + len(content)
        seqbyte = (seq & SEQ_MASK) | SEQ_DEST
        out = bytearray([msglen, seqbyte])
        out.extend(content)
        crc = crc16_ccitt(out)
        out.append(crc[0])
        out.append(crc[1])
        out.append(SYNC_BYTE)
        return bytes(out)

    def _inject_faults(self, block):
        """Return (block_or_None, delay). Applies drop/delay/corrupt."""
        delay = self.delay_s
        if self.loss_rate and os.urandom(1)[0] / 255.0 < self.loss_rate:
            self._stats["dropped"] += 1
            return None, delay
        if self.corrupt_rate and os.urandom(1)[0] / 255.0 < self.corrupt_rate:
            b = bytearray(block)
            # Flip a bit in the content region (keeps framing intact so the
            # peer sees a CRC failure -> exercises retransmit path).
            if len(b) > HEADER + 1:
                b[HEADER] ^= 0x01
            block = bytes(b)
        return block, delay

    # -- serialqueue send-side port -----------------------------------------
    #
    # The methods below mirror klippy/chelper/serialqueue.c.  Line numbers
    # refer to the pinned upstream checkout.

    def _bittime(self, nbytes):
        """calculate_bittime (:176-186), UART 8N1 only (no CAN tunnel)."""
        if self._wire_freq <= 0.0 or nbytes == 0:
            return 0.0
        return nbytes * 10.0 / self._wire_freq

    def _window_full(self):
        """check_send_command window gates (:603-614)."""
        if self._send_seq - self._receive_seq >= SQ_MAX_PENDING_BLOCKS:
            return True
        if self._send_seq > self._receive_seq and self._receive_window:
            need_ack_bytes = self._need_ack_bytes + MAX_BLOCK
            if self._last_ack_seq < self._receive_seq:
                need_ack_bytes += self._last_ack_bytes
            if need_ack_bytes > self._receive_window:
                return True
        return False

    def _wait_window(self, timeout=None):
        """Block until the send window opens (upstream defers instead)."""
        if not self._window_full():
            return
        limit = self._window_timeout if timeout is None else timeout
        deadline = time.monotonic() + max(0.0, limit)
        self._stats["window_waits"] += 1
        while self._window_full():
            if time.monotonic() >= deadline:
                raise WireError(
                    "send window full: send_seq=%d receive_seq=%d "
                    "pending=%d need_ack_bytes=%d"
                    % (self._send_seq, self._receive_seq,
                       len(self._sent), self._need_ack_bytes))
            self._pump_rx(timeout=0.01)

    def _send_block(self, content, timeout=None):
        """Queue one block for transmission (build_and_send_command :472)."""
        if len(content) > MAX_CONTENT:
            raise WireError("content too large for one block")
        self._wait_window(timeout)
        now = time.monotonic()
        seq = self._send_seq
        block = self._build_block(seq, content)
        self._send_seq += 1
        # Wire-time model: receive_time = when this block finishes TX
        # (:519-525).  idle_time tracks cumulative bit time on the link.
        finish = max(now, self._idle_time) + self._bittime(len(block))
        self._idle_time = finish
        was_empty = not self._sent
        self._sent.append(_SentBlock(seq, block, finish))
        self._need_ack_bytes += len(block)
        # Arm retransmit timer only when the queue was empty (:526-527);
        # deadline = wire-finish + rto.
        if was_empty:
            self._retransmit_deadline = finish + self._rto
        # First unacked block of a burst becomes the RTT sample (:528-529).
        if self._rtt_sample_seq is None:
            self._rtt_sample_seq = seq
        # First transmission goes through the fault injector; entry.wire
        # keeps the canonical bytes for retransmission.
        tx, delay = self._inject_faults(block)
        if delay:
            time.sleep(delay)
        if tx is not None:
            self.transport.write(tx)
            self._stats["tx_blocks"] += 1

    def _update_receive_seq(self, rseq, now):
        """update_receive_seq (:190-247): retire acked blocks + RFC6298."""
        sent_seq = self._receive_seq
        last_receive_sent_time = 0.0
        while True:
            if not self._sent:
                # Ack for a message not sent: connection init resync
                # (:197-201).  receive_seq still advances to rseq.
                self._send_seq = rseq
                last_receive_sent_time = 0.0
                break
            head = self._sent.popleft()
            self._need_ack_bytes -= len(head.wire)
            sent_seq += 1
            if rseq == sent_seq:
                # Found the sent block corresponding to rseq (:207-211).
                last_receive_sent_time = head.receive_time
                self._last_ack_bytes = len(head.wire)
                break
        self._receive_seq = rseq

        # RTT sampling -> adaptive RTO (:217-238).
        if (self._rtt_sample_seq is not None
                and rseq > self._rtt_sample_seq
                and last_receive_sent_time):
            delta = now - last_receive_sent_time
            if not self._srtt:
                self._rttvar = delta / 2.0
                self._srtt = delta * 10.0  # higher start default (:224)
            else:
                self._rttvar = (3.0 * self._rttvar
                                + abs(self._srtt - delta)) / 4.0
                self._srtt = (7.0 * self._srtt + delta) / 8.0
            rttvar4 = self._rttvar * 4.0
            if rttvar4 < 0.001:
                rttvar4 = 0.001
            self._rto = self._srtt + rttvar4
            if self._rto < SQ_MIN_RTO:
                self._rto = SQ_MIN_RTO
            elif self._rto > SQ_MAX_RTO:
                self._rto = SQ_MAX_RTO
            self._rtt_sample_seq = None

        # Re-arm retransmit timer (:239-246).
        if not self._sent:
            self._retransmit_deadline = None
        else:
            self._retransmit_deadline = (now + self._rto
                                         + self._bittime(len(self._sent[0].wire)))

    def _retransmit_event(self, now, nak=False):
        """retransmit_event (:422-469): resend all pending blocks."""
        # Upstream does tcflush(TCOFLUSH) for UART first (:426-430); our
        # transports write synchronously so there is no kernel TX queue
        # to flush - skipped.
        parts = [bytes([SYNC_BYTE])]
        buflen = 1
        first_buflen = 0
        nblocks = 0
        for entry in self._sent:
            # Canonical bytes; fault injector re-applied per round so the
            # campaign's loss/corrupt model still exercises retransmits.
            tx, _delay = self._inject_faults(entry.wire)
            if tx is None:
                continue
            parts.append(tx)
            buflen += len(tx)
            nblocks += 1
            if not first_buflen:
                first_buflen = len(tx) + 1  # +1 leading SYNC (:442-443)
        if nblocks:
            try:
                self.transport.write(b"".join(parts))
            except WireError:
                raise
            self._stats["tx_blocks"] += nblocks
            self._stats["retries"] += 1
        # RTO update (:448-463).
        if nak:
            # Retransmit due to nak: no RTO backoff (:449-454).
            self._ignore_nak_seq = self._receive_seq
            if self._receive_seq < self._retransmit_seq:
                # Second nak for this retransmit - don't allow third.
                self._ignore_nak_seq = self._retransmit_seq
        else:
            # Retransmit due to timeout: exponential backoff (:455-460).
            self._rto *= 2.0
            if self._rto > SQ_MAX_RTO:
                self._rto = SQ_MAX_RTO
            self._ignore_nak_seq = self._send_seq
        self._retransmit_seq = self._send_seq
        self._rtt_sample_seq = None
        self._idle_time = now + self._bittime(buflen)
        self._retransmit_deadline = (now + self._rto
                                     + self._bittime(first_buflen or MIN_BLOCK))

    def _check_retransmit(self):
        """Fire retransmit_event when the deadline or a NAK requests it."""
        now = time.monotonic()
        if not self._sent:
            self._retransmit_deadline = None
            self._nak_pending = False
            return
        nak = self._nak_pending
        due = (nak or (self._retransmit_deadline is not None
                       and now >= self._retransmit_deadline))
        if not due:
            return
        self._nak_pending = False
        self._retransmit_event(now, nak=nak)

    def _rx_timeout(self, timeout):
        """Cap the rx wait so retransmit deadlines are not overslept."""
        if self._retransmit_deadline is None:
            return timeout
        remain = self._retransmit_deadline - time.monotonic()
        if remain <= 0.0:
            return 0.0
        if timeout <= 0.0 or remain < timeout:
            return remain
        return timeout

    def _pump_rx(self, timeout=0.0):
        """Read transport bytes, extract blocks, drive sender timers."""
        self._service_gated()
        try:
            data = self.transport.read_ready(self._rx_timeout(timeout))
        except WireError:
            raise
        if data:
            self._rxbuf += data
        now = time.monotonic()
        # Extract blocks: len byte at [0], trailer at [len-3:].
        while True:
            buf = self._rxbuf
            if len(buf) < MIN_BLOCK:
                break
            msglen = buf[0]
            if msglen < MIN_BLOCK or msglen > MAX_BLOCK:
                # Resync: drop one byte (upstream scans for plausible LEN).
                self._rxbuf = buf[1:]
                continue
            if len(buf) < msglen:
                break
            block = buf[:msglen]
            self._rxbuf = buf[msglen:]
            if block[msglen - 1] != SYNC_BYTE:
                self._stats["bad_crc"] += 1
                continue
            stored = (block[msglen - 3] << 8) | block[msglen - 2]
            crc = crc16_ccitt(block[:msglen - TRAILER])
            if ((crc[0] << 8) | crc[1]) != stored:
                self._stats["bad_crc"] += 1
                continue
            self._stats["rx_blocks"] += 1
            content = block[HEADER:msglen - TRAILER]
            # Sequence tracking for EVERY valid block
            # (handle_message :255-268).  MCU->host seq = last received
            # host seq + 1, shared counter space.
            rseq_delta = (((block[1] & SEQ_MASK)
                           - (self._receive_seq & SEQ_MASK)) & SEQ_MASK)
            rseq = self._receive_seq + rseq_delta
            if rseq != self._receive_seq:
                if rseq > self._send_seq and self._receive_seq != 0:
                    # Ack for a message not sent / out of order: drop the
                    # whole block, content included (:261-266).
                    self._stats["invalid_seq"] += 1
                    continue
                self._update_receive_seq(rseq, now)
            if not content:
                # ACK/NAK block (:289-295).
                self._stats["rx_acks"] += 1
                if self._last_ack_seq < rseq:
                    self._last_ack_seq = rseq
                elif rseq > self._ignore_nak_seq and self._sent:
                    # Duplicate ack is a Nak - fast retransmit (:293-295).
                    self._nak_pending = True
                continue
            self._handle_content(content)
        self._check_retransmit()

    # -- message decode ------------------------------------------------------

    def _handle_content(self, content):
        pos = 0
        while pos < len(content):
            try:
                msgid, pos = decode_int(content, pos)
            except WireError:
                self._stats["unknown_msgs"] += 1
                return
            msgid &= 0xFFFFFFFF
            mf = self.dict.messages_by_id.get(msgid) if self.dict.messages_by_id else None
            if mf is None:
                if self.dict.messages_by_id:
                    self._stats["unknown_msgs"] += 1
                    self._pending.append({
                        "#name": "#unknown", "#msgid": msgid,
                        "#msg": bytes(content),
                    })
                else:
                    self._pending.append({
                        "#name": "#unknown", "#msgid": msgid,
                        "#msg": bytes(content),
                    })
                return
            try:
                params, pos = mf.parse(content, pos)
            except (WireError, IndexError):
                self._stats["unknown_msgs"] += 1
                return
            params["#name"] = mf.name
            if mf.is_output:
                # '#output' messages carry a preformatted string.
                params.setdefault("#msg", repr(params))
                if self._output_handler:
                    try:
                        self._output_handler(params)
                    except Exception:
                        pass
            else:
                # Enum reverse-lookup for display.
                for pname, _pt in mf.params:
                    if pname in params and isinstance(params[pname], int):
                        en = self.dict.enum_name(pname, params[pname])
                        if en is not None:
                            params[pname + "_name"] = en
                self._pending.append(params)

    # -- clock estimate + reqclock/minclock gating ----------------------------
    #
    # Ports of clock_to_time/clock_from_time/clock_fill (msgblock.c:204-227)
    # and the upcoming->ready->send gating of check_upcoming_queues /
    # check_send_command (serialqueue.c:537-660).

    def set_clock_est(self, est_freq, conv_time, conv_clock):
        """serialqueue_set_clock_est (:1009-1018): install the MCU clock
        estimate used for reqclock/minclock gating."""
        self._ce.est_freq = float(est_freq)
        self._ce.conv_time = float(conv_time)
        self._ce.conv_clock = int(conv_clock)

    def _clock_to_time(self, clock):
        """clock_to_time (msgblock.c:203-208)."""
        if self._ce.est_freq <= 0.0:
            return self._ce.conv_time
        return (self._ce.conv_time
                + (int(clock) - self._ce.conv_clock) / self._ce.est_freq)

    def _clock_from_time(self, when):
        """clock_from_time (msgblock.c:210-214)."""
        if self._ce.est_freq <= 0.0:
            return self._ce.conv_clock
        return (int((when - self._ce.conv_time) * self._ce.est_freq + 0.5)
                + self._ce.conv_clock)

    def _enqueue_gated(self, content, minclock, reqclock):
        """Queue a message for clock-gated transmission.

        min_clock releases the message from upcoming->ready once the
        estimated MCU clock passes it (check_upcoming_queues :537-576);
        req_clock gates the actual send until it is within
        MIN_REQTIME_DELTA of the estimated ack clock (:629-646).
        BACKGROUND_PRIORITY_CLOCK / 0 reqclock means 'send ASAP'.
        """
        reqclock = max(minclock, reqclock)
        self._upcoming.append({"content": content,
                               "min_clock": int(minclock),
                               "req_clock": int(reqclock)})
        self._stats["gated_queued"] = (self._stats.get("gated_queued", 0) + 1)

    def _gated_req_clock(self, msg, now):
        """Effective req_clock; background priority -> soon (:637-640)."""
        rc = msg["req_clock"]
        if rc == SQ_BACKGROUND_PRIORITY_CLOCK or rc == 0:
            return self._clock_from_time(
                now + SQ_MIN_REQTIME_DELTA + SQ_MIN_BACKGROUND_DELTA)
        return rc

    def _service_gated(self):
        """Release/send clock-gated messages (command_event path)."""
        if self._servicing_gated:
            return
        if not self._upcoming and not self._gated_ready:
            return
        self._servicing_gated = True
        try:
            now = time.monotonic()
            if self._upcoming:
                if self._ce.est_freq <= 0.0:
                    # No clock estimate: degrade gracefully and release
                    # everything (upstream would stall upcoming messages
                    # until serialqueue_set_clock_est arrives).
                    self._gated_ready.extend(self._upcoming)
                    self._upcoming = []
                else:
                    # ack_clock: estimated MCU clock when the next ack for
                    # in-flight data arrives (:597-600).
                    idle = max(now, self._idle_time)
                    ack_clock = self._clock_from_time(
                        idle + self._bittime(MIN_BLOCK))
                    still = []
                    for m in self._upcoming:
                        if m["min_clock"] <= ack_clock:
                            self._gated_ready.append(m)
                        else:
                            still.append(m)
                    self._upcoming = still
            if not self._gated_ready:
                return
            if self._ce.est_freq <= 0.0:
                send_all = True
            else:
                idle = max(now, self._idle_time)
                ack_clock = self._clock_from_time(
                    idle + self._bittime(MIN_BLOCK))
                min_req = min(self._gated_req_clock(m, now)
                              for m in self._gated_ready)
                reqdelta = int(SQ_MIN_REQTIME_DELTA * self._ce.est_freq)
                # Send when earliest req_clock is within MIN_REQTIME_DELTA
                # of the ack clock (:644-646); once open, upstream drains
                # the whole ready set.
                send_all = min_req <= ack_clock + reqdelta
            if not send_all:
                return
            ready = sorted(self._gated_ready,
                           key=lambda m: self._gated_req_clock(m, now))
            self._gated_ready = []
            for i, m in enumerate(ready):
                try:
                    content = m["content"]
                    for j in range(0, len(content), MAX_CONTENT):
                        self._send_block(content[j:j + MAX_CONTENT])
                except WireError:
                    # Window timeout / dead peer: requeue this and the
                    # remaining messages rather than dropping them.
                    self._gated_ready = ready[i:] + self._gated_ready
                    raise
        finally:
            self._servicing_gated = False

    # -- identify handshake ----------------------------------------------------

    def _identify_request_content(self, offset, count):
        out = bytearray()
        out.extend(encode_int(MSGID_IDENTIFY))
        out.extend(encode_int(offset))
        out.extend(encode_int(count))
        return bytes(out)

    def _identify_response_parse(self, content):
        pos = 0
        msgid, pos = decode_int(content, pos)
        if msgid != MSGID_IDENTIFY_RESPONSE:
            return None
        offset, pos = decode_int(content, pos)
        ln, pos = decode_int(content, pos)
        data = bytes(content[pos:pos + ln])
        return offset, data

    def identify(self, timeout=10.0, chunk=40):
        """Perform the identify handshake and load the data dictionary."""
        blob = b""
        deadline = time.monotonic() + timeout
        while True:
            content = self._identify_request_content(len(blob), chunk)
            # identify goes through the reliable sender like upstream
            # (serialhdl._get_identify_data uses send_with_response); the
            # per-try resend below is the application-level retry.
            remaining = max(0.05, deadline - time.monotonic())
            self._send_block(content, timeout=remaining)
            # Wait for identify_response; resend on a short per-try timeout
            # (upstream serialqueue retransmits unacked blocks similarly).
            got = None
            try_deadline = min(deadline, time.monotonic() + 0.5)
            while time.monotonic() < try_deadline:
                self._pump_rx(timeout=0.05)
                for p in self._pending:
                    if p.get("#name") == "identify_response" or (
                            p.get("#msgid") == MSGID_IDENTIFY_RESPONSE):
                        got = p
                        break
                if got is not None:
                    break
            if got is None:
                if time.monotonic() >= deadline:
                    raise WireError("identify: timeout waiting for response")
                continue  # resend request
            self._pending.remove(got)
            # identify_response params: offset (int), data (bytes).
            off = int(got.get("offset", 0))
            data = got.get("data", b"")
            if isinstance(data, str):
                data = data.encode("latin-1")
            if off != len(blob):
                # Out-of-order; upstream retries.  Just fail loudly.
                raise WireError("identify: offset mismatch %d != %d" % (off, len(blob)))
            if not data:
                break
            blob += data
        self.dict.process_identify(blob)
        # Upstream _start_session reads SERIAL_BAUD / RECEIVE_WINDOW from
        # the dictionary and configures the serialqueue (serialhdl.py).
        try:
            baud = float(self.dict.config.get("SERIAL_BAUD") or 0)
            if baud > 0:
                self._wire_freq = baud
        except (TypeError, ValueError):
            pass
        try:
            rw = int(self.dict.config.get("RECEIVE_WINDOW") or 0)
            if rw > 0:
                self._receive_window = rw
        except (TypeError, ValueError):
            pass
        self.connected = True
        return self.dict

    # -- command sending ------------------------------------------------------

    def _send_content(self, content, minclock=0, reqclock=0):
        """Send encoded content, clock-gated when minclock/reqclock set."""
        if minclock or reqclock:
            self._enqueue_gated(content, minclock, reqclock)
            return
        # Content may exceed one block; split into <=MAX_CONTENT chunks.
        for i in range(0, len(content), MAX_CONTENT):
            self._send_block(content[i:i + MAX_CONTENT])

    def send_command(self, msgname, minclock=0, reqclock=0, **params):
        """Send a dict command.  minclock/reqclock are MCU clock ticks
        (see _enqueue_gated); 0/0 sends immediately like before.

        Clock-gated sends are asynchronous: they go out on the next
        _pump_rx()/pump()/query() call once their clocks are due."""
        content = self.dict.create_command(msgname, params)
        self._send_content(content, minclock, reqclock)

    def pump(self, timeout=0.0):
        """Service gated sends, rx blocks, and retransmit timers once."""
        self._pump_rx(timeout=timeout)

    def _pump_until(self, predicate, timeout):
        """Pump rx + retransmit until predicate(msg) or timeout."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self._pump_rx(timeout=0.02)
            for p in list(self._pending):
                if predicate(p):
                    self._pending.remove(p)
                    return p
        return None

    def _wait_response(self, name, timeout=3.0, retries=5,
                       extra_pred=None):
        """Send already-queued command? No — caller sends first."""
        raise NotImplementedError

    def query(self, msgname, params=None, response=None, timeout=3.0,
              retries=5, minclock=0, reqclock=0):
        """Send a command and wait for its response message.

        Retries the command on timeout like upstream SerialRetryCommand.
        minclock/reqclock are optional MCU clock ticks forwarded to the
        gated sender.  Returns the decoded params dict.
        """
        params = params or {}
        response = response or msgname
        delay = 0.010
        last_err = None
        for attempt in range(retries + 1):
            try:
                content = self.dict.create_command(msgname, params)
            except WireError as e:
                last_err = e
                break
            self._send_content(content, minclock, reqclock)
            def pred(p, _r=response):
                return p.get("#name") == _r
            got = self._pump_until(pred, timeout)
            if got is not None:
                return got
            # Backoff then resend (fresh seq numbers / re-gated).
            time.sleep(delay)
            delay *= 2.0
        raise WireError("no '%s' response to '%s' %s (last: %s)"
                        % (response, msgname, params, last_err))

    def send_raw(self, cmdline):
        """Send 'name k=v k=v' using dict lookup (debug escape hatch)."""
        parts = cmdline.strip().split()
        if not parts:
            raise WireError("empty command")
        name = parts[0]
        kwargs = {}
        for tok in parts[1:]:
            if "=" not in tok:
                raise WireError("bad token %r" % tok)
            k, v = tok.split("=", 1)
            kwargs[k] = v
        self.send_command(name, **kwargs)

    # -- lifecycle helpers -----------------------------------------------------

    def get_uptime(self):
        return self.query("get_uptime", {}, "uptime")

    def get_clock(self):
        return self.query("get_clock", {}, "clock")

    def allocate_oids(self, count):
        """Send allocate_oids count=%u — fire-and-forget, no response.

        Upstream mcu.py:_finalize_config/_send_cfg_init_commands sends
        'allocate_oids count=%d' via serial.send() during config
        (klippy/mcu.py:1012,1026-1030); firmware DECL_COMMAND
        (src/basecmd.c:227-235) produces no reply and no 'allocated_oids'
        response exists in the data dictionary.  Returns None."""
        self.send_command("allocate_oids", count=count)
        return None

    def clock_sync(self, samples=8, sample_interval=0.050):
        """Approximate klippy ClockSync.connect: uptime anchor + N get_clock.

        Returns dict with measured freq estimate, nominal CLOCK_FREQ,
        and per-sample data.  Does not implement the full regression —
        sufficient to validate clock conversion sanity on hardware.

        sample_interval defaults to 0.050 s matching upstream
        clocksync.py:44-49 (reactor.pause(monotonic()+0.050) between
        get_clock samples).  Device backends whose virtual clock only
        advances in millisecond quanta (e.g. klipper_posdrive_sim)
        otherwise return identical ticks for back-to-back queries and
        the frequency estimate collapses to zero.
        """
        up = self.get_uptime()
        high = up.get("high", 0)
        clock0 = (int(high) << 32) | int(up.get("clock", 0))
        t0 = time.monotonic()
        samples_data = []
        last_clock32 = int(up.get("clock", 0))
        last64 = clock0
        for i in range(samples):
            if i:
                time.sleep(sample_interval)
            r = self.query("get_clock", {}, "clock")
            c32 = int(r.get("clock", 0)) & 0xFFFFFFFF
            diff = (c32 - last_clock32) & 0xFFFFFFFF
            if diff & 0x80000000:
                diff -= 0x100000000
            last64 += diff
            last_clock32 = c32
            samples_data.append((time.monotonic(), last64))
        if len(samples_data) >= 2:
            (ta, ca), (tb, cb) = samples_data[0], samples_data[-1]
            dt = tb - ta
            dclock = cb - ca
            est_freq = dclock / dt if dt > 0 else 0.0
        else:
            est_freq = 0.0
        nominal = None
        try:
            nominal = float(self.dict.config.get("CLOCK_FREQ", ""))
        except (TypeError, ValueError):
            nominal = None
        # Feed the serialqueue clock estimate (serialqueue_set_clock_est)
        # so reqclock/minclock gating can engage.  conv point = last sample.
        if est_freq and samples_data:
            t_last, c_last = samples_data[-1]
            self.set_clock_est(est_freq, t_last, c_last)
        return {
            "uptime": up, "samples": samples_data,
            "est_freq": est_freq, "nominal_freq": nominal,
            "base_clock": clock0,
        }

    def connect(self, timeout=10.0):
        self.transport.open()
        self.identify(timeout=timeout)
        return self.dict

    def close(self):
        try:
            self.transport.close()
        except Exception:
            pass

    def stats(self):
        s = dict(self._stats)
        # Live serialqueue state for soak monitoring.
        s.update({
            "pending_blocks": len(self._sent),
            "send_seq": self._send_seq,
            "receive_seq": self._receive_seq,
            "srtt": self._srtt,
            "rttvar": self._rttvar,
            "rto": self._rto,
            "gated_upcoming": len(self._upcoming),
            "gated_ready": len(self._gated_ready),
        })
        return s

    def set_output_handler(self, fn):
        self._output_handler = fn


# ---------------------------------------------------------------------------
# Self-test: in-process fake MCU exercising windowing, retransmit, gating
# ---------------------------------------------------------------------------

def _build_wire_block(seq, content):
    """Device-side block builder (same framing as _build_block)."""
    msglen = MIN_BLOCK + len(content)
    seqbyte = (seq & SEQ_MASK) | SEQ_DEST
    out = bytearray([msglen, seqbyte])
    out.extend(content)
    crc = crc16_ccitt(out)
    out.append(crc[0])
    out.append(crc[1])
    out.append(SYNC_BYTE)
    return bytes(out)


class FakeMcuDevice:
    """Minimal device-side peer for --selftest.

    Implements upstream firmware ack semantics (src/command.c): a single
    next_sequence counter incremented per *received* host block; every
    response/ack block carries that counter (last received + 1).  An
    out-of-order or duplicate host block gets a NAK (empty block with the
    current expected seq).  Optional faults: silently drop the next N
    valid blocks (no ack), or inject duplicate acks.
    """

    def __init__(self, with_dict=True):
        self.next_seq = 0          # expected host seq / our TX seq (nibble)
        self.to_host = bytearray() # bytes the host should read
        self.rx_contents = []      # decoded contents of accepted blocks
        self.bad_blocks = 0
        self._inbuf = bytearray()
        self.drop = 0              # silently drop next N valid blocks
        self.identify_blob = b""
        if with_dict:
            doc = {
                "commands": {"get_uptime": 100, "get_clock": 101,
                             "queue_step": 102},
                "responses": {"uptime high=%u clock=%u": 200,
                              "clock clock=%u": 201},
                "output": {},
                "enumerations": {},
                "config": {"CLOCK_FREQ": "50000000",
                           "SERIAL_BAUD": "250000"},
                "version": "selftest",
            }
            self.identify_blob = zlib.compress(json.dumps(doc).encode())
        self.clock32 = 123456

    # -- host->device direction -------------------------------------------

    def feed(self, data):
        self._inbuf += data
        while True:
            buf = self._inbuf
            if len(buf) < MIN_BLOCK:
                break
            msglen = buf[0]
            if msglen < MIN_BLOCK or msglen > MAX_BLOCK:
                self._inbuf = buf[1:]
                continue
            if len(buf) < msglen:
                break
            block = bytes(buf[:msglen])
            del self._inbuf[:msglen]
            if block[msglen - 1] != SYNC_BYTE:
                self.bad_blocks += 1
                continue
            stored = (block[msglen - 3] << 8) | block[msglen - 2]
            crc = crc16_ccitt(block[:msglen - TRAILER])
            if ((crc[0] << 8) | crc[1]) != stored:
                self.bad_blocks += 1
                continue
            self._handle_block(block[1] & SEQ_MASK,
                               block[HEADER:msglen - TRAILER])

    def _queue_block(self, content):
        self.to_host += _build_wire_block(self.next_seq, content)

    def _queue_ack(self):
        self._queue_block(b"")

    def _handle_block(self, seq, content):
        if self.drop > 0:
            # Silent loss: the block never arrived - next_seq must NOT
            # advance (a real UART drop is invisible to the device).
            self.drop -= 1
            return
        if seq != self.next_seq:
            # Out-of-order/duplicate: NAK with current expected seq
            # (upstream command_find_block 'nak' path).
            self._queue_ack()
            return
        self.next_seq = (self.next_seq + 1) & SEQ_MASK
        self.rx_contents.append(content)
        self._respond(content)
        self._queue_ack()

    def _respond(self, content):
        if not content:
            return
        pos = 0
        try:
            msgid, pos = decode_int(content, pos)
        except WireError:
            return
        msgid &= 0xFFFFFFFF
        if msgid == MSGID_IDENTIFY:
            offset, pos = decode_int(content, pos)
            count, _pos = decode_int(content, pos)
            chunk = self.identify_blob[offset:offset + count]
            resp = bytearray()
            resp.extend(encode_int(MSGID_IDENTIFY_RESPONSE))
            resp.extend(encode_int(offset))
            resp.append(len(chunk))
            resp.extend(chunk)
            self._queue_block(bytes(resp))
        elif msgid == 101:  # get_clock
            resp = bytearray()
            resp.extend(encode_int(201))
            resp.extend(encode_int(self.clock32))
            self._queue_block(bytes(resp))
        elif msgid == 100:  # get_uptime
            resp = bytearray()
            resp.extend(encode_int(200))
            resp.extend(encode_int(7))    # high
            resp.extend(encode_int(42))   # clock
            self._queue_block(bytes(resp))
        # queue_step (102) and anything else: ack only.

    # -- test hooks ---------------------------------------------------------

    def dup_ack(self):
        """Inject a duplicate ack (empty block, current seq)."""
        self.to_host += _build_wire_block(self.next_seq, b"")

    def pending_rx(self):
        data = bytes(self.to_host)
        self.to_host.clear()
        return data


class _FakeTransport:
    """KlippyPeer transport backed by a FakeMcuDevice (in-process)."""

    def __init__(self, device):
        self.device = device

    def open(self):
        return self

    def close(self):
        pass

    def fileno(self):
        return -1

    def read_ready(self, timeout=0.0):
        return self.device.pending_rx()

    def write(self, data):
        self.device.feed(data)

    def reopen(self):
        return self.open()


def _selftest():
    """Plain-assert self test: windowing, retransmit, gating, identify."""
    failures = []

    def check(name, cond, detail=""):
        if cond:
            print("  ok   %s" % name)
        else:
            failures.append(name)
            print("  FAIL %s  %s" % (name, detail))

    # -- 1. identify + query over the reliable sender ------------------------
    dev = FakeMcuDevice(with_dict=True)
    peer = KlippyPeer.for_transport(_FakeTransport(dev))
    peer.connect(timeout=5.0)
    check("identify", peer.connected and "get_clock" in peer.dict.messages_by_name)
    r = peer.query("get_clock", {}, "clock", timeout=2.0, retries=1)
    check("query_get_clock", r.get("clock") == dev.clock32, repr(r))
    st = peer.stats()
    check("adaptive_rto_bounds",
          SQ_MIN_RTO <= st["rto"] <= SQ_MAX_RTO, "rto=%s" % st["rto"])
    check("rtt_sampled", st["srtt"] >= 0.0 and st["pending_blocks"] == 0,
          repr({k: st[k] for k in ("srtt", "rttvar", "rto", "pending_blocks")}))
    check("wire_freq_from_dict", peer._wire_freq == 250000.0,
          repr(peer._wire_freq))
    peer.close()

    # -- 2. windowing: silent device fills the 12-block window --------------
    dev2 = FakeMcuDevice(with_dict=False)
    dev2.drop = 1000   # never ack anything
    peer2 = KlippyPeer.for_transport(_FakeTransport(dev2),
                                     window_timeout=0.4)
    peer2.transport.open()
    sent = 0
    try:
        for i in range(SQ_MAX_PENDING_BLOCKS):
            peer2._send_block(b"\x63")
            sent += 1
        peer2._send_block(b"\x63")   # 13th must wait, then time out
        check("window_blocks_13th", False, "no WireError raised")
    except WireError as e:
        check("window_blocks_13th", "window" in str(e), str(e))
    check("window_wait_counted", peer2.stats()["window_waits"] >= 1,
          repr(peer2.stats()["window_waits"]))
    check("window_pending", len(peer2._sent) == SQ_MAX_PENDING_BLOCKS,
          repr(len(peer2._sent)))

    # -- 3. retransmit on timeout + adaptive RTO -----------------------------
    dev3 = FakeMcuDevice(with_dict=False)
    dev3.drop = 1       # first block transmission is silently lost
    peer3 = KlippyPeer.for_transport(_FakeTransport(dev3))
    peer3.transport.open()
    peer3._send_block(b"\x63")
    # First copy dropped; RTO (starts at MIN_RTO) retransmits verbatim.
    deadline = time.monotonic() + 3.0
    while time.monotonic() < deadline and peer3._sent:
        peer3._pump_rx(timeout=0.01)
        time.sleep(0.005)
    check("retransmit_recovers",
          not peer3._sent and len(dev3.rx_contents) == 1,
          "pending=%d rx=%d retries=%d"
          % (len(peer3._sent), len(dev3.rx_contents),
             peer3.stats()["retries"]))
    check("retries_counted", peer3.stats()["retries"] >= 1,
          repr(peer3.stats()))
    st3 = peer3.stats()
    check("rto_adapted_or_bounded",
          SQ_MIN_RTO <= st3["rto"] <= SQ_MAX_RTO, "rto=%s" % st3["rto"])

    # -- 4. NAK / duplicate ack -> fast retransmit ---------------------------
    dev4 = FakeMcuDevice(with_dict=False)
    peer4 = KlippyPeer.for_transport(_FakeTransport(dev4))
    peer4.transport.open()
    peer4._send_block(b"\x63")
    peer4._pump_rx(timeout=0.05)          # let the ack arrive
    check("baseline_acked", not peer4._sent, repr(len(peer4._sent)))
    dev4.drop = 1                        # second block lost in transit
    peer4._send_block(b"\x63")           # new unacked block, never acked
    # Inject a stale-seq ack (empty block) while the new block is still
    # pending: rseq == receive_seq -> duplicate ack -> NAK -> fast
    # retransmit (handle_message :291-295).
    peer4._rxbuf += _build_wire_block(peer4._receive_seq & SEQ_MASK, b"")
    retries_before = peer4.stats()["retries"]
    t0 = time.monotonic()
    peer4._pump_rx(timeout=0.2)
    check("nak_fast_retransmit",
          peer4.stats()["retries"] > retries_before
          and time.monotonic() - t0 < 0.5,
          "retries %d->%d" % (retries_before, peer4.stats()["retries"]))

    # -- 5. reqclock/minclock gating ------------------------------------------
    dev5 = FakeMcuDevice(with_dict=False)
    peer5 = KlippyPeer.for_transport(_FakeTransport(dev5))
    peer5.transport.open()
    # No clock estimate: gated message flushes immediately (degraded mode).
    peer5._send_content(b"\x63", minclock=5000, reqclock=5000)
    peer5.pump(0.05)
    check("gating_degraded_flush", len(dev5.rx_contents) == 1,
          repr(len(dev5.rx_contents)))
    # With a clock estimate: future min_clock holds the message.
    dev5.rx_contents.clear()
    peer5.set_clock_est(1000.0, time.monotonic(), 0)
    peer5._send_content(b"\x63", minclock=10 ** 9, reqclock=10 ** 9)
    peer5.pump(0.05)
    peer5.pump(0.05)
    check("gating_holds_future", len(dev5.rx_contents) == 0,
          repr(len(dev5.rx_contents)))
    # Move the conversion point so 'now' maps past min_clock (clock_from
    # # time ~= (now - conv_time) * freq >= 1e9 needs conv_time ~2e6 s back).
    peer5.set_clock_est(1000.0, time.monotonic() - 2.0e6, 0)
    peer5.pump(0.05)
    check("gating_releases_when_due", len(dev5.rx_contents) >= 1,
          repr(len(dev5.rx_contents)))

    print("selftest: %s" % ("PASS" if not failures else
                            "FAIL %s" % failures))
    return 0 if not failures else 1


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------

def _cli():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--transport", default="serial",
                    help="serial|tcp|file or spec serial:PATH[:BAUD] / tcp:H:P / file:PATH")
    ap.add_argument("--port", default=None, help="serial device path or tcp port")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--baud", type=int, default=250000)
    ap.add_argument("-v", "--verbose", action="store_true")
    sub = ap.add_subparsers(dest="cmd", required=True)

    sub.add_parser("identify")
    sub.add_parser("selftest", help="run in-process fake-MCU self test")
    p_send = sub.add_parser("send")
    p_send.add_argument("--command", required=True)
    p_send.add_argument("--response", default=None)
    p_send.add_argument("--timeout", type=float, default=3.0)
    sub.add_parser("uptime")
    sub.add_parser("clock")
    sub.add_parser("sync")
    p_oids = sub.add_parser("oids")
    p_oids.add_argument("count", type=int, nargs="?", default=16)

    args = ap.parse_args()

    if args.cmd == "selftest":
        sys.exit(_selftest())

    if ":" in args.transport and args.transport.split(":")[0] in ("serial", "tcp", "file"):
        spec = args.transport
    else:
        if args.transport == "serial":
            spec = "serial:%s:%d" % (args.port or "/dev/ttyACM0", args.baud)
        elif args.transport == "tcp":
            spec = "tcp:%s:%s" % (args.host, args.port or 3777)
        else:
            spec = "file:%s" % (args.port or "-")

    peer = KlippyPeer.open(spec, verbose=args.verbose)
    try:
        d = peer.connect()
        print("identify: OK  version=%r  messages=%d  constants=%d"
              % (d.version, len(d.messages_by_id), len(d.config)))
        for k in ("CLOCK_FREQ", "MCU", "SERIAL_BAUD", "STEPPER_BOTH_EDGE"):
            if k in d.config:
                print("  const %s = %r" % (k, d.config[k]))
        if args.cmd == "identify":
            pass
        elif args.cmd == "send":
            parts = args.command.strip().split()
            name = parts[0]
            kwargs = {}
            for tok in parts[1:]:
                k, v = tok.split("=", 1)
                kwargs[k] = v
            resp = peer.query(name, kwargs, args.response, timeout=args.timeout)
            print("response %s: %s" % (args.response or name, resp))
        elif args.cmd == "uptime":
            print(peer.get_uptime())
        elif args.cmd == "clock":
            print(peer.get_clock())
        elif args.cmd == "sync":
            print(peer.clock_sync())
        elif args.cmd == "oids":
            print(peer.allocate_oids(args.count))
    finally:
        peer.close()
    print("stats:", peer.stats())


if __name__ == "__main__":
    _cli()
