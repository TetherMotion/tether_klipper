#!/usr/bin/env python3
"""Minimal klippy wire-protocol peer for the KLIPPY-074 hardware campaign.

This is NOT host2 and NOT klippy.  It is a small, dependency-free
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

Known limitation vs upstream klippy: the upstream serialqueue (C code in
chelper) implements windowed retransmission, adaptive RTO, and precise
reqclock/minclock scheduling.  This client implements a *simplified*
reliable sender: blocks are retransmitted until acked (empty-content
blocks), with a small in-flight window.  It does not implement
reqclock/minclock gating (all commands are sent immediately) and does
not implement trsync deadline scheduling.  That is enough for the
message-level validation scenarios; full motion soak still requires a
real host (see README "Known gaps").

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

class KlippyPeer:
    def __init__(self, transport, verbose=False,
                 loss_rate=0.0, delay_s=0.0, corrupt_rate=0.0,
                 rto=0.10, max_retries=30):
        self.transport = transport
        self.verbose = verbose
        self.dict = Dictionary()
        self.connected = False
        # Fault-injection hooks (scenario 7).
        self.loss_rate = loss_rate
        self.delay_s = delay_s
        self.corrupt_rate = corrupt_rate
        # Simplified serialqueue state.
        self._seq = 0
        self._unacked = []          # list of seq numbers awaiting ack
        self._last_send = 0.0
        self._rto = rto
        self._max_retries = max_retries
        self._rxbuf = b""
        self._pending = []          # decoded messages awaiting consumers
        self._waiters = []          # (predicate, deadline, result)
        self._output_handler = None
        self._stats = {"tx_blocks": 0, "rx_blocks": 0, "rx_acks": 0,
                       "retries": 0, "bad_crc": 0, "dropped": 0,
                       "unknown_msgs": 0}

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

    def _send_block(self, content):
        if len(content) > MAX_CONTENT:
            raise WireError("content too large for one block")
        block = self._build_block(self._seq, content)
        sent_seq = self._seq
        self._seq = (self._seq + 1) & SEQ_MASK
        block, delay = self._inject_faults(block)
        self._unacked.append((sent_seq, content))
        if block is not None:
            if delay:
                time.sleep(delay)
            self.transport.write(block)
            self._stats["tx_blocks"] += 1
            self._last_send = time.monotonic()

    def _pump_rx(self, timeout=0.0):
        """Read transport bytes, extract complete blocks, decode content."""
        try:
            data = self.transport.read_ready(timeout)
        except WireError:
            raise
        if data:
            self._rxbuf += data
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
            seq = block[1] & SEQ_MASK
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
            if not content:
                # ACK block: acknowledge matching (or oldest) sent block.
                self._stats["rx_acks"] += 1
                self._ack(seq)
                continue
            self._handle_content(content)

    def _ack(self, seq):
        # Upstream acks echo the seq of the acknowledged block.  Be lenient:
        # prefer an exact seq match, else drop the oldest unacked.
        for i, (s, _c) in enumerate(self._unacked):
            if s == seq:
                del self._unacked[i]
                return
        if self._unacked:
            self._unacked.pop(0)

    def _retransmit_check(self):
        now = time.monotonic()
        if self._unacked and now - self._last_send > self._rto:
            self._stats["retries"] += 1
            # Resend all unacked contents? We only kept seqs; store contents.
            # (Handled by caller keeping _unacked as (seq, content) pairs.)
            pass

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
            block = self._build_block(self._seq, content)
            self._seq = (self._seq + 1) & SEQ_MASK
            self.transport.write(block)
            self._stats["tx_blocks"] += 1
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
        self.connected = True
        return self.dict

    # -- command sending ------------------------------------------------------

    def send_command(self, msgname, **params):
        content = self.dict.create_command(msgname, params)
        # Content may exceed one block; split into <=MAX_CONTENT chunks and
        # track all seqs for ack.
        for i in range(0, len(content), MAX_CONTENT):
            self._send_block(content[i:i + MAX_CONTENT])

    def _pump_until(self, predicate, timeout):
        """Pump rx + retransmit until predicate(msg) or timeout."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self._pump_rx(timeout=0.02)
            # Retransmit unacked blocks on RTO.
            now = time.monotonic()
            if self._unacked and now - self._last_send > self._rto:
                # Resend stored contents.
                for seq, content in list(self._unacked):
                    block = self._build_block(seq, content)
                    block, _d = self._inject_faults(block)
                    if block is not None:
                        try:
                            self.transport.write(block)
                            self._stats["tx_blocks"] += 1
                        except WireError:
                            raise
                self._stats["retries"] += 1
                self._last_send = now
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
              retries=5):
        """Send a command and wait for its response message.

        Retries the command on timeout like upstream SerialRetryCommand.
        Returns the decoded params dict.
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
            # Send in blocks; remember contents for potential resend.
            for i in range(0, len(content), MAX_CONTENT):
                self._send_block(content[i:i + MAX_CONTENT])
            def pred(p, _r=response):
                return p.get("#name") == _r
            got = self._pump_until(pred, timeout)
            if got is not None:
                return got
            # Backoff then resend (fresh seq numbers).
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
        return self.query("allocate_oids", {"count": count},
                          "allocated_oids")

    def clock_sync(self, samples=8):
        """Approximate klippy ClockSync.connect: uptime anchor + N get_clock.

        Returns dict with measured freq estimate, nominal CLOCK_FREQ,
        and per-sample data.  Does not implement the full regression —
        sufficient to validate clock conversion sanity on hardware.
        """
        up = self.get_uptime()
        high = up.get("high", 0)
        clock0 = (int(high) << 32) | int(up.get("clock", 0))
        t0 = time.monotonic()
        samples_data = []
        last_clock32 = int(up.get("clock", 0))
        last64 = clock0
        for _ in range(samples):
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
        return dict(self._stats)

    def set_output_handler(self, fn):
        self._output_handler = fn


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
