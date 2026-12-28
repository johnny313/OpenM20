"""KY UFO packet formats. Pure encode/decode, no I/O. See REFERENCE.md."""
import io
import struct
from dataclasses import dataclass, replace
from functools import lru_cache, reduce

TC, GL = "tc", "gl"
TC_IDS = frozenset({5, 9, 12, 19, 20, 21, 23, 24, 31, 45, 51, 63, 64, 65, 66, 67, 72})
GL_IDS = frozenset({85, 103, *range(90, 102)})
CENTER = 128
CONTROL_PORT, RTSP_PORT, NATIVE_PORT = 7099, 7070, 8800     # on the drone

HEARTBEAT = b"\x01\x01"
LEAVE_FLIGHT = b"\x08\x01"
NATIVE_START = b"\xef\x00\x04\x00"
NATIVE_FIRST_FRAME, NATIVE_GOT_ID, NATIVE_LEAVE_FLIGHT = b"\x64", b"\x63", b"\x65"
FRAG = 1024
SETTINGS = {TC: bytes(5), GL: bytes.fromhex("1932234b00")}
QUALITIES = (5, 10, 25, 50, 75, 100)


def variant_for_id(model_id):
    return TC if model_id in TC_IDS else GL if model_id in GL_IDS else None


# --- flight frames ---------------------------------------------------------

@dataclass(frozen=True)
class Controls:
    roll: int = CENTER
    pitch: int = CENTER
    throttle: int = CENTER
    yaw: int = CENTER
    takeoff: bool = False
    land: bool = False      # GL sends the same bit for takeoff and land
    stop: bool = False
    flip: bool = False
    headless: bool = False
    light: bool = False
    calibrate: bool = False
    alt_hold: bool = True   # only GL has a wire bit for this


def _xor(data):
    return reduce(lambda a, b: a ^ b, data, 0)


def _axes(c):
    clamp = lambda v: max(1, min(255, int(v)))
    thr = max(0, min(255, int(c.throttle)))
    return bytes([clamp(c.roll), clamp(c.pitch), 0 if thr == 1 else thr, clamp(c.yaw)])


def encode_flight(variant, c):
    """The inner frame. The classic transport adds a 0x03 prefix."""
    if variant == TC:
        flags = (c.takeoff | c.land << 1 | c.stop << 2 | c.flip << 3
                 | c.headless << 4 | c.light << 6 | c.calibrate << 7)
        body = _axes(c) + bytes([flags])
        return b"\x66" + body + bytes([_xor(body), 0x99])
    if variant == GL:
        f1 = (c.takeoff or c.land) | c.stop << 1 | c.calibrate << 2 | c.flip << 3 | c.light << 4
        body = _axes(c) + bytes([f1, c.headless | c.alt_hold << 1]) + bytes(10)
        return b"\x66\x14" + body + bytes([_xor(body), 0x99])
    raise ValueError(f"unknown variant {variant!r}")


def decode_flight(frame):
    """Return (variant, Controls) or raise ValueError.

    For GL, a set takeoff/land bit decodes as takeoff=land=True: it is ambiguous.
    """
    if len(frame) == 8 and frame[0] == 0x66 and frame[-1] == 0x99:
        variant, body = TC, frame[1:6]
    elif len(frame) == 20 and frame[:2] == b"\x66\x14" and frame[-1] == 0x99:
        variant, body = GL, frame[2:18]
    else:
        raise ValueError(f"not a flight frame: {frame.hex(' ')}")
    if _xor(body) != frame[-2]:
        raise ValueError(f"bad checksum: {frame.hex(' ')}")
    c, f = Controls(*body[:4]), body[4]
    bit = lambda v, n: bool(v >> n & 1)
    if variant == TC:
        return TC, replace(c, takeoff=bit(f, 0), land=bit(f, 1), stop=bit(f, 2), flip=bit(f, 3),
                           headless=bit(f, 4), light=bit(f, 6), calibrate=bit(f, 7))
    return GL, replace(c, takeoff=bit(f, 0), land=bit(f, 0), stop=bit(f, 1), calibrate=bit(f, 2),
                       flip=bit(f, 3), light=bit(f, 4), headless=bit(body[5], 0),
                       alt_hold=bit(body[5], 1))


# --- native transport: drone to app ----------------------------------------

@dataclass(frozen=True)
class Fragment:
    seq: int
    ref: int        # the app only reports on frames with seq > ref
    index: int
    count: int
    body_len: int
    width: int
    height: int
    quality: int
    status: bytes   # 01 01 on GL
    data: bytes


_FRAG_HDR = struct.Struct("<BBHIQQQIIIHHB3x2s2x")
assert _FRAG_HDR.size == 0x38


def build_fragment(f):
    return _FRAG_HDR.pack(0x93, 1, 0x38 + len(f.data), 0, f.seq, 0, f.ref, f.index, f.count,
                          f.body_len, f.width, f.height, f.quality, f.status) + f.data


def parse_fragment(p):
    _, _, _, _, seq, _, ref, idx, cnt, blen, w, h, q, status = _FRAG_HDR.unpack_from(p)
    return Fragment(seq, ref, idx, cnt, blen, w, h, q, status, p[0x38:])


def packet_type(p):
    """Type of a drone packet, or None if the app would drop it."""
    if len(p) >= 4 and p[0] == 0x93 and int.from_bytes(p[2:4], "little") == len(p):
        return p[1]
    return None


def build_status(seq, payload):
    return struct.pack("<BBHIHH", 0x93, 4, 12 + len(payload), seq, len(payload), 0) + payload


def parse_status(p):
    seq, n = struct.unpack_from("<IH", p, 4)
    return seq, p[12:12 + n]


# --- native transport: app to drone ----------------------------------------

PARTIAL, COMPLETE, SKIPPED, REQUEST = 0, 1, 2, 3


@dataclass(frozen=True)
class AckEntry:
    seq: int
    state: int
    bitmap: bytes = b""


@dataclass(frozen=True)
class Ack:
    cmd_seq: int
    cmd: bytes
    settings: bytes
    entries: tuple


def build_ack(variant, ack):
    out = bytearray(0x20 if variant == TC else 0x58)
    out[0:2], out[4:8], out[8] = b"\xef\x02", b"\x02\x02\x00\x01", len(ack.entries)
    if ack.cmd_seq:
        struct.pack_into("<I", out, 0x0C, ack.cmd_seq)
        if variant == TC:
            out[0x10:0x10 + len(ack.cmd)] = ack.cmd
        else:
            struct.pack_into("<H", out, 0x10, len(ack.cmd))
            out[0x12:0x12 + len(ack.cmd)] = ack.cmd
    at = 0x18 if variant == TC else 0x52
    out[at:at + 5] = ack.settings
    for e in ack.entries:
        out += struct.pack("<QII", e.seq, e.state, 16 + len(e.bitmap)) + e.bitmap
    if variant == TC:
        out += bytes(4)     # the real TC library over-counts its length by 4
    struct.pack_into("<H", out, 2, len(out))
    return bytes(out)


def parse_ack(variant, p):
    base = 0x20 if variant == TC else 0x58
    if len(p) < base or p[:2] != b"\xef\x02" or int.from_bytes(p[2:4], "little") != len(p):
        raise ValueError(f"not a {variant} ack: {p[:16].hex(' ')} ({len(p)} bytes)")
    cmd_seq, = struct.unpack_from("<I", p, 0x0C)
    if variant == TC:
        cmd = p[0x10:0x18]  # TC carries no length
        if cmd[0] != 0x66:
            cmd = cmd[:1]
        settings = p[0x18:0x1D]
    else:
        n, = struct.unpack_from("<H", p, 0x10)
        cmd, settings = p[0x12:0x12 + n], p[0x52:0x57]
    entries, at = [], base
    for _ in range(p[8]):
        seq, state, n = struct.unpack_from("<QII", p, at)
        if n < 16 or at + n > len(p):
            raise ValueError("bad ack entry length")
        entries.append(AckEntry(seq, state, p[at + 16:at + n]))
        at += n
    return Ack(cmd_seq, cmd if cmd_seq else b"", settings, tuple(entries))


# --- JPEG ------------------------------------------------------------------

def _split_jpeg(jpeg):
    """Return (header without APPn segments, scan data without EOI)."""
    out, p = bytearray(jpeg[:2]), 2
    while True:
        marker, n = jpeg[p + 1], int.from_bytes(jpeg[p + 2:p + 4], "big")
        if not 0xE0 <= marker <= 0xEF:
            out += jpeg[p:p + 2 + n]
        p += 2 + n
        if marker == 0xDA:
            return bytes(out), jpeg[p:-2]


def quant_tables(header):
    """The quantization tables in a JPEG header, 64 bytes each, in order."""
    out, p = b"", 2
    while p < len(header) and header[p + 1] != 0xDA:
        n = int.from_bytes(header[p + 2:p + 4], "big")
        if header[p + 1] == 0xDB:
            tables = header[p + 4:p + 2 + n]
            out += b"".join(tables[i + 1:i + 65] for i in range(0, len(tables), 65))
        p += 2 + n
    return out


@lru_cache
def jpeg_header(quality, width, height):
    """The header KY UFO adds to native frames (4:4:4, standard tables)."""
    from PIL import Image
    buf = io.BytesIO()
    Image.new("RGB", (16, 16)).save(buf, "JPEG", quality=quality, subsampling=0)
    h = bytearray(_split_jpeg(buf.getvalue())[0])
    struct.pack_into(">HH", h, 0x91, height, width)
    return bytes(h)


def native_body(image, quality):
    """Encode a PIL image as native scan data that the app reassembles safely."""
    buf = io.BytesIO()
    image.save(buf, "JPEG", quality=quality, subsampling=0)
    body = _split_jpeg(buf.getvalue())[1]
    # The app never finishes 1-fragment frames, and TC drops a full last
    # fragment. 0xff is legal fill before the end marker.
    if len(body) <= FRAG:
        body = body.ljust(FRAG + 1, b"\xff")
    return body + b"\xff" if len(body) % FRAG == 0 else body
