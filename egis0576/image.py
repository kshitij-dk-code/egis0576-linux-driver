"""Frame handling for the EH576: statistics, enhancement, saving.

Frames are 70x57 bytes, one byte per pixel, brightest = ridge contact. They
are small enough that the whole pipeline is plain Python.
"""

from __future__ import annotations

import struct
import zlib

from . import protocol as P

WIDTH = P.IMGWIDTH
HEIGHT = P.IMGHEIGHT
SIZE = P.IMGSIZE


def variance(frame: bytes) -> float:
    """Variance of a raw frame -- the finger-presence signal.

    Baseline with nothing on the sensor sits near 4; a finger pushes it past
    12.
    """
    n = len(frame)
    if not n:
        return 0.0
    total = sum(frame)
    mean = total / n
    return sum((p - mean) ** 2 for p in frame) / n


def is_blank(frame: bytes) -> bool:
    """A blank frame means an invalid capture (missing re-arm), not 'no finger'."""
    return max(frame) == 0


def _box_blur(frame: bytes, radius: int) -> list[float]:
    """Separable box blur with a running sum, edges clamped."""
    w, h = WIDTH, HEIGHT
    tmp = [0.0] * SIZE
    span = 2 * radius + 1
    for y in range(h):
        row = y * w
        acc = 0.0
        for i in range(-radius, radius + 1):
            acc += frame[row + min(max(i, 0), w - 1)]
        for x in range(w):
            tmp[row + x] = acc / span
            acc -= frame[row + min(max(x - radius, 0), w - 1)]
            acc += frame[row + min(max(x + radius + 1, 0), w - 1)]
    out = [0.0] * SIZE
    for x in range(w):
        acc = 0.0
        for i in range(-radius, radius + 1):
            acc += tmp[min(max(i, 0), h - 1) * w + x]
        for y in range(h):
            out[y * w + x] = acc / span
            acc -= tmp[min(max(y - radius, 0), h - 1) * w + x]
            acc += tmp[min(max(y + radius + 1, 0), h - 1) * w + x]
    return out


def enhance(frame: bytes) -> list[float]:
    """Vendor-style background subtraction: 3x3 mean minus 9x9 mean.

    Cancels fixed-pattern shading without a stored flat field, which is what
    the vendor preprocessing does before matching.
    """
    small = _box_blur(frame, 1)
    large = _box_blur(frame, 4)
    return [s - l for s, l in zip(small, large)]


def to_pgm(frame: bytes) -> bytes:
    """Encode a frame as binary PGM (P5), viewable in any image viewer."""
    header = f"P5\n{WIDTH} {HEIGHT}\n255\n".encode()
    return header + bytes(frame)


def to_png(frame: bytes) -> bytes:
    """Encode a frame as an 8-bit grayscale PNG (no third-party dependency)."""
    raw = bytearray()
    for y in range(HEIGHT):
        raw.append(0)  # filter type 0 per scanline
        raw += frame[y * WIDTH:(y + 1) * WIDTH]

    def chunk(tag: bytes, payload: bytes) -> bytes:
        body = tag + payload
        return (struct.pack(">I", len(payload)) + body
                + struct.pack(">I", zlib.crc32(body) & 0xFFFFFFFF))

    ihdr = struct.pack(">IIBBBBB", WIDTH, HEIGHT, 8, 0, 0, 0, 0)
    return (b"\x89PNG\r\n\x1a\n"
            + chunk(b"IHDR", ihdr)
            + chunk(b"IDAT", zlib.compress(bytes(raw), 9))
            + chunk(b"IEND", b""))


def save(frame: bytes, path: str) -> str:
    """Save a frame, choosing the format from the file extension."""
    data = to_png(frame) if path.lower().endswith(".png") else to_pgm(frame)
    with open(path, "wb") as handle:
        handle.write(data)
    return path


def ascii_preview(frame: bytes, step: int = 2) -> str:
    """Rough terminal rendering of a frame, handy when no viewer is around."""
    ramp = " .:-=+*#%@"
    lines = []
    for y in range(0, HEIGHT, step):
        line = []
        for x in range(0, WIDTH, step):
            value = frame[y * WIDTH + x]
            line.append(ramp[min(len(ramp) - 1, value * len(ramp) // 256)])
        lines.append("".join(line))
    return "\n".join(lines)
