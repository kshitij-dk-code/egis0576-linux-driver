"""EGIS packet layer for the LighTuning / EgisTec EH576 (USB 1c7a:0576).

The sensor is a match-on-host image sensor: the host pulls 70x57 8-bit raw
frames and does feature extraction and matching itself.

Wire format (plain transport)
-----------------------------
Every command is a short vendor packet beginning with the ASCII magic
``EGIS``::

    45 47 49 53 <opcode> <arg0> <arg1> ...

Opcodes seen in the vendor driver:

    0x60  control / poll          (no payload, one byte argument)
    0x61  run command / set mode
    0x62  register write          (reg, value)
    0x63  bulk parameter write    (multi-byte register block)
    0x64  image request           (reads back one full frame)

After most commands the device returns a short echo/status packet (7-9
bytes), also starting with ``EGIS``. An image request (0x64) is answered with
a full 3990-byte frame instead.

The same packets are used inside the optional TLS-PSK channel (see tls.py);
only the transport wrapping differs.
"""

from __future__ import annotations

MAGIC = b"EGIS"

#: The device serialises the same 32-bit magic (0x53494745) in the opposite
#: byte order, so every reply starts with ``SIGE``:
#:     host  -> 45 47 49 53 60 00 00   ("EGIS" 0x60 00 00)
#:     sensor<- 53 49 47 45 00 aa 01   ("SIGE" 00 aa 01)
REPLY_MAGIC = b"SIGE"

#: Trailing status byte on an accepted command reply.
ACK_OK = 0x01

OP_CTRL = 0x60
OP_CMD = 0x61
OP_REG_WRITE = 0x62
OP_WRITE = 0x63
OP_IMAGE = 0x64

IMGWIDTH = 70
IMGHEIGHT = 57
IMGSIZE = IMGWIDTH * IMGHEIGHT  # 3990

#: Command responses are short; 64 bytes always covers them.
CMDRESP = 64

#: Baseline frame variance with no finger is ~4; a pressed finger exceeds 12.
FINGER_VARIANCE = 12.0

#: Sensor gain register and the value the vendor driver uses by default.
GAIN_REG = 0x12
GAIN_DEFAULT = 0

#: USB identifiers and endpoints.
VID = 0x1C7A
PID = 0x0576
EP_OUT = 0x01
EP_IN = 0x82
CONFIG = 1
INTERFACE = 0
TIMEOUT_MS = 10_000


def pkt(*args: int) -> bytes:
    """Build one EGIS command packet from opcode and argument bytes."""
    return MAGIC + bytes(args)


def register_write(reg: int, value: int) -> bytes:
    """Build a single-register write (opcode 0x62)."""
    return pkt(OP_REG_WRITE, reg & 0xFF, value & 0xFF)


def block_write(payload: bytes) -> bytes:
    """Build a multi-byte register block write (opcode 0x63)."""
    return MAGIC + bytes([OP_WRITE]) + bytes(payload)


def is_image_request(command: bytes) -> bool:
    return len(command) > 4 and command[:4] == MAGIC and command[4] == OP_IMAGE


def is_egis_packet(data: bytes) -> bool:
    return bytes(data[:4]) == MAGIC


def is_reply(data: bytes) -> bool:
    """True when bytes look like a command ack/status packet."""
    return bytes(data[:4]) in (MAGIC, REPLY_MAGIC)


def is_tls_record(data: bytes) -> bool:
    """True for a TLS record header (content type + version 3.x)."""
    return (len(data) >= 3 and data[0] in (0x14, 0x15, 0x16, 0x17)
            and data[1] == 0x03)


def parse_ack(data: bytes) -> dict | None:
    """Decode a command reply.

    Layout measured on the hardware (7 bytes minimum)::

        SIGE <echo of arg0> <device code> <status = 0x01> <echo of any
        remaining arguments>

    Concretely::

        tx 45 47 49 53 61 10 fc        cmd 0x10 0xfc
        rx 53 49 47 45 10 fc 01        echo, code, status OK

        tx 45 47 49 53 62 67 03        register write
        rx 53 49 47 45 67 03 01 00 71 4c   read-back + checksum

    The status byte is therefore index 6, not the last byte -- the register
    and block writes append their own trailing data after it.
    """
    if not is_reply(data) or len(data) < 7:
        return None
    return {
        "status": data[6],
        "ok": data[6] == ACK_OK,
        "echo": bytes(data[4:6]),
        "payload": bytes(data[7:]),
        "raw": bytes(data),
    }


#: Full bring-up sequence, sent in order. Each non-image packet is followed by
#: a short echo that is read and discarded; the 0x64 packet returns one frame
#: which is likewise discarded (it flushes stale pixels).
INIT_PACKETS: tuple[bytes, ...] = (
    pkt(0x60, 0x00, 0x00),
    pkt(0x60, 0x01, 0x00),
    pkt(0x61, 0x10, 0xFD),
    pkt(0x61, 0x35, 0x02),
    pkt(0x61, 0x80, 0x00),
    pkt(0x60, 0x80, 0x00),
    pkt(0x61, 0x10, 0xFC),
    pkt(0x63, 0x01, 0x02, 0x0F, 0x03),
    pkt(0x61, 0x0C, 0x22),
    pkt(0x61, 0x09, 0x83),
    pkt(0x63, 0x26, 0x06, 0x06, 0x60, 0x06, 0x05, 0x2F, 0x06),
    pkt(0x61, 0x10, 0xF4),
    pkt(0x61, 0x0C, 0x44),
    pkt(0x61, 0x50, 0x03),
    pkt(0x60, 0x50, 0x00),
    pkt(0x64, 0x0F, 0x96),
    pkt(0x60, 0x40, 0x00),
    pkt(0x63, 0x09, 0x0B, 0x83, 0x24, 0x00, 0x44, 0x0F, 0x08,
        0x20, 0x20, 0x00, 0x00, 0x52),
    pkt(0x63, 0x26, 0x06, 0x06, 0x60, 0x06, 0x05, 0x2F, 0x06),
    pkt(0x61, 0x23, 0x00),
    pkt(0x61, 0x24, 0x38),
    pkt(0x61, 0x20, 0x00),
    pkt(0x61, 0x21, 0x45),
    pkt(0x60, 0x00, 0x00),
    pkt(0x60, 0x01, 0x00),
    pkt(0x63, 0x2C, 0x02, 0x00, 0x57),
    pkt(0x60, 0x2D, 0x00),
    pkt(0x62, 0x67, 0x03),
    pkt(0x60, 0x0F, 0x00),
    pkt(0x63, 0x2C, 0x02, 0x00, 0x13),
)

#: Re-arm sequence, sent before each capture. Without it the sensor returns a
#: blank (all-zero) frame.
REPEAT_PACKETS: tuple[bytes, ...] = (
    pkt(0x63, 0x2C, 0x02, 0x00, 0x57),
    pkt(0x60, 0x2D, 0x00),
    pkt(0x62, 0x67, 0x03),
    pkt(0x60, 0x0F, 0x00),
    pkt(0x63, 0x2C, 0x02, 0x00, 0x13),
)

POLL = pkt(0x60, 0x00, 0x00)
IMAGE_REQUEST = pkt(0x64, 0x0F, 0x96)


def describe(command: bytes) -> str:
    """Human-readable one-line description of a packet (for logging)."""
    if len(command) < 5 or command[:4] != MAGIC:
        return f"raw {command.hex()}"
    op = command[4]
    args = command[5:].hex(" ")
    names = {
        OP_CTRL: "ctrl",
        OP_CMD: "cmd",
        OP_REG_WRITE: "reg-write",
        OP_WRITE: "block-write",
        OP_IMAGE: "image-request",
    }
    return f"{names.get(op, f'op{op:02x}')} [{args}]"
