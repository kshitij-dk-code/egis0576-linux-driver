"""High-level EH576 sensor session: transport selection, bring-up, capture."""

from __future__ import annotations

import logging
import time

from . import image, matcher
from . import protocol as P
from .tls import TlsError, TlsPskChannel
from .transport import SensorNotFound, TransportError, UsbTransport

log = logging.getLogger(__name__)

MODES = ("auto", "plain", "tls")

#: Two frames of one press agree at 0.93-0.99 when settled, 0.63-0.81 while
#: the press is still moving, and impostor-level agreement stays near 0.5. A
#: 0.85 gate discarded real presses that were still settling, so this sits at
#: 0.70 -- above the impostor band, below every same-press measurement.
GHOST_THRESHOLD = 0.70


class SensorError(RuntimeError):
    pass


class Sensor:
    """One open session with the sensor.

    ``mode`` selects the wire transport: ``"plain"`` (EGIS packets directly on
    the bulk pipe), ``"tls"`` (TLS 1.2 PSK wrapping the same packets) or
    ``"auto"`` (detect).
    """

    def __init__(self, mode: str = "auto", timeout_ms: int = P.TIMEOUT_MS):
        if mode not in MODES:
            raise ValueError(f"mode must be one of {MODES}")
        self.requested_mode = mode
        self.mode: str | None = None
        self.timeout_ms = timeout_ms
        self.transport: UsbTransport | None = None
        self.channel = None
        self._dirty = False

    # -- lifecycle ---------------------------------------------------------
    def open(self) -> "Sensor":
        self.transport = UsbTransport()
        self.transport.open()
        self.transport.drain()
        if self.requested_mode == "auto":
            self.mode = self._detect_mode()
        else:
            self.mode = self.requested_mode
        if self.mode == "tls":
            self._start_tls()
        else:
            self.channel = self.transport
        log.info("sensor open on %s transport", self.mode)
        return self

    def close(self) -> None:
        if self.mode == "tls" and isinstance(self.channel, TlsPskChannel):
            self.channel.close()
        if self.transport is not None:
            self.transport.close()
        self.transport = None
        self.channel = None

    def __enter__(self) -> "Sensor":
        return self.open()

    def __exit__(self, *exc) -> None:
        self.close()

    # -- transport detection ----------------------------------------------
    def _probe_plain(self) -> str | None:
        """Send one poll packet in the clear and classify the reply."""
        self.transport.write(P.POLL)
        data = self.transport.read_available(P.CMDRESP, 1000)
        if not data:
            log.debug("plain probe: no reply")
            return None
        log.debug("plain probe reply: %s", data[:16].hex(" "))
        if P.is_reply(data):
            return "plain"
        if P.is_tls_record(data):
            return "tls"
        return None

    def _detect_mode(self) -> str:
        guess = self._probe_plain()
        if guess == "plain":
            return "plain"
        log.debug("plain probe inconclusive (%s); trying TLS-PSK", guess)
        # A failed probe may have left bytes queued; start from a clean pipe.
        self.transport.drain()
        try:
            channel = TlsPskChannel(self.transport)
            channel.handshake()
        except (TlsError, TransportError, TimeoutError) as exc:
            raise SensorError(
                "could not establish either transport with the sensor "
                f"(plain probe={guess!r}, TLS error={exc}). "
                "Check `lsusb` and that no other driver holds the device."
            ) from exc
        self._tls_ready = channel
        return "tls"

    def _start_tls(self) -> None:
        channel = getattr(self, "_tls_ready", None)
        if channel is None:
            channel = TlsPskChannel(self.transport)
            channel.handshake()
        self.channel = channel

    # -- packet helpers ----------------------------------------------------
    def _send(self, packet: bytes) -> bytes:
        """Send a command and return its short echo/status reply."""
        log.debug("tx %s", P.describe(packet))
        self.channel.write(packet)
        data = self.channel.read(P.CMDRESP, self.timeout_ms)
        log.debug("rx %s", data.hex(" "))
        if not data:
            raise SensorError(f"no reply to {P.describe(packet)}")
        if not P.is_reply(data):
            raise SensorError(
                f"unexpected reply to {P.describe(packet)}: {data.hex(' ')}")
        ack = P.parse_ack(data)
        if ack is not None and not ack["ok"]:
            log.warning("sensor rejected %s: status 0x%02x",
                        P.describe(packet), ack["status"])
        return data

    def _send_no_reply(self, packet: bytes) -> None:
        self.channel.write(packet)

    def init(self) -> None:
        """Run the full bring-up sequence."""
        for packet in P.INIT_PACKETS:
            if P.is_image_request(packet):
                # The flush image request answers with a whole frame instead
                # of a short echo; read and discard it.
                self._send_no_reply(packet)
                self.channel.read(P.IMGSIZE, self.timeout_ms)
            else:
                self._send(packet)
        self._dirty = False

    def arm(self) -> None:
        """Re-arm the sensor; required before every capture."""
        for packet in P.REPEAT_PACKETS:
            self._send(packet)
        self._dirty = False

    def set_gain(self, gain: int = P.GAIN_DEFAULT) -> None:
        """Write the sensor gain register (0x12). Default is 0."""
        self._send(P.register_write(P.GAIN_REG, gain))

    # -- capture -----------------------------------------------------------
    def request_frame(self) -> bytes:
        """Arm, poll, request and read one raw frame."""
        self.arm()
        self._send(P.POLL)
        self._send_no_reply(P.IMAGE_REQUEST)
        frame = self.channel.read(P.IMGSIZE, self.timeout_ms)
        if len(frame) < P.IMGSIZE:
            raise SensorError(
                f"short frame: got {len(frame)} of {P.IMGSIZE} bytes")
        return frame

    def acquire(
        self,
        timeout: float = 20.0,
        poll_delay: float = 0.05,
        settle_frames: int = 3,
        max_frames: int = 20,
        require_lift: bool = True,
        allow_resting: bool = False,
    ) -> bytes:
        """Wait for a press and return the best (settled) frame of it.

        Mirrors the vendor flow: detect on frame variance, hold until the
        press settles, reject a frame that disagrees with the rest of the
        press (stale "ghost" frames), optionally wait for the finger to lift.
        """
        deadline = time.monotonic() + timeout
        best: bytes | None = None
        best_var = 0.0
        prev: bytes | None = None
        settle = 0
        press_frames = 0
        waiting_clear = not allow_resting
        blanks = 0

        while time.monotonic() < deadline:
            frame = self.request_frame()
            if image.is_blank(frame):
                blanks += 1
                if blanks > 10:
                    raise SensorError(
                        "sensor keeps returning blank frames; power-cycle the "
                        "machine if this persists (do not USB-reset it)")
                time.sleep(poll_delay)
                continue
            blanks = 0
            var = image.variance(frame)

            if waiting_clear:
                if var < P.FINGER_VARIANCE:
                    waiting_clear = False
                time.sleep(poll_delay)
                continue

            if var < P.FINGER_VARIANCE:
                if best is not None:
                    break  # finger lifted after the press settled
                time.sleep(poll_delay)
                continue

            press_frames += 1
            if prev is not None:
                prev = frame
            if var > best_var:
                best_var = var
                best = frame
                settle = 0
                prev = frame
            else:
                settle += 1

            if settle >= settle_frames or press_frames >= max_frames:
                break
            time.sleep(poll_delay)

        if best is None:
            raise TimeoutError("no finger detected before the timeout")

        if press_frames >= 2 and prev is not None and prev is not best:
            chosen = matcher.Template(best)
            other = matcher.Template(prev)
            # Only meaningful when both frames actually carry ridges. On a
            # light or rolling press one frame can be mostly background, and
            # the correlation then collapses for reasons unrelated to a
            # stale frame -- that produced spurious "ghost" rejections.
            if chosen.usable() and other.usable():
                score = matcher.best_match(chosen, other)
                log.debug("same-press agreement %.3f", score)
                if score < GHOST_THRESHOLD:
                    raise SensorError(
                        f"discarded inconsistent capture (agreement {score:.3f}); "
                        "possible stale frame -- try again")
            else:
                log.debug("ghost check skipped (coverage %.0f%%/%.0f%%)",
                          chosen.coverage * 100, other.coverage * 100)

        if require_lift:
            self.wait_for_lift(deadline, poll_delay)
        return best

    def wait_for_lift(self, deadline: float, poll_delay: float = 0.05) -> None:
        while time.monotonic() < deadline:
            frame = self.request_frame()
            if image.variance(frame) < P.FINGER_VARIANCE:
                return
            time.sleep(poll_delay)

    # -- info --------------------------------------------------------------
    def info(self) -> dict:
        data = {}
        if self.transport is not None:
            data.update(self.transport.info())
        data["transport"] = self.mode
        return data
