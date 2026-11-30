"""USB transport for the EgisTec EH576 (libusb via pyusb).

The sensor exposes one vendor-specific interface with two bulk endpoints:
0x01 OUT and 0x82 IN. No kernel driver claims it, so this userspace driver
talks to it directly.

WARNING: never issue a USB port reset (``dev.reset()``) or ``usbreset`` on
this sensor -- the firmware hangs and the device falls off the bus until the
machine is fully powered off.
"""

from __future__ import annotations

import logging
import time

import usb.core
import usb.util

from . import protocol as P

log = logging.getLogger(__name__)


class SensorNotFound(RuntimeError):
    pass


class TransportError(RuntimeError):
    pass


class UsbTransport:
    """Thin blocking wrapper around the two bulk endpoints."""

    def __init__(self, vid: int = P.VID, pid: int = P.PID):
        self.vid = vid
        self.pid = pid
        self.dev = usb.core.find(idVendor=vid, idProduct=pid)
        self._claimed = False
        if self.dev is None:
            raise SensorNotFound(
                f"no device with USB ID {vid:04x}:{pid:04x} "
                "(check `lsusb`; the EH576 is 1c7a:0576)"
            )

    # -- lifecycle ---------------------------------------------------------
    def open(self, retries: int = 3) -> None:
        dev = self.dev
        # Selecting the configuration resets endpoint toggles; without it the
        # first bulk OUT times out. The device may still be claimed for a
        # moment by a previously exiting process, so retry briefly.
        for attempt in range(retries):
            try:
                dev.set_configuration()
                break
            except usb.core.USBError as exc:
                if attempt == retries - 1:
                    raise TransportError(
                        f"cannot configure the sensor ({exc}). Close other "
                        "programs using it (fprintd, a previous run) and retry,\n"
                        "or unplug/replug the sensor.") from exc
                log.debug("set_configuration busy (%s), retrying", exc)
                time.sleep(0.3)
        try:
            if dev.is_kernel_driver_active(P.INTERFACE):
                dev.detach_kernel_driver(P.INTERFACE)
        except (NotImplementedError, usb.core.USBError):
            pass
        usb.util.claim_interface(dev, P.INTERFACE)
        self._claimed = True
        log.debug("claimed interface %d", P.INTERFACE)

    def close(self) -> None:
        if self.dev is None:
            return
        try:
            if self._claimed:
                usb.util.release_interface(self.dev, P.INTERFACE)
        except usb.core.USBError:
            pass
        usb.util.dispose_resources(self.dev)
        self.dev = None
        self._claimed = False

    def __enter__(self) -> "UsbTransport":
        self.open()
        return self

    def __exit__(self, *exc) -> None:
        self.close()

    # -- descriptors -------------------------------------------------------
    def info(self) -> dict:
        dev = self.dev
        def _str(index):
            if not index:
                return ""
            try:
                return usb.util.get_string(dev, index)
            except (usb.core.USBError, ValueError):
                # ValueError: no langid table -- typically no permission on
                # the device node before the udev rule is installed.
                return ""
        return {
            "usb_id": f"{dev.idVendor:04x}:{dev.idProduct:04x}",
            "manufacturer": _str(dev.iManufacturer),
            "product": _str(dev.iProduct),
            "serial": _str(dev.iSerialNumber),
            "bcd_device": f"{dev.bcdDevice >> 8:x}.{dev.bcdDevice & 0xFF:02x}",
            "bus": dev.bus,
            "address": dev.address,
            "speed": {0: "unknown", 1: "low", 2: "full", 3: "high",
                      4: "super"}.get(int(dev.speed), str(dev.speed)),
        }

    # -- bulk I/O ----------------------------------------------------------
    def write(self, data: bytes, timeout_ms: int = P.TIMEOUT_MS) -> int:
        if self.dev is None:
            raise TransportError("transport is closed")
        try:
            return self.dev.write(P.EP_OUT, data, timeout_ms)
        except usb.core.USBError as exc:
            raise TransportError(f"bulk OUT failed: {exc}") from exc

    def read(self, size: int, timeout_ms: int = P.TIMEOUT_MS) -> bytes:
        if self.dev is None:
            raise TransportError("transport is closed")
        try:
            return bytes(self.dev.read(P.EP_IN, size, timeout_ms))
        except usb.core.USBTimeoutError:
            raise TimeoutError(f"no data from sensor within {timeout_ms} ms")
        except usb.core.USBError as exc:
            raise TransportError(f"bulk IN failed: {exc}") from exc

    def read_available(self, size: int, timeout_ms: int = 200) -> bytes:
        """Read whatever is pending; returns b'' on timeout instead of raising."""
        try:
            return self.read(size, timeout_ms)
        except TimeoutError:
            return b""

    def drain(self, rounds: int = 32) -> int:
        """Discard stale bytes left from a previous session."""
        dropped = 0
        for _ in range(rounds):
            data = self.read_available(4096, 50)
            if not data:
                break
            dropped += len(data)
        return dropped
