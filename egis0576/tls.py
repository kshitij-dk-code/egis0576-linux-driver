"""Optional TLS 1.2 PSK channel over the bulk endpoints.

Some EH576 firmwares (the SGX build of the vendor driver, ``EgisTouchFP0576
SGX.dll``) do not expose the EGIS command packets in the clear. Instead the
bulk pipe carries TLS 1.2 records -- ``17 03 03 <len>`` application data,
5 bytes of header plus payload -- authenticated with a pre-shared key baked
into the Windows driver:

    PSK identity : b"APPID"
    PSK key      : 282849d33841d44fb3ecdb99135eae86 (16 bytes)
    Cipher suite : PSK-AES128-GCM-SHA256 (RFC 5487)

This module drives that session in userspace with Python's ``ssl`` module in
memory-BIO mode, so the encrypted channel lives entirely on top of the USB
bulk endpoints. The EGIS packets from :mod:`protocol` travel unchanged inside
it.
"""

from __future__ import annotations

import logging
import ssl
import time

from . import protocol as P

log = logging.getLogger(__name__)

PSK_IDENTITY = b"APPID"
PSK_KEY = bytes.fromhex("282849d33841d44fb3ecdb99135eae86")

#: OpenSSL cipher name (not the IANA name) -- and TLS 1.2 only, because the
#: PSK suites are not part of TLS 1.3's cipher list.
DEFAULT_CIPHERS = "PSK-AES128-GCM-SHA256"

#: Record header is 5 bytes; read in chunks that fit a bulk packet.
_RECORD_CHUNK = 4096


class TlsError(RuntimeError):
    pass


class TlsPskChannel:
    """TLS-PSK session multiplexed over a :class:`transport.UsbTransport`."""

    def __init__(
        self,
        transport,
        identity: bytes = PSK_IDENTITY,
        key: bytes = PSK_KEY,
        ciphers: str = DEFAULT_CIPHERS,
        handshake_timeout: float = 5.0,
    ):
        self.transport = transport
        self.identity = identity
        self.key = key
        self.handshake_timeout = handshake_timeout

        ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_CLIENT)
        ctx.minimum_version = ssl.TLSVersion.TLSv1_2
        ctx.maximum_version = ssl.TLSVersion.TLSv1_2
        ctx.check_hostname = False
        ctx.verify_mode = ssl.CERT_NONE
        ctx.set_ciphers(ciphers)
        ctx.set_psk_client_callback(self._psk)
        self._ctx = ctx
        self._in = ssl.MemoryBIO()
        self._out = ssl.MemoryBIO()
        self._tls = ctx.wrap_bio(self._in, self._out, server_side=False)
        self._plain_left = b""

    # -- internals ---------------------------------------------------------
    def _psk(self, hint):
        log.debug("server PSK hint: %r", hint)
        return self.identity, self.key

    def _flush(self) -> int:
        """Send whatever TLS records the engine has produced."""
        sent = 0
        while True:
            data = self._out.read()
            if not data:
                return sent
            self.transport.write(data)
            sent += len(data)

    def _pump(self, timeout_ms: int) -> int:
        """Move one chunk of bytes from USB into the TLS engine."""
        data = self.transport.read(_RECORD_CHUNK, timeout_ms)
        self._in.write(data)
        return len(data)

    # -- public API --------------------------------------------------------
    def handshake(self) -> None:
        deadline = time.monotonic() + self.handshake_timeout
        while True:
            try:
                self._tls.do_handshake()
                log.debug("TLS-PSK handshake complete: %s",
                          self._tls.version())
                return
            except ssl.SSLWantReadError:
                self._flush()
                if time.monotonic() > deadline:
                    raise TlsError("handshake timed out waiting for the sensor")
                try:
                    self._pump(1000)
                except TimeoutError:
                    pass
            except ssl.SSLWantWriteError:
                self._flush()
            except ssl.SSLError as exc:
                raise TlsError(f"handshake failed: {exc}") from exc

    def write(self, data: bytes) -> int:
        try:
            self._tls.write(data)
        except ssl.SSLError as exc:
            raise TlsError(f"write failed: {exc}") from exc
        self._flush()
        return len(data)

    def read(self, size: int, timeout_ms: int = P.TIMEOUT_MS) -> bytes:
        """Read exactly ``size`` plaintext bytes (or what a short record holds)."""
        deadline = time.monotonic() + timeout_ms / 1000.0
        out = bytearray(self._plain_left)
        self._plain_left = b""
        while len(out) < size:
            try:
                chunk = self._tls.read(min(size - len(out), _RECORD_CHUNK))
                if chunk:
                    out += chunk
                    continue
            except ssl.SSLWantReadError:
                pass
            except ssl.SSLError as exc:
                raise TlsError(f"read failed: {exc}") from exc
            if time.monotonic() > deadline:
                if not out:
                    raise TimeoutError(
                        f"no plaintext within {timeout_ms} ms")
                break
            remaining = max(1, int((deadline - time.monotonic()) * 1000))
            try:
                self._pump(min(remaining, 500))
            except TimeoutError:
                pass
        return bytes(out[:size])

    def close(self) -> None:
        try:
            self._tls.unwrap()
            self._flush()
        except (ssl.SSLError, OSError):
            pass
