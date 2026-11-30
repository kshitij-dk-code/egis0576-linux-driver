# EH576 Linux driver

A userspace driver for the **LighTuning / EgisTec EH576** fingerprint sensor
(USB **1c7a:0576**), the match-on-host image reader found in a number of
laptops. There is no in-kernel driver and upstream libfprint does not support
it, so this talks to the device directly over libusb and does the image
acquisition and matching on the host.

Validated on one laptop with this sensor (firmware 15.72) and real fingers.
The measured numbers are in [MEASUREMENTS.md](MEASUREMENTS.md).

## What it does

| Command | Purpose |
|---|---|
| `info` | USB identity and endpoints (no capture, no root needed to enumerate) |
| `probe` | Transport detection, full bring-up, one live frame |
| `scan` | Live frame variance — checks the sensor sees your finger |
| `capture` | Wait for a press, save it as PNG/PGM |
| `enroll` | Build an 8-template enrolment file |
| `verify` | Score one press against the enrolled templates |

## Install

```sh
sudo ./install.sh          # udev rule for non-root access + pyusb
sudo ./install.sh --uninstall
```

Without the udev rule the device node is `root:root 0660`, so you need `sudo`
for every command instead. `pyusb` is the only dependency:

```sh
python3 -m venv venv && venv/bin/pip install -r requirements.txt
venv/bin/python -m egis0576 probe
```

## Using it the way Ubuntu uses fingerprints (fprintd + PAM)

Ubuntu's Settings, `fprintd-enroll`, login, lock-screen unlock and `sudo` all
go through libfprint/fprintd, which cannot load this Python driver. For those,
the C driver in `libfprint-egis0576/` (same protocol, same matcher, same
thresholds) is built into libfprint:

```sh
git clone --depth 1 --branch v1.94.9 \
    https://gitlab.freedesktop.org/libfprint/libfprint.git
cd libfprint
cp /path/to/libfprint-egis0576/{egis0576.c,egis_match.c,egis_match.h} \
    libfprint/drivers/
# register 'egis0576' next to 'egis0570' in meson.build and libfprint/meson.build
meson setup build -Ddrivers=egis0576 -Ddoc=false -Dintrospection=false \
    -Dgtk-examples=false --prefix=/usr/local --libdir=lib/x86_64-linux-gnu
ninja -C build
sudo meson install -C build && sudo ldconfig
sudo systemctl restart fprintd

fprintd-list "$USER"     # should name "Egis Technology Inc. EH576"
fprintd-enroll          # 8 presses; vary the placement
fprintd-verify
sudo pam-auth-update --enable fprintd   # login / sudo / unlock, password fallback intact
```

**Keep backups out of ldconfig's search path.** An old library saved as
`/usr/local/lib/x86_64-linux-gnu/libfprint-2.so.2.0.0.bak` still matches
ldconfig's `lib*.so*` pattern, so `ldconfig` repoints `libfprint-2.so.2` at the
backup and the new driver silently never loads. Move backups to another
directory (e.g. `/usr/local/lib/fprintd-backup/`).

To revert: `sudo pam-auth-update --disable fprintd`, then remove the
`/usr/local/lib/x86_64-linux-gnu/libfprint-2.so*` files and run `sudo ldconfig`.

Debug the daemon side with:

```sh
sudo mkdir -p /etc/systemd/system/fprintd.service.d
printf '[Service]\nEnvironment=G_MESSAGES_DEBUG=all\n' | sudo tee /etc/systemd/system/fprintd.service.d/debug.conf
sudo systemctl daemon-reload && sudo systemctl restart fprintd
journalctl -u fprintd -f | grep egis0576     # frame variance / scores
```

## Hardware facts this driver relies on

- One vendor-specific interface, bulk pipes **0x01 OUT / 0x82 IN**, 512-byte
  packets, 100 mA bus-powered.
- **70×57, 8-bit grayscale frames**, 3990 bytes each, pulled by the host.
- Commands are short packets with the ASCII magic `EGIS`:

  ```
  45 47 49 53 <opcode> <args...>
  0x60 ctrl/poll     0x61 run cmd     0x62 register write
  0x63 block write   0x64 image request
  ```

- The device answers with the **same 32-bit magic in the opposite byte
  order**, so replies begin `53 49 47 45` (`SIGE`) and end with a status byte
  (`0x01` = accepted). Example from the real hardware:

  ```
  tx  45 47 49 53 60 00 00        poll
  rx  53 49 47 45 00 aa 01        SIGE, echo, status OK
  ```

- Bring-up is a fixed 30-packet sequence (`protocol.INIT_PACKETS`); the
  `0x64` packet inside it returns one frame that is read and discarded to
  flush stale pixels.
- Every capture must be preceded by the 5-packet re-arm sequence
  (`REPEAT_PACKETS`), otherwise the sensor returns an all-zero frame.
- Finger presence is detected by **frame variance**: ~4 with nothing on the
  sensor, >12 with a finger (`protocol.FINGER_VARIANCE`).

## Two transports

`--mode auto` (default) probes with a poll packet:

- reply starts `SIGE`/`EGIS` → **plain** transport, used on this unit;
- reply or unsolicited data looks like a TLS record (`17 03 03 ...`) → the
  firmware wants the **TLS 1.2 PSK** session that the SGX build of the vendor
  driver uses (identity `APPID`, key from the Windows driver, suite
  `PSK-AES128-GCM-SHA256`), and `tls.py` establishes it with Python's `ssl`
  module in memory-BIO mode over the same bulk endpoints. The same EGIS
  packets then travel inside the channel.

Force either one with `--mode plain` / `--mode tls`.

## Matching

70×57 is too small for minutiae matching (8–19 minutiae per frame; bozorth3
refuses to score under 10), so matching is normalized cross-correlation over
a ±7 px translation search on enhanced frames, restricted to ridge-carrying
pixels. Enhancement is the vendor's background subtraction: 3×3 box mean minus
9×9 box mean.

The ridge mask threshold adapts to each frame (`max(2.0, 0.40 × p90|enh|)`).
A fixed absolute floor was tried first and failed on real data: at 6.0 only
0.1–3.7 % of a genuine press counted as ridge, so every correlation came back
as exactly 0.0.

Measured on this unit, against an 8-template enrol:

| | score against the 8 templates | best |
|---|---|---|
| genuine press | 0.175–0.318, and **0.935** on the overlapping template | 0.935 |
| different finger | 0.162–0.417, never higher | 0.417 |

The acceptance threshold of **0.68** is the midpoint of that gap. One impostor
press demonstrates separation; it is not a measured FAR.

Enrolment sample the fingertip at **different positions** — press centred,
toward the tip, toward the knuckle, left, right, rolled left, rolled right.
Eight presses at one spot give profiles that only match that spot.

Two safeguards against this sensor's quirks:

- **Ghost frames.** The sensor intermittently serves a stale frame of an
  earlier press, with fresh noise, so byte comparison cannot catch it. A
  capture is only accepted if it agrees with another frame from the same
  press (two frames of one press agree at ~0.99; a ghost does not).
- **Coverage gate.** A press must carry ridges over at least 30 % of the
  frame, otherwise it is rejected instead of being enrolled. Measured: an
  empty sensor or a first-contact frame reaches ~20 %, an ordinary press
  40–60 %; a stricter 45 % gate rejected most real presses.

## Hardware warnings

- **Never USB-reset this sensor** (`dev.reset()`, `usbreset`, some hubs'
  port-reset). The firmware hangs and the device stays off the bus until the
  machine is fully powered off. The driver never resets the port.
- If every frame comes back all-zero, the sensor lost its arm state —
  power-cycle the machine rather than resetting USB.

## Layout

```
egis0576/protocol.py    packet tables, opcodes, ack parsing, constants
egis0576/transport.py   pyusb bulk transport, claim/release, diagnostics
egis0576/tls.py         TLS 1.2 PSK channel over the bulk endpoints
egis0576/device.py      bring-up, capture state machine, finger detection
egis0576/image.py       variance, vendor enhancement, PNG/PGM export
egis0576/matcher.py     coverage mask, NCC matching, ghost-frame agreement
egis0576/cli.py         command line interface
udev/60-egis0576.rules  non-root access rule
install.sh              installer / uninstaller
```

## Not included

Desktop login (PAM/fprintd) needs a libfprint `FpDevice` driver in C; this is
a standalone userspace driver with its own enrol/verify. `capture` and
`verify` give the same signal a PAM stack would need, but they are not wired
into fprintd.

## License

LGPL-2.1-or-later for the driver code (see `LICENSE`), matching the headers in
`libfprint-egis0576/`. The protocol and thresholds here were derived by
observation of a device in this repository's possession; no vendor code is
included.
