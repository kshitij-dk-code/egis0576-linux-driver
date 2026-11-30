"""Command-line interface for the EH576 Linux driver.

    python3 -m egis0576 info                     # USB identity, no capture
    python3 -m egis0576 probe                    # test transport + bring-up
    python3 -m egis0576 scan --save-dir frames   # live variance, save frames
    python3 -m egis0576 capture -o press.png     # wait for a press, save image
    python3 -m egis0576 enroll -o me.json        # 8-template enrolment
    python3 -m egis0576 verify -t me.json        # match one press
"""

from __future__ import annotations

import argparse
import base64
import json
import logging
import sys

from . import image, matcher
from . import protocol as P
from .device import Sensor, SensorError
from .transport import SensorNotFound, TransportError, UsbTransport

log = logging.getLogger("egis0576")


def _open(args) -> Sensor:
    """Return an unopened Sensor; the `with` block performs the USB open."""
    return Sensor(mode=args.mode)


def cmd_info(args) -> int:
    transport = UsbTransport()
    info = transport.info()
    width = max(len(k) for k in info)
    for key, value in info.items():
        print(f"{key:<{width}} : {value}")
    print(f"{'endpoints':<{width}} : OUT 0x{P.EP_OUT:02x} / IN 0x{P.EP_IN:02x} (bulk)")
    print(f"{'frame':<{width}} : {P.IMGWIDTH}x{P.IMGHEIGHT} "
          f"= {P.IMGSIZE} bytes, 8-bit grayscale")
    return 0


def cmd_probe(args) -> int:
    with _open(args) as sensor:
        sensor.init()
        frame = sensor.request_frame()
        print(f"transport    : {sensor.mode}")
        print(f"bring-up     : ok ({len(P.INIT_PACKETS)} init packets)")
        print(f"frame        : {len(frame)} bytes, blank={image.is_blank(frame)}")
        print(f"variance     : {image.variance(frame):.1f} "
              f"(finger threshold {P.FINGER_VARIANCE:.0f})")
        finger = image.variance(frame) >= P.FINGER_VARIANCE
        print(f"finger now   : {'yes' if finger else 'no'}")
    return 0


def cmd_scan(args) -> int:
    import os
    import time

    deadline = time.monotonic() + args.seconds if args.seconds else None
    if args.save_dir:
        os.makedirs(args.save_dir, exist_ok=True)
    index = 0
    with _open(args) as sensor:
        sensor.init()
        while deadline is None or time.monotonic() < deadline:
            frame = sensor.request_frame()
            var = image.variance(frame)
            marker = "FINGER" if var >= P.FINGER_VARIANCE else "clear "
            print(f"{index:5d}  var={var:8.1f}  {marker}")
            if args.save:
                path = os.path.join(args.save_dir or ".",
                                    f"frame-{index:05d}.png")
                image.save(frame, path)
                print(f"       saved {path}")
            index += 1
    return 0


def cmd_capture(args) -> int:
    with _open(args) as sensor:
        sensor.init()
        print("Place your finger on the sensor...", file=sys.stderr)
        try:
            frame = sensor.acquire(timeout=args.timeout)
        except TimeoutError as exc:
            print(f"timeout: {exc}", file=sys.stderr)
            return 1
        image.save(frame, args.output)
        print(f"saved {args.output}  (variance {image.variance(frame):.1f})")
        if args.preview:
            print(image.ascii_preview(frame))
    return 0


def _load_templates(path: str) -> list[bytes]:
    with open(path) as handle:
        data = json.load(handle)
    if data.get("version") != 1:
        raise SystemExit(f"{path}: unsupported template version")
    return [base64.b64decode(item) for item in data["frames"]]


def _save_templates(path: str, frames: list[bytes]) -> None:
    payload = {
        "version": 1,
        "width": P.IMGWIDTH,
        "height": P.IMGHEIGHT,
        "frames": [base64.b64encode(frame).decode() for frame in frames],
    }
    with open(path, "w") as handle:
        json.dump(payload, handle)


def cmd_enroll(args) -> int:
    positions = [
        "centred", "toward the tip", "toward the knuckle", "left",
        "right", "rolled left", "rolled right", "centred again",
    ]
    templates: list[bytes] = []
    with _open(args) as sensor:
        sensor.init()
        print("Cover different parts of the fingertip -- each press should "
              "overlap but not repeat the last one.")
        while len(templates) < args.count:
            hint = positions[len(templates) % len(positions)]
            print(f"\nPress {len(templates) + 1}/{args.count} -- {hint}")
            try:
                frame = sensor.acquire(timeout=args.timeout, require_lift=True)
            except (TimeoutError, SensorError) as exc:
                print(f"  rejected: {exc}")
                continue
            tpl = matcher.Template(frame)
            if not tpl.usable():
                print(f"  rejected: only {tpl.coverage:.0%} of the frame has "
                      f"ridges (need {matcher.MIN_COVERAGE:.0%}); press flatter")
                continue
            templates.append(frame)
            print(f"  ok (coverage {tpl.coverage:.0%})")
        _save_templates(args.output, templates)
    print(f"\nwrote {len(templates)} templates to {args.output}")
    return 0


def cmd_verify(args) -> int:
    try:
        stored = _load_templates(args.templates)
    except (OSError, KeyError) as exc:
        raise SystemExit(f"cannot read {args.templates}: {exc}")
    with _open(args) as sensor:
        sensor.init()
        print("Place your finger on the sensor...", file=sys.stderr)
        try:
            frame = sensor.acquire(timeout=args.timeout, require_lift=False)
        except (TimeoutError, SensorError) as exc:
            print(f"capture failed: {exc}", file=sys.stderr)
            return 1
        probe = matcher.Template(frame)
        if not probe.usable():
            print(f"rejected: coverage {probe.coverage:.0%} too low; "
                  "press flatter", file=sys.stderr)
            return 1
        best = 0.0
        for index, raw in enumerate(stored):
            score = matcher.best_match(matcher.Template(raw), probe)
            print(f"  template {index + 1}: {score:.3f}")
            best = max(best, score)
        matched = best >= matcher.MATCH_THRESHOLD
        print(f"best {best:.3f} vs threshold {matcher.MATCH_THRESHOLD:.2f} "
              f"-> {'MATCH' if matched else 'NO MATCH'}")
    return 0 if matched else 1


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="egis0576",
        description="Linux userspace driver for the EgisTec EH576 "
                    "fingerprint sensor (1c7a:0576)")
    parser.add_argument("-v", "--verbose", action="store_true",
                        help="log USB traffic")
    parser.add_argument("--mode", choices=("auto", "plain", "tls"),
                        default="auto",
                        help="wire transport (default: auto-detect)")
    sub = parser.add_subparsers(dest="command", required=True)

    sub.add_parser("info", help="show USB identity").set_defaults(func=cmd_info)
    sub.add_parser("probe", help="test transport and bring-up").set_defaults(
        func=cmd_probe)

    scan = sub.add_parser("scan", help="live frame variance")
    scan.add_argument("--seconds", type=float, default=None)
    scan.add_argument("--save", action="store_true", help="save every frame")
    scan.add_argument("--save-dir", default=None)
    scan.set_defaults(func=cmd_scan)

    capture = sub.add_parser("capture", help="capture a press as an image")
    capture.add_argument("-o", "--output", default="finger.png")
    capture.add_argument("--timeout", type=float, default=20.0)
    capture.add_argument("--preview", action="store_true",
                         help="also print an ASCII rendering")
    capture.set_defaults(func=cmd_capture)

    enroll = sub.add_parser("enroll", help="build a template set")
    enroll.add_argument("-o", "--output", default="fingerprint.json")
    enroll.add_argument("-n", "--count", type=int, default=8)
    enroll.add_argument("--timeout", type=float, default=20.0)
    enroll.set_defaults(func=cmd_enroll)

    verify = sub.add_parser("verify", help="match one press against templates")
    verify.add_argument("-t", "--templates", default="fingerprint.json")
    verify.add_argument("--timeout", type=float, default=20.0)
    verify.set_defaults(func=cmd_verify)
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    logging.basicConfig(
        level=logging.DEBUG if args.verbose else logging.INFO,
        format="%(message)s" if not args.verbose else "%(levelname)s %(name)s: %(message)s",
    )
    try:
        return args.func(args)
    except SensorNotFound as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2
    except PermissionError:
        print("error: permission denied on the USB device.\n"
              "Run `sudo ./install.sh` once to add the udev rule, then "
              "replug the sensor.", file=sys.stderr)
        return 3
    except (TransportError, SensorError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 4
    except KeyboardInterrupt:
        print("\ninterrupted", file=sys.stderr)
        return 130


if __name__ == "__main__":
    raise SystemExit(main())
