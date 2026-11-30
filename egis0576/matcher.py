"""Template matching for the EH576.

The sensing area is tiny (70x57), which puts minutiae matching out of reach --
a frame yields 8-19 minutiae and bozorth3 refuses to score below 10. The
vendor's Windows engine matches ridge structure instead, and so does this:
normalized cross-correlation of enhanced frames, restricted to the region where
both frames carry ridges, over a translation search and a small rotation search
(separate presses of one finger rotate by several degrees on a sensor this
small).

Thresholds are measured, not guessed -- see the notes on each constant. The C
implementation in libfprint-egis0576/egis_match.c mirrors this file; keep the
two in step.
"""

from __future__ import annotations

import math

from . import image

#: Ridge mask threshold. Measured on hardware: a settled press has median|enh|
#: 1.6-2.5, p90 4.0-5.1 and max ~8.8, so 2.0 separates ridges from background.
#: The 0.40*p90 term keeps the floor meaningful if gain or contrast changes. A
#: fixed floor of 6.0 (chosen before any real frame was seen) kept 0.1-3.7 % of
#: the frame and made every correlation return 0.
_NOISE_FLOOR = 2.0
_P90_FRACTION = 0.40

#: Acceptance threshold. Measured on 11 presses against an 8-template enrol:
#: normal same-finger presses score 0.84-0.93, presses landing away from an
#: enrolled area score 0.30-0.55, and different fingers never exceed 0.51.
#: 0.62 sits above every impostor score observed while accepting centred
#: presses; off-position presses are rejected and retried.
MATCH_THRESHOLD = 0.62

#: Two frames of one held press agree at 0.93-0.99; a stale "ghost" frame of an
#: earlier press falls far below.
GHOST_THRESHOLD = 0.85

#: Minimum fraction of the frame carrying ridges. Measured: empty sensor or
#: first contact ~20 %, ordinary press 40-60 %.
MIN_COVERAGE = 0.30

#: Pixels that must overlap before a correlation counts as valid.
_MIN_OVERLAP = 200

#: Translation search radius, and the rotation search. Separate presses shift
#: by 10-20 px and rotate a few degrees.
_SEARCH = 8
_ROT_MAX = 10.0
_ROT_STEP = 5.0


def ridge_threshold(enh: list[float]) -> float:
    """Per-frame ridge/noise boundary for the enhanced image."""
    ordered = sorted(abs(value) for value in enh)
    p90 = ordered[int(0.90 * (len(ordered) - 1))]
    return max(_NOISE_FLOOR, _P90_FRACTION * p90)


class Template:
    """An enhanced frame plus the ridge mask it was computed from."""

    __slots__ = ("raw", "enh", "mask", "coverage", "threshold")

    def __init__(self, raw: bytes):
        self.raw = bytes(raw)
        self.enh = image.enhance(self.raw)
        self.threshold = ridge_threshold(self.enh)
        self.mask = [1 if abs(value) >= self.threshold else 0
                     for value in self.enh]
        self.coverage = sum(self.mask) / len(self.mask)

    def usable(self) -> bool:
        return self.coverage >= MIN_COVERAGE

    def centroid(self) -> tuple[float, float]:
        """Intensity-weighted centre of the ridge mask."""
        width, height = image.WIDTH, image.HEIGHT
        mass = sx = sy = 0.0
        for y in range(height):
            row = y * width
            for x in range(width):
                index = row + x
                if not self.mask[index]:
                    continue
                weight = abs(self.enh[index])
                mass += weight
                sx += weight * x
                sy += weight * y
        if mass <= 0.0:
            return width / 2.0, height / 2.0
        return sx / mass, sy / mass


def _rotate(template: Template, degrees: float) -> Template:
    """Nearest-neighbour rotation of a template about its own centroid."""
    width, height = image.WIDTH, image.HEIGHT
    angle = math.radians(degrees)
    ca, sa = math.cos(angle), math.sin(angle)
    cx, cy = template.centroid()

    rotated = Template.__new__(Template)
    rotated.raw = template.raw
    rotated.threshold = template.threshold
    rotated.enh = [0.0] * (width * height)
    rotated.mask = [0] * (width * height)

    for y in range(height):
        for x in range(width):
            dx, dy = x - cx, y - cy
            sx = cx + ca * dx + sa * dy
            sy = cy - sa * dx + ca * dy
            ix, iy = int(round(sx)), int(round(sy))
            if 0 <= ix < width and 0 <= iy < height:
                src = iy * width + ix
                dst = y * width + x
                rotated.enh[dst] = template.enh[src]
                rotated.mask[dst] = template.mask[src]
    rotated.coverage = sum(rotated.mask) / len(rotated.mask)
    return rotated


def _ncc(a: Template, b: Template, dx: int, dy: int,
         masked: bool = True) -> float | None:
    """Correlation of the overlapping region at one offset.

    With ``masked`` only pixels carrying ridges in both frames are used. The
    result is ``None`` when too few pixels overlap for the score to mean
    anything -- callers must not treat that as a score of 0 (that is what made
    an earlier revision reject every valid press).
    """
    width, height = image.WIDTH, image.HEIGHT
    aval, bval = [], []
    for y in range(max(0, dy), min(height, height + dy)):
        for x in range(max(0, dx), min(width, width + dx)):
            ia = y * width + x
            ib = (y - dy) * width + (x - dx)
            if masked and not (a.mask[ia] and b.mask[ib]):
                continue
            aval.append(a.enh[ia])
            bval.append(b.enh[ib])
    if len(aval) < _MIN_OVERLAP:
        return None
    n = len(aval)
    ma = sum(aval) / n
    mb = sum(bval) / n
    num = sum((x - ma) * (y - mb) for x, y in zip(aval, bval))
    da = math.sqrt(sum((x - ma) ** 2 for x in aval))
    db = math.sqrt(sum((y - mb) ** 2 for y in bval))
    if da == 0.0 or db == 0.0:
        return None
    return num / (da * db)


def _aligned_search(template: Template, probe: Template) -> float:
    """Translation search around the centroid offset between the two frames."""
    ax, ay = template.centroid()
    bx, by = probe.centroid()
    cx, cy = int(round(ax - bx)), int(round(ay - by))

    best = -1.0
    for dy in range(-_SEARCH, _SEARCH + 1):
        for dx in range(-_SEARCH, _SEARCH + 1):
            score = _ncc(template, probe, cx + dx, cy + dy)
            if score is not None and score > best:
                best = score

    if best < 0.0:
        # Ridge masks too sparse to overlap: degrade to the whole frame
        # instead of returning a silent zero.
        for dy in range(-_SEARCH, _SEARCH + 1):
            for dx in range(-_SEARCH, _SEARCH + 1):
                score = _ncc(template, probe, cx + dx, cy + dy, masked=False)
                if score is not None and score > best:
                    best = score
    return max(best, 0.0)


def best_match(template: Template, probe: Template) -> float:
    """Best score over the rotation and translation search.

    Angles are tried outward from zero and the search stops as soon as the
    score clears the acceptance threshold, so a good centred press costs one
    pass while a borderline press pays for the full search.
    """
    angles = [0.0]
    step = 1
    while step * _ROT_STEP <= _ROT_MAX + 1e-9:
        angles.extend((step * _ROT_STEP, -step * _ROT_STEP))
        step += 1

    best = 0.0
    for degrees in angles:
        candidate = probe if degrees == 0.0 else _rotate(probe, degrees)
        score = _aligned_search(template, candidate)
        if score > best:
            best = score
            if best >= MATCH_THRESHOLD:
                break
    return best


def agreement(frame_a: bytes, frame_b: bytes) -> float:
    """Agreement between two frames of the same press (ghost-frame guard)."""
    return best_match(Template(frame_a), Template(frame_b))
