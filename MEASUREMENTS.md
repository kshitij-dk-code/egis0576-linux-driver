# Measured behaviour

All numbers below were measured on one laptop with sensor `1c7a:0576`
(firmware 15.72) using real fingers. They are the basis for every threshold in
the code, and they are the honest limits of what this driver does.

## Finger presence (frame variance)

| state | variance |
|---|---|
| nothing on the sensor | 4.13 – 4.18 |
| press, frames 1 → 6 | 18.2, 19.6, 19.6, 20.0, 21.1, 21.2 |
| different fingers, later session | 18.8 – 63.1 |

Threshold: **12.0**. Variance is a reliable finger-present signal; the highest
no-finger reading seen is 4.3.

## Enrolment (8 presses, varied positions)

| # | position | variance | coverage |
|---|---|---|---|
| 1 | centred | 21.3 | 55.2 % |
| 2 | toward tip | 18.7 | 59.9 % |
| 3 | toward knuckle | 16.7 | 48.0 % |
| 4 | left | 27.7 | 45.8 % |
| 5 | right | 17.1 | 46.4 % |
| 6 | rolled left | 17.7 | 45.0 % |
| 7 | rolled right | 17.4 | 49.7 % |
| 8 | centred again | 17.2 | 50.5 % |

Coverage (fraction of the frame above the ridge threshold) separates cleanly:
empty sensor / first contact ~18–20 %, real press 40–60 %. Gate: **30 %**.

Cross-template agreement for the same finger at different positions spans
0.12–0.96 (rolls to the left/right show a different patch of fingertip), so
enrolment must cover the fingertip rather than repeat one spot.

## Genuine vs impostor

8-template enrolment, 5 genuine presses (same finger, varied position) and 6
impostor presses (right thumb ×2, left index ×2, right middle ×2):

| probe | best score (translation ±7 only) | best score (rotation ±10°, ±8 px) |
|---|---|---|
| genuine g1 (centred) | 0.604 | 0.905 |
| genuine g2 | 0.619 | 0.839 |
| genuine g3 | 0.457 | 0.550 |
| genuine g4 (tip) | 0.265 | 0.368 |
| genuine g5 (knuckle) | 0.537 | 0.526 |
| impostor i1 | 0.301 | 0.414 |
| impostor i2 | 0.443 | 0.436 |
| impostor i3 | 0.355 | 0.478 |
| impostor i4 | 0.394 | 0.485 |
| impostor i5 | 0.440 | 0.507 |
| impostor i6 | 0.343 | 0.389 |

Reading this honestly:

- **Impostors never exceed 0.51** with rotation search, over 6 presses from 3
  fingers. That is the constraint the threshold has to respect.
- **Normal centred presses score 0.84–0.93**, well clear of it.
- **Deliberately off-position presses** (sensor tip, knuckle end) score
  0.37–0.55 and are rejected. These are not security failures — they are false
  rejects that a retry fixes, and they are what coverage-guided enrolment
  exists to reduce.
- Translation-only matching is not enough: g1 needed a wider search (0.60 →
  0.91) and g2 needed rotation (0.62 → 0.84).

Acceptance threshold: **0.62**, above every measured impostor score and below
every measured centred genuine press. Ghost-frame agreement threshold:
**0.70** (two frames of one held press measured 0.93–0.99 settled, 0.63–0.81
while still moving; impostor-level agreement stays near 0.5).

## What this is not

- 5 genuine and 6 impostor presses is a demonstration of separation, **not a
  measured FAR/FRR**. No claim of a false-accept rate should be made from it.
- Only one unit and one person.
- The matcher is correlation on a 70×57 image; it is not a certified biometric
  algorithm. Treat fingerprint login as a convenience layer over a password,
  never as a replacement for it.

## Reproducing

```sh
# dataset/*.bin are raw 3990-byte frames; templates/ are the enrolled frames
cc -O2 -DEGIS_EVAL libfprint-egis0576/egis_match.c -o egis_eval -lm
./egis_eval templates dataset
```
