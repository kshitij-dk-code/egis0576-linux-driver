/* Matching interface for the EgisTec EH576 (1c7a:0576). */

#ifndef EGIS_MATCH_H
#define EGIS_MATCH_H

#include <stdint.h>

#define EGIS_IMG_W 70
#define EGIS_IMG_H 57
#define EGIS_IMG_N (EGIS_IMG_W * EGIS_IMG_H)

typedef struct
{
  double  enh[EGIS_IMG_N];
  uint8_t mask[EGIS_IMG_N];
  double  coverage;
  double  threshold;
} EgisFrame;

/* Ridge mask: 2.0 absolute floor, or 0.40 * p90(|enhanced|). */
#define EGIS_MASK_FLOOR        2.0
#define EGIS_MASK_P90_FRACTION 0.40

/* Measured on hardware: empty sensor / first contact reaches ~20 %,
 * an ordinary press 40-60 %. */
#define EGIS_MIN_COVERAGE 0.30

/* Pixels that must overlap before a correlation counts as valid. */
#define EGIS_MIN_OVERLAP 200

void        egis_frame_compute (const uint8_t *raw, EgisFrame *frame);
double      egis_variance (const uint8_t *raw);
int         egis_frame_usable (const EgisFrame *frame);

/* Best correlation over a translation search. */
double      egis_match_frames (const EgisFrame *a, const EgisFrame *b,
                               int radius, int use_centroid);

/* Best correlation over rotations of b (about its own centroid), each with a
 * translation search. Separate presses of one finger rotate by several
 * degrees on a sensor this small. */
double      egis_match_rotation (const EgisFrame *a, const EgisFrame *b,
                                 int radius, double max_degrees,
                                 double step_degrees);

#endif /* EGIS_MATCH_H */
