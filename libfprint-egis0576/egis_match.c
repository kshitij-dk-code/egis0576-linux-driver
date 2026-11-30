/*
 * Matching for the EgisTec EH576 (1c7a:0576) fingerprint sensor.
 *
 * 70x57 frames are too small for minutiae matching, so this correlates ridge
 * structure instead: the vendor's own background subtraction (3x3 box mean
 * minus 9x9 box mean) followed by normalized cross-correlation, restricted to
 * pixels that carry ridges in both frames.
 *
 * Two alignment modes are supported:
 *   - flat:     search a square window of translations around (0,0)
 *   - centroid: first align the two frames on the intensity-weighted centroid
 *               of their ridge masks, then search a small window. This tracks
 *               the 10-20 px placement shifts between separate presses, which
 *               a small flat window misses.
 *
 * Thresholds below were measured on hardware (see MEASUREMENTS.md):
 *   ridge mask floor   2.0 absolute, or 0.40 * p90(|enhanced|)
 *   min coverage       30 %   (empty sensor ~20 %, real press 40-60 %)
 *   match threshold    0.68   (midpoint of genuine/impostor separation)
 *   ghost agreement    0.85   (two frames of one held press score 0.94-0.99)
 *
 * Build the standalone evaluator with:
 *   cc -O2 -DEGIS_EVAL egis_match.c -o egis_eval -lm
 */

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "egis_match.h"

static void
box_mean (const uint8_t *raw, int radius, double *out)
{
  static double sat[(EGIS_IMG_W + 1) * (EGIS_IMG_H + 1)];

  memset (sat, 0, sizeof (sat));
  for (int y = 1; y <= EGIS_IMG_H; y++)
    {
      double row = 0.0;
      for (int x = 1; x <= EGIS_IMG_W; x++)
        {
          row += raw[(y - 1) * EGIS_IMG_W + (x - 1)];
          sat[y * (EGIS_IMG_W + 1) + x] =
            sat[(y - 1) * (EGIS_IMG_W + 1) + x] + row;
        }
    }

  for (int y = 0; y < EGIS_IMG_H; y++)
    {
      int y0 = y - radius < 0 ? 0 : y - radius;
      int y1 = y + radius > EGIS_IMG_H - 1 ? EGIS_IMG_H - 1 : y + radius;
      for (int x = 0; x < EGIS_IMG_W; x++)
        {
          int x0 = x - radius < 0 ? 0 : x - radius;
          int x1 = x + radius > EGIS_IMG_W - 1 ? EGIS_IMG_W - 1 : x + radius;
          double sum =
            sat[(y1 + 1) * (EGIS_IMG_W + 1) + (x1 + 1)]
            - sat[y0 * (EGIS_IMG_W + 1) + (x1 + 1)]
            - sat[(y1 + 1) * (EGIS_IMG_W + 1) + x0]
            + sat[y0 * (EGIS_IMG_W + 1) + x0];
          /* Divide by the area actually summed, not span*span: at the frame
           * border the window is truncated (a 6x6 corner inside a 9x9 window).
           * Dividing by the full area made the border mean ~2x too small,
           * which produced a +66 phantom ridge peak there and pushed the p90
           * mask threshold from 2.0 to 9.3. */
          double area = (double) (y1 - y0 + 1) * (x1 - x0 + 1);

          out[y * EGIS_IMG_W + x] = sum / area;
        }
    }
}

static int
dcmp (const void *pa, const void *pb)
{
  double a = *(const double *) pa, b = *(const double *) pb;
  return (a > b) - (a < b);
}

void
egis_frame_compute (const uint8_t *raw, EgisFrame *f)
{
  static double small[EGIS_IMG_N], large[EGIS_IMG_N];
  double absv[EGIS_IMG_N];
  double p90, threshold;
  int covered = 0;

  box_mean (raw, 1, small);
  box_mean (raw, 4, large);

  for (int i = 0; i < EGIS_IMG_N; i++)
    {
      f->enh[i] = small[i] - large[i];
      absv[i] = fabs (f->enh[i]);
    }

  qsort (absv, EGIS_IMG_N, sizeof (double), dcmp);
  p90 = absv[(int) (0.90 * (EGIS_IMG_N - 1))];
  threshold = EGIS_MASK_P90_FRACTION * p90;
  if (threshold < EGIS_MASK_FLOOR)
    threshold = EGIS_MASK_FLOOR;

  f->threshold = threshold;
  for (int i = 0; i < EGIS_IMG_N; i++)
    {
      f->mask[i] = fabs (f->enh[i]) >= threshold;
      covered += f->mask[i];
    }
  f->coverage = (double) covered / EGIS_IMG_N;
}

double
egis_variance (const uint8_t *raw)
{
  double sum = 0.0, sq = 0.0, mean;

  for (int i = 0; i < EGIS_IMG_N; i++)
    sum += raw[i];
  mean = sum / EGIS_IMG_N;
  for (int i = 0; i < EGIS_IMG_N; i++)
    {
      double d = raw[i] - mean;
      sq += d * d;
    }
  return sq / EGIS_IMG_N;
}

int
egis_frame_usable (const EgisFrame *f)
{
  return f->coverage >= EGIS_MIN_COVERAGE;
}

static int
ncc (const EgisFrame *a, const EgisFrame *b, int dx, int dy, int masked,
     double *out)
{
  double sx = 0, sy = 0, sxx = 0, syy = 0, sxy = 0;
  int n = 0;
  int y0 = dy > 0 ? dy : 0;
  int y1 = dy < 0 ? EGIS_IMG_H + dy : EGIS_IMG_H;
  int x0 = dx > 0 ? dx : 0;
  int x1 = dx < 0 ? EGIS_IMG_W + dx : EGIS_IMG_W;

  for (int y = y0; y < y1; y++)
    {
      for (int x = x0; x < x1; x++)
        {
          int ia = y * EGIS_IMG_W + x;
          int ib = (y - dy) * EGIS_IMG_W + (x - dx);
          double va, vb;

          if (masked && !(a->mask[ia] && b->mask[ib]))
            continue;
          va = a->enh[ia];
          vb = b->enh[ib];
          sx += va;
          sy += vb;
          sxx += va * va;
          syy += vb * vb;
          sxy += va * vb;
          n++;
        }
    }

  if (n < EGIS_MIN_OVERLAP)
    return 0;

  {
    double cov = sxy - sx * sy / n;
    double vaa = sxx - sx * sx / n;
    double vbb = syy - sy * sy / n;

    if (vaa <= 0.0 || vbb <= 0.0)
      return 0;
    *out = cov / sqrt (vaa * vbb);
    return 1;
  }
}

static void
centroid (const EgisFrame *f, double *cx, double *cy)
{
  double mass = 0.0, sx = 0.0, sy = 0.0;

  for (int y = 0; y < EGIS_IMG_H; y++)
    for (int x = 0; x < EGIS_IMG_W; x++)
      {
        int i = y * EGIS_IMG_W + x;
        double w;

        if (!f->mask[i])
          continue;
        w = fabs (f->enh[i]);
        mass += w;
        sx += w * x;
        sy += w * y;
      }

  if (mass <= 0.0)
    {
      *cx = EGIS_IMG_W / 2.0;
      *cy = EGIS_IMG_H / 2.0;
      return;
    }
  *cx = sx / mass;
  *cy = sy / mass;
}

/* Rotate the probe around its own centroid into dst (nearest-neighbour).
 * Separate presses of one finger rotate by several degrees on a sensor this
 * small, which translation-only correlation cannot absorb. */
static void
warp_rotate (const EgisFrame *src, EgisFrame *dst, double degrees)
{
  double ax, ay, rad = degrees * M_PI / 180.0;
  double ca = cos (rad), sa = sin (rad);

  centroid (src, &ax, &ay);
  for (int y = 0; y < EGIS_IMG_H; y++)
    for (int x = 0; x < EGIS_IMG_W; x++)
      {
        double dx = x - ax, dy = y - ay;
        double sx = ax + ca * dx + sa * dy;
        double sy = ay - sa * dx + ca * dy;
        int ix = (int) lround (sx), iy = (int) lround (sy);
        int o = y * EGIS_IMG_W + x;

        if (ix < 0 || ix >= EGIS_IMG_W || iy < 0 || iy >= EGIS_IMG_H)
          {
            dst->enh[o] = 0.0;
            dst->mask[o] = 0;
            continue;
          }
        dst->enh[o] = src->enh[iy * EGIS_IMG_W + ix];
        dst->mask[o] = src->mask[iy * EGIS_IMG_W + ix];
      }
  dst->threshold = src->threshold;
  dst->coverage = src->coverage;
}

double
egis_match_rotation (const EgisFrame *a, const EgisFrame *b, int radius,
                        double max_degrees, double step_degrees)
{
  static EgisFrame warped;
  double best = 0.0;

  for (double deg = -max_degrees; deg <= max_degrees + 1e-9;
       deg += step_degrees)
    {
      double s;

      warp_rotate (b, &warped, deg);
      s = egis_match_frames (a, &warped, radius, 1);
      if (s > best)
        best = s;
    }
  return best;
}

double
egis_match_frames (const EgisFrame *a, const EgisFrame *b, int radius,
                   int use_centroid)
{
  int cx = 0, cy = 0;
  double best = -1.0;

  if (use_centroid)
    {
      double ax, ay, bx, by;

      centroid (a, &ax, &ay);
      centroid (b, &bx, &by);
      cx = (int) lround (ax - bx);
      cy = (int) lround (ay - by);
    }

  for (int dy = -radius; dy <= radius; dy++)
    for (int dx = -radius; dx <= radius; dx++)
      {
        double score;

        if (ncc (a, b, cx + dx, cy + dy, 1, &score) && score > best)
          best = score;
      }

  /* Fall back to the whole frame when the ridge masks are too sparse to
   * overlap: a low-contrast frame should degrade into a weak score, never
   * into a silent zero. */
  if (best < 0.0)
    for (int dy = -radius; dy <= radius; dy++)
      for (int dx = -radius; dx <= radius; dx++)
        {
          double score;

          if (ncc (a, b, cx + dx, cy + dy, 0, &score) && score > best)
            best = score;
        }

  return best < 0.0 ? 0.0 : best;
}

#ifdef EGIS_EVAL
/* ---------------------------------------------------------------- evaluator
 * cc -O2 -DEGIS_EVAL egis_match.c -o egis_eval -lm
 * ./egis_eval templates dataset
 */

typedef struct
{
  char   name[64];
  double score;
  double coverage;
  int    genuine;
} Result;

static int
load_frame (const char *path, uint8_t *raw)
{
  FILE *f = fopen (path, "rb");
  size_t n;

  if (!f)
    return 0;
  n = fread (raw, 1, EGIS_IMG_N, f);
  fclose (f);
  return n == EGIS_IMG_N;
}

int
main (int argc, char **argv)
{
  const char *tpl_dir = argc > 1 ? argv[1] : "templates";
  const char *probe_dir = argc > 2 ? argv[2] : "dataset";
  static uint8_t raws[16][EGIS_IMG_N];
  static EgisFrame tpls[16];
  int ntpls = 0;

  for (int i = 0; i < 16; i++)
    {
      char path[512];

      snprintf (path, sizeof (path), "%s/t%d.bin", tpl_dir, i);
      if (!load_frame (path, raws[ntpls]))
        break;
      egis_frame_compute (raws[ntpls], &tpls[ntpls]);
      ntpls++;
    }
  if (ntpls == 0)
    {
      fprintf (stderr, "no templates in %s\n", tpl_dir);
      return 1;
    }
  printf ("%d templates\n", ntpls);

  struct
  {
    const char *label;
    int         radius;
    int         centroid;
    double      max_deg;
    double      step_deg;
  } modes[] = {
    { "flat r=14",              14, 0,  0, 0 },
    { "centroid + r=14",        14, 1,  0, 0 },
    { "rotation +-10 (5deg, r=8)", 8, 1, 10, 5 },
    { "rotation +-20 (5deg, r=8)", 8, 1, 20, 5 },
    { "rotation +-30 (5deg, r=8)", 8, 1, 30, 5 },
  };

  for (unsigned m = 0; m < sizeof (modes) / sizeof (modes[0]); m++)
    {
      Result res[64];
      int nres = 0;
      double gen_min = 1e9, imp_max = -1e9;

      static const char *probes[] = {
        "g1", "g2", "g3", "g4", "g5",
        "i1", "i2", "i3", "i4", "i5", "i6",
      };

      for (unsigned p = 0; p < sizeof (probes) / sizeof (probes[0]); p++)
        {
          char path[512];
          EgisFrame probe;
          double best = -1.0;

          snprintf (path, sizeof (path), "%s/%s.bin", probe_dir, probes[p]);
          if (!load_frame (path, raws[0]))
            continue;
          egis_frame_compute (raws[0], &probe);
          for (int t = 0; t < ntpls; t++)
            {
              double s;

              if (modes[m].max_deg > 0)
                s = egis_match_rotation (&tpls[t], &probe, modes[m].radius,
                                         modes[m].max_deg, modes[m].step_deg);
              else
                s = egis_match_frames (&tpls[t], &probe, modes[m].radius,
                                       modes[m].centroid);
              if (s > best)
                best = s;
            }
          snprintf (res[nres].name, sizeof (res[nres].name), "%s", probes[p]);
          res[nres].score = best;
          res[nres].coverage = probe.coverage;
          res[nres].genuine = probes[p][0] == 'g';
          nres++;
        }

      printf ("\n== %s ==\n", modes[m].label);
      for (int i = 0; i < nres; i++)
        {
          printf ("  %-8s cov=%3.0f%% best=%.3f\n", res[i].name,
                  res[i].coverage * 100, res[i].score);
          if (res[i].genuine)
            {
              if (res[i].score < gen_min)
                gen_min = res[i].score;
            }
          else if (res[i].score > imp_max)
            imp_max = res[i].score;
        }
      if (imp_max < 0)
        imp_max = 0;
      if (gen_min > 1e8)
        gen_min = 0;
      printf ("  genuine min %.3f | impostor max %.3f | gap %.3f\n",
              gen_min, imp_max, gen_min - imp_max);

      if (gen_min > imp_max)
        {
          double mid = (gen_min + imp_max) / 2.0;

          printf ("  separated. threshold %.3f -> FAR 0/6, FRR 0/5\n", mid);
        }
      else
        printf ("  OVERLAPPING: no threshold separates these samples\n");
    }
  return 0;
}
#endif /* EGIS_EVAL */
