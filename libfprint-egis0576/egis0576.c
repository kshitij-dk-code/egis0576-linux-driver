/*
 * Egis Technology EH576 fingerprint sensor (1c7a:0576) for libfprint.
 *
 * Match-on-host 70x57 image sensor. libfprint cannot drive this as an
 * FpImageDevice: a frame yields 8-19 minutiae and bozorth3 refuses to score
 * below 10, so verification would always return 0. This is therefore a plain
 * FpDevice with driver-managed enrolment and matching (egis_match.c).
 *
 * Protocol (verified on hardware):
 *   bulk OUT 0x01 / bulk IN 0x82
 *   command  "EGIS" 0x60..0x64 <args>       (45 47 49 53 ...)
 *   reply    "SIGE" <echo> <code> 0x01 ...  (53 49 47 45 ...)  status at [6]
 *
 * WARNING: never USB-reset this sensor -- the firmware hangs until the machine
 * is fully powered off.
 *
 * This library is free software; you can redistribute it and/or modify it
 * under the terms of the GNU Lesser General Public License as published by the
 * Free Software Foundation; either version 2.1 of the License, or (at your
 * option) any later version.
 */

#define FP_COMPONENT "egis0576"

#include "drivers_api.h"
#include "egis_match.h"

#define EGIS_CONF   1
#define EGIS_INTF   0
#define EGIS_EP_OUT 0x01
#define EGIS_EP_IN  0x82

#define EGIS_TIMEOUT   10000
#define EGIS_CMD_RESP  64
#define EGIS_PKT_MAX   18

#define EGIS_VAR_THRESHOLD 12.0  /* finger presence, measured 4.1 clear / 18-21 pressed */
#define EGIS_MATCH_THRESHOLD 0.62 /* above the 0.51 measured impostor max (rotation +-10) */
#define EGIS_GHOST_THRESHOLD 0.70 /* two frames of one held press score
                                   * 0.93-0.99 when settled, 0.63-0.81 while
                                   * still moving; impostor-level agreement
                                   * stays near 0.5, so 0.70 separates them
                                   * without discarding real presses. */
#define EGIS_ROT_MAX 10.0
#define EGIS_ROT_STEP 5.0
#define EGIS_SEARCH_RADIUS 8

#define EGIS_ENROLL_STAGES 8
#define EGIS_POLL_DELAY 50
#define EGIS_SETTLE_FRAMES 3
#define EGIS_PRESS_FRAMES_MAX 20

struct egis_pkt
{
  gsize  len;
  guint8 data[EGIS_PKT_MAX];
};

static const struct egis_pkt init_pkts[] = {
  { .len =  7, .data = { 0x45, 0x47, 0x49, 0x53, 0x60, 0x00, 0x00 } },
  { .len =  7, .data = { 0x45, 0x47, 0x49, 0x53, 0x60, 0x01, 0x00 } },
  { .len =  7, .data = { 0x45, 0x47, 0x49, 0x53, 0x61, 0x10, 0xfd } },
  { .len =  7, .data = { 0x45, 0x47, 0x49, 0x53, 0x61, 0x35, 0x02 } },
  { .len =  7, .data = { 0x45, 0x47, 0x49, 0x53, 0x61, 0x80, 0x00 } },
  { .len =  7, .data = { 0x45, 0x47, 0x49, 0x53, 0x60, 0x80, 0x00 } },
  { .len =  7, .data = { 0x45, 0x47, 0x49, 0x53, 0x61, 0x10, 0xfc } },
  { .len =  9, .data = { 0x45, 0x47, 0x49, 0x53, 0x63, 0x01, 0x02, 0x0f, 0x03 } },
  { .len =  7, .data = { 0x45, 0x47, 0x49, 0x53, 0x61, 0x0c, 0x22 } },
  { .len =  7, .data = { 0x45, 0x47, 0x49, 0x53, 0x61, 0x09, 0x83 } },
  { .len = 13, .data = { 0x45, 0x47, 0x49, 0x53, 0x63, 0x26, 0x06, 0x06, 0x60, 0x06, 0x05, 0x2f, 0x06 } },
  { .len =  7, .data = { 0x45, 0x47, 0x49, 0x53, 0x61, 0x10, 0xf4 } },
  { .len =  7, .data = { 0x45, 0x47, 0x49, 0x53, 0x61, 0x0c, 0x44 } },
  { .len =  7, .data = { 0x45, 0x47, 0x49, 0x53, 0x61, 0x50, 0x03 } },
  { .len =  7, .data = { 0x45, 0x47, 0x49, 0x53, 0x60, 0x50, 0x00 } },
  { .len =  7, .data = { 0x45, 0x47, 0x49, 0x53, 0x64, 0x0f, 0x96 } },
  { .len =  7, .data = { 0x45, 0x47, 0x49, 0x53, 0x60, 0x40, 0x00 } },
  { .len = 18, .data = { 0x45, 0x47, 0x49, 0x53, 0x63, 0x09, 0x0b, 0x83, 0x24, 0x00, 0x44, 0x0f, 0x08, 0x20, 0x20, 0x00, 0x00, 0x52 } },
  { .len = 13, .data = { 0x45, 0x47, 0x49, 0x53, 0x63, 0x26, 0x06, 0x06, 0x60, 0x06, 0x05, 0x2f, 0x06 } },
  { .len =  7, .data = { 0x45, 0x47, 0x49, 0x53, 0x61, 0x23, 0x00 } },
  { .len =  7, .data = { 0x45, 0x47, 0x49, 0x53, 0x61, 0x24, 0x38 } },
  { .len =  7, .data = { 0x45, 0x47, 0x49, 0x53, 0x61, 0x20, 0x00 } },
  { .len =  7, .data = { 0x45, 0x47, 0x49, 0x53, 0x61, 0x21, 0x45 } },
  { .len =  7, .data = { 0x45, 0x47, 0x49, 0x53, 0x60, 0x00, 0x00 } },
  { .len =  7, .data = { 0x45, 0x47, 0x49, 0x53, 0x60, 0x01, 0x00 } },
  { .len =  9, .data = { 0x45, 0x47, 0x49, 0x53, 0x63, 0x2c, 0x02, 0x00, 0x57 } },
  { .len =  7, .data = { 0x45, 0x47, 0x49, 0x53, 0x60, 0x2d, 0x00 } },
  { .len =  7, .data = { 0x45, 0x47, 0x49, 0x53, 0x62, 0x67, 0x03 } },
  { .len =  7, .data = { 0x45, 0x47, 0x49, 0x53, 0x60, 0x0f, 0x00 } },
  { .len =  9, .data = { 0x45, 0x47, 0x49, 0x53, 0x63, 0x2c, 0x02, 0x00, 0x13 } },
};

static const struct egis_pkt repeat_pkts[] = {
  { .len =  9, .data = { 0x45, 0x47, 0x49, 0x53, 0x63, 0x2c, 0x02, 0x00, 0x57 } },
  { .len =  7, .data = { 0x45, 0x47, 0x49, 0x53, 0x60, 0x2d, 0x00 } },
  { .len =  7, .data = { 0x45, 0x47, 0x49, 0x53, 0x62, 0x67, 0x03 } },
  { .len =  7, .data = { 0x45, 0x47, 0x49, 0x53, 0x60, 0x0f, 0x00 } },
  { .len =  9, .data = { 0x45, 0x47, 0x49, 0x53, 0x63, 0x2c, 0x02, 0x00, 0x13 } },
};

static const guint8 poll_cmd[]    = { 0x45, 0x47, 0x49, 0x53, 0x60, 0x00, 0x00 };
static const guint8 img_req_cmd[] = { 0x45, 0x47, 0x49, 0x53, 0x64, 0x0f, 0x96 };

#define EGIS_INIT_TOTAL   (G_N_ELEMENTS (init_pkts))
#define EGIS_REPEAT_TOTAL (G_N_ELEMENTS (repeat_pkts))

#define IS_IMG_REQ(p) ((p)->data[4] == 0x64)

#define EGIS_PRINT_VERSION 1

struct _FpDeviceEgis0576
{
  FpDevice  parent;
  FpiSsm   *task_ssm;

  int       init_num;
  int       arm_num;

  guint8   *frame;
  guint8   *best_frame;
  guint8   *prev_frame;

  double    best_var;
  int       settle_num;
  int       press_num;
  gboolean  waiting_off;
  gboolean  wait_off;
  gboolean  waiting_clear;

  GByteArray *enroll_data;
  int         enroll_stage;
};

G_DECLARE_FINAL_TYPE (FpDeviceEgis0576, fpi_device_egis0576, FPI, DEVICE_EGIS0576, FpDevice)
G_DEFINE_TYPE (FpDeviceEgis0576, fpi_device_egis0576, FP_TYPE_DEVICE)

/* ---------------------------------------------------------------- USB glue */

static void
send_cmd_cb (FpiUsbTransfer *transfer, FpDevice *dev, gpointer user_data,
             GError *error)
{
  FpiUsbTransfer *rx;

  if (error)
    {
      fpi_ssm_mark_failed (transfer->ssm, error);
      return;
    }

  /* Every accepted command answers with a short echo/status packet. */
  rx = fpi_usb_transfer_new (dev);
  rx->ssm = transfer->ssm;
  fpi_usb_transfer_fill_bulk (rx, EGIS_EP_IN, EGIS_CMD_RESP);
  fpi_usb_transfer_submit (rx, EGIS_TIMEOUT,
                           fpi_device_get_cancellable (dev),
                           fpi_ssm_usb_transfer_cb, NULL);
}

static void
send_cmd (FpiSsm *ssm, FpDevice *dev, const guint8 *data, gsize len)
{
  FpiUsbTransfer *t = fpi_usb_transfer_new (dev);

  t->ssm = ssm;
  t->short_is_error = TRUE;
  fpi_usb_transfer_fill_bulk_full (t, EGIS_EP_OUT, (guint8 *) data, len, NULL);
  fpi_usb_transfer_submit (t, EGIS_TIMEOUT, fpi_device_get_cancellable (dev),
                           send_cmd_cb, NULL);
}

/* ------------------------------------------------------------------- init */

enum init_states { I_SEND, I_RECV_IMG, I_NEXT, I_NUM_STATES };

static void
init_ssm_run (FpiSsm *ssm, FpDevice *dev)
{
  FpDeviceEgis0576 *self = FPI_DEVICE_EGIS0576 (dev);
  const struct egis_pkt *pkt = &init_pkts[self->init_num];

  switch (fpi_ssm_get_cur_state (ssm))
    {
    case I_SEND:
      if (IS_IMG_REQ (pkt))
        {
          FpiUsbTransfer *tx = fpi_usb_transfer_new (dev);

          tx->ssm = ssm;
          tx->short_is_error = TRUE;
          fpi_usb_transfer_fill_bulk_full (tx, EGIS_EP_OUT,
                                           (guint8 *) pkt->data, pkt->len, NULL);
          fpi_usb_transfer_submit (tx, EGIS_TIMEOUT,
                                   fpi_device_get_cancellable (dev),
                                   fpi_ssm_usb_transfer_cb, NULL);
        }
      else
        {
          send_cmd (ssm, dev, pkt->data, pkt->len);
        }
      break;

    case I_RECV_IMG:
      if (IS_IMG_REQ (pkt))
        {
          FpiUsbTransfer *rx = fpi_usb_transfer_new (dev);

          rx->ssm = ssm;
          fpi_usb_transfer_fill_bulk (rx, EGIS_EP_IN, EGIS_IMG_N);
          fpi_usb_transfer_submit (rx, EGIS_TIMEOUT,
                                   fpi_device_get_cancellable (dev),
                                   fpi_ssm_usb_transfer_cb, NULL);
        }
      else
        {
          fpi_ssm_next_state (ssm);
        }
      break;

    case I_NEXT:
      self->init_num += 1;
      if (self->init_num < (int) EGIS_INIT_TOTAL)
        fpi_ssm_jump_to_state (ssm, I_SEND);
      else
        fpi_ssm_mark_completed (ssm);
      break;
    }
}

static FpiSsm *
init_ssm_new (FpDevice *dev)
{
  FpDeviceEgis0576 *self = FPI_DEVICE_EGIS0576 (dev);

  self->init_num = 0;
  return fpi_ssm_new (dev, init_ssm_run, I_NUM_STATES);
}

/* ---------------------------------------------------------------- capture */

enum capture_states {
  C_WAIT,
  C_ARM_SEND,
  C_ARM_LOOP,
  C_POLL,
  C_IMG_REQ,
  C_IMG_READ,
  C_CHECK,
  C_NUM_STATES
};

static void
img_read_cb (FpiUsbTransfer *transfer, FpDevice *dev, gpointer user_data,
             GError *error)
{
  FpDeviceEgis0576 *self = FPI_DEVICE_EGIS0576 (dev);

  if (error)
    {
      fpi_ssm_mark_failed (transfer->ssm, error);
      return;
    }
  memcpy (self->frame, transfer->buffer, EGIS_IMG_N);
  fpi_ssm_next_state (transfer->ssm);
}

static void
accept_press (FpiSsm *ssm, FpDevice *dev)
{
  static EgisFrame chosen, other;
  FpDeviceEgis0576 *self = FPI_DEVICE_EGIS0576 (dev);

  if (self->press_num >= 2)
    {
      egis_frame_compute (self->best_frame, &chosen);
      egis_frame_compute (self->prev_frame, &other);

      /* Only meaningful when both frames carry ridges; on a light press one
       * frame is mostly background and the correlation collapses for reasons
       * unrelated to a stale frame. */
      if (egis_frame_usable (&chosen) && egis_frame_usable (&other))
        {
          double agree = egis_match_rotation (&chosen, &other, 6, 5.0, 5.0);

          fp_dbg ("same-press agreement %.3f", agree);
          if (agree < EGIS_GHOST_THRESHOLD)
            {
              fp_warn ("discarding inconsistent frame (%.3f) -- possible "
                       "stale capture, waiting for a fresh press", agree);
              self->best_var = 0;
              self->settle_num = 0;
              self->press_num = 0;
              self->waiting_clear = TRUE;
              fpi_ssm_jump_to_state (ssm, C_WAIT);
              return;
            }
        }
    }

  if (self->wait_off)
    {
      self->waiting_off = TRUE;
      fpi_ssm_jump_to_state (ssm, C_WAIT);
    }
  else
    {
      fpi_device_report_finger_status (dev, FP_FINGER_STATUS_NONE);
      fpi_ssm_mark_completed (ssm);
    }
}

static void
capture_ssm_run (FpiSsm *ssm, FpDevice *dev)
{
  FpDeviceEgis0576 *self = FPI_DEVICE_EGIS0576 (dev);

  switch (fpi_ssm_get_cur_state (ssm))
    {
    case C_WAIT:
      self->arm_num = 0;
      fpi_ssm_next_state_delayed (ssm, EGIS_POLL_DELAY);
      break;

    case C_ARM_SEND:
      send_cmd (ssm, dev, repeat_pkts[self->arm_num].data,
                repeat_pkts[self->arm_num].len);
      break;

    case C_ARM_LOOP:
      self->arm_num += 1;
      if (self->arm_num < (int) EGIS_REPEAT_TOTAL)
        fpi_ssm_jump_to_state (ssm, C_ARM_SEND);
      else
        fpi_ssm_next_state (ssm);
      break;

    case C_POLL:
      send_cmd (ssm, dev, poll_cmd, sizeof (poll_cmd));
      break;

    case C_IMG_REQ:
      {
        FpiUsbTransfer *tx = fpi_usb_transfer_new (dev);

        tx->ssm = ssm;
        tx->short_is_error = TRUE;
        fpi_usb_transfer_fill_bulk_full (tx, EGIS_EP_OUT,
                                         (guint8 *) img_req_cmd,
                                         sizeof (img_req_cmd), NULL);
        fpi_usb_transfer_submit (tx, EGIS_TIMEOUT,
                                 fpi_device_get_cancellable (dev),
                                 fpi_ssm_usb_transfer_cb, NULL);
      }
      break;

    case C_IMG_READ:
      {
        FpiUsbTransfer *rx = fpi_usb_transfer_new (dev);

        rx->ssm = ssm;
        fpi_usb_transfer_fill_bulk (rx, EGIS_EP_IN, EGIS_IMG_N);
        fpi_usb_transfer_submit (rx, EGIS_TIMEOUT,
                                 fpi_device_get_cancellable (dev),
                                 img_read_cb, NULL);
      }
      break;

    case C_CHECK:
      {
        double var = egis_variance (self->frame);

        fp_dbg ("frame variance %.1f (threshold %.1f)", var,
                (double) EGIS_VAR_THRESHOLD);

        if (self->waiting_clear)
          {
            if (var < EGIS_VAR_THRESHOLD)
              self->waiting_clear = FALSE;
            fpi_ssm_jump_to_state (ssm, C_WAIT);
            break;
          }

        if (self->waiting_off)
          {
            if (var < EGIS_VAR_THRESHOLD)
              {
                fpi_device_report_finger_status (dev, FP_FINGER_STATUS_NONE);
                fpi_ssm_mark_completed (ssm);
              }
            else
              fpi_ssm_jump_to_state (ssm, C_WAIT);
            break;
          }

        if (var < EGIS_VAR_THRESHOLD)
          {
            if (self->best_var > 0)
              accept_press (ssm, dev);
            else
              fpi_ssm_jump_to_state (ssm, C_WAIT);
            break;
          }

        if (self->best_var == 0)
          fpi_device_report_finger_status (dev, FP_FINGER_STATUS_PRESENT);

        if (self->press_num >= 1)
          memcpy (self->prev_frame, self->frame, EGIS_IMG_N);
        self->press_num++;

        if (var > self->best_var)
          {
            self->best_var = var;
            self->settle_num = 0;
            memcpy (self->best_frame, self->frame, EGIS_IMG_N);
          }
        else
          {
            self->settle_num++;
          }

        if (self->settle_num >= EGIS_SETTLE_FRAMES ||
            self->press_num >= EGIS_PRESS_FRAMES_MAX)
          accept_press (ssm, dev);
        else
          fpi_ssm_jump_to_state (ssm, C_WAIT);
      }
      break;
    }
}

static FpiSsm *
capture_ssm_new (FpDevice *dev, gboolean wait_off)
{
  FpDeviceEgis0576 *self = FPI_DEVICE_EGIS0576 (dev);

  self->best_var = 0;
  self->settle_num = 0;
  self->press_num = 0;
  self->waiting_off = FALSE;
  self->wait_off = wait_off;
  self->waiting_clear = TRUE;
  fpi_device_report_finger_status (dev, FP_FINGER_STATUS_NEEDED);
  return fpi_ssm_new (dev, capture_ssm_run, C_NUM_STATES);
}

/* --------------------------------------------------------------- matching */

/* Score one probe against an enrolled print: best over all stored templates,
 * with a rotation search (separate presses of one finger rotate several
 * degrees on a sensor this small). */
static double
score_print (FpPrint *print, const EgisFrame *probe)
{
  g_autoptr(GVariant) data = NULL;
  g_autoptr(GVariant) raws = NULL;
  const guint8 *buf;
  gsize len = 0, i;
  double best = 0.0;
  guint16 version = 0;
  static EgisFrame tpl;

  g_object_get (print, "fpi-data", &data, NULL);
  if (!data || !g_variant_check_format_string (data, "(q@ay)", FALSE))
    return 0.0;
  /* The version out-parameter must be a real pointer: g_variant_get writes
   * through it, so passing NULL would corrupt the call. */
  g_variant_get (data, "(q@ay)", &version, &raws);
  if (version != EGIS_PRINT_VERSION)
    return 0.0;
  buf = g_variant_get_fixed_array (raws, &len, 1);

  for (i = 0; i + EGIS_IMG_N <= len; i += EGIS_IMG_N)
    {
      double s;

      egis_frame_compute (buf + i, &tpl);
      s = egis_match_rotation (&tpl, probe, EGIS_SEARCH_RADIUS,
                               EGIS_ROT_MAX, EGIS_ROT_STEP);
      if (s > best)
        best = s;
    }
  return best;
}

static void
print_set_templates (FpPrint *print, GByteArray *raws)
{
  fpi_print_set_type (print, FPI_PRINT_RAW);
  fpi_print_set_device_stored (print, FALSE);
  g_object_set (print, "fpi-data",
                g_variant_new ("(q@ay)", EGIS_PRINT_VERSION,
                               g_variant_new_fixed_array (G_VARIANT_TYPE_BYTE,
                                                          raws->data, raws->len,
                                                          1)),
                NULL);
}

/* ---------------------------------------------------------------- enrol */

enum enroll_states { E_INIT, E_CAPTURE, E_PROCESS, E_DONE, E_NUM_STATES };

static void
enroll_ssm_run (FpiSsm *ssm, FpDevice *dev)
{
  FpDeviceEgis0576 *self = FPI_DEVICE_EGIS0576 (dev);

  switch (fpi_ssm_get_cur_state (ssm))
    {
    case E_INIT:
      fpi_ssm_start_subsm (ssm, init_ssm_new (dev));
      break;

    case E_CAPTURE:
      fpi_ssm_start_subsm (ssm, capture_ssm_new (dev, TRUE));
      break;

    case E_PROCESS:
      {
        static EgisFrame probe;

        egis_frame_compute (self->best_frame, &probe);
        if (!egis_frame_usable (&probe))
          {
            fp_dbg ("enroll stage rejected: coverage %.2f", probe.coverage);
            fpi_device_enroll_progress (dev, self->enroll_stage, NULL,
                                        fpi_device_retry_new (FP_DEVICE_RETRY_CENTER_FINGER));
            fpi_ssm_jump_to_state (ssm, E_CAPTURE);
            break;
          }

        g_byte_array_append (self->enroll_data, self->best_frame, EGIS_IMG_N);
        self->enroll_stage++;
        fp_dbg ("enroll stage %d accepted (coverage %.2f)", self->enroll_stage,
                probe.coverage);
        fpi_device_enroll_progress (dev, self->enroll_stage, NULL, NULL);

        if (self->enroll_stage < EGIS_ENROLL_STAGES)
          fpi_ssm_jump_to_state (ssm, E_CAPTURE);
        else
          fpi_ssm_next_state (ssm);
      }
      break;

    case E_DONE:
      {
        FpPrint *print = NULL;

        fpi_device_get_enroll_data (dev, &print);
        print_set_templates (print, self->enroll_data);
        fpi_ssm_mark_completed (ssm);
      }
      break;
    }
}

static void
enroll_done (FpiSsm *ssm, FpDevice *dev, GError *error)
{
  FpDeviceEgis0576 *self = FPI_DEVICE_EGIS0576 (dev);
  FpPrint *print = NULL;

  self->task_ssm = NULL;
  g_clear_pointer (&self->enroll_data, g_byte_array_unref);

  if (error)
    {
      fpi_device_enroll_complete (dev, NULL, error);
      return;
    }
  fpi_device_get_enroll_data (dev, &print);
  fpi_device_enroll_complete (dev, g_object_ref (print), NULL);
}

static void
egis0576_enroll (FpDevice *dev)
{
  FpDeviceEgis0576 *self = FPI_DEVICE_EGIS0576 (dev);

  self->enroll_stage = 0;
  self->enroll_data = g_byte_array_new ();
  self->task_ssm = fpi_ssm_new (dev, enroll_ssm_run, E_NUM_STATES);
  fpi_ssm_start (self->task_ssm, enroll_done);
}

/* -------------------------------------------------------------- identify */

enum identify_states { D_INIT, D_CAPTURE, D_MATCH, D_NUM_STATES };

static void
identify_ssm_run (FpiSsm *ssm, FpDevice *dev)
{
  FpDeviceEgis0576 *self = FPI_DEVICE_EGIS0576 (dev);

  switch (fpi_ssm_get_cur_state (ssm))
    {
    case D_INIT:
      fpi_ssm_start_subsm (ssm, init_ssm_new (dev));
      break;

    case D_CAPTURE:
      fpi_ssm_start_subsm (ssm, capture_ssm_new (dev, FALSE));
      break;

    case D_MATCH:
      {
        static EgisFrame probe;
        GPtrArray *prints = NULL;
        FpPrint *best_print = NULL;
        double best = -1.0;

        egis_frame_compute (self->best_frame, &probe);
        fp_dbg ("probe coverage %.2f", probe.coverage);

        if (!egis_frame_usable (&probe))
          {
            fpi_device_identify_report (dev, NULL, NULL,
                                        fpi_device_retry_new (FP_DEVICE_RETRY_CENTER_FINGER));
            fpi_ssm_mark_completed (ssm);
            break;
          }

        fpi_device_get_identify_data (dev, &prints);
        for (guint i = 0; prints && i < prints->len; i++)
          {
            FpPrint *print = g_ptr_array_index (prints, i);
            double s = score_print (print, &probe);

            fp_dbg ("print %u score %.3f", i, s);
            if (s > best)
              {
                best = s;
                best_print = print;
              }
          }

        fp_dbg ("best %.3f (threshold %.2f)", best,
                (double) EGIS_MATCH_THRESHOLD);
        if (best_print && best >= EGIS_MATCH_THRESHOLD)
          fpi_device_identify_report (dev, best_print, NULL, NULL);
        else
          fpi_device_identify_report (dev, NULL, NULL, NULL);
        fpi_ssm_mark_completed (ssm);
      }
      break;
    }
}

static void
identify_done (FpiSsm *ssm, FpDevice *dev, GError *error)
{
  FpDeviceEgis0576 *self = FPI_DEVICE_EGIS0576 (dev);

  self->task_ssm = NULL;
  fpi_device_identify_complete (dev, error);
}

static void
egis0576_identify (FpDevice *dev)
{
  FpDeviceEgis0576 *self = FPI_DEVICE_EGIS0576 (dev);

  self->task_ssm = fpi_ssm_new (dev, identify_ssm_run, D_NUM_STATES);
  fpi_ssm_start (self->task_ssm, identify_done);
}

/* ---------------------------------------------------------------- verify
 * libfprint 1.94 does not fall back from verify to identify, so a driver that
 * only implements identify answers "Device has no verification support".
 */

enum verify_states { V_INIT, V_CAPTURE, V_MATCH, V_NUM_STATES };

static void
verify_ssm_run (FpiSsm *ssm, FpDevice *dev)
{
  FpDeviceEgis0576 *self = FPI_DEVICE_EGIS0576 (dev);

  switch (fpi_ssm_get_cur_state (ssm))
    {
    case V_INIT:
      fpi_ssm_start_subsm (ssm, init_ssm_new (dev));
      break;

    case V_CAPTURE:
      fpi_ssm_start_subsm (ssm, capture_ssm_new (dev, FALSE));
      break;

    case V_MATCH:
      {
        static EgisFrame probe;
        FpPrint *print = NULL;
        double score;

        egis_frame_compute (self->best_frame, &probe);
        if (!egis_frame_usable (&probe))
          {
            fp_dbg ("verify probe rejected: coverage %.2f", probe.coverage);
            fpi_device_verify_report (dev, FPI_MATCH_FAIL, NULL,
                                      fpi_device_retry_new (FP_DEVICE_RETRY_CENTER_FINGER));
            fpi_ssm_mark_completed (ssm);
            break;
          }

        fpi_device_get_verify_data (dev, &print);
        score = print ? score_print (print, &probe) : 0.0;
        fp_dbg ("verify score %.3f (threshold %.2f)", score,
                (double) EGIS_MATCH_THRESHOLD);

        if (score >= EGIS_MATCH_THRESHOLD)
          fpi_device_verify_report (dev, FPI_MATCH_SUCCESS, print, NULL);
        else
          fpi_device_verify_report (dev, FPI_MATCH_FAIL, NULL, NULL);
        fpi_ssm_mark_completed (ssm);
      }
      break;
    }
}

static void
verify_done (FpiSsm *ssm, FpDevice *dev, GError *error)
{
  FpDeviceEgis0576 *self = FPI_DEVICE_EGIS0576 (dev);

  self->task_ssm = NULL;
  fpi_device_verify_complete (dev, error);
}

static void
egis0576_verify (FpDevice *dev)
{
  FpDeviceEgis0576 *self = FPI_DEVICE_EGIS0576 (dev);

  self->task_ssm = fpi_ssm_new (dev, verify_ssm_run, V_NUM_STATES);
  fpi_ssm_start (self->task_ssm, verify_done);
}

/* ----------------------------------------------------------- open / close */

static void
egis0576_open (FpDevice *dev)
{
  GError *error = NULL;
  FpDeviceEgis0576 *self = FPI_DEVICE_EGIS0576 (dev);
  GUsbDevice *usb = fpi_device_get_usb_device (dev);

  /* Selecting the configuration resets the endpoint toggles; without it the
   * first bulk OUT transfer times out on this sensor. */
  if (!g_usb_device_set_configuration (usb, EGIS_CONF, &error))
    {
      fpi_device_open_complete (dev, error);
      return;
    }
  if (!g_usb_device_claim_interface (usb, EGIS_INTF, 0, &error))
    {
      fpi_device_open_complete (dev, error);
      return;
    }

  self->frame = g_malloc0 (EGIS_IMG_N);
  self->best_frame = g_malloc0 (EGIS_IMG_N);
  self->prev_frame = g_malloc0 (EGIS_IMG_N);
  fpi_device_open_complete (dev, NULL);
}

static void
egis0576_close (FpDevice *dev)
{
  GError *error = NULL;
  FpDeviceEgis0576 *self = FPI_DEVICE_EGIS0576 (dev);

  g_clear_pointer (&self->frame, g_free);
  g_clear_pointer (&self->best_frame, g_free);
  g_clear_pointer (&self->prev_frame, g_free);
  g_usb_device_release_interface (fpi_device_get_usb_device (dev),
                                  EGIS_INTF, 0, &error);
  fpi_device_close_complete (dev, error);
}

static void
fpi_device_egis0576_init (FpDeviceEgis0576 *self)
{
}

static const FpIdEntry egis0576_id_table[] = {
  { .vid = 0x1c7a, .pid = 0x0576 },
  { .vid = 0, .pid = 0, .driver_data = 0 },
};

static void
fpi_device_egis0576_class_init (FpDeviceEgis0576Class *klass)
{
  FpDeviceClass *dev_class = FP_DEVICE_CLASS (klass);

  dev_class->id = FP_COMPONENT;
  dev_class->full_name = "Egis Technology Inc. EH576";
  dev_class->type = FP_DEVICE_TYPE_USB;
  dev_class->scan_type = FP_SCAN_TYPE_PRESS;
  dev_class->id_table = egis0576_id_table;
  dev_class->nr_enroll_stages = EGIS_ENROLL_STAGES;

  dev_class->open = egis0576_open;
  dev_class->close = egis0576_close;
  dev_class->enroll = egis0576_enroll;
  dev_class->verify = egis0576_verify;
  dev_class->identify = egis0576_identify;
  fpi_device_class_auto_initialize_features (dev_class);
}
