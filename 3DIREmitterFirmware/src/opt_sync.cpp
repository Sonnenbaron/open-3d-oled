/*
 * Open3DOLED is licensed under CC BY-NC-SA 4.0. To view a copy of this license, visit http://creativecommons.org/licenses/by-nc-sa/4.0/
 *
 * opt_sync.cpp -- step-detection-based source-clock sync for mode 7.
 *
 *
 * WHY STEP DETECTION, NOT DIP DETECTION
 *
 * The panel refreshes at 120 Hz. Each panel refresh produces a brief
 * "dip" at the photodiode (the rolling scanout briefly cycles the pixel
 * voltage at the photodiode's row) -- but this happens for BOTH real
 * content updates AND for the in-between "fake" rewrites that just
 * re-write the same content. The two types are indistinguishable as
 * single dips.
 *
 * However, when a real content frame brings a new pixel value at the
 * photodiode's location, the brightness shifts to a new STABLE level
 * and stays there until the next content change. This is observable
 * as a SUSTAINED step in the brightness signal -- e.g. moving bars or
 * objects passing across the photodiode cause clear ~10-20 ADC unit
 * step transitions in the captured trace.
 *
 * Fake rewrites never produce these step transitions (the panel
 * re-writes the same content). So a confirmed sustained brightness
 * step is a clean, content-source-locked event we can use as our
 * anchor for soft-aligning the IR strobe to the SOURCE clock (= the
 * media source / GPU clock), eliminating drift between the strobe
 * phase and the actual content updates.
 *
 *
 * ALGORITHM
 *
 * For every photodiode sample we maintain a slow-EMA "stable level"
 * baseline. When a sample deviates from the baseline by more than
 * opt_sync_classify_threshold ADC units (default 8) AND the deviation
 * persists for opt_sync_step_confirm_samples consecutive samples
 * (default 4, ~0.6 ms at typical loop rate), we declare a confirmed
 * step at the time of the FIRST deviating sample. The baseline is
 * then hard-reset to the current sample so it tracks the new stable
 * level, and a debounce timer prevents a follow-up false trigger for
 * opt_sync_step_debounce_us microseconds.
 *
 * Each confirmed step calls soft_align_to_real(step_time), which
 * applies a clamped (max +/- opt_sync_max_nudge_us) phase nudge to
 * the free-run timer. The 60 Hz LEFT/RIGHT alternation is preserved
 * bit-for-bit.
 *
 * If no steps are detected (static / very calm content, or photodiode
 * in a uniform area), no nudges fire and the timer just keeps running
 * on its own crystal. The user-visible band may drift slowly, but
 * never as a result of algorithm misclassification -- if you see
 * stable content with no detected steps, that's exactly what the
 * algorithm is reporting.
 */

#include <Arduino.h>

#include "settings.h"
#include "ir_signal.h"
#include "opt_sensor.h"
#include "opt_sync.h"

// ---------------------------------------------------------------------------
// Tunables (defaults).
// ---------------------------------------------------------------------------
volatile uint8_t  opt_sync_dip_threshold       = 3;     // kept for ABI compat
volatile uint8_t  opt_sync_classify_threshold  = 4;     // |sample - baseline| >= this counts as candidate step
volatile uint8_t  opt_sync_baseline_decay_div  = 9;     // slow baseline EMA shift (>=4); larger = slower decay
volatile uint16_t opt_sync_dip_dwell_us        = 7000;  // kept for ABI compat
volatile uint16_t opt_sync_post_dip_wait_us    = 2000;  // kept for ABI compat
volatile uint8_t  opt_sync_sensor_channel      = 1;     // 1 = left photodiode

volatile uint16_t opt_sync_open_offset_us      = 11600;
volatile uint8_t  opt_sync_corr_shift          = 3;     // err >> 3 = err/8 per correction
volatile uint16_t opt_sync_max_nudge_us        = 50;    // 50 us = 0.3 % Cycle-Variation, unter Flicker-Threshold; 500 us/sec Kompensationskapazitaet (deckt bis 500 ppm Drift ab)
volatile uint16_t opt_sync_coast_after_cycles  = 120;   // ~2 s @ 60 Hz w/o real -> COASTING (diagnostic)

// Step-detection compile-time tunables
#define OPT_SYNC_STEP_CONFIRM_SAMPLES   4      // consecutive samples in step direction
#define OPT_SYNC_STEP_DEBOUNCE_US       2000   // min time between consecutive anchors

// ---------------------------------------------------------------------------
// Diagnostic state.
// ---------------------------------------------------------------------------
volatile uint8_t  opt_sync_lock_state          = OPT_SYNC_STATE_FREERUN;
volatile uint8_t  opt_sync_baseline            = 0;
volatile uint8_t  opt_sync_last_before         = 0;
volatile uint8_t  opt_sync_last_after          = 0;
volatile int16_t  opt_sync_last_delta          = 0;
volatile uint32_t opt_sync_last_dip_us         = 0;
volatile uint32_t opt_sync_last_real_us        = 0;
volatile uint16_t opt_sync_real_count          = 0;
volatile uint16_t opt_sync_ignored_count       = 0;

// ---------------------------------------------------------------------------
// Internal step-detection state.
// ---------------------------------------------------------------------------
// Step-Detection-State (EMA-basierte Baseline + step_count)
static uint16_t baseline_ema_q4      = 0;       // baseline in q4 (= raw value << 4)
static bool     baseline_seeded      = false;
static uint8_t  step_dir             = 0;       // 0=none, 1=up, 2=down
static uint8_t  step_count           = 0;       // consecutive samples in step direction
static uint32_t step_start_us        = 0;       // time of first step-direction sample
static uint32_t last_anchor_us       = 0;

// opt_sensor.cpp owns this; declared extern locally since opt_sensor.h
// does not export it.
extern volatile uint8_t opt_sensor_readings[];

// ---------------------------------------------------------------------------
// Soft-align: nudge the free-run timer toward a target LEFT-trigger time
// derived from a measured real-refresh time. Per-call clamp to
// opt_sync_max_nudge_us microseconds. Never touches eye state.
// ---------------------------------------------------------------------------
static void soft_align_to_real(uint32_t real_refresh_us)
{
  if (opt_sync_max_nudge_us == 0) return;

  uint32_t desired_open_us   = real_refresh_us + (uint32_t)opt_sync_open_offset_us;
  uint32_t desired_left_trig = desired_open_us - (uint32_t)ir_frame_delay;

  uint32_t current_next_us;
  uint8_t  current_next_eye;
  ir_signal_free_run_get_state(&current_next_us, &current_next_eye);

  uint32_t next_left_us = (current_next_eye == EYE_LEFT)
                              ? current_next_us
                              : current_next_us + (uint32_t)target_frametime;

  int32_t err = (int32_t)next_left_us - (int32_t)desired_left_trig;

  int32_t tf = (int32_t)target_frametime;
  while (err >  tf) err -= 2 * tf;
  while (err < -tf) err += 2 * tf;

  // Symmetric correction: compute magnitude from |err|, then re-apply sign.
  int32_t abs_err = err < 0 ? -err : err;
  int32_t mag     = abs_err >> opt_sync_corr_shift;
  int32_t correction = err > 0 ? -mag : mag;

  int32_t max_n = (int32_t)opt_sync_max_nudge_us;
  if (correction >  max_n) correction =  max_n;
  if (correction < -max_n) correction = -max_n;

  if (correction != 0)
  {
    ir_signal_free_run_nudge(correction);
  }
}

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------

void opt_sync_reset(void)
{
  cli();
  baseline_ema_q4       = 0;
  baseline_seeded       = false;
  step_dir              = 0;
  step_count            = 0;
  step_start_us         = 0;
  last_anchor_us        = 0;

  opt_sync_lock_state    = OPT_SYNC_STATE_FREERUN;
  opt_sync_baseline      = 0;
  opt_sync_last_before   = 0;
  opt_sync_last_after    = 0;
  opt_sync_last_delta    = 0;
  opt_sync_last_dip_us   = 0;
  opt_sync_last_real_us  = 0;
  opt_sync_real_count    = 0;
  opt_sync_ignored_count = 0;
  sei();
}

void opt_sync_init(void)
{
  opt_sync_reset();
}

// ---------------------------------------------------------------------------
// Main entry point.
// ---------------------------------------------------------------------------

void opt_sync_update(void)
{
  if (target_frametime == 0)
  {
    return;
  }

  uint8_t ch = (opt_sync_sensor_channel < OPT_SENSOR_CHANNELS)
                   ? opt_sync_sensor_channel : 1;
  uint8_t sample = opt_sensor_readings[ch];

  uint32_t now = micros();

  // Seed baseline on first call
  if (!baseline_seeded)
  {
    baseline_ema_q4 = ((uint16_t)sample) << 4;
    baseline_seeded = true;
    return;
  }

  uint8_t baseline_u8 = (uint8_t)(baseline_ema_q4 >> 4);
  opt_sync_baseline   = baseline_u8;

  int16_t delta = (int16_t)sample - (int16_t)baseline_u8;
  opt_sync_last_delta = delta;
  int16_t abs_delta = delta < 0 ? -delta : delta;

  bool is_step_candidate = (abs_delta >= (int16_t)opt_sync_classify_threshold);

  if (is_step_candidate)
  {
    uint8_t dir = (delta > 0) ? 1 : 2;
    if (step_dir == dir)
    {
      if (step_count < 255) step_count++;
    }
    else
    {
      step_dir       = dir;
      step_count     = 1;
      step_start_us  = now;
    }

    if (step_count >= OPT_SYNC_STEP_CONFIRM_SAMPLES)
    {
      // Confirmed step -- emit anchor (with debounce)
      if ((int32_t)(now - last_anchor_us) >= (int32_t)OPT_SYNC_STEP_DEBOUNCE_US)
      {
        int16_t saved_delta  = delta;
        uint8_t saved_dir    = step_dir;
        uint8_t saved_before = baseline_u8;
        uint8_t saved_after  = sample;
        uint32_t saved_start = step_start_us;

        opt_sync_last_before  = saved_before;
        opt_sync_last_after   = saved_after;
        opt_sync_last_dip_us  = saved_start;
        opt_sync_last_real_us = saved_start;
        last_anchor_us        = now;
        if (opt_sync_real_count < 65535) opt_sync_real_count++;
        opt_sync_lock_state   = OPT_SYNC_STATE_LOCKED;

        uint32_t pre_next_left_us = 0;
        uint8_t  pre_next_eye     = 0;
        ir_signal_free_run_get_state(&pre_next_left_us, &pre_next_eye);
        uint32_t pre_next_LEFT    = (pre_next_eye == EYE_LEFT)
                                        ? pre_next_left_us
                                        : pre_next_left_us + (uint32_t)target_frametime;

        soft_align_to_real(saved_start);

#ifdef OPT_SENSOR_ENABLE_STREAM_READINGS_TO_SERIAL
        if (opt_sensor_enable_stream_readings_to_serial)
        {
          uint32_t post_next_left_us = 0;
          uint8_t  post_next_eye     = 0;
          ir_signal_free_run_get_state(&post_next_left_us, &post_next_eye);
          uint32_t post_next_LEFT    = (post_next_eye == EYE_LEFT)
                                           ? post_next_left_us
                                           : post_next_left_us + (uint32_t)target_frametime;

          Serial.print("+a ");
          Serial.print(now);                      Serial.print(',');
          Serial.print(saved_start);              Serial.print(',');
          Serial.print((unsigned)saved_dir);      Serial.print(',');
          Serial.print((unsigned)saved_before);   Serial.print(',');
          Serial.print((unsigned)saved_after);    Serial.print(',');
          Serial.print((int)saved_delta);         Serial.print(',');
          Serial.print(pre_next_LEFT);            Serial.print(',');
          Serial.println(post_next_LEFT);
        }
#endif
      }
      // Hard-reset baseline to the new level so we stop firing on
      // subsequent samples at the new plateau.
      baseline_ema_q4 = ((uint16_t)sample) << 4;
      step_dir   = 0;
      step_count = 0;
    }
  }
  else
  {
    // Not a step. Reset step tracking and update slow EMA baseline.
    if (step_count) opt_sync_ignored_count++;
    step_dir   = 0;
    step_count = 0;

    uint8_t shift = opt_sync_baseline_decay_div;
    if (shift < 4) shift = 4;
    uint16_t sample_q4 = ((uint16_t)sample) << 4;
    if (sample_q4 > baseline_ema_q4)
      baseline_ema_q4 += (sample_q4 - baseline_ema_q4) >> (shift - 4);
    else
      baseline_ema_q4 -= (baseline_ema_q4 - sample_q4) >> (shift - 4);
  }

  // ---- COASTING transition (diagnostic only) --------------------------
  if (opt_sync_lock_state == OPT_SYNC_STATE_LOCKED && opt_sync_last_real_us != 0)
  {
    uint32_t since_real_us = now - opt_sync_last_real_us;
    uint32_t coast_threshold_us =
        (uint32_t)opt_sync_coast_after_cycles * (uint32_t)target_frametime * 2UL;
    if (since_real_us > coast_threshold_us)
    {
      opt_sync_lock_state = OPT_SYNC_STATE_COASTING;
    }
  }

#ifdef OPT_SENSOR_ENABLE_STREAM_READINGS_TO_SERIAL
  // ---- Continuous +o sample stream (when enabled via command 10,1) ----
  //
  // Format (10-byte payload, same as opt_sensor.cpp's existing format):
  //   left_val  = sample  (= what the algorithm just processed -- KRITISCH:
  //                        NICHT erneut aus opt_sensor_readings[] lesen, da
  //                        ADC-ISR mit ISR_NOBLOCK staendig dazwischen
  //                        schreiben kann)
  //   right_val = baseline_u8  (= aktuelle EMA-Baseline -- als zweite Linie
  //                              im Chart sichtbar, damit man EMA-Tracking
  //                              verifizieren kann)
  //   flags1 bits:
  //     0x08 = sync_state == TRACKING
  //     0x04 = sync_state == IN_DIP
  //     0x20 = sync_state == POST_DIP
  //   flags2 bits:
  //     0x08 = LOCKED
  //     0x01 = COASTING
  //   step_count (byte 5) = sync_state (0/1/2) for redundant clarity
  if (opt_sensor_enable_stream_readings_to_serial)
  {
    // Wichtig: lokales sample verwenden (NICHT opt_sensor_readings re-lesen),
    // weil ADC-ISR mit ISR_NOBLOCK das Array zwischendurch ueberschreiben kann.
    uint8_t left_val  = sample;
    uint8_t right_val = baseline_u8;   // EMA-Baseline als rote Linie

    uint8_t flags1 = 0x80
        | (step_dir == 1 && step_count >= 2 ? 0x20 : 0x00)  // step UP in progress
        | (step_dir == 1                    ? 0x08 : 0x00)   // step_dir = UP this iter
        | (step_dir == 2 && step_count >= 2 ? 0x04 : 0x00)  // step DOWN in progress
        | (step_dir == 2                    ? 0x01 : 0x00); // step_dir = DOWN this iter

    uint8_t flags2 = 0x80
        | (opt_sync_lock_state == OPT_SYNC_STATE_LOCKED   ? 0x08 : 0x00)
        | (opt_sync_lock_state == OPT_SYNC_STATE_COASTING ? 0x01 : 0x00);

    uint8_t buffer[15];
    buffer[0]  = '+';
    buffer[1]  = 'o';
    buffer[2]  = ' ';
    buffer[3]  = flags1;
    buffer[4]  = flags2;
    buffer[5]  = 0x80 | ((uint8_t)step_count & 0x7f);   // step_count for diagnostics
    buffer[6]  = 0x80 | ((right_val >> 2) & 0x3f);
    buffer[7]  = 0x80 | ((left_val  >> 3) & 0x1f) | ((right_val << 5) & 0x60);
    buffer[8]  = 0x80 | ((now >> 28) & 0x0f)        | ((left_val  << 4) & 0x70);
    buffer[9]  = 0x80 | ((now >> 21) & 0x7f);
    buffer[10] = 0x80 | ((now >> 14) & 0x7f);
    buffer[11] = 0x80 | ((now >>  7) & 0x7f);
    buffer[12] = 0x80 | ((now >>  0) & 0x7f);
    buffer[13] = '\r';
    buffer[14] = '\n';
    Serial.write(buffer, 15);
  }
#endif
}
