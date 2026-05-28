/*
 * Open3DOLED is licensed under CC BY-NC-SA 4.0. To view a copy of this license, visit http://creativecommons.org/licenses/by-nc-sa/4.0/
 *
 * opt_sync.cpp -- photodiode-locked sync for IR_DRIVE_MODE_FREE_RUNNING_SYNC.
 * See opt_sync.h for the full timing model and design.
 */

#include <Arduino.h>

#include "settings.h"
#include "ir_signal.h"
#include "opt_sensor.h"
#include "opt_sync.h"

// ---------------------------------------------------------------------------
// Tunable parameters
// (defaults assume LG G5 / 60 Hz content / 165 Hz scanout / 120 Hz panel /
//  photodiode roughly mid-screen, 8-bit ADC readings)
// ---------------------------------------------------------------------------
volatile uint8_t  opt_sync_dip_threshold        = 3;     // sample < baseline - this counts as a dip
volatile uint8_t  opt_sync_classify_threshold   = 2;     // |delta| > this => REAL refresh
volatile uint8_t  opt_sync_baseline_decay_div   = 6;     // baseline EMA shift: 6 => alpha = 1/4 effective; tc ~4 samples
volatile uint16_t opt_sync_dip_dwell_us         = 7000;  // hard timeout for a dip (covers worst-case 6.6 ms scanout)
volatile uint16_t opt_sync_post_dip_wait_us     = 2000;  // wait this long after dip end before reading "after"
volatile uint8_t  opt_sync_sensor_channel       = 1;     // 1 = left photodiode (ADC6); 0 = right (ADC7)

volatile uint16_t opt_sync_open_offset_us       = 11600; // dip_start -> OPEN target: 6.6 ms scanout + 5 ms = mid-hold
volatile uint16_t opt_sync_capture_window_us    = 2000;  // +/- around predicted REAL slot
volatile uint16_t opt_sync_dead_zone_us         = 400;   // |err| < this => no correction; timer continues untouched
volatile uint8_t  opt_sync_corr_shift           = 3;     // 1/8 phase correction per accepted REAL refresh
volatile uint16_t opt_sync_coast_after_cycles   = 60;    // ~1 second at 60 Hz without REAL -> COASTING
volatile uint8_t  opt_sync_static_fallback_dips = 6;     // dips without |delta| in ACQUIRING before arbitrary lock

// ---------------------------------------------------------------------------
// Diagnostic state (exposed via header)
// ---------------------------------------------------------------------------
volatile uint8_t  opt_sync_lock_state    = OPT_SYNC_STATE_INIT;
volatile uint8_t  opt_sync_baseline      = 0;
volatile uint8_t  opt_sync_last_before   = 0;
volatile uint8_t  opt_sync_last_after    = 0;
volatile int16_t  opt_sync_last_delta    = 0;
volatile uint32_t opt_sync_last_dip_us   = 0;
volatile uint32_t opt_sync_last_real_us  = 0;
volatile uint16_t opt_sync_real_count    = 0;
volatile uint16_t opt_sync_fake_count    = 0;
volatile uint16_t opt_sync_spurious_count = 0;

// ---------------------------------------------------------------------------
// Internal state
// ---------------------------------------------------------------------------
// Dip detection lifecycle:
//   IDLE       waiting for sample < baseline - dip_threshold
//   IN_DIP     dip is ongoing; track minimum sample, wait for recovery
//   POST_DIP   dip ended; wait post_dip_wait_us, then sample "after" and classify
typedef enum {
  DIP_IDLE     = 0,
  DIP_IN_DIP   = 1,
  DIP_POST_DIP = 2,
} dip_phase_t;

static dip_phase_t dip_phase            = DIP_IDLE;
static uint32_t    dip_start_us         = 0;
static uint32_t    dip_end_us           = 0;
static uint8_t     dip_baseline_before  = 0;   // baseline snapshot at dip start
static uint16_t    baseline_ema_q4      = 0;   // baseline EMA in 4-bit fixed point (>>4 = uint8 baseline)
static bool        baseline_seeded      = false;

// Static-content fallback counter
static uint8_t  acq_dips_without_delta  = 0;

// Tracking for periodicity-based confirmation in LOCKED state
static uint32_t expected_real_slot_us   = 0;   // when the next REAL refresh is predicted
static uint16_t cycles_since_real       = 0;

// opt_sensor.cpp owns this; we just read it. (Not exposed in opt_sensor.h, so
// we re-declare the extern here.)
extern volatile uint8_t opt_sensor_readings[];

// Forward decl
static inline int32_t abs_i32(int32_t x) { return x < 0 ? -x : x; }

// Reset everything to a clean state.
void opt_sync_reset(void)
{
  cli();
  dip_phase             = DIP_IDLE;
  dip_start_us          = 0;
  dip_end_us            = 0;
  dip_baseline_before   = 0;
  baseline_ema_q4       = 0;
  baseline_seeded       = false;
  acq_dips_without_delta = 0;
  expected_real_slot_us  = 0;
  cycles_since_real     = 0;

  opt_sync_lock_state    = OPT_SYNC_STATE_INIT;
  opt_sync_baseline      = 0;
  opt_sync_last_before   = 0;
  opt_sync_last_after    = 0;
  opt_sync_last_delta    = 0;
  opt_sync_last_dip_us   = 0;
  opt_sync_last_real_us  = 0;
  opt_sync_real_count    = 0;
  opt_sync_fake_count    = 0;
  opt_sync_spurious_count = 0;
  sei();
}

void opt_sync_init(void)
{
  opt_sync_reset();
}

// HARD lock the alternating-trigger anchor so that the upcoming LEFT trigger
// produces an OPEN_LEFT token at (real_refresh_us + opt_sync_open_offset_us).
// Disrupts the LEFT/RIGHT alternation; use ONLY for initial acquire and
// re-acquire after COASTING, NEVER for ongoing drift correction.
static void apply_real_refresh_anchor(uint32_t real_refresh_us)
{
  uint32_t open_time = real_refresh_us + (uint32_t)opt_sync_open_offset_us;
  uint32_t trigger_time = open_time - (uint32_t)ir_frame_delay;
  ir_signal_free_run_set_anchor(trigger_time, EYE_LEFT);
}

void opt_sync_update(void)
{
  if (target_frametime == 0)
  {
    // No cycle configured yet. Nothing to anchor.
    return;
  }

  // The CONTENT cycle is always 2 * target_frametime in this mode because
  // target_frametime is the eye-switch interval (matching FREE_RUNNING).
  // 8333 us -> 16667 us content cycle. The REAL refresh slot recurs at
  // that period.
  uint32_t content_cycle_us = (uint32_t)target_frametime << 1;

  // ---- 1. Read current sample from opt_sensor's ADC buffer --------------
  uint8_t ch = (opt_sync_sensor_channel < OPT_SENSOR_CHANNELS)
                   ? opt_sync_sensor_channel : 1;
  uint8_t sample = opt_sensor_readings[ch];

  uint32_t now = micros();

  // ---- 2. Maintain a slow-decay baseline (EMA) --------------------------
  // baseline_ema_q4 holds the baseline in Q4 fixed point (i.e. value * 16).
  // We only feed samples that are "high" (i.e. not currently inside a dip)
  // into the EMA. The EMA decay constant is controlled by baseline_decay_div.
  if (!baseline_seeded)
  {
    baseline_ema_q4 = ((uint16_t)sample) << 4;
    baseline_seeded = true;
  }
  else
  {
    uint8_t baseline_now = (uint8_t)(baseline_ema_q4 >> 4);
    // Only update the baseline when the sample is plausibly above a dip --
    // otherwise dips would drag the baseline down. Threshold = baseline - half
    // of the dip threshold so we still track slow brightness changes.
    bool sample_is_high =
        (baseline_now < (opt_sync_dip_threshold >> 1)) ||
        (sample >= (uint8_t)(baseline_now - (opt_sync_dip_threshold >> 1)));
    if (sample_is_high)
    {
      // Standard EMA: ema += (sample - (ema >> Q)) where Q = baseline_decay_div
      // To keep the math in uint16 we operate on the Q4-scaled value.
      uint16_t sample_q4 = ((uint16_t)sample) << 4;
      // Bring decay shift into Q4 domain.
      uint8_t shift = opt_sync_baseline_decay_div;
      if (shift < 4) shift = 4;
      // delta = sample_q4 - baseline_ema_q4, then baseline_ema_q4 += delta >> (shift - 4)
      if (sample_q4 > baseline_ema_q4)
      {
        baseline_ema_q4 += (sample_q4 - baseline_ema_q4) >> (shift - 4);
      }
      else
      {
        baseline_ema_q4 -= (baseline_ema_q4 - sample_q4) >> (shift - 4);
      }
    }
  }
  opt_sync_baseline = (uint8_t)(baseline_ema_q4 >> 4);

  // ---- 3. Dip-detection state machine ----------------------------------
  switch (dip_phase)
  {
    case DIP_IDLE:
    {
      // Look for a fresh dip edge.
      if (opt_sync_baseline > opt_sync_dip_threshold &&
          sample < (uint8_t)(opt_sync_baseline - opt_sync_dip_threshold))
      {
        // Dip edge detected.
        dip_start_us         = now;
        dip_baseline_before  = opt_sync_baseline;
        opt_sync_last_before = opt_sync_baseline;
        opt_sync_last_dip_us = now;
        dip_phase            = DIP_IN_DIP;
      }
      break;
    }

    case DIP_IN_DIP:
    {
      // Wait for the sample to recover above (baseline - half-threshold), or
      // hard-timeout if it doesn't.
      bool recovered =
          opt_sync_baseline > (opt_sync_dip_threshold >> 1) &&
          sample >= (uint8_t)(opt_sync_baseline - (opt_sync_dip_threshold >> 1));
      bool timed_out = (int32_t)(now - (dip_start_us + opt_sync_dip_dwell_us)) >= 0;

      if (recovered || timed_out)
      {
        dip_end_us = now;
        dip_phase  = DIP_POST_DIP;
      }
      break;
    }

    case DIP_POST_DIP:
    {
      // Wait post_dip_wait_us after the dip end before sampling "after"
      // brightness, to let the panel settle into its HOLD plateau.
      if ((int32_t)(now - (dip_end_us + opt_sync_post_dip_wait_us)) < 0)
      {
        break; // keep waiting
      }

      // Sample "after" brightness, compute delta, classify.
      uint8_t after = opt_sync_baseline; // current EMA, post-recovery
      opt_sync_last_after = after;
      int16_t delta = (int16_t)after - (int16_t)dip_baseline_before;
      opt_sync_last_delta = delta;

      // Compute dip phase relative to the predicted REAL slot.
      int32_t phase_err = 0;
      bool have_lock = (opt_sync_lock_state == OPT_SYNC_STATE_LOCKED) ||
                       (opt_sync_lock_state == OPT_SYNC_STATE_COASTING);
      if (have_lock && content_cycle_us > 0)
      {
        // Number of content cycles since last predicted REAL.
        int32_t since = (int32_t)(dip_start_us - expected_real_slot_us);
        // Normalize "since" modulo content_cycle to (-cycle/2, +cycle/2].
        int32_t cyc = (int32_t)content_cycle_us;
        int32_t half = cyc >> 1;
        // First, modulo
        since %= cyc;
        if (since < 0) since += cyc;
        // Wrap to half-range
        if (since >  half) since -= cyc;
        phase_err = since; // 0 = exactly at expected REAL slot
      }

      // Classification logic:
      //   |delta| > classify_threshold => looks like REAL
      //   else if static-content fallback says so, treat as REAL anyway
      bool looks_real = false;
      int16_t adelta = (delta < 0) ? -delta : delta;
      if (adelta > (int16_t)opt_sync_classify_threshold)
      {
        looks_real = true;
      }

      switch (opt_sync_lock_state)
      {
        case OPT_SYNC_STATE_INIT:
        {
          // First-ever dip. Move into ACQUIRING. We don't lock yet
          // because we have no "before" reference to compare against.
          opt_sync_lock_state    = OPT_SYNC_STATE_ACQUIRING;
          acq_dips_without_delta = looks_real ? 0 : 1;
          if (looks_real)
          {
            // Even a single dip with a strong delta is enough to lock.
            opt_sync_last_real_us = dip_start_us;
            expected_real_slot_us = dip_start_us + content_cycle_us;
            apply_real_refresh_anchor(dip_start_us);
            opt_sync_lock_state   = OPT_SYNC_STATE_LOCKED;
            opt_sync_real_count++;
            cycles_since_real = 0;
          }
          break;
        }

        case OPT_SYNC_STATE_ACQUIRING:
        {
          if (looks_real)
          {
            // Confirmed REAL refresh -- lock.
            opt_sync_last_real_us  = dip_start_us;
            expected_real_slot_us  = dip_start_us + content_cycle_us;
            apply_real_refresh_anchor(dip_start_us);
            opt_sync_lock_state    = OPT_SYNC_STATE_LOCKED;
            opt_sync_real_count++;
            acq_dips_without_delta = 0;
            cycles_since_real      = 0;
          }
          else
          {
            // No clear delta. Static-content fallback: after N dips
            // without a delta, just pick this dip as the anchor and
            // call it REAL. The user can shift by half a cycle via
            // opt_sync_open_offset_us if the chosen slot is the wrong one.
            if (acq_dips_without_delta < 255) acq_dips_without_delta++;
            if (acq_dips_without_delta >= opt_sync_static_fallback_dips)
            {
              opt_sync_last_real_us  = dip_start_us;
              expected_real_slot_us  = dip_start_us + content_cycle_us;
              apply_real_refresh_anchor(dip_start_us);
              opt_sync_lock_state    = OPT_SYNC_STATE_LOCKED;
              opt_sync_real_count++;
              acq_dips_without_delta = 0;
              cycles_since_real      = 0;
            }
            else
            {
              opt_sync_fake_count++;
            }
          }
          break;
        }

        case OPT_SYNC_STATE_LOCKED:
        {
          // Periodicity check: is this dip near the REAL slot, the FAKE
          // slot, or somewhere else entirely?
          int32_t cyc  = (int32_t)content_cycle_us;
          int32_t half = cyc >> 1;
          int32_t err_real = phase_err;
          int32_t err_fake = phase_err - half;
          if (err_fake >  half) err_fake -= cyc;
          if (err_fake < -half) err_fake += cyc;

          int32_t aerr_real = abs_i32(err_real);
          int32_t aerr_fake = abs_i32(err_fake);
          int32_t win = (int32_t)opt_sync_capture_window_us;

          bool in_real_slot = (aerr_real <= win);
          bool in_fake_slot = (aerr_fake <= win);

          if (in_real_slot && (looks_real || !in_fake_slot))
          {
            // In the expected REAL slot. Advance the prediction baseline
            // strictly by one CONTENT cycle on the emitter clock -- DO NOT
            // re-base on the measurement, otherwise err would always just
            // be one cycle's worth of drift (~1-2 us @ 50-100 ppm) and the
            // dead zone would never be crossed: our triggers would keep
            // running pure emitter-clock and drift unboundedly from the
            // panel. By keeping expected_real_slot_us on a pure emitter
            // schedule, err accumulates as expected and crosses the dead
            // zone whenever drift is enough to matter visually.
            opt_sync_last_real_us = dip_start_us;
            expected_real_slot_us += content_cycle_us;
            opt_sync_real_count++;
            cycles_since_real      = 0;

            // Dead zone: only nudge if drift has accumulated enough to be
            // worth correcting. Inside the dead zone the timer is left
            // completely alone so the LEFT/RIGHT alternation produces an
            // absolutely regular strobe.
            if (aerr_real > (int32_t)opt_sync_dead_zone_us)
            {
              // err_real > 0 => dip arrived LATER than predicted, our
              //                 triggers are running early relative to
              //                 the panel -> nudge them forward (later).
              // err_real < 0 => triggers running late -> nudge them earlier.
              int32_t correction = err_real >> opt_sync_corr_shift;
              ir_signal_free_run_nudge(correction);
              // Also pull the prediction by the same amount, so next
              // cycle's measured err starts from near zero again rather
              // than immediately re-tripping the dead zone.
              expected_real_slot_us = (uint32_t)((int32_t)expected_real_slot_us + correction);
            }
          }
          else if (in_fake_slot && !looks_real)
          {
            // In the expected FAKE slot, and no content delta -- confirms
            // the fake. No timing change.
            opt_sync_fake_count++;
          }
          else
          {
            // Out of phase entirely. Could be noise, IR interference,
            // garbage, or a missed cycle. Ignore for timing purposes.
            opt_sync_spurious_count++;
          }
          break;
        }

        case OPT_SYNC_STATE_COASTING:
        {
          // We lost lock for a while. On the first in-phase REAL dip we
          // see, hard-re-anchor (we accept the one-time alternation
          // disruption as the price of regaining sync), then go back to
          // LOCKED.
          int32_t cyc  = (int32_t)content_cycle_us;
          int32_t half = cyc >> 1;
          int32_t err_real = phase_err;
          int32_t err_fake = phase_err - half;
          if (err_fake >  half) err_fake -= cyc;
          if (err_fake < -half) err_fake += cyc;

          int32_t aerr_real = abs_i32(err_real);
          int32_t aerr_fake = abs_i32(err_fake);
          int32_t win = (int32_t)opt_sync_capture_window_us;

          bool in_real_slot = (aerr_real <= win);
          bool in_fake_slot = (aerr_fake <= win);

          if (looks_real || (in_real_slot && !in_fake_slot))
          {
            // Re-acquire on this dip.
            opt_sync_last_real_us  = dip_start_us;
            expected_real_slot_us  = dip_start_us + content_cycle_us;
            apply_real_refresh_anchor(dip_start_us);
            opt_sync_real_count++;
            cycles_since_real      = 0;
            opt_sync_lock_state    = OPT_SYNC_STATE_LOCKED;
          }
          else
          {
            opt_sync_spurious_count++;
          }
          break;
        }
      }

      dip_phase = DIP_IDLE;
      break;
    }
  }

  // ---- 4. COASTING transition ------------------------------------------
  // Bump cycles_since_real whenever the predicted REAL slot has passed
  // without us seeing a confirmed REAL dip in or near it. We use the
  // predicted slot for this rather than wall time so we don't slip
  // during long sub-loops.
  if (opt_sync_lock_state == OPT_SYNC_STATE_LOCKED)
  {
    if ((int32_t)(now - expected_real_slot_us) > (int32_t)content_cycle_us)
    {
      // We're already more than one full cycle past the expected slot
      // without confirming -- advance the expectation and count a miss.
      while ((int32_t)(now - expected_real_slot_us) > (int32_t)content_cycle_us)
      {
        expected_real_slot_us += content_cycle_us;
        if (cycles_since_real < 65535) cycles_since_real++;
      }
      if (cycles_since_real >= opt_sync_coast_after_cycles)
      {
        opt_sync_lock_state = OPT_SYNC_STATE_COASTING;
      }
    }
  }
}
