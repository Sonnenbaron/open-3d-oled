/*
 * Open3DOLED is licensed under CC BY-NC-SA 4.0. To view a copy of this license, visit http://creativecommons.org/licenses/by-nc-sa/4.0/
 *
 * opt_sync.h
 * ------------------------------------------------------------------------
 * IR_DRIVE_MODE_FREE_RUNNING_SYNC (mode 7):
 *
 * Same IR signal pattern as IR_DRIVE_MODE_FREE_RUNNING (mode 6) -- the
 * existing alternating LEFT/RIGHT trigger pipeline -- with the addition
 * that the photodiode is used to lock the timer anchor to real
 * (content-changing) panel refreshes.
 *
 *
 * TIMING MODEL (LG G5, 60 Hz content, 120 Hz panel refresh, 165 Hz scanout)
 *
 * Per 16.67 ms content cycle the panel performs TWO writes:
 *
 *   t = 0       real refresh (frame N -> N)      content can change
 *   t = 8.33    fake refresh (frame N rewritten) content does not change
 *   t = 16.67   real refresh (frame N+1)         content can change again
 *
 * Each refresh is a ~6.6 ms rolling scanout followed by ~10 ms HOLD.
 * On the photodiode this looks like a brief dip (when the scanout
 * passes the diode's row) followed by a stable plateau.
 *
 *
 * REAL vs FAKE CLASSIFICATION
 *
 * For each detected dip we compare the mean photodiode level shortly
 * BEFORE the dip with the mean shortly AFTER the dip:
 *
 *   delta = mean_after - mean_before
 *
 *   |delta| > opt_sync_classify_threshold  -> REAL refresh
 *   |delta| <= threshold                   -> FAKE refresh (or static-
 *                                              content real; harmless)
 *
 * Once a REAL refresh is identified, all further real refreshes are
 * predicted to be 16.67 ms later (= 2 * target_frametime). Dips landing
 * inside the capture window around the predicted REAL slot drive small
 * phase corrections. Dips at the FAKE slot are ignored.
 *
 * For static content the brightness delta is ~0 for both refresh types;
 * the algorithm degrades gracefully to "any dip = anchor". Visually this
 * is fine because both holds show the same image.
 *
 *
 * ANCHORING THE FREE-RUN TIMER
 *
 * When a REAL refresh is confirmed at time t_real, we want the LEFT
 * trigger to fire opt_sync_open_offset_us - ir_frame_delay later, so
 * that the actual OPEN_LEFT token (which is emitted ir_frame_delay
 * after the trigger) lands at t_real + opt_sync_open_offset_us -- i.e.
 * roughly mid-hold.
 *
 * Default opt_sync_open_offset_us = 11600 us (= 6.6 ms scanout duration
 * + 5 ms = mid-hold for a top-of-panel photodiode position). Tune lower
 * if the photodiode is mid-panel or bottom (less scanout to wait for).
 *
 *
 * STATE MACHINE
 *
 *   INIT       no dip seen yet
 *   ACQUIRING  one or more dips seen, not yet classified as REAL
 *   LOCKED     a REAL refresh has been confirmed; applying soft phase corrections
 *   COASTING   no in-phase dip for opt_sync_coast_after_cycles cycles
 *              -> free-running on the timer alone, like mode 6
 *
 * Static-content fallback inside ACQUIRING: if N dips arrive at periodic
 * 8.33 ms spacing without producing any |delta| > classify_threshold,
 * we arbitrarily anchor on the next dip and call it REAL. The user can
 * shift by 8.33 ms via opt_sync_open_offset_us if the chosen slot is the
 * wrong one for that content.
 * ------------------------------------------------------------------------
 */

#ifndef _OPT_SYNC_H_
#define _OPT_SYNC_H_

#include <stdint.h>

// Lock states (diagnostic, read-only externally)
#define OPT_SYNC_STATE_INIT       0
#define OPT_SYNC_STATE_ACQUIRING  1
#define OPT_SYNC_STATE_LOCKED     2
#define OPT_SYNC_STATE_COASTING   3

// Detection / classification tunables ---------------------------------------
extern volatile uint8_t  opt_sync_dip_threshold;        // sample drop below baseline counted as a dip
extern volatile uint8_t  opt_sync_classify_threshold;   // |delta_before_after| > this => REAL refresh
extern volatile uint8_t  opt_sync_baseline_decay_div;   // baseline EMA shift (higher = slower decay)
extern volatile uint16_t opt_sync_dip_dwell_us;         // hard timeout for a dip; ignore further dips inside this
extern volatile uint16_t opt_sync_post_dip_wait_us;     // wait this long after dip end before sampling "after"
extern volatile uint8_t  opt_sync_sensor_channel;       // 0 = right photodiode, 1 = left

// Phase locking tunables ---------------------------------------------------
extern volatile uint16_t opt_sync_open_offset_us;       // dip_start -> OPEN_token target time
extern volatile uint16_t opt_sync_capture_window_us;    // +/- around predicted REAL slot still counted as in-phase
extern volatile uint16_t opt_sync_dead_zone_us;         // |err| < this => apply NO correction (timer stays untouched)
extern volatile uint8_t  opt_sync_corr_shift;           // err >> corr_shift = phase correction per accepted REAL
extern volatile uint16_t opt_sync_coast_after_cycles;   // cycles without in-phase REAL before going COASTING
extern volatile uint8_t  opt_sync_static_fallback_dips; // dips in ACQUIRING without a Delta before arbitrary lock

// Diagnostic state (read-only externally) -----------------------------------
extern volatile uint8_t  opt_sync_lock_state;
extern volatile uint8_t  opt_sync_baseline;
extern volatile uint8_t  opt_sync_last_before;
extern volatile uint8_t  opt_sync_last_after;
extern volatile int16_t  opt_sync_last_delta;
extern volatile uint32_t opt_sync_last_dip_us;
extern volatile uint32_t opt_sync_last_real_us;
extern volatile uint16_t opt_sync_real_count;
extern volatile uint16_t opt_sync_fake_count;
extern volatile uint16_t opt_sync_spurious_count;

void opt_sync_init(void);
void opt_sync_reset(void);
void opt_sync_update(void);

#endif /* _OPT_SYNC_H_ */
