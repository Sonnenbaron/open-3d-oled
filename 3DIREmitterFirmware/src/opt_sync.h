/*
 * Open3DOLED is licensed under CC BY-NC-SA 4.0. To view a copy of this license, visit http://creativecommons.org/licenses/by-nc-sa/4.0/
 *
 * opt_sync.h
 * ------------------------------------------------------------------------
 * IR_DRIVE_MODE_FREE_RUNNING_SYNC (mode 7):
 *
 * Same IR signal pattern as IR_DRIVE_MODE_FREE_RUNNING (mode 6) -- the
 * existing alternating LEFT/RIGHT trigger pipeline -- with the addition
 * that the photodiode is used to gently lock the timer anchor to real
 * (content-changing) panel refreshes whenever such a refresh can be
 * confidently identified.
 *
 *
 * DESIGN
 *
 *   - The emitter starts emitting IR pulses immediately on entry into
 *     mode 7, at strict 60 Hz strobe rate (target_frametime = 8333 us
 *     for 60 Hz strobing). No observation phase, no waiting -- if the
 *     TV is still off / dark, the brille just runs in a free phase
 *     until a confident anchor appears.
 *
 *   - Every detected dip is classified by comparing the EMA baseline
 *     just before the dip with the EMA baseline shortly after the dip
 *     end. If |delta| exceeds opt_sync_classify_threshold, the dip is
 *     treated as a HIGH-CONFIDENCE real frame refresh: only those
 *     drive phase corrections. Dips below the threshold (fake refreshes,
 *     static content, noise) are observed for diagnostics and ignored
 *     for timing.
 *
 *   - Each confident real refresh nudges the free-run timer toward the
 *     desired LEFT-trigger phase. The nudge is hard-capped at
 *     opt_sync_max_nudge_us (default 30 us = 0.18 % of one 16.67 ms
 *     strobe cycle = perceptually invisible). The LEFT/RIGHT alternation
 *     and the strict target_frametime interval are NEVER otherwise
 *     touched, so the 60 Hz rhythm is preserved bit-for-bit through
 *     any classification event.
 *
 *   - If no confident detection arrives for opt_sync_coast_after_cycles
 *     cycles, the lock state is reported as COASTING (diagnostic only).
 *     The behaviour is identical to LOCKED-with-no-detection: timer
 *     keeps free-running, no nudges, drift accumulates against the
 *     panel until the next confident real refresh arrives.
 *
 *
 * TUNABLES
 *
 *   opt_sync_open_offset_us       Desired phase of OPEN_LEFT relative to
 *                                 the detected real-refresh dip start.
 *                                 Default 11600 us (~mid-hold on a 165 Hz
 *                                 scanout display with 60 Hz content).
 *
 *   opt_sync_max_nudge_us         Hard upper bound for a single nudge.
 *                                 Default 30 us. Increase for faster
 *                                 convergence at the cost of more visible
 *                                 interval variation. Anything <= 30 us
 *                                 is below human flicker perception.
 *
 *   opt_sync_corr_shift           Per-detection correction strength:
 *                                 nudge = -err >> shift. Default 5
 *                                 (= err/32). Higher = smaller corrections
 *                                 per dip, smoother but slower.
 *
 *   opt_sync_classify_threshold   |delta_before_after| > this triggers
 *                                 the high-confidence path. Default 4
 *                                 ADC units. Higher = stricter, fewer
 *                                 false positives.
 *
 *   opt_sync_dip_threshold        Sample drop below baseline that
 *                                 counts as the start of a dip. Default
 *                                 3 ADC units.
 *
 *   opt_sync_coast_after_cycles   Cycles without a confident real
 *                                 refresh before the lock state is
 *                                 reported as COASTING. Default 120
 *                                 (~2 s at 60 Hz). Diagnostic only;
 *                                 algorithm behaviour does not change.
 * ------------------------------------------------------------------------
 */

#ifndef _OPT_SYNC_H_
#define _OPT_SYNC_H_

#include <stdint.h>

// Lock state (read-only externally, diagnostic)
#define OPT_SYNC_STATE_FREERUN   0   // emitting, no confident anchor yet
#define OPT_SYNC_STATE_LOCKED    1   // emitting with active drift correction
#define OPT_SYNC_STATE_COASTING  2   // emitting, anchor lost for a while

// Detection tunables ---------------------------------------------------
extern volatile uint8_t  opt_sync_dip_threshold;        // ADC drop below baseline counted as a dip
extern volatile uint8_t  opt_sync_classify_threshold;   // |delta_before_after| > this => HIGH-CONFIDENCE real
extern volatile uint8_t  opt_sync_baseline_decay_div;   // baseline EMA shift (>=4)
extern volatile uint16_t opt_sync_dip_dwell_us;         // hard timeout per dip
extern volatile uint16_t opt_sync_post_dip_wait_us;     // settle time after dip end before sampling "after"
extern volatile uint8_t  opt_sync_sensor_channel;       // 0 = right photodiode, 1 = left

// Phase-tracking tunables ---------------------------------------------
extern volatile uint16_t opt_sync_open_offset_us;       // dip -> OPEN target time
extern volatile uint8_t  opt_sync_corr_shift;           // err >> corr_shift per accepted REAL
extern volatile uint16_t opt_sync_max_nudge_us;         // hard clamp on a single nudge
extern volatile uint16_t opt_sync_coast_after_cycles;   // cycles without confident real -> COASTING (diagnostic)

// Diagnostic state (read-only externally) -----------------------------
extern volatile uint8_t  opt_sync_lock_state;
extern volatile uint8_t  opt_sync_baseline;
extern volatile uint8_t  opt_sync_last_before;
extern volatile uint8_t  opt_sync_last_after;
extern volatile int16_t  opt_sync_last_delta;
extern volatile uint32_t opt_sync_last_dip_us;
extern volatile uint32_t opt_sync_last_real_us;
extern volatile uint16_t opt_sync_real_count;
extern volatile uint16_t opt_sync_ignored_count;        // dips without a confident delta

void opt_sync_init(void);
void opt_sync_reset(void);
void opt_sync_update(void);

#endif /* _OPT_SYNC_H_ */
