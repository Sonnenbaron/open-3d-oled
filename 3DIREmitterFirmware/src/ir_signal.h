/*
 * Open3DOLED is licensed under CC BY-NC-SA 4.0. To view a copy of this license, visit http://creativecommons.org/licenses/by-nc-sa/4.0/
 */

#ifndef _IR_SIGNAL_H_
#define _IR_SIGNAL_H_

#define EYE_RIGHT 0
#define EYE_LEFT 1
#define SIGNAL_SEND_QUEUE_SIZE 4
#define MAX_SIGNALS_TO_GENERATE_WITHOUT_TRIGGER 160 // this must be larger than OPT_FRAMETIME_COUNT_PERIOD

typedef enum
{
  SIGNAL_NONE,
  SIGNAL_OPEN_RIGHT,
  SIGNAL_CLOSE_RIGHT,
  SIGNAL_OPEN_LEFT,
  SIGNAL_CLOSE_LEFT,
  SIGNAL_OPEN_RIGHT_FAST_SWAP,
  SIGNAL_OPEN_LEFT_FAST_SWAP,
  SIGNAL_MODE_RIGHT_AND_LEFT,
  SIGNAL_MODE_RIGHT_ONLY,
  SIGNAL_MODE_LEFT_ONLY,
  SIGNAL_OPEN_RIGHT_CLOSE_LEFT,
  SIGNAL_OPEN_LEFT_CLOSE_RIGHT,
} ir_signal_type;

extern volatile uint8_t ir_drive_mode;
extern volatile uint8_t ir_glasses_selected;
extern volatile uint16_t ir_frame_duration;
extern volatile uint16_t ir_frame_delay;
extern volatile uint16_t ir_signal_spacing;
extern volatile uint8_t ir_average_timing_mode;
extern volatile uint8_t ir_flip_eyes;
extern volatile bool ir_led_token_active;
extern volatile bool ir_led_token_active_flag; // this is set by ir_signal.cpp but if used must be cleared by whoever is checking ir_led_token_active, this is used to ensure we don't miss a potential active interval and process a missdetected a transition caused by an ir signal interference.
extern volatile bool ir_led_pulse_active_flag; // this is et by ir_signal.cpp but if used must be cleared by whoever is checking it, it is used to ensure anyone monitoring for an active pulse doesn't miss that it happened.
extern uint16_t target_frametime;

void ir_signal_init(void);
void ir_signal_send(ir_signal_type signal);
void ir_signal_send_request(ir_signal_type signal);
void ir_signal_send_finished(void);
void ir_signal_schedule_send_request(ir_signal_type signal, uint16_t delay);
void ir_signal_process_trigger(uint8_t left_eye);
void ir_signal_reset_average_timing(void);
void ir_signal_free_run_reset(void);
void ir_signal_free_run_update(void);
// Used by opt_sync (mode 7) to lock the free-run timer anchor to a real
// panel refresh detected on the photodiode. Sets the next trigger time
// (in micros() domain) and which eye should be triggered next.
// next_eye must be EYE_LEFT or EYE_RIGHT.
// HARD set -- use only for initial lock / re-acquire, NOT for ongoing
// drift correction, because forcing next_eye disrupts the alternation.
void ir_signal_free_run_set_anchor(uint32_t next_time_us, uint8_t next_eye);

// Soft nudge: shift ir_free_run_next_time by delta_us without touching the
// eye state or active flag. Use this for ongoing drift correction so the
// LEFT/RIGHT alternation stays intact.
void ir_signal_free_run_nudge(int32_t delta_us);

// Read-only access for opt_sync: returns the currently-scheduled next
// trigger time (in micros() domain) and which eye it will fire (EYE_LEFT
// or EYE_RIGHT). Reads are atomic.
void ir_signal_free_run_get_state(uint32_t *next_time_us, uint8_t *next_eye);

#endif /* _IR_SIGNAL_H_ */
