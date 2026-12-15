/*
 * drum_ui.h - control surface + pattern/voice glue for the drum station
 *
 * Owns the per-channel drum state (voice algorithm, euclidean pattern,
 * level, pitch, filter/decay/other) and the mapping from the SWN's
 * physical controls onto it:
 *   - channel slider      -> that channel's own active-step count (k),
 *                            i.e. pattern density, no selection needed.
 *   - channel button press -> edit-focus selection (persists until
 *                            another channel button is pressed).
 *   - channel button HELD + browse-encoder turn -> that channel's level.
 *   - browse-encoder turn (no channel held) -> rotate the selected
 *                            channel's pattern.
 *   - browse-encoder push+turn -> selected channel's total step count (n).
 *   - Depth/Latitude/Longitude -> filter/decay/other, Transpose -> pitch,
 *     LFO speed -> clock divide/multiply, LFO shape -> cycle the
 *     channel's voice within its own fixed category (see
 *     kDrumVoiceRegistry in drum_voice.h), all always acting on the
 *     selected channel (never global).
 *   - Depth/Latitude/Longitude push+turn -> that same param's own random
 *     offset amount, rerolled bipolar on every hit; OCT push+turn ->
 *     ghost-note amount; OCT turn -> chaos (Grids: shared; Euclid:
 *     per-channel); LFOMODE press -> cycle the selected channel's
 *     CV-jack mode (trigger/density/filter); FINE held -> record that
 *     channel's filter/decay/other performance, released -> loop it
 *     (see read_automation() in drum_ui.c).
 * Channel roles are fixed by category, one per channel (A=Kick,
 * B=Snare, C=Closed HH, D=Open HH, E=Other, F=Other). The closed-hat
 * channel firing always chokes (instantly silences) the open-hat
 * channel, same as a real hi-hat's two sounds sharing one cymbal.
 * Timing is pulse-counted: the clock input is 4ppqn and DRUM_BAR_TICKS
 * (32) pulses make one bar; every pattern position is derived from the
 * pulse count since the last reset (see update_drum_triggers()). The
 * kit-wide pattern mode (drum_pattern_engine) is euclidean
 * (polymetric: one step every 2 pulses, each channel wrapping at its
 * own n, so different n drift apart and meet again at the LCM), Grids
 * (the original's 32-step drum map, one map step per pulse, one loop
 * per bar), or Turing Machine (a loop of n random values on the
 * euclidean step clock: the slider sets how many play, LFO SPEED how
 * often they re-roll -- see the tm_* fields). LFO speed push+turn then
 * multiplies/divides that per channel.
 * The Transpose CV jack is a beat offset for the whole kit: +/-5V shifts
 * which step the clock plays, forward or backward across one bar, in
 * whole-step jumps (see read_beat_offset() in drum_ui.c).
 * The ENV OUT jacks double as gate outputs: driven high for
 * DRUM_GATE_TICKS PWM ticks whenever that channel fires (see
 * update_envout_pwm() in envout_pwm.c), in lockstep with the existing
 * channel-button trigger-flash LED.
 *
 * -----------------------------------------------------------------------------
 */

#pragma once

#include <stdint.h>

#include "globals.h"
#include "drum_voice.h"
#include "euclid_pattern.h"
#include "pattern_grids.h"


/* Clock pulses (4ppqn) per bar, shared by every channel regardless of
 * its own step count -- see the file header comment. */
#define DRUM_BAR_TICKS	32

/* Clock pulses per euclidean step at rate 1.
 * Grids plays one of its 32 map steps per pulse, so its map steps are
 * 32nds against a 16-step euclidean pattern -- the same relationship the
 * original Grids has between its drum map and its euclidean mode. */
#define DRUM_PULSES_PER_STEP	2

typedef struct o_drum_chan {
	const DrumVoiceOps *ops;			// NULL => channel renders silence
	EuclidChannelState	euclid;

	/* Grids-mode pattern density for this channel, 0..255 (Grids'
	 * own scale, compared against the interpolated 0..255 level --
	 * kept as a byte rather than a 0..1 float like the voice params
	 * below so it feeds grids_step_active() untouched). Only read
	 * while drum_pattern_engine == PATTERN_ENGINE_GRIDS and this
	 * channel is Grids-eligible; the euclidean k is left alone. */
	uint8_t				density;

	/* Output gain multiplier applied on top of `level` for whichever
	 * hit is currently sounding (see oscillator.c's mixing stage).
	 * Only Grids-driven hits ever set this away from 1.0 -- a Grids
	 * step whose post-perturbation level exceeds GRIDS_ACCENT_LEVEL is
	 * an accent, so it's mixed at full gain while everything else is
	 * pulled back, giving audible loud/soft variation without needing
	 * per-voice velocity support. Euclidean hits (and CV-triggered
	 * hits on a Grids-eligible channel, which bypass Grids entirely)
	 * always leave it at 1.0. Set at trigger time in OSC_TIM, held
	 * until the next hit overwrites it -- by then the previous hit has
	 * long since decayed to silence, so there's no audible seam. */
	float				accent_gain;

	/* 0..1, from rotm_LATITUDE push+turn (sec_DISPPATT). How many of
	 * the pattern's empty steps get a ghost note -- a classic ghost
	 * note, layered on top of the real pattern rather than softening
	 * it. See ghost_threshold() in drum_ui.c for the curve (1.0 = every
	 * empty step) and DRUM_GHOST_GAIN for the gain it fires at. */
	float				ghost_amount;

	/* One stable random value per step (Euclid: 0..n-1; Grids: 0..31,
	 * this channel's own copy even though the step position itself is
	 * shared); an empty step fires a ghost when its value is under the
	 * current threshold. Only a few are rerolled per lap (see
	 * mutate_ghost_rand()), so the ghost layer reads as a stable
	 * pattern of its own that slowly drifts, while turning ghost_amount
	 * takes effect on the very next step, and turning it up only ever
	 * adds ghosts. */
	uint8_t				ghost_rand[32];

	/* 0..255, from OCT turn while in Euclid mode (same control, scale,
	 * and step size as the shared pattern_chaos it stands in for --
	 * see read_voice_encoders()). Grids-driven channels keep reading
	 * the one shared pattern_chaos instead; per-channel chaos is only
	 * meaningful for Euclid, where each channel already has its own
	 * independent pattern. */
	uint8_t				chaos_amount;

	/* 0..1, from rotm_TRANSPOSE push+turn (sec_OSC_SPREAD). Applied to
	 * every pattern-triggered hit (both engines; not CV-triggered
	 * hits, which already have real-world timing): a bit of random
	 * gain jitter always, plus a small random *delay* before the hit
	 * actually fires (never early -- there's no way to trigger before
	 * "on the grid"). See schedule_pattern_hit() in drum_ui.c. */
	float				humanize;

	/* Counts down in OSC_TIM ticks to a humanize-delayed fire(); 0 =
	 * nothing pending. Only meaningful while humanize > 0. */
	uint8_t				fire_delay;

	float				level;			// 0..1, from this channel's slider
	float				pitch;			// semitones, from rotm_TRANSPOSE
	float				filter;			// 0..1, rotm_DEPTH
	float				decay;			// 0..1, rotm_LATITUDE
	float				other;			// 0..1, rotm_LONGITUDE

	/* 0..1, from each of DEPTH/LATITUDE/LONGITUDE's own push+turn
	 * (sec_DISPERSION/sec_DISPPATT/sec_WTSEL_SPREAD respectively, all
	 * dead in the old wavetable UI). How much random bipolar offset
	 * (-amount..+amount) gets added to that param's own base value
	 * every time this channel fires. Not rerolled every hit -- see
	 * apply_random_offsets() in drum_ui.c: the offset below carries over
	 * from hit to hit, only rerolled with a probability that scales with
	 * the amount itself. */
	float				filter_random;
	float				decay_random;
	float				other_random;

	/* The offset currently in force for this hit, rerolled by
	 * apply_random_offsets() each time the channel fires and held
	 * (clamped to the current *_random range) on the hits where the
	 * reroll doesn't trigger. Zeroed whenever its *_random is 0 so a
	 * stale offset can't linger after the randomisation is dialled out. */
	float				filter_offset;
	float				decay_offset;
	float				other_offset;

	/* Per-channel clock divide/multiply, from rotm_LFOSPEED acting on
	 * the selected channel only (not global). clock_divmult_id indexes
	 * the same LFO_DIVMULTS[] ratio table as the rest of the module
	 * (see calc_divmult_amount()); clock_rate is that ratio, applied
	 * to the pulse count in update_drum_triggers(). */
	float				clock_divmult_id;
	float				clock_rate;

	/* Set by the pattern/CV logic in OSC_TIM, consumed (and cleared) by
	 * the audio ISR just before rendering, so a hit always lands on a
	 * block boundary rather than mid-render. */
	volatile uint8_t	trigger_pending;

	/* Same producer/consumer split as trigger_pending: set from
	 * OSC_TIM (fire()) when the closed-hat channel fires, consumed by
	 * the audio ISR to silence this (the open-hat) channel instantly --
	 * a classic hi-hat choke group. Never touch `state` directly from
	 * OSC_TIM: only the audio ISR reads/writes a voice's state buffer,
	 * so silencing it has to go through this same flag handoff. */
	volatile uint8_t	choke_pending;

	/* Which target this channel's own CV jack (A_VOCT+c) is currently
	 * routed to -- DRUM_CV_TARGET_TRIGGER (0, the default) for today's
	 * original "rising edge fires a hit, bypassing the pattern"
	 * behavior, otherwise 1+a DrumParamId (see that enum) and the jack
	 * instead drives that parameter directly while patched (an absolute
	 * substitute, not an offset added on top -- see drum_param_set01()
	 * in drum_ui.c), leaving the manual control free to resume exactly
	 * where it sits the moment the cable comes out. Routed by holding
	 * this channel's button and turning the control for whichever
	 * parameter should be the target -- see assign_cv_target_if_held()
	 * in drum_ui.c. This same target is also what automation below
	 * records/plays. */
	uint8_t				cv_mode;

	/* Which DrumParamId automation records/plays for this channel --
	 * independent of cv_mode above (a channel can have its CV jack
	 * modulating one parameter and automation looping a completely
	 * different one). Defaults to DRUM_PARAM_FILTER (0), same as a
	 * fresh memset(). Routed the same hold-and-touch way as cv_mode,
	 * but with FINE also held -- see assign_automation_target_if_held()
	 * in drum_ui.c -- to disambiguate from routing cv_mode (channel
	 * held, FINE not held) without needing a second physical gesture. */
	uint8_t				automation_target;

	/* Automation transport for automation_target above, driven by
	 * holding FINE (see read_automation() in drum_ui.c): OFF while
	 * under manual control, RECORD while FINE is held (sampling the
	 * live value into the lane below once per bar_tick), PLAY once FINE
	 * is released (looping the last recording, linearly interpolated
	 * between its DRUM_BAR_TICKS points, normalized 0..1 -- see
	 * drum_param_get01()/drum_param_set01()). Manually touching the
	 * target parameter while PLAY-ing cancels back to OFF -- see
	 * cancel_automation_if_target(). Not saved with presets/autosave in
	 * v1; lost on power-cycle, same as any other live performance loop. */
	uint8_t				automation_state;
	float				automation_lane[DRUM_BAR_TICKS];

	/* Performance mode only (VOCTSW -- see drum_ui_performance_mode()):
	 * this channel's mute. A plain channel-button press toggles it
	 * immediately; FINE+press instead queues the toggle for the next
	 * bar boundary, applied in update_drum_triggers(). Not saved with
	 * presets/autosave -- always starts unmuted on boot, same as
	 * automation above. */
	uint8_t				muted;

	/* Turing Machine mode (PATTERN_ENGINE_TURING) -- a loop of n random
	 * values, one per step, in the same pattern-space indexing as the
	 * euclidean step edits (so rotation shifts the loop against the
	 * bar, and shrinking n hides steps rather than losing them). A step
	 * plays when its value is below the threshold set by tm_density
	 * (from the slider: 255 = every step, 0 = none), and is re-rolled
	 * as the playhead leaves it with a probability set by tm_change
	 * (LFO SPEED turn, the knob position: 0 = locked loop, 1 = every
	 * step new every pass, cubed in between -- see tm_reroll_prob()).
	 * The values are also blended toward a per-role metric structure
	 * by tm_freedom (below) -- see drum_tm_effective(). Seeded
	 * from the channel's euclidean pattern the first time it enters the
	 * mode (tm_seeded), then kept -- see drum_ui_tm_seed_unseeded(). */
	uint8_t				tm_value[EUCLID_MAX_STEPS];
	uint8_t				tm_density;
	float				tm_change;
	uint8_t				tm_seeded;

	/* 0..1, OCT push+turn in Turing mode: how far the loop's values are
	 * blended from the channel's role structure (0) toward pure random
	 * (1) -- see drum_tm_effective(). Its own field rather than reusing
	 * chaos_amount, so it can default to 0.5 without euclidean mode
	 * inheriting 50% chaos. */
	float				tm_freedom;

	/* The current voice's opaque state: this channel's own fixed buffer,
	 * drum_chan_state_bytes() long. Set once by init_drum_ui(). */
	void				*state;
} o_drum_chan;

/* Every per-channel value a manual control can reach -- the full set
 * both CV routing (o_drum_chan.cv_mode) and automation
 * (o_drum_chan.automation_state/automation_lane) can target. See
 * drum_param_get01()/drum_param_set01() in drum_ui.c, which are the
 * only two places that need to know how each of these maps to and
 * from the channel's own native fields. */
typedef enum DrumParamId {
	DRUM_PARAM_FILTER,
	DRUM_PARAM_FILTER_RANDOM,
	DRUM_PARAM_DECAY,
	DRUM_PARAM_DECAY_RANDOM,
	DRUM_PARAM_OTHER,
	DRUM_PARAM_OTHER_RANDOM,
	DRUM_PARAM_PITCH,
	DRUM_PARAM_HUMANIZE,
	DRUM_PARAM_GHOST,
	DRUM_PARAM_CHAOS,
	DRUM_PARAM_SPEED,
	DRUM_PARAM_DENSITY,
	DRUM_PARAM_ROTATION,
	DRUM_PARAM_STEPS,
	DRUM_PARAM_CHANGE,		/* Turing mode's re-roll probability, tm_change */
	NUM_DRUM_PARAMS,
} DrumParamId;

/* o_drum_chan.cv_mode: 0 means the jack overrides this channel's
 * trigger (today's original, and still default, behavior); any other
 * value is 1+a DrumParamId, meaning the jack instead drives that
 * parameter -- see drum_param_set01() in drum_ui.c. */
#define DRUM_CV_TARGET_TRIGGER	0
#define NUM_CV_MODES			(1 + NUM_DRUM_PARAMS)

enum DrumAutomationState {
	AUTOMATION_OFF,
	AUTOMATION_RECORD,
	AUTOMATION_PLAY,
};

extern o_drum_chan	drum_chan[NUM_CHANNELS];
extern uint8_t		drum_selected_chan;

/* Pressing the button of the already-selected channel (rather than
 * switching to a different one) toggles this instead of changing
 * selection. While set, the knob params in read_voice_encoders()
 * (filter/decay/other/pitch/clock-rate/humanize) apply their delta to
 * every channel at once instead of just drum_selected_chan -- pattern
 * shape (rotation/n/k), voice selection, and CV/preset controls stay
 * per-channel regardless. Selecting a different channel always clears
 * it. */
extern uint8_t		drum_global_edit_mode;

/* Which pattern algorithm drives the kit, cycled kit-wide by
 * butm_LFOVCA_BUTTON: polymetric euclidean (the default) -> Grids ->
 * Turing Machine -- see the file header comment and o_drum_chan's tm_*
 * fields. Turing runs on the same step clock as euclidean. Grids only has kick/snare/hihat data, so it
 * can only drive channels 0..3 (see drum_chan_grids_part()); the two
 * Other channels stay euclidean while in Grids mode. Values are stored
 * in presets as-is: 0 was the since-removed "squeeze" mode, which
 * loads as euclidean. */
enum DrumPatternEngine {
	PATTERN_ENGINE_GRIDS     = 1,
	PATTERN_ENGINE_EUCLIDEAN = 2,
	PATTERN_ENGINE_TURING    = 3,
};

extern enum DrumPatternEngine	drum_pattern_engine;

/* Seeds the Turing loop of every channel that doesn't have one yet from
 * its current euclidean pattern, so entering Turing mode first plays
 * exactly what was already playing. Channels already seeded keep their
 * loop. Main loop only. */
void drum_ui_tm_seed_unseeded(void);

/* Turing mode: 0..256 threshold a step's value must be under to play. */
uint16_t drum_tm_threshold(const o_drum_chan *d);

/* Turing mode: the value playback step `step` is actually compared
 * against drum_tm_threshold() -- its random value placed within the
 * channel's role structure, blended back toward pure random by the
 * channel's tm_freedom. */
float drum_tm_effective(const o_drum_chan *d, int step);

/* Whether playback step `step` of channel c plays in euclidean/Turing
 * mode, manual step edits included. */
uint8_t drum_chan_step_plays(uint8_t c, int step);

/* Call after changing patterns wholesale from outside the UI (preset
 * load): realigns every channel to its new position without firing the
 * steps in between. */
void drum_ui_request_pattern_realign(void);

/* One shared 32-step position for the whole kit (Grids has no
 * per-channel step count), plus its shared X/Y map position, all
 * 0..255. */
extern GridsState	grids_state;
extern uint8_t		grids_x;
extern uint8_t		grids_y;

/* The X/Y position Grids actually plays: grids_x/y plus the sphere CV
 * inputs (see update_grids_xy_cv() in drum_ui.c). grids_x/y stay the
 * manual (saved) setting. */
extern volatile uint8_t	grids_x_eff;
extern volatile uint8_t	grids_y_eff;

/* Shared perturbation amount, 0..255, for Grids only -- edited via a
 * plain turn of the OCT encoder (rotm_OCT/pec_OCT -- otherwise fully
 * dead) while in Grids mode, threaded straight into
 * grids_step_active()'s own chaos parameter. The same OCT turn edits
 * each channel's own o_drum_chan.chaos_amount instead while in Euclid
 * mode, since each Euclid channel already has its own independent
 * pattern -- see update_drum_triggers() in drum_ui.c. */
extern uint8_t		pattern_chaos;

/* Shared clock divide/multiply for Grids' one stepper -- see the
 * comment on its definition in drum_ui.c. Same LFO_DIVMULTS[] scale as
 * the per-channel euclidean clock_divmult_id/clock_rate. */
extern float		grids_clock_divmult_id;
extern float		grids_clock_rate;

/* Grids part (0=kick, 1=snare, 2=hihat) driving channel `c`, or -1 if
 * that channel has no Grids data and always stays euclidean. Both hat
 * channels share the one hihat part; their densities stay independent. */
int8_t	drum_chan_grids_part(uint8_t c);

/* Non-zero for a short while after channel `c` fires; decremented by the
 * LED update so the channel button/inring LED flashes on each hit. */
extern volatile uint8_t drum_trig_flash[NUM_CHANNELS];

/* Non-zero for a short while after channel `c` fires; decremented by
 * update_envout_pwm() (PWM_OUTS_TIM, 7.2 kHz) to drive that channel's
 * ENV OUT jack high as a gate pulse. Same trigger event as
 * drum_trig_flash, different clock domain/consumer.
 *
 * lfos.out_lpf[] (which calculate_lfo_leds() reads for the panel's
 * "LFO out" LEDs) mirrors this same gate, but that LED redraw only
 * runs at 60 Hz (16.7 ms) -- an asynchronous ~2.8 ms pulse against a
 * 16.7 ms sampler is a coin flip to ever get seen at all, which is why
 * those LEDs were barely lighting up. 240 ticks is ~2x one LED period,
 * long enough that the sampler can't miss it regardless of phase,
 * while still reading as a short gate at the physical ENV OUT jack. */
#define DRUM_GATE_TICKS	240		/* ~33.3 ms at 7.2 kHz */
extern volatile uint8_t drum_gate_ticks[NUM_CHANNELS];

/* How long the outer-ring param bar (Depth/Latitude/Longitude) stays up
 * after the last encoder tick, in ms -- see start_ongoing_display_drum_param()
 * in led_cont.c. */
#define DRUM_PARAM_DISPLAY_TIMER_LIMIT	700

void init_drum_ui(void);

/* Size of channel c's voice state buffer: the largest state_size it can hold. */
size_t drum_chan_state_bytes(uint8_t c);

/* Gives channel c a voice with fresh state and the channel's current
 * filter/decay/other. Safe against the audio ISR, which hears a silent
 * channel until the new state is ready. NULL silences the channel, and so
 * does a voice too big for its buffer. Main loop only. */
void drum_ui_bind_voice(uint8_t c, const DrumVoiceOps *ops);

/* Main-loop poll: sliders, channel buttons, parameter/pattern encoders. */
void read_drum_ui(void);

/* Call after loading a preset: suspends every channel's slider (k or
 * Grids density) until the user physically moves it back to
 * (approximately) match the just-loaded value, so it can't instantly
 * overwrite what was just loaded. See read_channel_sliders() in
 * drum_ui.c for why this is needed at all. */
void drum_ui_request_slider_pickup(void);

/* True while channel c's slider LED should read as "not showing the
 * real value" (see drum_ui_request_slider_pickup()) -- led_cont.c
 * pulses it instead of the usual behaviour while this holds. */
uint8_t drum_ui_slider_pickup_pending(uint8_t chan);

/* True while the panel's VCA/1V-oct switch (VOCTSW) is in its
 * performance-mode position: sliders become channel volume and buttons
 * become mutes (see read_performance_controls() in drum_ui.c) instead
 * of density/select, and everything else -- knob edits, voice
 * browsing, the pattern-engine toggle, CV mode, automation -- is
 * unreachable until the switch flips back. Whichever pattern was
 * already programmed in edit mode keeps playing underneath the whole
 * time; this is a live mixing overlay, not a pause. Read live off the
 * switch, not stored state, same as the FINE_BUTTON checks elsewhere. */
uint8_t drum_ui_performance_mode(void);

/* True while channel c has a FINE+press mute toggle queued for the
 * next bar boundary (performance mode only) -- led_cont.c blinks the
 * channel button between its current and pending state while this
 * holds, so a cued change reads differently from one that already
 * landed. */
uint8_t drum_ui_mute_pending(uint8_t chan);

/* True for DRUM_RESET_LED_MS after each reset input edge -- drives the
 * LED next to the reset (LFO CV) jack. */
uint8_t drum_ui_reset_led(void);

/* Playback step (0..n-1 of the selected channel) the browse-encoder
 * step-edit cursor is on -- see read_pattern_encoder() in drum_ui.c. */
uint8_t drum_ui_step_edit_cursor(void);

/* Channel currently held down (button_pressed() != RELEASED), or -1 if
 * none -- see assign_cv_target_if_held() in drum_ui.c. Used by
 * display_drum_cv_mode() (led_cont.c), which shows whichever channel's
 * CV mode a hold just routed rather than drum_selected_chan. */
int8_t drum_ui_held_chan(void);

/* The pattern clock's latest committed pulse, for anything that needs
 * to line up with the grid outside OSC_TIM (beat repeat, in the audio
 * ISR). `pulse` counts from the last reset (0 = downbeat), as every
 * pattern does; `pulse_cycles` is that pulse's edge time (DWT->CYCCNT)
 * and `period_cycles` the current pulse length (0 = unknown). `valid`
 * is 0 until the first pulse. Safe to call from any context that can
 * preempt OSC_TIM: a read that interrupts an update returns the
 * previous complete snapshot instead. */
typedef struct {
	uint32_t	pulse;
	uint32_t	pulse_cycles;
	uint32_t	period_cycles;
	uint8_t		valid;
} DrumClockSnapshot;

void drum_clock_snapshot(DrumClockSnapshot *out);

/* OSC_TIM: advances every channel's pattern on each master-clock step and
 * arms triggers (or takes them from a plugged CV jack instead). */
void update_drum_triggers(void);

/* Audio ISR, once per block before the per-channel renders: applies
 * pending chokes and triggers on every channel. */
void drum_render_begin_block(void);
/* Audio ISR: renders `n` samples of `chan` into `out` (already filtered
 * and enveloped, unscaled by level). */
void drum_render_channel(uint8_t chan, float *out, int n);
/* Stereo path, for voices whose ops->render_stereo is non-NULL. */
void drum_render_channel_stereo(uint8_t chan, float *outL, float *outR, int n);
