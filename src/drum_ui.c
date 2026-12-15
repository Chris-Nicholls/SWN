/*
 * drum_ui.c - control surface + pattern/voice glue for the drum station
 *
 * -----------------------------------------------------------------------------
 */

#include <math.h>
#include <string.h>

#include "drum_ui.h"
#include "analog_conditioning.h"
#include "hardware_controls.h"
#include "UI_conditioning.h"
#include "params_lfo.h"
#include "params_lfo_period.h"
#include "math_util.h"
#include "led_cont.h"
#include "drum_repeat.h"
#include "params_lfo_clk.h"
#include <stm32f7xx.h>

extern o_analog	analog[NUM_ANALOG_ELEMENTS];

static uint8_t tm_generated(const o_drum_chan *d, int step);
static void tm_build_structure(void);

o_drum_chan	drum_chan[NUM_CHANNELS];
uint8_t		drum_selected_chan = 0;
uint8_t		drum_global_edit_mode = 0;

enum DrumPatternEngine	drum_pattern_engine = PATTERN_ENGINE_EUCLIDEAN;

GridsState	grids_state;
uint8_t		grids_x       = 128;
uint8_t		grids_y       = 128;

/* grids_x/y plus the sphere CV inputs -- see update_grids_xy_cv(). */
volatile uint8_t	grids_x_eff = 128;
volatile uint8_t	grids_y_eff = 128;
uint8_t		pattern_chaos = 0;	/* off by default: the map/pattern alone is already musical */

/* Clock divide/multiply for Grids' one shared stepper -- unlike the
 * euclidean per-channel clock_rate, this is a single value shared by
 * every Grids-driven channel, same as x/y/chaos, since they all read
 * one grids_state.step position rather than having their own. */
float		grids_clock_divmult_id = LFO_UNITY_DIVMULT_ID;
float		grids_clock_rate       = 1.0f;

/* Counts down in LED-update ticks; non-zero means "this channel just hit"
 * and its button LED is flashed. Written from OSC_TIM, read/decremented
 * by led_cont.c. */
volatile uint8_t drum_trig_flash[NUM_CHANNELS];

/* Counts down in PWM_OUTS_TIM ticks; non-zero drives that channel's
 * ENV OUT jack high as a gate pulse. Written from OSC_TIM, read/
 * decremented by update_envout_pwm(). */
volatile uint8_t drum_gate_ticks[NUM_CHANNELS];

/* Channel currently held down (button_pressed() != RELEASED), or -1 if
 * none. While held, turning the DEPTH or LFOSPEED encoder routes that
 * channel's CV jack to the corresponding modulation target instead of
 * (only) editing the knob -- see assign_cv_target_if_held(). */
static int8_t drum_held_chan = -1;

/* display_drum_cv_mode() needs this: assign_cv_target_if_held() routes
 * the HELD channel's CV mode, which can differ from drum_selected_chan
 * (you can hold one channel while turning a knob that's still editing
 * whichever channel is selected -- see apply_to_selected_or_all()). */
int8_t drum_ui_held_chan(void) { return drum_held_chan; }

/* Set by assign_cv_target_if_held() the moment a hold actually routes a
 * CV target, cleared at the start of each new hold -- read_channel_buttons()
 * checks this on release to suppress the channel-select/global-edit-toggle
 * action for a hold that was really a CV-routing gesture, not a tap. */
static uint8_t held_chan_cv_assigned = 0;

/* Holding a channel for this long *without* touching a knob (see
 * held_chan_cv_assigned above) clears that channel's CV mode back to
 * DRUM_CV_TARGET_TRIGGER -- the only way back now that routing a target is a
 * plain "set", not a toggle (see assign_cv_target_if_held()). Tracked
 * in ms (HAL_GetTick(), same clock read_automation() already uses)
 * rather than a tick count, since read_drum_ui() runs off the variable-
 * period main loop, not a fixed timer. */
#define DRUM_CV_CLEAR_HOLD_MS	4000u
static uint32_t held_chan_press_start_ms = 0;
static uint8_t  held_chan_cv_cleared = 0;

/* A FINE+press mute toggle queued in performance mode, one per channel.
 * Set here (main loop, read_performance_controls()), consumed and
 * cleared in update_drum_triggers() (OSC_TIM) at the next bar boundary
 * -- same producer/consumer split as pattern_realign_pending below,
 * since bar_start is only computed on the OSC_TIM side. */
static volatile uint8_t mute_toggle_pending[NUM_CHANNELS];

uint8_t drum_ui_mute_pending(uint8_t chan)
{
	return (chan < NUM_CHANNELS) ? mute_toggle_pending[chan] : 0;
}

uint8_t drum_ui_performance_mode(void)
{
	return switch_pressed(VOCTSW) != RELEASED;
}

/* Each channel has a fixed role (category), but it's no longer a 1:1
 * cast onto DrumVoiceCategory: channels E and F both map to
 * DRUM_CAT_OTHER (crash voices moved into DRUM_CAT_OPEN_HAT instead --
 * they read as more hat-like than a distinct instrument, so there's no
 * dedicated crash category any more), hence an explicit table rather
 * than `(DrumVoiceCategory)c`. rotm_LFOSHAPE cycles a channel through
 * only its own category's registry entries (see read_voice_encoders()),
 * so a channel is always "a kick" (etc.) no matter how far you turn it. */
static const DrumVoiceCategory kChannelCategory[NUM_CHANNELS] = {
	DRUM_CAT_KICK,
	DRUM_CAT_SNARE,
	DRUM_CAT_CLOSED_HAT,
	DRUM_CAT_OPEN_HAT,
	DRUM_CAT_OTHER,
	DRUM_CAT_OTHER,
};

/* Factory-default voice pick within each channel's category. */
static const DrumVoiceOps *const kMvpKit[NUM_CHANNELS] = {
	&drum_voice_plaits_kick,		/* DRUM_CAT_KICK */
	&drum_voice_plaits_snare,		/* DRUM_CAT_SNARE */
	&drum_voice_plaits_hihat,		/* DRUM_CAT_CLOSED_HAT */
	&drum_voice_plaits_hihat,		/* DRUM_CAT_OPEN_HAT -- same generator as closed, see the registry's own comment on this pairing */
	/* Was mpump_rimshot -- mpump is hidden from selection FOR NOW (see
	 * voice_engine_hidden()), so defaulting to one here would boot a
	 * voice the button can't cycle back to once moved away from. Always
	 * fm_ring regardless of DRUM_VOICE_DISABLE_MPUMP_CHIP_ROLLER now:
	 * that knob only controls whether mpump/chip/roller compile in at
	 * all, and fm_ring exists in every build either way. */
	&drum_voice_fm_ring,			/* DRUM_CAT_OTHER (channel E) */
	&drum_voice_phisem_shaker,		/* DRUM_CAT_OTHER (channel F) */
};

/* Factory-default decay, per channel -- every other default is uniform
 * (see init_drum_ui() below) but a closed hat reading as "closed" and
 * an open hat reading as "open" is mostly about decay length, so this
 * one gets its own per-channel table rather than one shared constant. */
static const float kDefaultDecay[NUM_CHANNELS] = {
	0.5f,	/* Kick */
	0.5f,	/* Snare */
	0.15f,	/* Closed HH -- short/tight by default */
	0.5f,	/* Open HH -- unchanged */
	0.5f,	/* Other (E) */
	0.0f,	/* Other (F) -- shaker's own default channel; its shortest length is now the default, see drum_voice_phisem_shaker.c */
};

/* Factory-default filter, per channel -- uniform 1.0 (fully open) for
 * every voice using the shared lowpass-only drum_shared_filter, except
 * where the channel's default voice gives 0.5 (not 1.0) a specific
 * meaning of its own:
 *   - channel F (the shaker's own default channel): its set_filter
 *     morphs lowpass -> neutral -> highpass around a center of 0.5, so
 *     1.0 there would default to a full highpass rather than neutral.
 *     See drum_voice_phisem_shaker.c.
 *   - channel E (fm_ring's own default channel): its set_filter sweeps
 *     a plain lowpass, but NOT linearly -- 0.5 is the exact cutoff the
 *     patch was auditioned and verified against (8730Hz), with 1.0
 *     reaching a full octave brighter (18kHz) than what was actually
 *     tuned. Booting at 1.0 here silently shipped a voice that sounded
 *     different from the one that was checked. See fm_set_filter() in
 *     drum_voice_fm_ring.c. */
static const float kDefaultFilter[NUM_CHANNELS] = {
	1.0f,	/* Kick */
	1.0f,	/* Snare */
	1.0f,	/* Closed HH */
	1.0f,	/* Open HH */
	0.5f,	/* Other (E) -- fm_ring, its own auditioned cutoff */
	0.5f,	/* Other (F) -- shaker, neutral */
};

/* Channel -> Grids part, a plain table rather than a per-voice lookup:
 * Grids authors only three parts, and both hi-hat channels read the
 * one hihat part (their densities stay independent, so open/closed
 * still thin out separately). Channels E and F (both DRUM_CAT_OTHER)
 * have no Grids data. */
static const int8_t kChanGridsPart[NUM_CHANNELS] = {
	0,	/* Kick  -> Grids kick */
	1,	/* Snare -> Grids snare */
	2,	/* Closed HH -> Grids hihat */
	2,	/* Open HH   -> Grids hihat, shared */
	-1,	/* Other (E) -> always euclidean */
	-1,	/* Other (F) -> always euclidean */
};

int8_t drum_chan_grids_part(uint8_t c)
{
	return (c < NUM_CHANNELS) ? kChanGridsPart[c] : -1;
}

/* True when this channel's pattern is currently coming from Grids. */
static uint8_t chan_is_grids_driven(uint8_t c)
{
	return (drum_pattern_engine == PATTERN_ENGINE_GRIDS) && (drum_chan_grids_part(c) >= 0);
}

#define DRUM_CV_TRIG_THRESHOLD	0.2f	/* of the V/oct input's ~0..10.4V range, i.e. ~2V */

/* Trigger height -> velocity for CV-triggered hits: a trigger just over
 * the threshold plays at DRUM_CV_VEL_MIN_GAIN, rising linearly to full
 * gain at DRUM_CV_VEL_FULL (~5V) and above -- so ordinary 5V (or 10V)
 * triggers play at full level exactly as before, and only deliberately
 * lower triggers come out softer. */
#define DRUM_CV_VEL_FULL		0.48f	/* ~5V */
#define DRUM_CV_VEL_MIN_GAIN	0.25f
#define DRUM_ACCENT_GAIN		1.0f	/* accented hit (Grids level > GRIDS_ACCENT_LEVEL, or Euclid's own downbeat): full loudness */
#define DRUM_UNACCENT_GAIN		0.6f	/* everything else real: pulled back rather than boosted, so accents can't newly clip */
#define DRUM_GHOST_GAIN			0.12f	/* extra hit ghost_amount inserts on an otherwise-silent step -- quieter than any real hit */
#define DRUM_DENSITY_DETENTS	32u		/* slider -> Grids density resolution, see read_channel_sliders() */
#define DRUM_TM_DENSITY_DETENTS	64u		/* slider -> Turing play threshold resolution */
#define DRUM_GRIDS_XY_STEP		6		/* encoder clicks are coarse: ~42 turns spans the whole map */
#define DRUM_CHAOS_STEP			6		/* same coarseness as DRUM_GRIDS_XY_STEP, one shared 0..255 range */
#define DRUM_PARAM_STEP			0.02f
#define DRUM_PITCH_STEP			1.0f	/* one semitone per encoder click */
/* LED update runs at 60 Hz, so 4 ticks is a ~66 ms visible blip. */
#define DRUM_FLASH_TICKS		4

/* The read/write pair every DrumParamId funnels through, normalized to
 * 0..1 regardless of the target's own native range/type -- what lets
 * CV routing (read_cv_param_mod()) and automation (read_automation())
 * share one implementation instead of each needing its own per-
 * parameter special-casing. Chaos/density/speed each branch on
 * chan_is_grids_driven(c) the same way their own manual controls
 * already do (see read_voice_encoders()), so routing one of these on a
 * Grids-driven channel reaches whichever storage (shared or
 * per-channel) that channel's own knob would have reached too.
 * Rotation/steps always address this channel's own euclid state
 * regardless of engine -- harmless (if inaudible) to route on a
 * Grids-driven channel, same as turning their own knobs already is. */
static float drum_param_get01(uint8_t c, DrumParamId id)
{
	const o_drum_chan *d = &drum_chan[c];

	switch (id) {
		case DRUM_PARAM_FILTER:        return d->filter;
		case DRUM_PARAM_FILTER_RANDOM: return d->filter_random;
		case DRUM_PARAM_DECAY:         return d->decay;
		case DRUM_PARAM_DECAY_RANDOM:  return d->decay_random;
		case DRUM_PARAM_OTHER:         return d->other;
		case DRUM_PARAM_OTHER_RANDOM:  return d->other_random;
		case DRUM_PARAM_PITCH:         return (d->pitch + 24.0f) / 48.0f;
		case DRUM_PARAM_HUMANIZE:      return d->humanize;
		case DRUM_PARAM_GHOST:         return d->ghost_amount;
		case DRUM_PARAM_CHAOS:
			if (drum_pattern_engine == PATTERN_ENGINE_TURING)
				return d->tm_freedom;
			return (float)(chan_is_grids_driven(c) ? pattern_chaos : d->chaos_amount) / 255.0f;
		case DRUM_PARAM_SPEED: {
			float divmult_id = chan_is_grids_driven(c) ? grids_clock_divmult_id : d->clock_divmult_id;
			return (divmult_id - LFO_MIN_DIVMULT_ID) / (LFO_MAX_DIVMULT_ID - LFO_MIN_DIVMULT_ID);
		}
		case DRUM_PARAM_DENSITY:
			if (chan_is_grids_driven(c))
				return (float)d->density / 255.0f;
			if (drum_pattern_engine == PATTERN_ENGINE_TURING)
				return (float)d->tm_density / 255.0f;
			return (d->euclid.n > 0) ? (float)d->euclid.k / (float)d->euclid.n : 0.0f;
		case DRUM_PARAM_ROTATION:
			return (d->euclid.n > 0) ? (float)d->euclid.rotation / (float)d->euclid.n : 0.0f;
		case DRUM_PARAM_STEPS:
			return (float)(d->euclid.n - 1) / (float)(EUCLID_MAX_STEPS - 1);
		case DRUM_PARAM_CHANGE:
			return d->tm_change;
		default:
			return 0.0f;
	}
}

/* Sets the target directly from a 0..1 value -- an absolute
 * substitute, not a modulation added on top of the manual value, same
 * as CV_MODE_DENSITY's original (pre-generalization) behavior: while a
 * routed jack is patched, it fully owns this parameter every tick (see
 * read_cv_param_mod()), and the manual control for it does nothing
 * until the cable comes out. Chosen over an additive scheme because
 * most of these parameters (density, rotation, chaos, speed, steps...)
 * have no separate "live" value distinct from their own stored field
 * the way filter/decay/other's voice-coefficient push does -- writing
 * a modulated result back into that same field would either drift the
 * manual value permanently or need a second shadow copy of every
 * parameter, so one consistent rule (CV wins outright while patched)
 * beats a per-parameter special case. */
static void drum_param_set01(uint8_t c, DrumParamId id, float v01)
{
	o_drum_chan *d = &drum_chan[c];
	v01 = _CLAMP_F(v01, 0.0f, 1.0f);

	switch (id) {
		case DRUM_PARAM_FILTER:
			d->filter = v01;
			if (d->ops) d->ops->set_filter(d->state, d->filter);
			break;
		case DRUM_PARAM_FILTER_RANDOM:
			d->filter_random = v01;
			break;
		case DRUM_PARAM_DECAY:
			d->decay = v01;
			if (d->ops) d->ops->set_decay(d->state, d->decay);
			break;
		case DRUM_PARAM_DECAY_RANDOM:
			d->decay_random = v01;
			break;
		case DRUM_PARAM_OTHER:
			d->other = v01;
			if (d->ops) d->ops->set_other(d->state, d->other);
			break;
		case DRUM_PARAM_OTHER_RANDOM:
			d->other_random = v01;
			break;
		case DRUM_PARAM_PITCH:
			d->pitch = -24.0f + v01 * 48.0f;
			break;
		case DRUM_PARAM_HUMANIZE:
			d->humanize = v01;
			break;
		case DRUM_PARAM_GHOST:
			d->ghost_amount = v01;
			break;
		case DRUM_PARAM_CHAOS:
			if (drum_pattern_engine == PATTERN_ENGINE_TURING)
				d->tm_freedom = v01;
			else if (chan_is_grids_driven(c))
				pattern_chaos = (uint8_t)(v01 * 255.0f);
			else
				d->chaos_amount = (uint8_t)(v01 * 255.0f);
			break;
		case DRUM_PARAM_SPEED: {
			float divmult_id = LFO_MIN_DIVMULT_ID + v01 * (LFO_MAX_DIVMULT_ID - LFO_MIN_DIVMULT_ID);
			if (chan_is_grids_driven(c)) {
				grids_clock_divmult_id = divmult_id;
				grids_clock_rate = calc_divmult_amount(divmult_id);
			} else {
				d->clock_divmult_id = divmult_id;
				d->clock_rate = calc_divmult_amount(divmult_id);
			}
			break;
		}
		case DRUM_PARAM_DENSITY:
			if (chan_is_grids_driven(c)) {
				d->density = (uint8_t)(v01 * 255.0f);
			} else if (drum_pattern_engine == PATTERN_ENGINE_TURING) {
				d->tm_density = (uint8_t)(v01 * 255.0f);
			} else {
				__disable_irq();
				euclid_set_k(&d->euclid, (int)(v01 * (float)d->euclid.n + 0.5f));
				__enable_irq();
			}
			break;
		case DRUM_PARAM_ROTATION:
			__disable_irq();
			euclid_set_rotation(&d->euclid, (int)(v01 * (float)d->euclid.n));
			__enable_irq();
			break;
		case DRUM_PARAM_STEPS:
			__disable_irq();
			euclid_set_n(&d->euclid, 1 + (int)(v01 * (float)(EUCLID_MAX_STEPS - 1) + 0.5f));
			__enable_irq();
			break;
		case DRUM_PARAM_CHANGE:
			d->tm_change = v01;
			break;
		default:
			break;
	}
}

/* Steps `current` forward/back by `step` positions within just the
 * registry entries tagged `cat`, wrapping within that subset (not the
 * whole registry) -- this is what keeps a channel's voice cycling
 * "in-category" regardless of how far LFO shape gets turned. If
 * `current` isn't itself in `cat` (e.g. a channel loaded from a preset
 * saved before categories existed), treats it as if positioned just
 * before the first match. Registry is small (tens of entries) and this
 * only runs on an encoder tick, so a linear scan is fine. */
/* A registry row this channel can actually be given. The state_size test
 * is the important half: every bind site refuses a voice whose state
 * doesn't fit (it would otherwise run off the end of o_drum_chan.state
 * and corrupt the next channel), but refusing it HERE is what keeps the
 * cycle moving. Filtering only at the bind site left d->ops unchanged on
 * a refusal, so the next press re-derived the same oversized voice from
 * the same current one and was refused again -- an absorbing barrier
 * that made the button appear dead and put every voice after it out of
 * reach. An oversized voice now simply isn't in the rotation. */
/* mpump/chip/roller hidden from voice selection FOR NOW -- decluttering
 * the LFOMODE cycle while the newer families (deluge/plaits/capture/fm
 * ring) are what's actually being worked on. Deliberately a selection-
 * time filter, not a registry deletion: the rows stay put (so nothing
 * about their preset index shifts -- see the registry's own
 * append-only contract in drum_voice.h) and a kit saved with one of
 * these voices still loads and plays correctly; you just can't dial
 * into one fresh via the button while this is in effect. Delete
 * voice_engine_hidden() (and its use below) to bring them back. */
static uint8_t voice_engine_hidden(DrumVoiceEngine engine)
{
	return engine == DRUM_ENGINE_MPUMP
	    || engine == DRUM_ENGINE_CHIP
	    || engine == DRUM_ENGINE_ROLLER;
}

static uint8_t voice_is_selectable(const DrumVoiceEntry *e, uint8_t chan)
{
	return e->ops
	    && e->category == kChannelCategory[chan]
	    && e->ops->state_size <= drum_chan_state_bytes(chan)
	    && !voice_engine_hidden(e->engine);
}

static const DrumVoiceOps *cycle_voice_in_category(uint8_t chan, const DrumVoiceOps *current, int step)
{
	int count = 0;
	int cur_pos = -1;

	for (uint8_t i = 0; i < kNumDrumVoices; i++) {
		if (!voice_is_selectable(&kDrumVoiceRegistry[i], chan))
			continue;
		if (kDrumVoiceRegistry[i].ops == current)
			cur_pos = count;
		count++;
	}
	if (count == 0)
		return NULL;

	int target_pos = ((cur_pos < 0 ? 0 : cur_pos) + step) % count;
	if (target_pos < 0)
		target_pos += count;

	int seen = 0;
	for (uint8_t i = 0; i < kNumDrumVoices; i++) {
		if (!voice_is_selectable(&kDrumVoiceRegistry[i], chan))
			continue;
		if (seen == target_pos)
			return kDrumVoiceRegistry[i].ops;
		seen++;
	}
	return NULL; /* unreachable: target_pos < count, which is how many matches exist */
}

static void push_params(uint8_t chan, const DrumVoiceOps *ops)
{
	o_drum_chan *d = &drum_chan[chan];
	if (!ops) return;
	ops->set_filter(d->state, d->filter);
	ops->set_decay (d->state, d->decay);
	ops->set_other (d->state, d->other);
}

/* Voice state buffers, in DTCM like the rest of .bss. */
#define NUM_LARGE_STATE_CHANNELS	2	/* the last two: E and F */
#define FIRST_LARGE_STATE_CHANNEL	(NUM_CHANNELS - NUM_LARGE_STATE_CHANNELS)

static uint8_t small_state[FIRST_LARGE_STATE_CHANNEL][DRUM_VOICE_STATE_BYTES]       __attribute__((aligned(8)));
static uint8_t large_state[NUM_LARGE_STATE_CHANNELS][DRUM_VOICE_STATE_BYTES_LARGE]  __attribute__((aligned(8)));

size_t drum_chan_state_bytes(uint8_t c)
{
	return (c >= FIRST_LARGE_STATE_CHANNEL) ? DRUM_VOICE_STATE_BYTES_LARGE : DRUM_VOICE_STATE_BYTES;
}

/* What a channel's knobs were at before picking a voice with its own
 * defaults overwrote them -- see read_voice_select_button(). */
static struct {
	float	filter, decay, other;
	uint8_t	valid;
} knobs_before_defaults[NUM_CHANNELS];

void drum_ui_bind_voice(uint8_t c, const DrumVoiceOps *ops)
{
	o_drum_chan *d = &drum_chan[c];

	if (ops && ops->state_size > drum_chan_state_bytes(c))
		ops = NULL;

	knobs_before_defaults[c].valid = 0;

	/* The buffer still holds the old voice's bytes, so the audio ISR must
	 * never see the new ops before init() has run: the ride would take
	 * delay-line write positions from them. The barriers keep the compiler
	 * from moving the two ops stores past the work between them. */
	d->ops = NULL;
	__asm volatile ("" ::: "memory");
	if (ops) {
		ops->init(d->state);
		push_params(c, ops);
	}
	__asm volatile ("" ::: "memory");
	d->ops = ops;
}

void init_drum_ui(void)
{
	tm_build_structure();

	for (uint8_t c = 0; c < NUM_CHANNELS; c++) {
		o_drum_chan *d = &drum_chan[c];

		memset(d, 0, sizeof(*d));
		d->state = (c >= FIRST_LARGE_STATE_CHANNEL) ? large_state[c - FIRST_LARGE_STATE_CHANNEL] : small_state[c];
		euclid_init(&d->euclid);

		/* Default n/rotation so the module makes a beat as soon as a
		 * clock arrives; k is overwritten on the very next
		 * read_channel_sliders() call to match wherever that
		 * channel's slider physically sits, so its initial value
		 * here is inconsequential. */
		euclid_set_n(&d->euclid, 16);
		euclid_set_k(&d->euclid, (c == 0) ? 4 : 2);
		euclid_set_rotation(&d->euclid, (c == 0) ? 0 : 4);

		/* Level is no longer slider-live (sliders now drive k), so it
		 * needs an audible default -- there's no other way to hear a
		 * channel until its button is held and browse is turned. */
		/* Same story as k: overwritten from the slider on the next
		 * read_channel_sliders() while Grids mode is active. */
		d->density = 128;

		/* Ghost values must start out spread across 0..255 -- all-zero
		 * would make every empty step a ghost the moment the knob
		 * leaves 0. Own xorshift here, since this runs before (and
		 * apart from) OSC_TIM's humanize_rng. */
		{
			static uint32_t seed = 0x6C8E9CF5u;
			for (uint8_t i = 0; i < sizeof(d->ghost_rand); i++) {
				seed ^= seed << 13;
				seed ^= seed >> 17;
				seed ^= seed << 5;
				d->ghost_rand[i] = (uint8_t)(seed >> 24);
			}
		}
		d->accent_gain = 1.0f;
		d->tm_freedom  = 0.5f;
		d->humanize    = 0.0f;
		d->fire_delay  = 0;

		d->level  = 0.8f;
		d->pitch  = 0.0f;
		d->filter = kDefaultFilter[c];
		d->decay  = kDefaultDecay[c];
		d->other  = 0.5f;

		d->clock_divmult_id = LFO_UNITY_DIVMULT_ID;
		d->clock_rate       = calc_divmult_amount(d->clock_divmult_id);

		drum_ui_bind_voice(c, kMvpKit[c]);

		drum_trig_flash[c] = 0;
	}

	grids_init(&grids_state);
}

/* ── Control surface ─────────────────────────────────────────────────── */

/* Each channel's own slider sets its own pattern density (active-step
 * count k) directly -- no channel selection needed to sculpt a beat.
 * Actually moving a slider enough to change k also jumps edit focus to
 * that channel, so Depth/Latitude/Longitude/browse immediately act on
 * whichever voice you're touching. */
/* Rounds slider01 (0..1) to one of num_levels+1 discrete steps
 * (0..num_levels), but keeps returning `current` unless slider01 has
 * moved past its boundary by a bit of margin. Plain round-to-nearest
 * flickers between two neighbouring levels forever when the (already
 * IIR-filtered, but not perfectly still) ADC value happens to sit
 * right on a boundary -- and for k, every flicker was also re-grabbing
 * edit focus via drum_selected_chan, which is what "a channel gets
 * stuck as active" actually was: not one bad read, but a continuous
 * back-and-forth at rest. */
static int slider_to_level_hysteretic(float slider01, int current, int num_levels)
{
	if (num_levels <= 0)
		return 0;

	float step = 1.0f / (float)num_levels;
	float margin = step * 0.25f;
	float lower = ((float)current - 0.5f) * step - margin;
	float upper = ((float)current + 0.5f) * step + margin;

	if (slider01 >= lower && slider01 <= upper)
		return current;

	int target = (int)(slider01 * (float)num_levels + 0.5f);
	if (target < 0) target = 0;
	if (target > num_levels) target = num_levels;
	return target;
}

/* After a preset load, a slider sitting anywhere other than the
 * loaded k/density's own position would otherwise instantly overwrite
 * it on the very next call below -- this runs every main-loop tick and
 * has no way to tell "the user just moved this" apart from "we just
 * loaded a different value than wherever this physical slider happens
 * to sit", so the loaded pattern density snapped back to the slider
 * position within a few milliseconds of loading. This is almost
 * certainly why loading a preset looked like it did nothing.
 *
 * Fix: a "soft takeover" per channel, the standard answer to this on
 * any hardware controller with absolute (non-motorized) faders --
 * after a load, a channel's slider is ignored until the user actually
 * moves it back to (approximately) the loaded value, then normal
 * absolute control resumes. Set by drum_preset.c after a load. */
typedef struct {
	uint8_t	pending;
	float	best_diff;	/* closest approach this arming, -1 = none yet */
	float	anchor;		/* slider position when armed, -1 = not read yet */
} SliderPickup;

static SliderPickup density_pickup[NUM_CHANNELS];

/* Same idea, for performance mode's slider->level takeover instead of
 * a preset load -- see its doc comment further down, next to
 * read_performance_controls(). Declared here, alongside
 * density_pickup, purely so drum_ui_slider_pickup_pending() below can
 * report either one through the one shared LED. Every slider target
 * goes through the same arm_slider_pickup()/slider_pickup_still_pending()
 * below, so they all behave identically. */
static SliderPickup level_pickup[NUM_CHANNELS];

/* Waiting for an exact crossing can leave a channel stuck in pickup
 * indefinitely if the slider gets moved the *wrong* way -- e.g. it
 * starts well below the target and gets pushed further down instead of
 * up. Tracks each pending channel's closest approach so far (in that
 * target's own 0..1 fractional units -- slider01 for level, the k or
 * density fraction for density); once the live distance drifts
 * DRUM_PICKUP_ABANDON_MARGIN past that closest approach, pickup gives
 * up and snaps straight to the slider's real position instead of
 * waiting for a crossing that may never come. */
#define DRUM_PICKUP_ABANDON_MARGIN	0.12f

/* A pending slider pickup ignores the slider completely -- no crossing,
 * no abandon -- until it has physically moved more than this (0..1
 * slider travel) from where it sat when pickup was armed. Without it, a
 * slider resting still could release pickup on its own: by ADC jitter
 * across a detent, or just by the encoder turning k/density through
 * the value the untouched slider happens to read. */
#define DRUM_PICKUP_MOVE_THRESHOLD	0.03f

/* (Re-)arms a slider pickup from scratch. The closest-approach tracking
 * must restart too: it's relative to whatever target was pending when
 * it was recorded, so carrying it over after the encoder moved the
 * target made the abandon check fire straight away and snap the value
 * back to the untouched slider. */
static void arm_slider_pickup(SliderPickup *pk)
{
	pk->pending   = 1;
	pk->best_diff = -1.0f;
	pk->anchor    = -1.0f;
}

/* One read of a pending slider pickup: `matched` is whether the slider
 * currently lands on the target's value, `diff` how far it is from it
 * (same 0..1 units as DRUM_PICKUP_ABANDON_MARGIN). Returns 1 while the
 * slider should still be ignored. */
static uint8_t slider_pickup_still_pending(SliderPickup *pk, float slider01, uint8_t matched, float diff)
{
	if (!pk->pending)
		return 0;
	if (pk->anchor < 0.0f)
		pk->anchor = slider01;
	if (fabsf(slider01 - pk->anchor) < DRUM_PICKUP_MOVE_THRESHOLD)
		return 1;

	if (matched) {
		pk->pending = 0;
	} else {
		if (pk->best_diff < 0.0f || diff < pk->best_diff)
			pk->best_diff = diff;
		if (diff > pk->best_diff + DRUM_PICKUP_ABANDON_MARGIN)
			pk->pending = 0;	/* moved further away, not closer -- give up and snap live */
	}
	return pk->pending;
}

void drum_ui_request_slider_pickup(void)
{
	for (uint8_t c = 0; c < NUM_CHANNELS; c++)
		arm_slider_pickup(&density_pickup[c]);
}

/* For the slider LED: true while channel c's slider is being ignored
 * (see above), i.e. while its LED does *not* reflect the channel's
 * real k/density/level -- the physical slider hasn't been moved to
 * catch up with a just-loaded preset or a performance-mode switch yet.
 * The two pending flags are mutually exclusive in practice (edit vs.
 * performance mode), so reporting either one through the one LED is
 * unambiguous. */
uint8_t drum_ui_slider_pickup_pending(uint8_t chan)
{
	return (chan < NUM_CHANNELS) ? (density_pickup[chan].pending || level_pickup[chan].pending) : 0;
}

static void read_channel_sliders(void)
{
	for (uint8_t c = 0; c < NUM_CHANNELS; c++) {
		EuclidChannelState *e = &drum_chan[c].euclid;

		/* If this channel's CV is routed to density and the jack is
		 * patched, read_cv_param_mod() overwrites whatever gets set
		 * below again later this same tick (it runs after this in
		 * read_drum_ui()) -- so this always reads the physical slider
		 * unconditionally; CV, when routed and patched, simply wins
		 * every tick, same as any other routed target. */
		float slider01 = _CLAMP_F(analog[A_SLIDER + c].lpf_val / 4095.0f, 0.0f, 1.0f);

		/* Grids has no k -- the same slider becomes that part's
		 * density threshold instead. The two Other channels have no Grids data,
		 * so they keep driving k in either mode. */
		if (chan_is_grids_driven(c)) {
			/* Quantized to DRUM_DENSITY_DETENTS steps rather than the
			 * full 0..255, both for a coarser/more usable feel and so
			 * the hysteresis margin below means something (a margin on
			 * a 256-level range would be sub-single-bit). */
			uint8_t current_detent = (uint8_t)(((uint16_t)drum_chan[c].density * DRUM_DENSITY_DETENTS + 127u) / 255u);

			if (density_pickup[c].pending) {
				int raw_detent = (int)(slider01 * (float)DRUM_DENSITY_DETENTS + 0.5f);
				float diff = fabsf(slider01 - (float)current_detent / (float)DRUM_DENSITY_DETENTS);
				if (slider_pickup_still_pending(&density_pickup[c], slider01, raw_detent == (int)current_detent, diff))
					continue;
			}

			int target_detent = slider_to_level_hysteretic(slider01, current_detent, DRUM_DENSITY_DETENTS);
			uint8_t target_density = (uint8_t)(((uint32_t)target_detent * 255u) / DRUM_DENSITY_DETENTS);
			if (target_density != drum_chan[c].density) {
				drum_chan[c].density = target_density;
				drum_selected_chan = c;
			}
			continue;
		}

		/* Squared rather than linear: low k values (near the bottom of
		 * the slider's travel) then span more of the slider's physical
		 * range, giving finer control over sparse patterns, at the
		 * cost of coarser control approaching a fully-active one --
		 * the more usable tradeoff for a density control, where "how
		 * sparse" matters more than "how dense". */
		float k_slider01 = slider01 * slider01;

		/* Turing mode: the same slider (same squared curve, so a slider
		 * position means the same fraction of steps as k/n would) sets
		 * the loop's play threshold instead of k -- full = every step,
		 * minimum = none. */
		if (drum_pattern_engine == PATTERN_ENGINE_TURING) {
			o_drum_chan *d = &drum_chan[c];
			int cur = (int)(((uint16_t)d->tm_density * DRUM_TM_DENSITY_DETENTS + 127u) / 255u);

			if (density_pickup[c].pending) {
				int raw = (int)(k_slider01 * (float)DRUM_TM_DENSITY_DETENTS + 0.5f);
				float diff = fabsf(k_slider01 - (float)cur / (float)DRUM_TM_DENSITY_DETENTS);
				if (slider_pickup_still_pending(&density_pickup[c], slider01, raw == cur, diff))
					continue;
			}

			int target = slider_to_level_hysteretic(k_slider01, cur, DRUM_TM_DENSITY_DETENTS);
			if (target != cur) {
				d->tm_density = (uint8_t)(((uint32_t)target * 255u) / DRUM_TM_DENSITY_DETENTS);
				drum_selected_chan = c;
			}
			continue;
		}

		if (density_pickup[c].pending) {
			int raw_k = (int)(k_slider01 * (float)e->n + 0.5f);
			float diff = fabsf(k_slider01 - (float)e->k / (float)e->n);
			if (slider_pickup_still_pending(&density_pickup[c], slider01, raw_k == e->k, diff))
				continue;
		}

		int target_k = slider_to_level_hysteretic(k_slider01, e->k, e->n);

		if (target_k != e->k) {
			__disable_irq();
			euclid_set_k(e, target_k);
			__enable_irq();
			drum_selected_chan = c;
		}
	}
}

/* Select/global-edit-toggle now lands on release rather than press, and
 * only for a genuine short tap that never routed a CV target (see
 * assign_cv_target_if_held()) -- holding a channel to route CV, or just
 * holding it a while for no reason, must not also reselect it or flip
 * global edit mode out from under whatever the hold was actually for.
 * "Short" reuses the existing button_pressed() press-length ladder
 * (RELEASED < PRESSED < SHORT_PRESSED < ...): the decision is made on
 * the release edge by looking at whichever level the press had reached
 * right before it, same idiom as read_drum_preset_ui()'s load/save
 * decision -- a press released before it ever reaches SHORT_PRESSED
 * (500ms) counts as short here. */
/* Set by read_drum_ui() the instant performance mode ends, since this
 * whole function (and the prev_press_level[] state below it depends
 * on) is skipped entirely while performance mode is active -- without
 * this, a channel button that was mid-press at the moment VOCTSW flips
 * into performance mode leaves prev_press_level[] stuck on that stale
 * press, so the first read after flipping back out reads as a
 * release-edge no one actually made and fires an unwanted
 * select/global-edit-toggle. */
static uint8_t channel_buttons_need_resync = 0;

static void read_channel_buttons(void)
{
	static enum PressTypes prev_press_level[NUM_CHANNELS];
	int8_t held = -1;

	if (channel_buttons_need_resync) {
		for (uint8_t c = 0; c < NUM_CHANNELS; c++)
			prev_press_level[c] = button_pressed(c);
		channel_buttons_need_resync = 0;
	}

	for (uint8_t c = 0; c < NUM_CHANNELS; c++) {
		enum PressTypes level = button_pressed(c);

		if (level != RELEASED && prev_press_level[c] == RELEASED) {
			held_chan_cv_assigned = 0;
			held_chan_cv_cleared = 0;
			held_chan_press_start_ms = HAL_GetTick() / TICKS_PER_MS;
		}

		if (level == RELEASED && prev_press_level[c] != RELEASED
		    && !held_chan_cv_assigned && prev_press_level[c] < SHORT_PRESSED) {
			/* Re-pressing the channel that's already selected toggles
			 * global edit mode instead of just reselecting it (a no-op
			 * otherwise); pressing a genuinely different channel always
			 * drops back to normal per-channel editing. */
			if (c == drum_selected_chan)
				drum_global_edit_mode = !drum_global_edit_mode;
			else {
				drum_selected_chan = c;
				drum_global_edit_mode = 0;
			}
		}

		if (level != RELEASED)
			held = (int8_t)c;
		prev_press_level[c] = level;
	}
	drum_held_chan = held;

	/* DRUM_CV_CLEAR_HOLD_MS held with no knob touched (held_chan_cv_assigned
	 * still clear) clears this channel's CV mode back to trigger -- see
	 * that constant's doc comment. Checked live, not on release, so it
	 * reads as an immediate "held long enough" moment rather than
	 * something that only shows up once you let go. */
	if (held >= 0 && !held_chan_cv_assigned && !held_chan_cv_cleared) {
		uint32_t now_ms = HAL_GetTick() / TICKS_PER_MS;
		if (now_ms - held_chan_press_start_ms >= DRUM_CV_CLEAR_HOLD_MS) {
			drum_chan[held].cv_mode = DRUM_CV_TARGET_TRIGGER;
			held_chan_cv_cleared = 1;
			start_ongoing_display_drum_cv_mode();
		}
	}
}

/* Performance mode (VOCTSW -- see drum_ui_performance_mode()'s doc
 * comment): sliders drive level directly (no detents/hysteresis
 * needed, unlike k/density -- level is already a plain continuous
 * knob) and channel buttons mute instead of selecting. A plain press
 * toggles immediately; FINE+press instead queues the toggle for the
 * next bar boundary (mute_toggle_pending, applied in
 * update_drum_triggers()), so a change can be cued up without landing
 * off-beat. Entirely separate from read_channel_buttons()/
 * read_channel_sliders() above -- read_drum_ui() calls one set or the
 * other, never both. */
/* level_pickup is declared next to density_pickup above.
 * Armed on the edit-to-performance transition (see read_drum_ui()),
 * cleared per channel once its slider is moved back within
 * DRUM_LEVEL_PICKUP_MARGIN of the level it already had -- entering
 * performance mode otherwise has each slider instantly snap that
 * channel's level to wherever it physically happens to be sitting,
 * almost never where it was already set to. */
#define DRUM_LEVEL_PICKUP_MARGIN	0.03f

/* Performance mode: beat repeat as a loop roll on the browse (sphere)
 * encoder. Push to roll the last 1/8 straight away; while held, turning
 * steps the division (clockwise = shorter, down to 1/64; counter-
 * clockwise = longer, up to 1/2), one step per DRUM_REPEAT_CLICKS_PER_DIV
 * clicks so it can't run away from a small nudge. Release drops back to
 * the live kit. The outer ring shows it while held -- see
 * display_drum_repeat() in led_cont.c. A plain turn (not pushed) is
 * ignored, and drained so it can't pile up and move the step-edit
 * cursor on returning to edit mode. */
#define DRUM_REPEAT_CLICKS_PER_DIV	2

static uint8_t beat_repeat_engaged = 0;

static void read_beat_repeat(void)
{
	static int8_t	div = DRUM_REPEAT_DEFAULT_DIV;
	static int16_t	clicks = 0;
	static uint8_t	prev_pressed = 0;

	(void)pop_encoder_q(pec_WBROWSE);
	int16_t turn = pop_encoder_q(sec_WTSEL);
	uint8_t pressed = (rotary_pressed(rotm_WAVETABLE) != RELEASED);

	if (pressed && !prev_pressed) {
		beat_repeat_engaged = 1;
		div = DRUM_REPEAT_DEFAULT_DIV;
		clicks = 0;
		drum_repeat_request(1, (uint8_t)div);
	}

	if (pressed && beat_repeat_engaged && turn) {
		clicks += turn;
		int8_t new_div = div;
		while (clicks >= DRUM_REPEAT_CLICKS_PER_DIV) {
			clicks -= DRUM_REPEAT_CLICKS_PER_DIV;
			new_div++;
		}
		while (clicks <= -DRUM_REPEAT_CLICKS_PER_DIV) {
			clicks += DRUM_REPEAT_CLICKS_PER_DIV;
			new_div--;
		}
		new_div = (int8_t)_CLAMP_I32(new_div, 0, DRUM_REPEAT_NUM_DIVS - 1);
		if (new_div != div) {
			div = new_div;
			drum_repeat_request(1, (uint8_t)div);
		}
	}

	if (!pressed && beat_repeat_engaged) {
		beat_repeat_engaged = 0;
		drum_repeat_request(0, (uint8_t)div);
	}
	prev_pressed = pressed;

	if (beat_repeat_engaged)
		start_ongoing_display_drum_repeat();
}

static void read_performance_controls(void)
{
	static uint8_t prev_pressed[NUM_CHANNELS];
	uint8_t fine_held = switch_pressed(FINE_BUTTON);

	for (uint8_t c = 0; c < NUM_CHANNELS; c++) {
		float slider01 = _CLAMP_F(analog[A_SLIDER + c].lpf_val / 4095.0f, 0.0f, 1.0f);

		float diff = fabsf(slider01 - drum_chan[c].level);
		if (!slider_pickup_still_pending(&level_pickup[c], slider01, diff <= DRUM_LEVEL_PICKUP_MARGIN, diff))
			drum_chan[c].level = slider01;

		uint8_t now = (button_pressed(c) != RELEASED);
		if (now && !prev_pressed[c]) {
			if (fine_held)
				mute_toggle_pending[c] = 1;
			else
				drum_chan[c].muted = !drum_chan[c].muted;
		}
		prev_pressed[c] = now;
	}
}

/* Manually touching a knob always wins over a looping automation
 * playback on that same channel -- same "the real control wins"
 * precedent as the slider-pickup fix and CV-density mode -- but only
 * when it's the knob automation is actually driving (automation_target,
 * independent of cv_mode -- see that field's doc comment): touching an
 * unrelated parameter shouldn't stop a loop that has nothing to do
 * with it. Doesn't apply while RECORD is armed (FINE held): that's the
 * manual knob turning itself being captured, not something to cancel. */
static void cancel_automation_if_target(uint8_t c, DrumParamId id)
{
	o_drum_chan *dc = &drum_chan[c];
	if (dc->automation_state == AUTOMATION_PLAY && dc->automation_target == id)
		dc->automation_state = AUTOMATION_OFF;
}

/* Applies `delta` to *one* channel's filter, re-pushing to its voice.
 * Broken out so the DEPTH handler below can hit either just the
 * selected channel or (in global edit mode) all six identically. */
static void apply_filter_delta(uint8_t c, float delta)
{
	o_drum_chan *dc = &drum_chan[c];
	cancel_automation_if_target(c, DRUM_PARAM_FILTER);
	dc->filter = _CLAMP_F(dc->filter + delta, 0.0f, 1.0f);
	if (dc->ops) dc->ops->set_filter(dc->state, dc->filter);
}

static void apply_decay_delta(uint8_t c, float delta)
{
	o_drum_chan *dc = &drum_chan[c];
	cancel_automation_if_target(c, DRUM_PARAM_DECAY);
	dc->decay = _CLAMP_F(dc->decay + delta, 0.0f, 1.0f);
	if (dc->ops) dc->ops->set_decay(dc->state, dc->decay);
}

static void apply_other_delta(uint8_t c, float delta)
{
	o_drum_chan *dc = &drum_chan[c];
	cancel_automation_if_target(c, DRUM_PARAM_OTHER);
	dc->other = _CLAMP_F(dc->other + delta, 0.0f, 1.0f);
	if (dc->ops) dc->ops->set_other(dc->state, dc->other);
}

static void apply_filter_random_delta(uint8_t c, float delta)
{
	cancel_automation_if_target(c, DRUM_PARAM_FILTER_RANDOM);
	drum_chan[c].filter_random = _CLAMP_F(drum_chan[c].filter_random + delta, 0.0f, 1.0f);
}

static void apply_decay_random_delta(uint8_t c, float delta)
{
	cancel_automation_if_target(c, DRUM_PARAM_DECAY_RANDOM);
	drum_chan[c].decay_random = _CLAMP_F(drum_chan[c].decay_random + delta, 0.0f, 1.0f);
}

static void apply_other_random_delta(uint8_t c, float delta)
{
	cancel_automation_if_target(c, DRUM_PARAM_OTHER_RANDOM);
	drum_chan[c].other_random = _CLAMP_F(drum_chan[c].other_random + delta, 0.0f, 1.0f);
}

static void apply_pitch_delta(uint8_t c, float delta)
{
	o_drum_chan *dc = &drum_chan[c];
	cancel_automation_if_target(c, DRUM_PARAM_PITCH);
	dc->pitch = _CLAMP_F(dc->pitch + delta, -24.0f, 24.0f);
}

static void apply_clock_rate_delta(uint8_t c, float delta)
{
	o_drum_chan *dc = &drum_chan[c];
	cancel_automation_if_target(c, DRUM_PARAM_SPEED);
	dc->clock_divmult_id = _CLAMP_F(dc->clock_divmult_id + delta, LFO_MIN_DIVMULT_ID, LFO_MAX_DIVMULT_ID);
	dc->clock_rate = calc_divmult_amount(dc->clock_divmult_id);
}

static void apply_change_delta(uint8_t c, float delta)
{
	o_drum_chan *dc = &drum_chan[c];
	cancel_automation_if_target(c, DRUM_PARAM_CHANGE);
	dc->tm_change = _CLAMP_F(dc->tm_change + delta, 0.0f, 1.0f);
}

static void apply_humanize_delta(uint8_t c, float delta)
{
	o_drum_chan *dc = &drum_chan[c];
	cancel_automation_if_target(c, DRUM_PARAM_HUMANIZE);
	dc->humanize = _CLAMP_F(dc->humanize + delta, 0.0f, 1.0f);
}

static void apply_ghost_delta(uint8_t c, float delta)
{
	o_drum_chan *dc = &drum_chan[c];
	cancel_automation_if_target(c, DRUM_PARAM_GHOST);
	dc->ghost_amount = _CLAMP_F(dc->ghost_amount + delta, 0.0f, 1.0f);
}

static void apply_freedom_delta(uint8_t c, float delta)
{
	o_drum_chan *dc = &drum_chan[c];
	cancel_automation_if_target(c, DRUM_PARAM_CHAOS);
	dc->tm_freedom = _CLAMP_F(dc->tm_freedom + delta, 0.0f, 1.0f);
}

static void apply_chaos_delta(uint8_t c, float delta)
{
	o_drum_chan *dc = &drum_chan[c];
	cancel_automation_if_target(c, DRUM_PARAM_CHAOS);
	dc->chaos_amount = (uint8_t)_CLAMP_I32((int32_t)dc->chaos_amount + (int32_t)delta, 0, 255);
}

/* Active step count / density, the same value read_channel_sliders()
 * drives -- see this function's own doc comment there for why Grids-
 * driven channels use a quantized density threshold while everyone
 * else (Euclid-mode selected channel, or channels E/F regardless of
 * engine -- see chan_is_grids_driven()) uses k. `delta` is encoder
 * clicks, not a 0..1 fraction like the other apply_*_delta functions
 * here -- one click moves one Grids detent or one Euclid k step.
 *
 * Arms this channel's own density_pickup the same way a preset
 * load does (see that flag's doc comment above) -- without it,
 * read_channel_sliders() runs again on the very next tick, sees the
 * physical slider sitting away from the value the encoder just set,
 * and immediately snaps it right back to wherever the slider happens
 * to be resting. */
static void apply_density_delta(uint8_t c, float delta)
{
	o_drum_chan *dc = &drum_chan[c];
	cancel_automation_if_target(c, DRUM_PARAM_DENSITY);
	if (chan_is_grids_driven(c)) {
		int32_t step = (int32_t)(delta * (255.0f / DRUM_DENSITY_DETENTS));
		dc->density = (uint8_t)_CLAMP_I32((int32_t)dc->density + step, 0, 255);
	} else {
		__disable_irq();
		euclid_set_k(&dc->euclid, dc->euclid.k + (int)delta);
		__enable_irq();
	}
	arm_slider_pickup(&density_pickup[c]);
}

/* Runs `apply` on every channel if global edit mode is active, else on
 * just the selected one -- the one piece of logic every knob handler
 * below shares. */
static void apply_to_selected_or_all(void (*apply)(uint8_t, float), float delta)
{
	if (drum_global_edit_mode) {
		for (uint8_t c = 0; c < NUM_CHANNELS; c++)
			apply(c, delta);
	} else {
		apply(drum_selected_chan, delta);
	}
}

/* While a channel button is held, turning *any* per-channel knob
 * routes that held channel's CV jack to that parameter *instead of*
 * editing the knob's value -- the target is chosen by touching the
 * control you want it to affect, and the hold is a dedicated "pick a
 * target" gesture, not also a live edit (held channel and selected
 * channel can be two different channels, and it would be surprising
 * for turning a knob to route one channel's CV to also change another
 * channel's sound). The only way back to DRUM_CV_TARGET_TRIGGER is
 * holding the channel for DRUM_CV_CLEAR_HOLD_MS without touching a
 * knob at all -- see read_channel_buttons(). */
static void assign_cv_target_if_held(DrumParamId id)
{
	drum_chan[drum_held_chan].cv_mode = 1 + (uint8_t)id;
	held_chan_cv_assigned = 1;
	start_ongoing_display_drum_cv_mode();
}

/* Same idea as assign_cv_target_if_held() above, but for
 * automation_target instead of cv_mode -- automation's own,
 * independent target (see that field's doc comment), routed with FINE
 * also held so the same "hold channel + turn a knob" gesture can pick
 * either one without a second physical control: FINE held routes
 * automation, released routes CV -- see route_cv_or_edit(). No
 * "hold-to-clear" here since automation_target has no special
 * "nothing routed" state the way cv_mode's trigger default is --
 * it's just always some DrumParamId, defaulting to filter. */
static void assign_automation_target_if_held(DrumParamId id)
{
	drum_chan[drum_held_chan].automation_target = (uint8_t)id;
	held_chan_cv_assigned = 1;
	start_ongoing_display_drum_automation_target();
}

/* The one piece of logic every per-channel knob handler below shares:
 * while a channel is held, route its CV target (or, with FINE also
 * held, its automation target instead) to `id` and report "I handled
 * this, don't also edit the value" (1); otherwise report "go ahead and
 * edit normally" (0). See assign_cv_target_if_held()/
 * assign_automation_target_if_held() above. */
static uint8_t route_cv_or_edit(DrumParamId id)
{
	if (drum_held_chan < 0)
		return 0;
	if (switch_pressed(FINE_BUTTON))
		assign_automation_target_if_held(id);
	else
		assign_cv_target_if_held(id);
	return 1;
}

static void read_voice_encoders(void)
{
	o_drum_chan *d = &drum_chan[drum_selected_chan];
	int16_t enc;

	enc = pop_encoder_q(pec_DEPTH);
	if (enc && !route_cv_or_edit(DRUM_PARAM_FILTER)) {
		apply_to_selected_or_all(apply_filter_delta, (float)enc * DRUM_PARAM_STEP);
		start_ongoing_display_drum_param(DRUM_PARAM_DISP_FILTER);
	}

	/* Push+turn on DEPTH (sec_DISPERSION, dead in the old wavetable UI)
	 * -- how much random bipolar offset gets added to filter on each
	 * hit (see apply_random_offsets() in drum_render_channel()). */
	enc = pop_encoder_q(sec_DISPERSION);
	if (enc && !route_cv_or_edit(DRUM_PARAM_FILTER_RANDOM)) {
		apply_to_selected_or_all(apply_filter_random_delta, (float)enc * DRUM_PARAM_STEP);
		start_ongoing_display_drum_param(DRUM_PARAM_DISP_FILTER_RANDOM);
	}

	enc = pop_encoder_q(pec_LATITUDE);
	if (enc && !route_cv_or_edit(DRUM_PARAM_DECAY)) {
		apply_to_selected_or_all(apply_decay_delta, (float)enc * DRUM_PARAM_STEP);
		start_ongoing_display_drum_param(DRUM_PARAM_DISP_DECAY);
	}

	/* Push+turn on LATITUDE (sec_DISPPATT) -- same idea, for decay.
	 * Used to be ghost-note amount; that moved to OCT push+turn below
	 * to make room for all three params to get this symmetrically. */
	enc = pop_encoder_q(sec_DISPPATT);
	if (enc && !route_cv_or_edit(DRUM_PARAM_DECAY_RANDOM)) {
		apply_to_selected_or_all(apply_decay_random_delta, (float)enc * DRUM_PARAM_STEP);
		start_ongoing_display_drum_param(DRUM_PARAM_DISP_DECAY_RANDOM);
	}

	enc = pop_encoder_q(pec_LONGITUDE);
	if (enc && !route_cv_or_edit(DRUM_PARAM_OTHER)) {
		apply_to_selected_or_all(apply_other_delta, (float)enc * DRUM_PARAM_STEP);
		start_ongoing_display_drum_param(DRUM_PARAM_DISP_OTHER);
	}

	/* Push+turn on LONGITUDE (sec_WTSEL_SPREAD, dead in the old
	 * wavetable UI) -- same idea, for other. */
	enc = pop_encoder_q(sec_WTSEL_SPREAD);
	if (enc && !route_cv_or_edit(DRUM_PARAM_OTHER_RANDOM)) {
		apply_to_selected_or_all(apply_other_random_delta, (float)enc * DRUM_PARAM_STEP);
		start_ongoing_display_drum_param(DRUM_PARAM_DISP_OTHER_RANDOM);
	}

	enc = pop_encoder_q(pec_TRANSPOSE);
	if (enc && !route_cv_or_edit(DRUM_PARAM_PITCH))
		apply_to_selected_or_all(apply_pitch_delta, (float)enc * DRUM_PITCH_STEP);

	/* Push+turn on the same encoder (sec_OSC_SPREAD, "spread" in the
	 * old wavetable UI this panel used to drive) -- humanize amount:
	 * see schedule_pattern_hit() in update_drum_triggers() for what it
	 * actually does to a hit. Global-edit-mode-aware like every other
	 * knob here. */
	enc = pop_encoder_q(sec_OSC_SPREAD);
	if (enc && !route_cv_or_edit(DRUM_PARAM_HUMANIZE)) {
		apply_to_selected_or_all(apply_humanize_delta, (float)enc * DRUM_PARAM_STEP);
		start_ongoing_display_drum_param(DRUM_PARAM_DISP_HUMANIZE);
	}

	/* LFOSPEED: active step count / density -- the same value the
	 * channel slider drives (see read_channel_sliders()' doc comment),
	 * just reachable from an encoder too. apply_density_delta() picks
	 * Grids density vs Euclid k per channel on its own (see
	 * chan_is_grids_driven()), so this is safe to broadcast in global
	 * edit mode even with a mix of Grids- and Euclid-driven channels
	 * selected. */
	/* Turing mode: the slider already sets the play threshold, so
	 * this turn becomes the loop's change amount instead -- the main
	 * Turing Machine knob (0 = locked loop, full = every step re-rolled
	 * every pass). */
	enc = pop_encoder_q(pec_LFOSPEED);
	if (enc && drum_pattern_engine == PATTERN_ENGINE_TURING) {
		if (!route_cv_or_edit(DRUM_PARAM_CHANGE)) {
			apply_to_selected_or_all(apply_change_delta, (float)enc * DRUM_PARAM_STEP);
			start_ongoing_display_drum_param(DRUM_PARAM_DISP_CHANGE);
		}
	} else if (enc && !route_cv_or_edit(DRUM_PARAM_DENSITY)) {
		apply_to_selected_or_all(apply_density_delta, (float)enc);
	}

	/* Push+turn on LFOSPEED (sec_LFOGAIN, dead until now) -- total step
	 * count, always for the selected channel only (not global-edit-mode
	 * aware -- a step count only means something relative to that one
	 * channel's own pattern). No effect on a Grids-driven channel,
	 * which has no step count of its own (see chan_is_grids_driven()). */
	enc = pop_encoder_q(sec_LFOGAIN);
	if (enc && !route_cv_or_edit(DRUM_PARAM_STEPS) && !chan_is_grids_driven(drum_selected_chan)) {
		EuclidChannelState *e = &d->euclid;
		cancel_automation_if_target(drum_selected_chan, DRUM_PARAM_STEPS);
		__disable_irq();
		euclid_set_n(e, e->n + enc);
		__enable_irq();
	}

	/* LFOSHAPE: pattern rotation, always for the selected channel only
	 * -- same convention and same Grids-driven exclusion as step count
	 * above (this used to be the WBROWSE plain turn's job; see
	 * read_pattern_encoder()). */
	enc = pop_encoder_q(pec_LFOSHAPE);
	if (enc && !route_cv_or_edit(DRUM_PARAM_ROTATION) && !chan_is_grids_driven(drum_selected_chan)) {
		EuclidChannelState *e = &d->euclid;
		/* euclid_rotate() advances a step's *source* index with
		 * +rotation, which moves onsets to earlier step indices
		 * (anticipates) as rotation increases -- backwards from
		 * the expected "turn = later/lag" feel, hence the sign
		 * flip here rather than in the (tested) pattern engine. */
		cancel_automation_if_target(drum_selected_chan, DRUM_PARAM_ROTATION);
		__disable_irq();
		euclid_set_rotation(e, e->rotation - enc);
		__enable_irq();
	}

	/* Push+turn on LFOSHAPE (sec_LFOPHASE) -- clock divide/multiply,
	 * the job pec_LFOSPEED's plain turn used to do before LFOSPEED took
	 * over density above. FINE used to fine-scale this; FINE is now
	 * dedicated entirely to automation record/play (see
	 * read_automation()), so this always uses its one coarse step now.
	 * In Grids mode this is one shared rate for the whole stepper --
	 * unconditional on selected channel, same as x/y -- since all four
	 * Grids-driven channels read the one grids_state.step; in Euclid
	 * mode it stays per-channel (global-edit-mode-aware). Channels E/F
	 * have no Grids data (see kChanGridsPart) and always run their own
	 * independent Euclidean pattern -- including their own clock_rate --
	 * even while the kit is in Grids mode, so selecting one of them
	 * keeps editing its own per-channel rate instead of the shared one. */
	enc = pop_encoder_q(sec_LFOPHASE);
	if (enc && !route_cv_or_edit(DRUM_PARAM_SPEED)) {
		if (drum_pattern_engine == PATTERN_ENGINE_GRIDS && chan_is_grids_driven(drum_selected_chan)) {
			grids_clock_divmult_id = _CLAMP_F(grids_clock_divmult_id + (float)enc, LFO_MIN_DIVMULT_ID, LFO_MAX_DIVMULT_ID);
			grids_clock_rate = calc_divmult_amount(grids_clock_divmult_id);
		} else {
			apply_to_selected_or_all(apply_clock_rate_delta, (float)enc);
		}
		start_ongoing_display_drum_param(DRUM_PARAM_DISP_SPEED);
	}

	/* Plain turn on OCT (fully dead otherwise) -- ghost-note amount,
	 * same shape as humanize above. Paired with chaos on the same
	 * physical encoder since both are "pattern variation" controls. */
	enc = pop_encoder_q(pec_OCT);
	if (enc && !route_cv_or_edit(DRUM_PARAM_GHOST)) {
		apply_to_selected_or_all(apply_ghost_delta, (float)enc * DRUM_PARAM_STEP);
		start_ongoing_display_drum_param(DRUM_PARAM_DISP_GHOST);
	}

	/* Push+turn on OCT (sec_SCALE, dead in the old wavetable UI) --
	 * chaos amount. Grids mode edits the one shared pattern_chaos (its
	 * parts have no other per-channel identity); Euclid mode edits the
	 * selected channel's own chaos_amount instead, same selected-vs-
	 * global convention as every other per-channel knob here, since
	 * each Euclid channel already has its own independent pattern. */
	enc = pop_encoder_q(sec_SCALE);
	if (enc && !route_cv_or_edit(DRUM_PARAM_CHAOS)) {
		if (drum_pattern_engine == PATTERN_ENGINE_GRIDS) {
			pattern_chaos = (uint8_t)_CLAMP_I32((int32_t)pattern_chaos + enc * DRUM_CHAOS_STEP, 0, 255);
		} else if (drum_pattern_engine == PATTERN_ENGINE_TURING) {
			/* Turing: freedom instead -- see tm_freedom in drum_ui.h. */
			apply_to_selected_or_all(apply_freedom_delta, (float)enc * DRUM_PARAM_STEP);
		} else {
			apply_to_selected_or_all(apply_chaos_delta, (float)(enc * DRUM_CHAOS_STEP));
		}
		start_ongoing_display_drum_param(DRUM_PARAM_DISP_CHAOS);
	}

}

/* butm_LFOMODE_BUTTON: cycles the selected channel's voice within its
 * own category (see kChannelCategory) -- the job pec_LFOSHAPE's plain
 * turn used to do before LFOSHAPE took over rotation above. In the old
 * wavetable UI this button toggled each channel's LFO/LPG mode, hence
 * its name; fully free on the drum station until now. Edge-triggered,
 * one step forward per press. Deliberately ignores global edit mode --
 * "same position in each channel's own category" isn't a coherent
 * action across channels with different categories, unlike a plain
 * knob delta. Re-init rather than carry over DSP state across a voice
 * swap -- the old voice's envelope/oscillator phase means nothing to
 * the new one -- then re-push filter/decay/other so the knobs don't
 * silently reset to that voice's own defaults. */
static void read_voice_select_button(void)
{
	static uint8_t prev_pressed = 0;
	uint8_t now = (button_pressed(butm_LFOMODE_BUTTON) != RELEASED);

	if (now && !prev_pressed) {
		o_drum_chan *d = &drum_chan[drum_selected_chan];
		uint8_t c = drum_selected_chan;
		const DrumVoiceOps *new_ops = cycle_voice_in_category(c, d->ops, 1);

		if (new_ops && new_ops != d->ops) {
			/* A voice with its own defaults starts from them. Moving on
			 * from it puts back what the knobs were at before, so cycling
			 * past it doesn't disturb the other voices' settings. */
			if (knobs_before_defaults[c].valid) {
				d->filter = knobs_before_defaults[c].filter;
				d->decay  = knobs_before_defaults[c].decay;
				d->other  = knobs_before_defaults[c].other;
			}

			const DrumVoiceDefaults *def = drum_voice_defaults_of(new_ops);
			float filter = d->filter, decay = d->decay, other = d->other;
			if (def) {
				d->filter = def->filter;
				d->decay  = def->decay;
				d->other  = def->other;
			}

			drum_ui_bind_voice(c, new_ops);

			if (def) {
				knobs_before_defaults[c].filter = filter;
				knobs_before_defaults[c].decay  = decay;
				knobs_before_defaults[c].other  = other;
				knobs_before_defaults[c].valid  = 1;
			}
		}
		start_ongoing_display_drum_voice();
	}
	prev_pressed = now;
}

/* How long the red step-edit cursor stays up after the last turn or
 * push, in ms -- see display_drum_pattern() in led_cont.c. */
#define DRUM_STEP_EDIT_DISPLAY_MS	2000

/* Playback step the browse-encoder cursor sits on, in the selected
 * channel's own 0..n-1 (clamped on use -- n can shrink under it). */
static uint8_t step_edit_cursor = 0;

uint8_t drum_ui_step_edit_cursor(void)
{
	uint8_t n = (uint8_t)drum_chan[drum_selected_chan].euclid.n;
	return (step_edit_cursor < n) ? step_edit_cursor : (uint8_t)(n - 1);
}

/* The browse encoder (the main sphere encoder). On a Grids-driven
 * channel: Grids' shared X/Y map position (turn = X, push+turn = Y),
 * unconditional on the selected channel since X/Y are shared.
 *
 * On any euclidean channel (every channel in euclidean mode, E/F in Grids mode):
 * manual step editing. Turning moves a red cursor around the selected
 * channel's steps; a push (released without turning) toggles whether
 * the cursor's step plays; a long push clears all of that channel's
 * edits. Edits are force-on/force-off overrides on the generated
 * pattern -- see force_on/force_off in euclid_pattern.h for how they
 * behave when k, n, or rotation change afterwards. */
static void read_pattern_encoder(void)
{
	static enum PressTypes prev_press = RELEASED;
	static uint8_t turned_while_pressed = 0;

	int16_t enc = pop_encoder_q(pec_WBROWSE);
	int16_t enc2 = pop_encoder_q(sec_WTSEL);
	enum PressTypes press = rotary_pressed(rotm_WAVETABLE);

	if (chan_is_grids_driven(drum_selected_chan)) {
		if (enc) {
			grids_x = (uint8_t)_CLAMP_I32((int32_t)grids_x + enc * DRUM_GRIDS_XY_STEP, 0, 255);
			start_ongoing_display_drum_param(DRUM_PARAM_DISP_GRIDS_X);
		}
		if (enc2) {
			grids_y = (uint8_t)_CLAMP_I32((int32_t)grids_y + enc2 * DRUM_GRIDS_XY_STEP, 0, 255);
			start_ongoing_display_drum_param(DRUM_PARAM_DISP_GRIDS_Y);
		}
		prev_press = press;
		turned_while_pressed = 0;
		return;
	}

	EuclidChannelState *e = &drum_chan[drum_selected_chan].euclid;

	/* A turn while held (sec_WTSEL) still moves the cursor -- it's easy
	 * to nudge the knob while pushing -- but cancels that push's
	 * toggle, so a slightly-turned press never edits the wrong step. */
	int16_t turn = enc + enc2;
	if (turn) {
		step_edit_cursor = (uint8_t)_WRAP_I16((int16_t)drum_ui_step_edit_cursor() + turn, 0, e->n);
		start_ongoing_display_drum_step_edit(DRUM_STEP_EDIT_DISPLAY_MS);
	}
	if (press != RELEASED && enc2)
		turned_while_pressed = 1;

	if (press == RELEASED && prev_press != RELEASED) {
		if (!turned_while_pressed) {
			__disable_irq();
			if (prev_press == LONG_PRESSED)
				euclid_clear_edits(e);
			else if (drum_pattern_engine == PATTERN_ENGINE_TURING)
				euclid_toggle_step_over(e, drum_ui_step_edit_cursor(),
				                        tm_generated(&drum_chan[drum_selected_chan], drum_ui_step_edit_cursor()));
			else
				euclid_toggle_step(e, drum_ui_step_edit_cursor());
			__enable_irq();
			start_ongoing_display_drum_step_edit(DRUM_STEP_EDIT_DISPLAY_MS);
		}
		turned_while_pressed = 0;
	}
	prev_press = press;
}

/* ── Turing Machine mode ─────────────────────────────────────────────── */

uint16_t drum_tm_threshold(const o_drum_chan *d)
{
	/* 0..255 -> 0..256, so a full slider plays every value (0..255). */
	return (uint16_t)d->tm_density + (d->tm_density >> 7);
}

/* Playback step -> the loop slot it plays, same mapping as the step
 * edits (see euclid_edit_index() in euclid_pattern.c). */
static uint8_t tm_index(const EuclidChannelState *e, int step)
{
	return (uint8_t)((step + e->rotation) % e->n);
}

/* tm_change is the knob position (0..1, 50 clicks); the per-step
 * re-roll probability is its cube. Used linearly, the musically useful
 * range (a step or two changing every few passes) was squeezed into the
 * first ~10 clicks and everything past that was near-random: at 0.2 a
 * 16-step loop already re-rolls ~3 steps every pass. Cubed, that point
 * sits ~29 clicks in, the low end resolves slow drift finely (10 clicks
 * ~ one re-roll every 8 passes), and full is still fully random. */
static float tm_reroll_prob(const o_drum_chan *d)
{
	return d->tm_change * d->tm_change * d->tm_change;
}

/* ── Turing structure ──
 *
 * Pure random values treat every step alike, so an offbeat 16th is as
 * likely to play (and accent) as the downbeat, and the loop reads as
 * random rather than rhythmic. Each channel therefore also has a fixed
 * strength ranking of its loop slots, by drum role, that the random
 * values are blended toward -- how far is the channel's tm_freedom (OCT
 * push+turn in Turing mode, where chaos would otherwise sit: 0 = follow
 * the role's structure, full = the pure random loop, 0.5 by default).
 * See drum_tm_effective().
 *
 * Ranking: for n = 4/8/16 the usual metric hierarchy (downbeat, then
 * the half, then quarters, 8ths, 16ths); for any other n euclidean
 * order (a slot outranks another if it appears in E(k,n) for a smaller
 * k -- e.g. a triplet hierarchy for 12). Equally strong slots form a
 * tier, and each tier gets a share of the 0..256 value range in
 * proportion to how many slots it holds, so the slider still reads as
 * roughly "this fraction of steps play". Within its tier a slot's
 * position comes from its random value, so hits still fill in one at a
 * time and re-rolls still reshuffle -- just within the structure.
 *
 * Each role's ranking is anchored at a different point in the loop, as
 * a fraction of n (and it rotates with the loop, like everything else):
 * kick on the downbeat, snare on the backbeat, closed hat on the
 * offbeat 8ths, open hat on the "and" of 2 and 4, E and F on two
 * different syncopated 16ths so they don't just double the kick. */
static const uint8_t kTmRoleAnchor16[NUM_CHANNELS] = {
	0,	/* kick: 1 */
	4,	/* snare: 2 (then 4) */
	2,	/* closed hat: & of 1 (then the other offbeat 8ths) */
	6,	/* open hat: & of 2 (then & of 4) */
	3,	/* E: syncopated 16th */
	5,	/* F: a different syncopated 16th */
};

typedef struct {
	uint16_t lo;	/* start of this slot's tier band, 0..255 */
	uint16_t w;		/* band width, >= 1 */
} TmBand;

/* [channel][n][slot], built once by tm_build_structure(). */
static TmBand tm_band[NUM_CHANNELS][EUCLID_MAX_STEPS + 1][EUCLID_MAX_STEPS];

static uint8_t tm_tier(uint8_t j, uint8_t n)
{
	if ((n & (n - 1)) == 0) {
		/* Power of two: tier = how far down the metric tree j sits. */
		uint8_t levels = 0, tz = 0;
		while ((1u << levels) < n)
			levels++;
		if (j == 0)
			return 0;
		while (!((j >> tz) & 1u))
			tz++;
		return (uint8_t)(levels - tz);
	}

	/* Otherwise euclidean order: the smallest k whose E(k,n) has j. */
	EuclidChannelState e;
	euclid_init(&e);
	euclid_set_n(&e, n);
	for (int k = 1; k <= n; k++) {
		euclid_set_k(&e, k);
		if ((e.pattern >> j) & 1u)
			return (uint8_t)(k - 1);
	}
	return (uint8_t)(n - 1);
}

static void tm_build_structure(void)
{
	for (uint8_t c = 0; c < NUM_CHANNELS; c++) {
		for (uint8_t n = 1; n <= EUCLID_MAX_STEPS; n++) {
			uint8_t anchor = (uint8_t)((kTmRoleAnchor16[c] * n + 8u) / 16u) % n;
			uint8_t tier[EUCLID_MAX_STEPS];
			uint8_t count[EUCLID_MAX_STEPS] = {0};

			for (uint8_t i = 0; i < n; i++) {
				tier[i] = tm_tier((uint8_t)((i + n - anchor) % n), n);
				count[tier[i]]++;
			}
			for (uint8_t i = 0; i < n; i++) {
				uint16_t before = 0;
				for (uint8_t t = 0; t < tier[i]; t++)
					before += count[t];
				uint16_t lo = (uint16_t)(before * 256u / n);
				uint16_t hi = (uint16_t)((before + count[tier[i]]) * 256u / n);
				tm_band[c][n][i].lo = lo;
				tm_band[c][n][i].w  = (hi > lo) ? (uint16_t)(hi - lo) : 1u;
			}
		}
	}
}

/* The value a Turing step is compared against the threshold with: its
 * random value placed within its role tier, blended toward the pure
 * random value by the channel's freedom (chaos amount). */
float drum_tm_effective(const o_drum_chan *d, int step)
{
	uint8_t c = (uint8_t)(d - drum_chan);
	const EuclidChannelState *e = &d->euclid;
	uint8_t slot = tm_index(e, step);
	float v = (float)d->tm_value[slot];
	const TmBand *b = &tm_band[c][e->n][slot];
	float structured = (float)b->lo + v * (float)b->w / 256.0f;
	float freedom = d->tm_freedom;
	return structured + (v - structured) * freedom;
}

static uint8_t tm_generated(const o_drum_chan *d, int step)
{
	return drum_tm_effective(d, step) < (float)drum_tm_threshold(d);
}

uint8_t drum_chan_step_plays(uint8_t c, int step)
{
	const o_drum_chan *d = &drum_chan[c];
	if (drum_pattern_engine == PATTERN_ENGINE_TURING) {
		int edit = euclid_step_edit(&d->euclid, step);
		return edit ? (edit > 0) : tm_generated(d, step);
	}
	return euclid_step_active(&d->euclid, step);
}

static uint8_t tm_seed_rand(void)
{
	static uint32_t s = 0x1B873593u;
	s ^= s << 13;
	s ^= s >> 17;
	s ^= s << 5;
	return (uint8_t)(s >> 24);
}

/* Hits get values under the threshold and rests values at or over it,
 * each spread randomly within its side, so the loop starts out playing
 * the euclidean pattern exactly but with a random strength order --
 * which steps drop out first as the slider comes down, which accent. */
static void tm_seed_from_euclid(o_drum_chan *d)
{
	const EuclidChannelState *e = &d->euclid;

	d->tm_density = (e->n > 0) ? (uint8_t)((e->k * 255 + e->n / 2) / e->n) : 0;
	uint16_t t = drum_tm_threshold(d);

	for (uint8_t idx = 0; idx < EUCLID_MAX_STEPS; idx++) {
		uint8_t hit = 0;
		if (idx < e->n) {
			int step = (idx - e->rotation + e->n) % e->n;
			hit = (e->pattern >> step) & 1u;
		}
		uint8_t r = tm_seed_rand();
		if (hit && t > 0)
			d->tm_value[idx] = (uint8_t)((uint16_t)r * t / 256u);
		else if (t < 256)
			d->tm_value[idx] = (uint8_t)(t + (uint16_t)r * (256u - t) / 256u);
		else
			d->tm_value[idx] = r;
	}
	d->tm_seeded = 1;
}

void drum_ui_tm_seed_unseeded(void)
{
	for (uint8_t c = 0; c < NUM_CHANNELS; c++) {
		if (drum_chan[c].tm_seeded)
			continue;
		__disable_irq();
		tm_seed_from_euclid(&drum_chan[c]);
		__enable_irq();
	}
}

/* Set from the main loop (pattern-mode switch, preset load), consumed in
 * update_drum_triggers() (OSC_TIM): realigns every channel's fired-step
 * counter to wherever the new mode/settings put it, without firing.
 * Positions themselves are all derived from the one shared pulse count,
 * so a mode switch lands every channel in phase with no reset needed --
 * this just stops the switch itself from reading as a burst of steps. */
static volatile uint8_t pattern_realign_pending = 0;

void drum_ui_request_pattern_realign(void) { pattern_realign_pending = 1; }

/* Bar tick and the fractional progress through the current pulse, both
 * written once per OSC_TIM tick in update_drum_triggers() and read
 * (loosely -- a stale-by-one-tick read is imperceptible here) by
 * read_automation() on the main loop to index/interpolate the
 * automation lanes. */
static volatile uint16_t g_bar_tick  = 0;
static volatile float    g_clk_frac  = 0.0f;

/* butm_LFOVCA_BUTTON is dead on the drum station (the keys-mode combo it
 * used to belong to has no call site left), so it cycles the kit-wide
 * pattern mode: euclidean -> Grids -> Turing -> euclidean. Edge-
 * triggered, not level: holding it must not keep cycling. */
static void read_pattern_engine_button(void)
{
	static uint8_t prev_pressed = 0;
	uint8_t now = (button_pressed(butm_LFOVCA_BUTTON) != RELEASED);

	if (now && !prev_pressed) {
		switch (drum_pattern_engine) {
			case PATTERN_ENGINE_EUCLIDEAN:	drum_pattern_engine = PATTERN_ENGINE_GRIDS;  break;
			case PATTERN_ENGINE_GRIDS:		drum_pattern_engine = PATTERN_ENGINE_TURING; break;
			default:						drum_pattern_engine = PATTERN_ENGINE_EUCLIDEAN; break;
		}
		if (drum_pattern_engine == PATTERN_ENGINE_TURING)
			drum_ui_tm_seed_unseeded();
		start_ongoing_display_drum_engine();
		pattern_realign_pending = 1;
	}
	prev_pressed = now;
}

/* Drives whichever parameter this channel's CV is routed to (anything
 * but DRUM_CV_TARGET_TRIGGER -- see o_drum_chan.cv_mode's doc comment)
 * straight from the jack, every tick, via drum_param_set01() -- this
 * has to run continuously rather than only on a change, since the CV
 * itself can be moving every tick. Only while actually patched: an
 * unplugged jack leaves the target exactly where manual control (or a
 * previous CV reading) last set it, rather than pulling it to some
 * default. Runs after every manual control above in read_drum_ui(), so
 * a routed+patched target always wins the tick over its own knob --
 * same "the cable's job, not the knob's, while it's plugged in"
 * behavior CV_MODE_DENSITY originally established, just generalized to
 * every parameter instead of one. */
static void read_cv_param_mod(void)
{
	for (uint8_t c = 0; c < NUM_CHANNELS; c++) {
		o_drum_chan *d = &drum_chan[c];
		if (d->cv_mode == DRUM_CV_TARGET_TRIGGER || !analog_jack_plugged(A_VOCT + c))
			continue;

		float cv01 = _CLAMP_F(analog[A_VOCT + c].lpf_val / 4095.0f, 0.0f, 1.0f);
		drum_param_set01(c, (DrumParamId)(d->cv_mode - 1), cv01);
	}
}


/* FINE dedicated entirely to automation record/play for this channel's
 * own automation_target (independent of cv_mode -- see that field's
 * doc comment), one lane per channel, one bar long
 * (DRUM_BAR_TICKS points, linearly interpolated between them, stored
 * normalized 0..1 via drum_param_get01()/drum_param_set01() regardless
 * of the target's own native range). Holding FINE arms/continues
 * RECORD on the selected channel (or every channel, in global edit
 * mode) -- sampling the live target value once per bar_tick, wrapping
 * and overwriting continuously, so a hold of any length just keeps the
 * most recent lap. Releasing commits and starts PLAY, looping forever
 * until a manual edit of that same target cancels it (see
 * cancel_automation_if_target()) or FINE is held again for a fresh
 * take. Playback always runs for every channel regardless of
 * selection, so switching which channel is selected mid-loop doesn't
 * stall one that's already playing. Retargeting a channel (holding it
 * and touching a different control) takes effect on the *next* RECORD
 * -- an in-progress PLAY keeps looping whatever it already captured
 * under the old target until re-recorded, rather than reinterpreting
 * old lane data against a new parameter. */
/* Guards against exactly the bug that caused a boot crash: a
 * momentary power-on glitch on FINE's GPIO read as a "press" for a
 * tick or two arms RECORD, and the instant it clears (still within
 * the same boot sequence, no user anywhere near the panel) the old
 * code committed straight to PLAY -- which then pushed a bogus
 * (all-zero, since the lanes are freshly memset) value into that
 * channel's voice on every single tick forever. Requiring a real,
 * sustained hold before a take counts as valid closes that off, and
 * is also just better behavior on its own terms: a "recording" a
 * few milliseconds long was never a usable loop anyway. */
#define AUTOMATION_MIN_RECORD_MS	200u

static void read_automation(void)
{
	static uint32_t record_start_ms[NUM_CHANNELS];
	static DrumParamId play_target[NUM_CHANNELS];

	uint8_t fine_held = switch_pressed(FINE_BUTTON);
	uint32_t now_ms = HAL_GetTick() / TICKS_PER_MS;
	uint16_t tick = g_bar_tick;
	uint16_t next = (tick + 1) % DRUM_BAR_TICKS;
	float frac = g_clk_frac;

	for (uint8_t c = 0; c < NUM_CHANNELS; c++) {
		o_drum_chan *d = &drum_chan[c];
		uint8_t recording = fine_held && (drum_global_edit_mode || c == drum_selected_chan);

		if (recording) {
			if (d->automation_state != AUTOMATION_RECORD)
				record_start_ms[c] = now_ms;
			d->automation_state = AUTOMATION_RECORD;
			d->automation_lane[tick] = drum_param_get01(c, (DrumParamId)d->automation_target);
			continue;
		}

		if (d->automation_state == AUTOMATION_RECORD) {
			/* Commits this take's target now, once, rather than
			 * re-reading automation_target every PLAY tick below -- see
			 * this function's own doc comment on retargeting. */
			play_target[c] = (DrumParamId)d->automation_target;
			d->automation_state = ((now_ms - record_start_ms[c]) >= AUTOMATION_MIN_RECORD_MS)
			                     ? AUTOMATION_PLAY : AUTOMATION_OFF;
		}

		if (d->automation_state != AUTOMATION_PLAY)
			continue;

		float v = d->automation_lane[tick] + (d->automation_lane[next] - d->automation_lane[tick]) * frac;
		drum_param_set01(c, play_target[c], v);
	}
}

void read_drum_ui(void)
{
	/* Performance mode takes the sliders and buttons over entirely and
	 * locks out everything else -- no density editing, voice browsing,
	 * pattern-engine toggle, CV mode, or automation reachable until
	 * VOCTSW flips back. Whichever pattern was already programmed in
	 * edit mode just keeps playing underneath (update_drum_triggers()
	 * isn't touched by this at all); this is a live mixing overlay, not
	 * a pause. */
	static uint8_t was_performance_mode = 0;
	uint8_t now_performance_mode = drum_ui_performance_mode();

	if (now_performance_mode) {
		/* Just switched in from edit mode -- arm soft pickup on every
		 * slider (see level_pickup's doc comment) rather than
		 * letting each one instantly snap the channel's level to
		 * wherever it physically happens to be sitting. */
		if (!was_performance_mode) {
			for (uint8_t c = 0; c < NUM_CHANNELS; c++)
				arm_slider_pickup(&level_pickup[c]);
		}
		was_performance_mode = 1;
		read_performance_controls();
		read_beat_repeat();
		return;
	}
	if (was_performance_mode) {
		/* Just switched back from performance mode -- arm the same
		 * soft pickup in the other direction, on k/density this
		 * time, so the pattern doesn't snap to wherever the slider
		 * happens to be sitting after moving levels around. Also
		 * clear level_pickup: any channel whose slider was
		 * never nudged back to its level in performance mode would
		 * otherwise leave that flag set forever, which is harmless
		 * functionally (read_channel_sliders() never looks at it) but
		 * leaves the shared pickup LED reporting a stale pending state
		 * for a mode that's no longer active. And resync
		 * read_channel_buttons()'s press tracking -- see
		 * channel_buttons_need_resync's doc comment. */
		for (uint8_t c = 0; c < NUM_CHANNELS; c++) {
			arm_slider_pickup(&density_pickup[c]);
			level_pickup[c].pending = 0;
		}
		channel_buttons_need_resync = 1;

		/* A repeat held while flipping back to edit mode ends here --
		 * the encoder it lives on is the step editor in edit mode. */
		if (beat_repeat_engaged) {
			beat_repeat_engaged = 0;
			drum_repeat_request(0, DRUM_REPEAT_DEFAULT_DIV);
		}
	}
	was_performance_mode = 0;

	read_channel_sliders();
	read_channel_buttons();
	read_voice_encoders();
	read_pattern_encoder();
	read_pattern_engine_button();
	read_voice_select_button();
	read_cv_param_mod();
	read_automation();
}

/* ── Clock / trigger ─────────────────────────────────────────────────── */

static void fire(uint8_t chan)
{
	drum_chan[chan].trigger_pending = 1;
	drum_trig_flash[chan] = DRUM_FLASH_TICKS;

	/* Performance-mode mute (see drum_ui_performance_mode()) silences
	 * this channel's audio via the level ramp in oscillator.c, but that
	 * doesn't touch the ENV OUT gate jack at all -- without this check
	 * a muted channel would still pulse CV out on every hit, which
	 * defeats the point of muting it for anything patched from that
	 * jack downstream. */
	if (!drum_chan[chan].muted)
		drum_gate_ticks[chan] = DRUM_GATE_TICKS;

	/* Hi-hat choke group: the closed-hat channel firing always cuts the
	 * open-hat channel dead (or closes it, if its voice has a close()),
	 * same as a real cymbal being one physical object. Channel roles are fixed by category (see kMvpKit), so
	 * this is just the two category indices, not a special case per
	 * voice. */
	if (chan == DRUM_CAT_CLOSED_HAT)
		drum_chan[DRUM_CAT_OPEN_HAT].choke_pending = 1;
}

#define DRUM_HUMANIZE_MAX_DELAY_TICKS	20u		/* ~11ms at the 1.8kHz OSC_TIM rate; late-only, see schedule_pattern_hit() */
#define DRUM_HUMANIZE_VELOCITY_RANGE	0.6f	/* +/- this fraction of gain at humanize=1.0 */

static uint32_t humanize_rng = 0x9E3779B9u;	/* arbitrary nonzero xorshift seed */

static float humanize_rand01(void)
{
	humanize_rng ^= humanize_rng << 13;
	humanize_rng ^= humanize_rng >> 17;
	humanize_rng ^= humanize_rng << 5;
	return (float)(humanize_rng >> 8) / (float)0x00FFFFFFu;
}

/* How many of a channel's per-step ghost values are rerolled each
 * lap -- see mutate_ghost_rand() below. */
#define DRUM_GHOST_MUTATE_CHANCE	0.15f

/* Evolves a channel's ghost values for its next lap rather than
 * replacing them outright: each of the first `num_steps` has only a
 * DRUM_GHOST_MUTATE_CHANCE chance of being rerolled, the rest carry
 * over unchanged. A full reroll every lap is indistinguishable from
 * randomizing every hit fresh each time; this instead reads as one
 * recognizable pattern that slowly drifts, a few steps at a time. */
static void mutate_ghost_rand(o_drum_chan *d, uint8_t num_steps)
{
	for (uint8_t i = 0; i < num_steps && i < sizeof(d->ghost_rand); i++) {
		if (humanize_rand01() < DRUM_GHOST_MUTATE_CHANCE)
			d->ghost_rand[i] = (uint8_t)(humanize_rand01() * 255.0f);
	}
}

/* 0..1: fraction of empty steps that become ghosts. The bottom half of
 * the knob scales with the pattern's own density (so a sparse pattern
 * sprouts proportionally fewer), reaching density_frac at 50%; the top
 * half then opens up from there to every empty step at 100%. */
static float ghost_threshold(const o_drum_chan *d, float density_frac)
{
	float g = d->ghost_amount;
	if (g <= 0.0f || density_frac <= 0.0f)
		return 0.0f;
	if (g <= 0.5f)
		return 2.0f * g * density_frac;
	return density_frac + (1.0f - density_frac) * (2.0f * g - 1.0f);
}

static uint8_t ghost_step(const o_drum_chan *d, uint8_t step, float threshold)
{
	if (step >= sizeof(d->ghost_rand))
		return 0;
	return ((float)d->ghost_rand[step] + 0.5f) / 256.0f < threshold;
}

/* 0..1: how densely packed this channel's own pattern currently is --
 * k/n for Euclid, density/255 for Grids (grids_part >= 0 selects which).
 * Both ghost and chaos scale their probability by this, so a channel
 * with a sparse pattern sprouts proportionally fewer extra/flipped hits,
 * and a fully silent one (k==0 or density==0) sprouts none at all --
 * ghost/chaos are meant to vary a pattern that's there, not invent one
 * out of nothing. */
static float channel_density_frac(const o_drum_chan *d, int8_t grids_part)
{
	if (grids_part >= 0)
		return (float)d->density / 255.0f;
	if (drum_pattern_engine == PATTERN_ENGINE_TURING)
		return (float)d->tm_density / 255.0f;
	return (d->euclid.n > 0) ? (float)d->euclid.k / (float)d->euclid.n : 0.0f;
}

/* A pattern-triggered hit (never a CV-triggered one -- that already has
 * real-world timing) goes through here instead of calling fire()
 * directly. `base_gain` is whatever the pattern engine already decided
 * (Grids' accent or a flat 1.0 for euclidean) -- humanize scales it by
 * a small random amount for velocity variation, and, since there's no
 * way to fire *before* the grid position, adds a small random delay
 * before the hit actually lands so it doesn't read as machine-quantized. */
static void schedule_pattern_hit(uint8_t c, float base_gain)
{
	o_drum_chan *d = &drum_chan[c];

	if (d->humanize <= 0.0f) {
		d->accent_gain = base_gain;
		fire(c);
		return;
	}

	/* Squared rather than linear: most of the knob's travel stays
	 * subtle (a small nudge low/mid), and the effect only really opens
	 * up approaching full -- makes the top end read as distinctly
	 * "loose"/"drunk" rather than a smooth, easy-to-miss ramp. */
	float amount = d->humanize * d->humanize;

	float jitter = (humanize_rand01() * 2.0f - 1.0f) * amount * DRUM_HUMANIZE_VELOCITY_RANGE;
	d->accent_gain = _CLAMP_F(base_gain * (1.0f + jitter), 0.15f, 1.3f);

	uint8_t delay = (uint8_t)(humanize_rand01() * amount * DRUM_HUMANIZE_MAX_DELAY_TICKS);
	if (delay > 0)
		d->fire_delay = delay;
	else
		fire(c);
}

/* ── Pulse clock ─────────────────────────────────────────────────────────
 *
 * Timing is pulse-counted, never predicted (same model as MI Grids): the
 * clock input is 4ppqn, DRUM_BAR_TICKS (32) pulses make one bar, and
 * g_pulse is the index of the most recent pulse since the last reset
 * (pulse 0 = the first edge after a reset, or after power-up). Every
 * pattern position is derived from g_pulse directly -- see
 * pattern_target() -- so nothing accumulates, nothing drifts, and there
 * is no periodic resync to get wrong.
 *
 * The one thing predicted is g_frac, how far through the current pulse
 * we are (elapsed time / last measured pulse interval), used only to
 * place the extra steps of a multiplied rate. It's clamped below 1, so a late (or
 * stopped) clock just holds on the last step instead of running ahead
 * into the next pulse -- the next real edge always gets to land it.
 *
 * Sources: an external clock (CLK jack, or the bus clock if enabled)
 * feeds raw edges from read_ext_clk(). With nothing patched, pulses are
 * synthesized here from the internal tempo instead. */

/* How long a clock edge is held before it's committed as a pulse. The
 * reset input comes in through the ADC path (conditioning at 3kHz) while
 * the clock is a GPIO polled at 7.2kHz, so a reset sent together with
 * its clock edge can land a fraction of a millisecond late. Holding
 * each edge briefly lets that reset still label the edge as pulse 0,
 * rather than the edge playing whatever step came next and the reset
 * then only taking effect one pulse late. Costs this much fixed latency
 * on pattern hits (CV-triggered hits aren't delayed). */
#define DRUM_CLOCK_GRACE_CYCLES		216000u		/* 1ms at 216MHz */

/* A reset that still arrives after the grace period -- slow input
 * filtering on the jack, a slow-rising trigger, ADC/poll latency -- but
 * within this long of the pulse that just played is treated as late for
 * that pulse rather than early for the next one: see
 * relabel_as_downbeat(). A quarter of a pulse, capped: anything later
 * is far more likely a reset sent ahead of the next clock edge. */
#define DRUM_LATE_RESET_MAX_CYCLES	5400000u	/* 25ms */
#define DRUM_CYCLES_PER_LFO_TICK	27000.0f	/* lfos.period[] is in 1/8000s ticks */

/* Reset threshold on the raw (unfiltered) LFO CV reading, with
 * hysteresis -- the FIR-filtered value lags the edge by several ADC
 * samples, which would eat most of the grace period above. */
#define DRUM_RESET_HIGH_THRESH		2248.0f	/* centred on the old 2048 threshold */
#define DRUM_RESET_LOW_THRESH		1848.0f

/* When the last reset edge arrived (ms), for the reset LED -- see
 * drum_ui_reset_led(). */
static volatile uint32_t last_reset_ms = 0;
#define DRUM_RESET_LED_MS	100u

static uint32_t	g_pulse         = 0;
static uint8_t	g_have_pulse    = 0;	/* nothing plays until the first pulse arrives */
static uint8_t	g_reset_armed   = 1;	/* next committed pulse is pulse 0 (armed at boot too) */
static uint32_t	g_pulse_cycles  = 0;	/* DWT timestamp of the latest committed pulse */
static uint32_t	g_period_cycles = 0;	/* interval used to compute g_frac; 0 = unknown */
static uint8_t	g_pulse_from_reset = 0;	/* the current pulse was made pulse 0 by a reset */
static uint8_t	g_pulse_is_restart = 0;	/* the current pulse is the first after the clock (re)started */

/* A late reset while the clock was running: whether it belonged to the
 * pulse that just played or was a "reset on stop" can only be told from
 * the next edge -- see update_pulse_clock(). */
static uint8_t	late_reset_pending = 0;

/* Set by update_pulse_clock() when a late reset turns the new pulse into
 * pulse 1: update_drum_triggers() then marks every channel as having
 * already played pulse 0 in full, so only what pulse 1 itself brings
 * fires. */
static uint8_t	realign_after_late_reset = 0;

/* Which channels played a real (non-ghost) pattern hit during the
 * current pulse, and which must skip their next evaluated step -- both
 * for relabel_as_downbeat(). */
static uint8_t	chan_hit_this_pulse[NUM_CHANNELS];
static uint8_t	relabel_suppress[NUM_CHANNELS];

/* Last target (see pattern_target()) each channel has fired, -1 = none
 * yet. Grids has one shared stepper, so one counter for it. */
static int64_t	chan_fired[NUM_CHANNELS];
static int64_t	grids_fired = -1;

/* Clock divide/multiply as an exact integer ratio mul/div, so pattern
 * positions stay exact integers. LFO_DIVMULTS are all whole multiples
 * or whole divisions; a CV-driven fractional id snaps to the nearest. */
static void rate_ratio(float rate, uint32_t *mul, uint32_t *div)
{
	if (!(rate > 0.0f))
		rate = 1.0f;
	if (rate >= 1.0f) {
		float m = rate + 0.5f;
		*mul = (m > 64.0f) ? 64u : (uint32_t)m;
		*div = 1u;
	} else {
		float d = 1.0f / rate + 0.5f;
		*mul = 1u;
		*div = (d > 1024.0f) ? 1024u : (uint32_t)d;
	}
}

/* floor((g_pulse + frac) * a / b), exactly: the number of grid ticks
 * since the last reset at a rate of a/b ticks per pulse. Grids steps
 * once per tick, euclidean once every DRUM_PULSES_PER_STEP ticks. */
static int64_t pattern_target_at(uint32_t pulse, uint32_t a, uint32_t b, float frac)
{
	uint64_t num = (uint64_t)pulse * a + (uint64_t)(frac * (float)a);
	return (int64_t)(num / b);
}

static int64_t pattern_target(uint32_t a, uint32_t b, float frac)
{
	return pattern_target_at(g_pulse, a, b, frac);
}

/* Fires at most one step per OSC_TIM tick (trigger_pending is a flag,
 * not a counter, so two steps in the same tick would collapse into one
 * hit): catching up after an edge that landed earlier than g_frac
 * predicted just drains over the next few ticks. A jump backwards, or
 * further forwards than any clock could legitimately cause (n or the
 * rate was just edited, or the mode switched), realigns silently
 * rather than bursting through the skipped steps. */
static uint8_t take_due_step(int64_t *fired, int64_t target, uint32_t a, uint32_t b)
{
	if (target <= *fired) {
		*fired = target;
		return 0;
	}
	if (target - *fired > (int64_t)(a / b) + 2) {
		*fired = target;
		return 0;
	}
	(*fired)++;
	return 1;
}

/* A reset that arrived too late to label the first pulse after the
 * clock started (see DRUM_LATE_RESET_MAX_CYCLES) -- a sequencer sending
 * reset alongside its first clock: make the pulse that just played
 * pulse 0 after the fact, and have every channel re-evaluate its step 0
 * right away. A channel whose downbeat is a hit plays it now, a few ms
 * late, instead of the whole kit running a pulse behind (with the first
 * note doubled) until the next reset. A channel that already played a
 * real hit on this pulse skips that re-evaluation, so the downbeat
 * never doubles up. */
static void relabel_as_downbeat(void)
{
	g_pulse = 0;
	g_pulse_from_reset = 1;
	for (uint8_t c = 0; c < NUM_CHANNELS; c++) {
		relabel_suppress[c] = chan_hit_this_pulse[c];
		chan_fired[c] = -1;
	}
	grids_fired = -1;
}

/* Polls the reset input and the clock source, and commits pulses. Pulse
 * 0 restarts every pattern from its own step 0 on that same pulse --
 * the reset itself is silent (like Grids and MIDI Start), it just
 * labels the next pulse as the downbeat. Returns 1 if a pulse was
 * committed this tick. */
static uint8_t update_pulse_clock(void)
{
	static uint32_t	seen_edge_count = 0;
	static uint8_t	edge_pending = 0;
	static uint32_t	pending_cycles = 0;
	static uint8_t	int_running = 0;
	static uint32_t	int_edge_cycles = 0;
	static uint8_t	reset_high = 0;

	uint32_t now = DWT->CYCCNT;
	uint8_t use_edges = jack_plugged(CLK_SENSE) || lfos.use_ext_clock;
	uint8_t reset_edge = 0;

	if (analog_jack_plugged(LFO_CV)) {
		float v = analog[LFO_CV].raw_val;
		if (!reset_high && v > DRUM_RESET_HIGH_THRESH) {
			reset_high = 1;
			reset_edge = 1;
		} else if (reset_high && v < DRUM_RESET_LOW_THRESH) {
			reset_high = 0;
		}
	} else {
		reset_high = 0;
	}

	/* Read count+timestamp as a consistent pair: read_ext_clk() runs in
	 * a higher-priority ISR and can land between the two reads. */
	uint32_t edge_count, edge_cycles;
	do {
		edge_count  = ext_clk_edge_count;
		edge_cycles = ext_clk_edge_cycles;
	} while (edge_count != ext_clk_edge_count);

	uint32_t period = 0;

	if (use_edges) {
		int_running = 0;
		if (edge_count != seen_edge_count) {
			edge_pending   = 1;
			pending_cycles = edge_cycles;
		}
		period = ext_clk_period_cycles;
	} else {
		/* Internal tempo: whatever the global clock's period is (the
		 * last external tempo, or LFO_INIT_PERIOD). A reset restarts
		 * it, so the downbeat lands right now rather than whenever
		 * the free-running internal pulse next comes round. */
		float p = lfos.period[GLO_CLK] * DRUM_CYCLES_PER_LFO_TICK;
		period = (p >= 216000.0f && p < 2.0e9f) ? (uint32_t)p : 216000000u;

		if (!int_running || reset_edge) {
			int_running = 1;
			int_edge_cycles = now;
			edge_pending = 1;
			pending_cycles = now;
		} else if ((now - int_edge_cycles) >= period) {
			int_edge_cycles += period;
			if ((now - int_edge_cycles) >= period)
				int_edge_cycles = now;		/* fell badly behind (tempo change) -- don't burst */
			edge_pending = 1;
			pending_cycles = int_edge_cycles;
		}
	}
	seen_edge_count = edge_count;

	uint8_t committed = 0;

	/* A reset labels the next pulse as the downbeat -- including an edge
	 * still in its grace period. If no edge is pending but one played
	 * only just now, the reset is late for that one instead: see
	 * relabel_as_downbeat(). */
	if (reset_edge) {
		last_reset_ms = HAL_GetTick() / TICKS_PER_MS;
		if (!last_reset_ms)
			last_reset_ms = 1;

		uint32_t window = g_period_cycles ? g_period_cycles / 4u : DRUM_LATE_RESET_MAX_CYCLES;
		if (window > DRUM_LATE_RESET_MAX_CYCLES)
			window = DRUM_LATE_RESET_MAX_CYCLES;

		if (use_edges && !edge_pending && g_have_pulse && !g_pulse_from_reset
		    && (now - g_pulse_cycles) < window) {
			if (g_pulse_is_restart) {
				relabel_as_downbeat();
				committed = 1;		/* so bar-start work (cued mutes) runs for the new downbeat */
			} else {
				/* Mid-run: either late for this pulse, or a "reset on
				 * stop" sent just after the last clock. Decided at the
				 * next edge (see the commit below). */
				late_reset_pending = 1;
			}
		} else {
			g_reset_armed = 1;
		}
	}
	uint32_t grace = use_edges ? DRUM_CLOCK_GRACE_CYCLES : 0u;

	if (edge_pending && (now - pending_cycles) >= grace) {
		edge_pending = 0;
		committed = 1;

		/* First edge after a stop (or ever): more than 1.5 pulses since
		 * the last one, judged against the tempo before this edge. */
		uint8_t restart = !g_have_pulse || g_period_cycles == 0
		               || (pending_cycles - g_pulse_cycles) > g_period_cycles + g_period_cycles / 2u;

		if (late_reset_pending && !g_reset_armed) {
			/* On tempo: the late reset was for the pulse that just
			 * played, so this is pulse 1. After a gap: the clock
			 * stopped in between, so it was a reset on stop and this
			 * is the downbeat. */
			if (restart)
				g_reset_armed = 1;
			else
				realign_after_late_reset = 1;
		}
		late_reset_pending = 0;

		g_pulse_from_reset = g_reset_armed;
		g_pulse_is_restart = restart;
		if (g_reset_armed || !g_have_pulse) {
			g_reset_armed = 0;
			g_pulse = 0;
			for (uint8_t c = 0; c < NUM_CHANNELS; c++)
				chan_fired[c] = -1;
			grids_fired = -1;
		} else if (realign_after_late_reset) {
			g_pulse = 1;
		} else {
			g_pulse++;
		}
		for (uint8_t c = 0; c < NUM_CHANNELS; c++) {
			chan_hit_this_pulse[c] = 0;
			relabel_suppress[c] = 0;
		}
		g_have_pulse    = 1;
		g_pulse_cycles  = pending_cycles;
		g_period_cycles = period;
	}

	if (use_edges)
		g_period_cycles = period;

	return committed;
}

/* Seqlock-published copy of the pulse clock for drum_clock_snapshot():
 * odd seq = an update is in progress. Only OSC_TIM writes; readers are
 * higher-priority ISRs that can interrupt it but never the reverse, so
 * a reader that sees an odd seq just falls back to its last good copy. */
static volatile uint32_t		clk_pub_seq = 0;
static volatile DrumClockSnapshot	clk_pub;

static void publish_clock(void)
{
	clk_pub_seq++;
	clk_pub.pulse         = g_pulse;
	clk_pub.pulse_cycles  = g_pulse_cycles;
	clk_pub.period_cycles = g_period_cycles;
	clk_pub.valid         = g_have_pulse;
	clk_pub_seq++;
}

void drum_clock_snapshot(DrumClockSnapshot *out)
{
	static DrumClockSnapshot last;

	if ((clk_pub_seq & 1u) == 0) {
		last.pulse         = clk_pub.pulse;
		last.pulse_cycles  = clk_pub.pulse_cycles;
		last.period_cycles = clk_pub.period_cycles;
		last.valid         = clk_pub.valid;
	}
	*out = last;
}

static float current_pulse_frac(uint32_t now)
{
	if (!g_have_pulse || g_period_cycles == 0)
		return 0.0f;
	float f = (float)(now - g_pulse_cycles) / (float)g_period_cycles;
	if (f < 0.0f)
		f = 0.0f;
	if (f > 0.999f)
		f = 0.999f;
	return f;
}

/* Grids X/Y CV: the sphere navigate CV (WBROWSE_CV) adds to X and the
 * sphere select CV (WTSEL_CV) to Y -- the same pairing as the encoder
 * (turn = X, push+turn = Y) -- the way the original Grids sums its X/Y
 * CVs with its knobs: the manual position is the base, the CV sweeps
 * from there, clamped at the map's edge. Unplugged (or at 0V) it's
 * exactly the manual setting, and the CV never touches the saved
 * grids_x/y. Computed here in OSC_TIM rather than with the other CV
 * routing on the main loop, so it keeps working in performance mode. */
static uint8_t grids_axis_with_cv(uint8_t manual, uint8_t jack)
{
	if (!analog_jack_plugged(jack))
		return manual;
	float cv01 = _CLAMP_F(analog[jack].lpf_val / 4095.0f, 0.0f, 1.0f);
	return (uint8_t)_CLAMP_I32((int32_t)manual + (int32_t)(cv01 * 255.0f + 0.5f), 0, 255);
}

static void update_grids_xy_cv(void)
{
	grids_x_eff = grids_axis_with_cv(grids_x, WBROWSE_CV);
	grids_y_eff = grids_axis_with_cv(grids_y, WTSEL_CV);
}

/* ── Beat offset ─────────────────────────────────────────────────────────
 *
 * The Transpose CV jack shifts where in the loop the whole kit plays
 * from, for breakbeat-style chops: the clock still decides *when* steps
 * are evaluated, the offset only changes *which* step that is. The jack
 * is +/-5V (see initial_voltage_ranges[] in adc_interface.c): positive
 * moves forward round the bar, negative backward, in slots of one
 * euclidean step (~0.31V), so a chop always lands on the step grid.
 * Slots are centred on their voltage, so noise around 0V stays at no
 * offset, same as unpatched. The clock position itself never moves, so
 * going back to 0V drops straight back into the original place in the
 * bar, and resets, cued mutes, automation and beat repeat are all
 * unaffected. */
#define DRUM_OFFSET_SLOTS		(DRUM_BAR_TICKS / DRUM_PULSES_PER_STEP)
#define DRUM_OFFSET_ZERO		2048.0f	/* 0V */
#define DRUM_OFFSET_SLOT_WIDTH	(2048.0f / (float)DRUM_OFFSET_SLOTS)
#define DRUM_OFFSET_HYST		12.0f	/* ~30mV past a slot's edge before leaving it */

/* Latest offset, in clock pulses (0..DRUM_BAR_TICKS-1; a backward offset
 * wraps to the equivalent forward one). Read off the raw CV rather than
 * lpf_val so that a sample & hold clocked together with the module has
 * the clock edge's grace period (DRUM_CLOCK_GRACE_CYCLES) to settle with
 * as little lag as possible; the hysteresis deals with noise. */
static uint32_t read_beat_offset(void)
{
	static int8_t slot = 0;

	if (analog_jack_plugged(TRANSPOSE_CV) != PRESSED) {
		slot = 0;
		return 0;
	}

	float v = (analog[TRANSPOSE_CV].raw_val - DRUM_OFFSET_ZERO) / DRUM_OFFSET_SLOT_WIDTH;
	float margin = 0.5f + DRUM_OFFSET_HYST / DRUM_OFFSET_SLOT_WIDTH;

	if (v > (float)slot + margin || v < (float)slot - margin) {
		int32_t nearest = (int32_t)(v + (v >= 0.0f ? 0.5f : -0.5f));
		/* A full bar either way would be no offset at all, so the ends
		 * of the range stop one step short of it. */
		slot = (int8_t)_CLAMP_I32(nearest, -(DRUM_OFFSET_SLOTS - 1), DRUM_OFFSET_SLOTS - 1);
	}

	return (uint32_t)((slot + DRUM_OFFSET_SLOTS) % DRUM_OFFSET_SLOTS) * DRUM_PULSES_PER_STEP;
}

uint8_t drum_ui_reset_led(void)
{
	return last_reset_ms && ((HAL_GetTick() / TICKS_PER_MS) - last_reset_ms) < DRUM_RESET_LED_MS;
}

/* CV-triggered hit with velocity from the trigger's height. The ADC can
 * catch a trigger mid-rise on the tick it first crosses the threshold,
 * so the hit waits one OSC_TIM tick (~0.55ms) and uses the higher of
 * the two readings as the trigger's height. */
static void handle_cv_trigger(uint8_t c, float cv, uint8_t rising)
{
	static uint8_t	wait[NUM_CHANNELS];
	static float	peak[NUM_CHANNELS];

	if (wait[c]) {
		wait[c] = 0;
		float h = (cv > peak[c]) ? cv : peak[c];
		float v = (h - DRUM_CV_TRIG_THRESHOLD) / (DRUM_CV_VEL_FULL - DRUM_CV_TRIG_THRESHOLD);
		drum_chan[c].accent_gain = DRUM_CV_VEL_MIN_GAIN
		                         + (1.0f - DRUM_CV_VEL_MIN_GAIN) * _CLAMP_F(v, 0.0f, 1.0f);
		fire(c);
	} else if (rising) {
		peak[c] = cv;
		wait[c] = 1;
	}
}

void update_drum_triggers(void)
{
	static uint8_t	prev_cv_high[NUM_CHANNELS];

	uint8_t pulse = update_pulse_clock();
	float frac = current_pulse_frac(DWT->CYCCNT);
	publish_clock();
	update_grids_xy_cv();

	/* Read once per tick so every channel jumps to the same place. Each
	 * pattern scales it by its own clock rate, as it does the pulse
	 * count, so channels at different rates stay lined up. */
	uint32_t beat_offset = read_beat_offset();

	g_bar_tick = (uint16_t)(g_pulse % DRUM_BAR_TICKS);
	g_clk_frac = frac;

	uint8_t bar_start = pulse && (g_pulse % DRUM_BAR_TICKS) == 0;

	if (bar_start) {
		/* A FINE+press mute toggle cued in performance mode lands here,
		 * on the beat, rather than the instant it was pressed -- see
		 * read_performance_controls(). */
		for (uint8_t c = 0; c < NUM_CHANNELS; c++) {
			if (mute_toggle_pending[c]) {
				mute_toggle_pending[c] = 0;
				drum_chan[c].muted = !drum_chan[c].muted;
			}
		}
	}

	uint8_t realign = pattern_realign_pending;
	pattern_realign_pending = 0;

	/* See realign_after_late_reset: everything up to the end of pulse 0
	 * counts as played, so pulse 1 fires exactly what it would have if
	 * the reset had arrived on time. */
	uint8_t late_reset_realign = realign_after_late_reset;
	realign_after_late_reset = 0;

	/* Grids shares one position across all its parts, so it advances
	 * once here rather than per-channel: one map step per pulse, so all
	 * 32 steps of the drum map play and the pattern loops once per
	 * 32-pulse bar. (The original at 4ppqn moves two steps per pulse and
	 * skips the odd ones -- deliberately not done here.) */
	uint8_t grids_advanced = 0;
	uint8_t grids_new_lap = 0;
	if (drum_pattern_engine == PATTERN_ENGINE_GRIDS && g_have_pulse) {
		uint32_t mul, div;
		rate_ratio(grids_clock_rate, &mul, &div);
		int64_t target = pattern_target(mul, div, frac);
		if (late_reset_realign)
			grids_fired = pattern_target_at(0, mul, div, 0.999f);
		if (realign) {
			grids_fired = target;
		} else if (take_due_step(&grids_fired, target, mul, div)) {
			/* Laps (new perturbation, ghost drift) are counted on the
			 * clock's own position, so they come round once per loop
			 * however the beat offset jumps about; the step played is
			 * the offset one. */
			uint8_t clock_step = (uint8_t)(grids_fired % GRIDS_NUM_STEPS);
			grids_set_step(&grids_state, clock_step);
			grids_new_lap = (clock_step == 0);
			grids_state.step = (uint8_t)((clock_step + beat_offset * mul / div) % GRIDS_NUM_STEPS);
			grids_advanced = 1;
		}
	}

	for (uint8_t c = 0; c < NUM_CHANNELS; c++) {
		o_drum_chan *d = &drum_chan[c];

		/* Runs every tick regardless of engine/branch below, so a
		 * humanize-delayed hit from schedule_pattern_hit() still fires
		 * on schedule even once this loop iteration continues past it. */
		if (d->fire_delay > 0) {
			d->fire_delay--;
			if (d->fire_delay == 0)
				fire(c);
		}

		uint8_t cv_high = 0;
		float cv = 0.0f;

		/* A plugged CV jack takes over as this channel's trigger source
		 * only in DRUM_CV_TARGET_TRIGGER -- any other target is read
		 * elsewhere instead (read_cv_param_mod(), main loop) and leaves
		 * the pattern engine driving triggers normally here. Either way
		 * the pattern keeps advancing underneath, so switching target
		 * or unplugging drops back in sync rather than at a stale step. */
		uint8_t cv_override = (d->cv_mode == DRUM_CV_TARGET_TRIGGER) && analog_jack_plugged(A_VOCT + c);
		if (cv_override) {
			cv = analog[A_VOCT + c].lpf_val / 4095.0f;
			cv_high = (cv > DRUM_CV_TRIG_THRESHOLD);
		}

		uint8_t pattern_hit = 0;
		uint8_t ghost_hit = 0;
		int8_t grids_part = (drum_pattern_engine == PATTERN_ENGINE_GRIDS) ? drum_chan_grids_part(c) : -1;

		if (grids_part >= 0) {
			uint8_t out_level = 0;

			if (grids_advanced) {
				float density_frac = channel_density_frac(d, grids_part);

				/* New lap: drift which steps are ghost hits before
				 * evaluating its first step below, so this lap's ghost
				 * layer is settled up front. */
				if (grids_new_lap)
					mutate_ghost_rand(d, GRIDS_NUM_STEPS);

				/* pattern_chaos itself scaled by density_frac too, same
				 * reasoning as ghost above -- a near-empty pattern
				 * shouldn't get proportionally the same chaos jitter as
				 * a dense one. */
				pattern_hit = grids_step_active(&grids_state, (uint8_t)grids_part, grids_state.step,
				                                grids_x_eff, grids_y_eff, d->density,
				                                (uint8_t)((float)pattern_chaos * density_frac), &out_level);
				/* Ghost: an extra quiet hit on a step Grids itself
				 * didn't fire -- chaos is already baked into
				 * grids_step_active() above, so it doesn't need a
				 * separate roll here the way Euclid does below. */
				if (!pattern_hit && ghost_step(d, grids_state.step, ghost_threshold(d, density_frac)))
					ghost_hit = 1;

				/* Late-reset downbeat this channel already covered --
				 * see relabel_as_downbeat(). */
				if (relabel_suppress[c]) {
					relabel_suppress[c] = 0;
					pattern_hit = 0;
					ghost_hit = 0;
				}
			}

			if (cv_override) {
				/* CV bypasses Grids entirely -- velocity comes from the
				 * trigger's own height instead, and humanize doesn't
				 * apply (real-world timing already). */
				handle_cv_trigger(c, cv, cv_high && !prev_cv_high[c]);
			} else if (pattern_hit) {
				float base_gain = (out_level > GRIDS_ACCENT_LEVEL) ? DRUM_ACCENT_GAIN : DRUM_UNACCENT_GAIN;
				schedule_pattern_hit(c, base_gain);
				chan_hit_this_pulse[c] = 1;
			} else if (ghost_hit) {
				schedule_pattern_hit(c, DRUM_GHOST_GAIN);
			}

			prev_cv_high[c] = cv_high;
			continue;
		}

		/* Euclidean channels: one step every DRUM_PULSES_PER_STEP grid
		 * ticks, wrapping at n (so different n drift against each other
		 * and meet again at the LCM). In Grids mode the two Other
		 * channels, which have no Grids data, run this way too.
		 * Everything is counted from the last reset. */
		uint8_t chaos_flip = 0;
		uint8_t downbeat = 0;
		uint8_t accent = 0;

		if (g_have_pulse) {
			uint32_t n = (uint32_t)d->euclid.n;
			uint32_t mul, div;
			rate_ratio(d->clock_rate, &mul, &div);

			/* This channel's own grid ticks: one per pulse at rate 1,
			 * subdivided/stretched by its rate. */
			int64_t target = pattern_target(mul, div, frac);
			if (late_reset_realign)
				chan_fired[c] = pattern_target_at(0, mul, div, 0.999f);

			if (realign) {
				chan_fired[c] = target;
			} else if (n > 0 && take_due_step(&chan_fired[c], target, mul, div)
			           && (chan_fired[c] % DRUM_PULSES_PER_STEP) == 0) {
				uint32_t clock_step = (uint32_t)((chan_fired[c] / DRUM_PULSES_PER_STEP) % n);
				uint32_t offset_steps = beat_offset * mul / div / DRUM_PULSES_PER_STEP;
				int step = (int)((clock_step + offset_steps) % n);
				d->euclid.current_step = step;

				/* This channel's own pattern is restarting -- drift
				 * which steps are ghost hits for the lap about to
				 * begin, same as Grids does on its own lap wrap (and
				 * likewise counted on the clock's position). The
				 * downbeat accent belongs to the step itself, so it
				 * moves with the beat offset. */
				if (clock_step == 0)
					mutate_ghost_rand(d, (uint8_t)n);
				downbeat = (step == 0);

				if (drum_pattern_engine == PATTERN_ENGINE_TURING) {
					/* Plays if its effective value (see drum_tm_effective())
					 * is under the threshold (unless edited); the strongest
					 * quarter of the playing range accents -- with any
					 * structure dialled in, that's the role's strong beats. Then, as the playhead leaves it, re-rolled
					 * with probability tm_reroll_prob() -- the value used
					 * this pass is already decided, the new one plays next
					 * lap. */
					uint8_t idx = tm_index(&d->euclid, step);
					float t = (float)drum_tm_threshold(d);
					float v = drum_tm_effective(d, step);
					int edit = euclid_step_edit(&d->euclid, step);

					pattern_hit = edit ? (edit > 0) : (v < t);
					accent = !edit && (v * 4.0f < t);

					if (d->tm_change > 0.0f && humanize_rand01() < tm_reroll_prob(d))
						d->tm_value[idx] = (uint8_t)(humanize_rand01() * 255.999f);
				} else {
					pattern_hit = euclid_step_active(&d->euclid, step);
					accent = downbeat;
				}
				ghost_hit = ghost_step(d, (uint8_t)step, ghost_threshold(d, channel_density_frac(d, -1)));

				/* Chaos: symmetric flip of this tick's fire decision --
				 * borrowed from Grids, where a chaos-perturbed level can
				 * land either side of its threshold. An active step can
				 * go silent, a silent one can fire (at DRUM_UNACCENT_GAIN,
				 * not the ghost gain -- this is meant to read as "the
				 * pattern itself varied", not a soft ornament on top of
				 * it, which is ghost's job below). Per-channel, unlike
				 * Grids' one shared pattern_chaos -- see chaos_amount's
				 * doc comment in drum_ui.h. Scaled by this channel's own
				 * density (k/n), same reasoning as ghost -- a near-empty
				 * pattern (k near 0) shouldn't flip nearly as often as a
				 * dense one, and a fully silent one (k==0) never flips. */
				if (d->chaos_amount > 0 && drum_pattern_engine != PATTERN_ENGINE_TURING &&
				    humanize_rand01() < (float)d->chaos_amount / 255.0f * channel_density_frac(d, -1)) {
					pattern_hit = !pattern_hit;
					chaos_flip = 1;
				}

				/* Ghost: an extra quiet hit on a step that still isn't
				 * firing after the chaos flip above -- from the stable,
				 * slowly drifting ghost_rand values, not a fresh roll every
				 * single step. */
				if (pattern_hit)
					ghost_hit = 0;

				/* Late-reset downbeat this channel already covered --
				 * see relabel_as_downbeat(). */
				if (relabel_suppress[c]) {
					relabel_suppress[c] = 0;
					pattern_hit = 0;
					ghost_hit = 0;
				}
			}
		}

		if (cv_override) {
			handle_cv_trigger(c, cv, cv_high && !prev_cv_high[c]);
		} else if (pattern_hit) {
			/* Euclid's own accent: the first step of the pattern
			 * reads as the downbeat and fires loud (Turing: the
			 * loop's strongest steps instead), same binary split
			 * Grids already has -- everything else, including a
			 * chaos-flipped-on step, fires normal. */
			float base_gain = (!chaos_flip && accent) ? DRUM_ACCENT_GAIN : DRUM_UNACCENT_GAIN;
			schedule_pattern_hit(c, base_gain);
			chan_hit_this_pulse[c] = 1;
		} else if (ghost_hit) {
			schedule_pattern_hit(c, DRUM_GHOST_GAIN);
		}

		prev_cv_high[c] = cv_high;
	}
}

/* ── Audio ─────────────────────────────────────────────────────────────── */

/* Own RNG, separate from humanize_rng: everything below runs in the
 * audio ISR, not OSC_TIM, so sharing mutable RNG state across two
 * different interrupt contexts without locking would race. */
static uint32_t render_rng = 0xB5297A4Du;

static float render_rand01(void)
{
	render_rng ^= render_rng << 13;
	render_rng ^= render_rng >> 17;
	render_rng ^= render_rng << 5;
	return (float)(render_rng >> 8) / (float)0x00FFFFFFu;
}

/* Applies each of filter/decay/other's carried-over bipolar offset
 * (-amount..+amount) on top of that param's own base value. The offset
 * itself only gets a fresh roll with probability == its own *_random
 * amount -- so a low amount reads as a mostly-static offset that
 * occasionally nudges, while amount==1.0 rerolls every single hit (the
 * old always-reroll behavior). This both grows the reroll rate and the
 * roll's own range with the knob, same as the TODO asked for ghost
 * notes' bar-to-bar drift to also apply here, just per-hit instead of
 * per-bar. Called right before ops->trigger() below. */
static void apply_random_offsets(uint8_t c)
{
	o_drum_chan *d = &drum_chan[c];
	if (!d->ops)
		return;

	if (d->filter_random > 0.0f) {
		if (render_rand01() < d->filter_random)
			d->filter_offset = (render_rand01() * 2.0f - 1.0f) * d->filter_random;
		else
			d->filter_offset = _CLAMP_F(d->filter_offset, -d->filter_random, d->filter_random);
		d->ops->set_filter(d->state, _CLAMP_F(d->filter + d->filter_offset, 0.0f, 1.0f));
	} else {
		d->filter_offset = 0.0f;
	}
	if (d->decay_random > 0.0f) {
		if (render_rand01() < d->decay_random)
			d->decay_offset = (render_rand01() * 2.0f - 1.0f) * d->decay_random;
		else
			d->decay_offset = _CLAMP_F(d->decay_offset, -d->decay_random, d->decay_random);
		d->ops->set_decay(d->state, _CLAMP_F(d->decay + d->decay_offset, 0.0f, 1.0f));
	} else {
		d->decay_offset = 0.0f;
	}
	if (d->other_random > 0.0f) {
		if (render_rand01() < d->other_random)
			d->other_offset = (render_rand01() * 2.0f - 1.0f) * d->other_random;
		else
			d->other_offset = _CLAMP_F(d->other_offset, -d->other_random, d->other_random);
		d->ops->set_other(d->state, _CLAMP_F(d->other + d->other_offset, 0.0f, 1.0f));
	} else {
		d->other_offset = 0.0f;
	}
}

/* Choke/trigger handling for one channel, once per block. */
static void drum_channel_preroll(uint8_t chan)
{
	o_drum_chan *d = &drum_chan[chan];

	if (!d->ops)
		return;

	if (d->choke_pending) {
		d->choke_pending = 0;
		/* A choke wins over a same-block trigger for this channel --
		 * matches a real hi-hat choke group, where re-striking closed
		 * always cuts an open hit even if it "just" started. */
		d->trigger_pending = 0;
		if (d->ops->close) {
			d->ops->close(d->state);
		} else {
			d->ops->init(d->state);
			push_params(chan, d->ops);
		}
	}

	/* A muted open-hat channel must not open a hat the closed channel is
	 * still playing (see drum_voice_hat.c). */
	if (d->trigger_pending && d->muted && d->ops->close)
		d->trigger_pending = 0;

	if (d->trigger_pending) {
		d->trigger_pending = 0;
		apply_random_offsets(chan);
		if (d->ops->set_velocity)
			d->ops->set_velocity(d->state, d->accent_gain);
		d->ops->trigger(d->state, d->pitch);
	}
}

/* Every channel's hits land before any channel renders: the two hat
 * channels can share one body, which the first of them renders for both. */
void drum_render_begin_block(void)
{
	for (uint8_t c = 0; c < NUM_CHANNELS; c++)
		drum_channel_preroll(c);
}

void drum_render_channel(uint8_t chan, float *out, int n)
{
	o_drum_chan *d = &drum_chan[chan];

	if (!d->ops) {
		memset(out, 0, (size_t)n * sizeof(float));
		return;
	}
	d->ops->render(d->state, out, n);
}

/* Only call when the channel's voice actually implements render_stereo;
 * the mix stage checks first, because a voice without it wants the
 * parity panning instead (see process_audio_block_codec()). */
void drum_render_channel_stereo(uint8_t chan, float *outL, float *outR, int n)
{
	o_drum_chan *d = &drum_chan[chan];

	if (!d->ops || !d->ops->render_stereo) {
		memset(outL, 0, (size_t)n * sizeof(float));
		memset(outR, 0, (size_t)n * sizeof(float));
		return;
	}
	d->ops->render_stereo(d->state, outL, outR, n);
}
