/*
 * drum_voice_capture_kick_live.c
 *
 * Port of capture_kick_pitch_envelope() applied to OS_SC_Kick_Live.wav in
 * drum_prototype/render_wavetable_drums.py: a real captured texture layer
 * (the click/attack, continuous-morph across the source's early frames,
 * high-pass filtered so it only contributes click character) plus a
 * synthesised pitch-enveloped sine (the sustained low thump), summed --
 * not blended -- with separate decay envelopes, since a real kick's low
 * end outlasts its click.
 *
 * The texture layer is read back at the fixed "natural" rate (source_sr /
 * table_len, same as the snare captures) regardless of the kick's own
 * pitch -- only the sub sine's frequency sweeps/settles at the measured
 * settled pitch. sweep_ms/sweep_ratio/click_decay_ms/sub_hp_cutoff are
 * baked from the python reference's own defaults (not exposed as knobs);
 * decay01 scales the sub's body length, other01 the click/body balance.
 *
 * Simplification vs. the python reference: the captured texture layer is
 * NOT whole-buffer RMS-normalised before the highpass (that needs a
 * two-pass, non-streaming render) -- KICK_LIVE_TEXTURE_GAIN is a fixed
 * makeup gain tuned by ear/measurement instead. See drum_capture_dsp.h.
 *
 * -----------------------------------------------------------------------------
 */

#include <math.h>
#include <string.h>

#include "drum_capture_data/capture_kick_live.h"
#include "drum_capture_dsp.h"
#include "drum_fast_math.h"
#include "drum_voice.h"
#include "drum_shared_filter.h"

#define KICK_LIVE_TEXTURE_NATURAL_FREQ (44100.0f / 512.0f)

#define KICK_LIVE_SWEEP_RATIO   3.0f
#define KICK_LIVE_LOG_SWEEP_RATIO 1.0986123f /* logf(KICK_LIVE_SWEEP_RATIO), precomputed: compile-time constant */
#define KICK_LIVE_SWEEP_MS      35.0f
#define KICK_LIVE_DECAY_FLOOR   0.001f
#define KICK_LIVE_SUB_HP_HZ     110.0f
#define KICK_LIVE_TEXTURE_GAIN  0.55f   /* makeup gain, see file header */
#define KICK_LIVE_OUTPUT_GAIN   0.6f    /* headroom: texture+sub can otherwise sum past 1.0 */

#define KICK_LIVE_DUR_MIN 0.25f
#define KICK_LIVE_DUR_MAX 1.4f

#define KICK_LIVE_SUB_MIX_MIN 0.25f
#define KICK_LIVE_SUB_MIX_MAX 0.9f

typedef struct {
	float a;
	float prev_x, prev_y;
} KickLiveHpf;

static void hpf_set(KickLiveHpf *hp, float cutoff_hz)
{
	hp->a = expf(-2.0f * (float)M_PI * cutoff_hz / DRUM_VOICE_SAMPLE_RATE);
}

static float hpf_process1(KickLiveHpf *hp, float x)
{
	float y = hp->a * (hp->prev_y + x - hp->prev_x);
	hp->prev_x = x;
	hp->prev_y = y;
	return y;
}

typedef struct {
	DrumSharedFilter filt;
	KickLiveHpf hpf;

	float texture_phase;
	int   texture_sample_idx;
	float texture_phase_inc;

	float sub_phase;   /* turns, 0..1 */
	int   sample_idx;
	int   n_samples;
	int   sweep_n_samples;

	float click_env, click_mul;
	float sub_env, sub_mul;

	float duration_s;  /* from set_decay */
	float sub_mix;     /* from set_other */
} KickLiveState;

static void kick_live_init(void *state_v)
{
	KickLiveState *st = (KickLiveState *)state_v;
	memset(st, 0, sizeof(*st));
	drum_shared_filter_init(&st->filt);
	hpf_set(&st->hpf, KICK_LIVE_SUB_HP_HZ);
	st->duration_s = CAPTURE_KICK_LIVE_TOTAL_DURATION_S;
	st->sub_mix = 1.3f;
}

static void kick_live_trigger(void *state_v, float pitch)
{
	(void)pitch; /* captured single-morph voice has no per-note transposition input */
	KickLiveState *st = (KickLiveState *)state_v;

	st->texture_phase = 0.0f;
	st->texture_sample_idx = 0;
	st->texture_phase_inc = KICK_LIVE_TEXTURE_NATURAL_FREQ * (float)DRUM_CAPTURE_TABLE_LEN / DRUM_VOICE_SAMPLE_RATE;

	st->sub_phase = 0.0f;
	st->sample_idx = 0;
	st->n_samples = (int)(st->duration_s * DRUM_VOICE_SAMPLE_RATE);
	if (st->n_samples < 1) st->n_samples = 1;
	st->sweep_n_samples = (int)(KICK_LIVE_SWEEP_MS / 1000.0f * DRUM_VOICE_SAMPLE_RATE);

	st->click_env = 1.0f;
	/* click decays over CAPTURE_KICK_LIVE_CLICK_DECAY_MS, independent of body duration */
	int click_n = (int)(CAPTURE_KICK_LIVE_CLICK_DECAY_MS / 1000.0f * DRUM_VOICE_SAMPLE_RATE);
	if (click_n < 1) click_n = 1;
	st->click_mul = powf(KICK_LIVE_DECAY_FLOOR, 1.0f / (float)click_n);

	st->sub_env = 1.0f;
	st->sub_mul = powf(KICK_LIVE_DECAY_FLOOR, 1.0f / (float)st->n_samples);

	hpf_set(&st->hpf, KICK_LIVE_SUB_HP_HZ);
	st->hpf.prev_x = 0.0f;
	st->hpf.prev_y = 0.0f;
}

static void kick_live_render(void *state_v, float *out, int n)
{
	KickLiveState *st = (KickLiveState *)state_v;

	for (int i = 0; i < n; i++) {
		if (st->sample_idx >= st->n_samples) {
			out[i] = 0.0f;
			continue;
		}

		float texture = drum_capture_morph_step(&kCaptureKickLiveTables[0][0], CAPTURE_KICK_LIVE_N_FRAMES,
		                                         st->texture_phase_inc, st->n_samples,
		                                         &st->texture_phase, &st->texture_sample_idx);
		texture = hpf_process1(&st->hpf, texture) * KICK_LIVE_TEXTURE_GAIN;

		float freq;
		if (st->sample_idx < st->sweep_n_samples) {
			float frac = (float)st->sample_idx / (float)(st->sweep_n_samples > 1 ? st->sweep_n_samples - 1 : 1);
			freq = CAPTURE_KICK_LIVE_SETTLED_HZ * drum_fast_expf(KICK_LIVE_LOG_SWEEP_RATIO * (1.0f - frac));
		} else {
			freq = CAPTURE_KICK_LIVE_SETTLED_HZ;
		}
		st->sub_phase += freq / DRUM_VOICE_SAMPLE_RATE;
		if (st->sub_phase >= 1.0f) st->sub_phase -= 1.0f;
		float sub = drum_fast_sin_turns(st->sub_phase);

		out[i] = (texture * st->click_env + st->sub_mix * sub * st->sub_env) * KICK_LIVE_OUTPUT_GAIN;

		st->click_env *= st->click_mul;
		st->sub_env *= st->sub_mul;
		st->sample_idx++;
	}

	drum_shared_filter_process(&st->filt, out, n);
}

static void kick_live_set_filter(void *state_v, float cutoff01)
{
	KickLiveState *st = (KickLiveState *)state_v;
	drum_shared_filter_set_cutoff(&st->filt, cutoff01);
}

static void kick_live_set_decay(void *state_v, float decay01)
{
	KickLiveState *st = (KickLiveState *)state_v;
	if (decay01 < 0.0f) decay01 = 0.0f;
	if (decay01 > 1.0f) decay01 = 1.0f;
	st->duration_s = KICK_LIVE_DUR_MIN + decay01 * (KICK_LIVE_DUR_MAX - KICK_LIVE_DUR_MIN);
}

static void kick_live_set_other(void *state_v, float other01)
{
	KickLiveState *st = (KickLiveState *)state_v;
	if (other01 < 0.0f) other01 = 0.0f;
	if (other01 > 1.0f) other01 = 1.0f;
	st->sub_mix = KICK_LIVE_SUB_MIX_MIN + other01 * (KICK_LIVE_SUB_MIX_MAX - KICK_LIVE_SUB_MIX_MIN);
}

const DrumVoiceOps drum_voice_capture_kick_live = {
	.init       = kick_live_init,
	.trigger    = kick_live_trigger,
	.render     = kick_live_render,
	.set_filter = kick_live_set_filter,
	.set_decay  = kick_live_set_decay,
	.set_other  = kick_live_set_other,
	.state_size = sizeof(KickLiveState),
};
