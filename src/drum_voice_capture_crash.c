/*
 * drum_voice_capture_crash.c
 *
 * Port of capture_crash_hybrid() from
 * drum_prototype/render_wavetable_drums.py: a one-shot captured wavetable
 * transient (DelugeMicKit_Crash.wav sliced into 16 tables, played once via
 * continuous morph -- never looped, so no fixed-loop periodicity) that
 * crossfades into a calibrated tail made of 9 noise bands (each with its
 * own fitted level/decay, CAPTURE_CRASH_Band in
 * inc/drum_capture_data/capture_crash.h) plus 6 narrow resonant "modes"
 * (real ringing measured in the source recording) riding on top.
 *
 * The tail bands/modes run (and their envelopes decay) from note-on
 * onward, same as the python reference -- they're just not audible in the
 * mix until the transient crossfades out, exactly matching
 * capture_crash_hybrid's own out[:t_start]/ramp/tail structure.
 *
 * Simplification vs. the python reference: python calibrates each band's
 * absolute level by measuring its own filtered-noise baseline via STFT and
 * correcting for it; this firmware version uses the fitted level_db0
 * directly as a linear gain (see drum_capture_dsp.h's
 * drum_capture_noise_band_init) and relies on one tuned CAPTURE_CRASH_GAIN
 * makeup constant instead -- the relative shape across bands/modes (which
 * carries the actual timbre) is preserved; only the exact absolute-level
 * calibration is approximated.
 *
 * -----------------------------------------------------------------------------
 */

#include <math.h>
#include <string.h>

#include "drum_capture_data/capture_crash.h"
#include "drum_capture_dsp.h"
#include "drum_voice.h"
#include "drum_shared_filter.h"

#define CRASH_TRANSIENT_FREQ    150.0f  /* one-shot playback pitch, a chosen Hz, not source-rate-derived */
#define CRASH_TRANSIENT_MS      45.0f
#define CRASH_XFADE_MS          25.0f

#define CRASH_DEFAULT_DURATION_S 1.0f   /* ~source (0.82s) * 1.1, capped */
#define CRASH_DUR_MIN 0.4f
#define CRASH_DUR_MAX 2.0f

/* other01 -> "size": shifts the transient pitch and every band/mode
 * center freq together, same convention as drum_voice_mpump_crash.c's
 * crash_set_other (small/bright <-> big/dark). */
#define CRASH_FREQ_SCALE_MIN 0.6f
#define CRASH_FREQ_SCALE_MAX 1.8f

#define CRASH_MODE_Q 25.0f          /* matches capture_crash_hybrid's biquad_bandpass_signal(..., q=25) */
#define CRASH_MODE_PROMINENCE_SCALE 1.0f /* hand-verified modes, used as-is (unlike the auto-fit crash_shiny) */

#define CRASH_GAIN 0.5f             /* makeup gain, see file header */

typedef struct {
	DrumSharedFilter filt;

	float transient_phase;
	int   transient_sample_idx;
	float transient_phase_inc;
	int   n_transient_only;
	int   n_transient_xfade_end;

	DrumCaptureNoiseBand bands[CAPTURE_CRASH_NUM_BANDS];
	DrumCaptureNoiseBand modes[CAPTURE_CRASH_NUM_MODES];

	int sample_idx;
	int n_samples;

	float duration_s;   /* from set_decay */
	float freq_scale;   /* from set_other */
} CaptureCrashState;

static float interp_linear(float x, const float *xs, const float *ys, int n)
{
	if (x <= xs[0]) return ys[0];
	if (x >= xs[n - 1]) return ys[n - 1];
	for (int i = 0; i < n - 1; i++) {
		if (x >= xs[i] && x <= xs[i + 1]) {
			float t = (x - xs[i]) / (xs[i + 1] - xs[i]);
			return ys[i] + t * (ys[i + 1] - ys[i]);
		}
	}
	return ys[n - 1];
}

static void crash_init(void *state_v)
{
	CaptureCrashState *st = (CaptureCrashState *)state_v;
	memset(st, 0, sizeof(*st));
	drum_shared_filter_init(&st->filt);
	st->duration_s = CRASH_DEFAULT_DURATION_S;
	st->freq_scale = 1.0f;
}

static void crash_trigger(void *state_v, float pitch)
{
	(void)pitch; /* captured single-morph voice has no per-note transposition input */
	CaptureCrashState *st = (CaptureCrashState *)state_v;

	float band_centers[CAPTURE_CRASH_NUM_BANDS];
	float band_levels[CAPTURE_CRASH_NUM_BANDS];
	float band_rates[CAPTURE_CRASH_NUM_BANDS];
	for (int i = 0; i < CAPTURE_CRASH_NUM_BANDS; i++) {
		band_centers[i] = 0.5f * (kCaptureCrashBands[i].lo_hz + kCaptureCrashBands[i].hi_hz);
		band_levels[i]  = kCaptureCrashBands[i].level_db0;
		band_rates[i]   = kCaptureCrashBands[i].rate_db_per_sec;
	}

	float rate_scale = CRASH_DEFAULT_DURATION_S / st->duration_s;

	st->transient_phase = 0.0f;
	st->transient_sample_idx = 0;
	float freq = CRASH_TRANSIENT_FREQ * st->freq_scale;
	st->transient_phase_inc = freq * (float)DRUM_CAPTURE_TABLE_LEN / DRUM_VOICE_SAMPLE_RATE;
	st->n_transient_only = (int)(CRASH_TRANSIENT_MS / 1000.0f * DRUM_VOICE_SAMPLE_RATE);
	st->n_transient_xfade_end = st->n_transient_only + (int)(CRASH_XFADE_MS / 1000.0f * DRUM_VOICE_SAMPLE_RATE);

	for (int i = 0; i < CAPTURE_CRASH_NUM_BANDS; i++) {
		float center = band_centers[i] * st->freq_scale;
		if (i == 0) {
			drum_capture_biquad_set_lowpass(&st->bands[i].bq, kCaptureCrashBands[i].hi_hz * st->freq_scale, 0.707f);
		} else {
			float width = (kCaptureCrashBands[i].hi_hz - kCaptureCrashBands[i].lo_hz) * st->freq_scale;
			float q = center / width;
			drum_capture_biquad_set_bandpass(&st->bands[i].bq, center, q);
		}
		drum_capture_noise_band_init(&st->bands[i], 1000u + (uint32_t)i, band_levels[i], band_rates[i] * rate_scale);
	}

	for (int i = 0; i < CAPTURE_CRASH_NUM_MODES; i++) {
		float mf = kCaptureCrashModes[i].freq_hz * st->freq_scale;
		float local_level = interp_linear(kCaptureCrashModes[i].freq_hz, band_centers, band_levels, CAPTURE_CRASH_NUM_BANDS);
		float local_rate  = interp_linear(kCaptureCrashModes[i].freq_hz, band_centers, band_rates, CAPTURE_CRASH_NUM_BANDS);
		float level_db0 = local_level + kCaptureCrashModes[i].prominence_db * CRASH_MODE_PROMINENCE_SCALE;

		drum_capture_biquad_set_bandpass(&st->modes[i].bq, mf, CRASH_MODE_Q);
		drum_capture_noise_band_init(&st->modes[i], 2000u + (uint32_t)i, level_db0, local_rate * rate_scale);
	}

	st->sample_idx = 0;
	st->n_samples = (int)(st->duration_s * DRUM_VOICE_SAMPLE_RATE);
	if (st->n_samples < 1) st->n_samples = 1;
}

static void crash_render(void *state_v, float *out, int n)
{
	CaptureCrashState *st = (CaptureCrashState *)state_v;

	for (int i = 0; i < n; i++) {
		if (st->sample_idx >= st->n_samples) {
			out[i] = 0.0f;
			continue;
		}

		float tail = 0.0f;
		for (int b = 0; b < CAPTURE_CRASH_NUM_BANDS; b++)
			tail += drum_capture_noise_band_process1(&st->bands[b]);
		for (int m = 0; m < CAPTURE_CRASH_NUM_MODES; m++)
			tail += drum_capture_noise_band_process1(&st->modes[m]);

		float value;
		if (st->sample_idx < st->n_transient_only) {
			float transient = drum_capture_morph_step(&kCaptureCrashTables[0][0], CAPTURE_CRASH_N_FRAMES,
			                                           st->transient_phase_inc, st->n_transient_xfade_end,
			                                           &st->transient_phase, &st->transient_sample_idx);
			value = transient;
		} else if (st->sample_idx < st->n_transient_xfade_end) {
			float transient = drum_capture_morph_step(&kCaptureCrashTables[0][0], CAPTURE_CRASH_N_FRAMES,
			                                           st->transient_phase_inc, st->n_transient_xfade_end,
			                                           &st->transient_phase, &st->transient_sample_idx);
			float ramp = (float)(st->sample_idx - st->n_transient_only) /
			             (float)(st->n_transient_xfade_end - st->n_transient_only);
			value = transient * (1.0f - ramp) + tail * ramp;
		} else {
			value = tail;
		}

		out[i] = value * CRASH_GAIN;
		st->sample_idx++;
	}

	drum_shared_filter_process(&st->filt, out, n);
}

static void crash_set_filter(void *state_v, float cutoff01)
{
	CaptureCrashState *st = (CaptureCrashState *)state_v;
	drum_shared_filter_set_cutoff(&st->filt, cutoff01);
}

static void crash_set_decay(void *state_v, float decay01)
{
	CaptureCrashState *st = (CaptureCrashState *)state_v;
	if (decay01 < 0.0f) decay01 = 0.0f;
	if (decay01 > 1.0f) decay01 = 1.0f;
	st->duration_s = CRASH_DUR_MIN + decay01 * (CRASH_DUR_MAX - CRASH_DUR_MIN);
}

static void crash_set_other(void *state_v, float other01)
{
	CaptureCrashState *st = (CaptureCrashState *)state_v;
	if (other01 < 0.0f) other01 = 0.0f;
	if (other01 > 1.0f) other01 = 1.0f;
	st->freq_scale = CRASH_FREQ_SCALE_MIN + other01 * (CRASH_FREQ_SCALE_MAX - CRASH_FREQ_SCALE_MIN);
}

const DrumVoiceOps drum_voice_capture_crash = {
	.init       = crash_init,
	.trigger    = crash_trigger,
	.render     = crash_render,
	.set_filter = crash_set_filter,
	.set_decay  = crash_set_decay,
	.set_other  = crash_set_other,
	.state_size = sizeof(CaptureCrashState),
};
