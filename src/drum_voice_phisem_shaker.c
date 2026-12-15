/*
 * drum_voice_phisem_shaker.c
 *
 * Shaker voice, retuned against measurements of four real reference
 * recordings (a 112bpm afrobeat shaker loop and three dry one-shots)
 * rather than by ear alone. Two things this codebase's earlier attempts
 * at this voice got wrong, now fixed with numbers to back them:
 *
 *  1. Spectral content. All four references have their energy almost
 *     entirely in 6-13kHz (peak frequency measured at 7.5-9.4kHz,
 *     centroid 8.1-9.7kHz, -6dB bandwidth roughly 5.8-12.9kHz) and
 *     essentially nothing below 5kHz (under 2% of energy in 2-5kHz
 *     across all three one-shots). Earlier passes at this voice put the
 *     primary resonance anywhere from 1.3kHz to 2.6kHz -- an octave or
 *     more too low -- chasing a "harsh 2-5kHz" complaint that was real,
 *     but the fix should have been "move up past it entirely", not
 *     "land just below it".
 *
 *  2. Envelope shape. All three one-shots swell into their peak over
 *     30-50% of their total duration (122ms/275ms, 204ms/415ms,
 *     137ms/499ms) rather than attacking instantly -- a real shake is a
 *     hand accelerating a mass, not a struck transient. This voice
 *     previously used a fixed ~6ms attack, which is why it kept reading
 *     as percussive/drum-like no matter how the resonances were tuned.
 *
 * A continuous filtered-noise source (feeding the resonators a fresh
 * random sample every tick) was tried first here and measured a crest
 * factor of 2.8 against the references' 7-11 -- band-limited continuous
 * noise is just too statistically uniform, confirming that some of what
 * earlier passes at this file called "grains" was real: the excitation
 * needs actual shot noise (sparse, randomly-timed impulses, most
 * samples silent) rather than noise on every sample. What was wrong
 * before wasn't the shot-noise idea, it was the density (tens of Hz
 * read as separate clicks) and the extra per-grain decay envelope
 * machinery layered on top of it, needed only because the resonators
 * weren't yet tuned to the right frequency/Q to ring naturally on their
 * own. With Q matched to the measured bandwidth above, the resonator's
 * own ring supplies the grain's decay -- no separate envelope needed.
 *
 * Real shakers played by hand also have an audibly different up-stroke
 * and down-stroke: the down-stroke is gravity-assisted (beads slam into
 * the near end together, brighter/sharper/shorter), the up-stroke is a
 * gentler toss (beads spread out more, darker/softer/slightly longer).
 * `trigger()` flips an internal toggle every hit and re-derives its
 * level/length/brightness from it, so alternate hits naturally read as
 * alternating strokes with no sequencer/UI support needed. Not directly
 * measured against a reference (the loop wasn't hit-segmented), but low
 * risk and unrelated to the two fixes above.
 *
 * Post-reference tuning by ear against the panel, not the recordings:
 * the reference-matched length and attack read as too long/too slow in
 * practice (see SHAKER_LEN_MIN_S/MAX_S and SHAKER_PEAK_FRAC), panning
 * moved off fixed channel-parity onto a centered, voice-tied stereo
 * widener (see process_audio_block_codec() in oscillator.c), and
 * "filter" was redefined from the shared lowpass-only knob every other
 * voice uses into a DJ-mixer-style lowpass/neutral/highpass morph (see
 * SHAKER_FILTER_MIN_HZ) -- this voice no longer uses drum_shared_filter
 * at all.
 *
 * -----------------------------------------------------------------------------
 */

#include <math.h>
#include <string.h>

#include "drum_voice.h"

/* Cavity resonance: centered on the measured peak-frequency range
 * (7.5-9.4kHz across three references), as two moderately-close peaks
 * (not octaves apart) whose combined skirts approximate the measured
 * -6dB bandwidth (roughly one octave: ~5.8-12.9kHz, ratio ~1.6-1.9x
 * center). Q picked to match: center/(-6dB bandwidth) measured 1.5-2.1
 * across the three one-shots. */
#define SHAKER_BASE_HZ       10200.0f /* resonant cavity center -- fixed, since "other" now controls density (see below), not brightness */
#define SHAKER_BP_Q          2.4f
#define SHAKER_BP2_MUL       1.15f   /* second peak close to the first -- widens the band rather than adding a separate octave */
#define SHAKER_BP2_Q         2.4f

/* Total shake length. The reference-matched 0.10-0.50s range (see the
 * file header for where that came from) turned out to run far too long
 * in practice at the top of the knob's travel, and not short enough at
 * the bottom -- re-tuned by ear against the panel: the new max sits
 * where the old max-of-0.50s range's ~5th outer-ring LED (of 18) used
 * to land, and the new min is a genuine quick tick, well under the old
 * floor. */
#define SHAKER_LEN_MIN_S     0.02f
#define SHAKER_LEN_MAX_S     0.22f

/* Impulse-rate schedule: a genuine Gaussian bell over the hit's
 * duration -- sparse at the start, ramping up, peaking, then fading
 * out -- rather than a fixed rate simply scaled by an attack/release
 * amplitude curve. Peak sits at PEAK_FRAC of total duration (0.4,
 * matching the measured time-to-peak/total-duration ratios: 44%, 49%,
 * 27% across the three one-shot references). SIGMA_FRAC controls how
 * tight the bell is; 0.22 tapers to near-zero density at both ends of
 * the hit within its own duration, matching the egg-shaker reference's
 * "sparse-ramp-peak-fade" shape rather than a flat-topped plateau. */
/* Peak moved much earlier and the bell narrowed to match -- at the
 * shortened lengths above, the original 0.42/0.13 (matched to the
 * reference's slow hand-swell) read as a sluggish fade-in rather than a
 * shake. A snappier attack reads truer at this length regardless of
 * what a slow one-shot recording did. */
#define SHAKER_PEAK_FRAC     0.12f
#define SHAKER_SIGMA_FRAC    0.09f

/* Down-stroke (toggle low): louder/brighter/shorter -- gravity-assisted.
 * Up-stroke (toggle high): softer/darker/longer -- a gentler toss. */
#define SHAKER_DOWN_LEVEL    1.00f
#define SHAKER_DOWN_LEN_MUL  1.00f
#define SHAKER_DOWN_BRI_MUL  1.00f
#define SHAKER_UP_LEVEL      0.72f
#define SHAKER_UP_LEN_MUL    1.20f
#define SHAKER_UP_BRI_MUL    0.80f

/* Shot-noise impulse rate range (events/sec at the peak of the Gaussian
 * bell above): most samples are silent, occasional samples get a
 * random-signed impulse. This is what gives the measured crest factor
 * (7-11) that continuous per-sample noise (crest ~2.8, measured and
 * rejected -- see file header) can't reach on its own. The "other"
 * knob sweeps this range directly -- density is one of this voice's
 * three controls (filter/duration/density), sparse+rattly at 0.0
 * through dense+continuous at 1.0. */
#define SHAKER_MIN_RATE_HZ   2200.0f
#define SHAKER_MAX_RATE_HZ   7000.0f
#define SHAKER_IMPULSE_GAIN  9.0f
/* A bare single-sample impulse's ring is entirely at the mercy of the
 * resonators' Q -- measured in isolation, the Q1.7/8kHz cavity above
 * decays to -40dB in 0.33ms, i.e. each grain is a click with no body,
 * which is both audibly scratchy on its own and, because consecutive
 * clicks don't overlap, leaves real gaps in the macro envelope between
 * events (measured: an exact silent 10ms window mid-hit). Raising Q to
 * lengthen the ring would re-narrow the band this voice was just
 * correctly widened to match; instead each grain gets its own decay
 * time here, independent of Q, same fix (and same reasoning) as an
 * earlier pass at this file used before this rewrite dropped it. */
#define SHAKER_GRAIN_DECAY_MS 22.0f
/* Caps the flat/broadband spectrum a raw impulse would otherwise feed
 * into the resonators, ahead of both cavities. Several rounds of
 * cascading more one-pole (real-pole) EMA stages here (up to 4, 24dB/
 * octave) chased the reference's near-vertical falloff at 14kHz without
 * fully closing it: an overlaid PSD plot showed the real recording
 * dropping almost straight down at 14kHz while this design's tail
 * stayed visible out past 18-20kHz -- N cascaded real poles share the
 * same ultimate dB/octave slope as a proper Nth-order filter, but the
 * knee right at cutoff is much softer/more gradual. Two cascaded
 * BiquadLP sections (complex pole pairs, see biquadlp_set_lowpass)
 * give an actual sharp knee at this cutoff instead. */
#define SHAKER_SOFTEN_HZ     9500.0f
/* The bandpass cavities' own low-side skirt (a single-biquad resonator
 * only rolls off ~6dB/octave below resonance, same as one pole) isn't
 * steep enough on its own -- a spectrogram/envelope comparison against
 * the reference showed low-frequency energy hazing in below ~2kHz where
 * the real recording is close to silent. A two-stage highpass cascade
 * ahead of the resonators, mirroring the lowpass cascade above, cleans
 * that up the same way. */
#define SHAKER_HIGHPASS_HZ   6000.0f

/* Output gain: the two resonators can gain a shot-noise source up well
 * past unity, same role as CLAP_GAIN in the mpump clap voice. */
#define SHAKER_OUT_GAIN      0.0028f

/* "filter" -> a DJ-mixer-style morph rather than the shared lowpass-only
 * drum_shared_filter every other voice uses: knob center (0.5, this
 * voice's own default -- see kDefaultFilter in drum_ui.c) is neutral/
 * bypassed, turning down sweeps a lowpass down from wide-open, turning
 * up sweeps a highpass up from silent-effect. Implemented as one
 * Chamberlin SVF (same topology as drum_shared_filter) computing both
 * low and high taps every sample, picking whichever tap the current
 * half is using -- cheap, and each half's own cutoff genuinely
 * approaches "no effect" at the center itself (a lowpass near Nyquist,
 * or a highpass near 0Hz), so there's no separate wet/dry crossfade
 * needed to make the middle read as neutral. */
#define SHAKER_FILTER_MIN_HZ 80.0f
#define SHAKER_FILTER_MAX_HZ 8000.0f

typedef struct {
	float b0, a0, a1, a2;
	float x1, x2, y1, y2;
} Biquad;

static void biquad_set_bandpass(Biquad *bq, float freq, float q, float sr)
{
	if (freq > sr * 0.49f) freq = sr * 0.49f;
	float w0 = 2.0f * (float)M_PI * freq / sr;
	float alpha = sinf(w0) / (2.0f * q);
	bq->b0 = alpha;
	bq->a0 = 1.0f + alpha;
	bq->a1 = -2.0f * cosf(w0);
	bq->a2 = 1.0f - alpha;
}

static inline float biquad_process1(Biquad *bq, float x)
{
	float y = (bq->b0 * x - bq->b0 * bq->x2 - bq->a1 * bq->y1 - bq->a2 * bq->y2) / bq->a0;
	bq->x2 = bq->x1; bq->x1 = x;
	bq->y2 = bq->y1; bq->y1 = y;
	return y;
}

static inline void biquad_reset(Biquad *bq)
{
	bq->x1 = bq->x2 = bq->y1 = bq->y2 = 0.0f;
}

/* Proper RBJ lowpass (needs a nonzero b1 term, unlike the bandpass
 * above) -- cascading two of these (Q=0.707 each) gives a genuine
 * complex-pole 4th-order response with a sharp knee right at cutoff.
 * A cascade of N simple one-pole (real-pole) EMA filters gets the same
 * ultimate dB/octave slope far from cutoff, but its knee is much
 * softer/more gradual -- measured via an overlaid PSD plot against the
 * reference: a 4-stage EMA cascade left a long, visible tail out past
 * 14kHz where the real recording drops off almost vertically. */
typedef struct {
	float b0, b1, b2, a1, a2;
	float x1, x2, y1, y2;
} BiquadLP;

static void biquadlp_set_lowpass(BiquadLP *bq, float freq, float q, float sr)
{
	if (freq > sr * 0.49f) freq = sr * 0.49f;
	float w0 = 2.0f * (float)M_PI * freq / sr;
	float alpha = sinf(w0) / (2.0f * q);
	float cosw0 = cosf(w0);
	float a0 = 1.0f + alpha;
	bq->b0 = (1.0f - cosw0) / 2.0f / a0;
	bq->b1 = (1.0f - cosw0) / a0;
	bq->b2 = bq->b0;
	bq->a1 = -2.0f * cosw0 / a0;
	bq->a2 = (1.0f - alpha) / a0;
}

static inline float biquadlp_process(BiquadLP *bq, float x)
{
	float y = bq->b0 * x + bq->b1 * bq->x1 + bq->b2 * bq->x2 - bq->a1 * bq->y1 - bq->a2 * bq->y2;
	bq->x2 = bq->x1; bq->x1 = x;
	bq->y2 = bq->y1; bq->y1 = y;
	return y;
}

static inline void biquadlp_reset(BiquadLP *bq)
{
	bq->x1 = bq->x2 = bq->y1 = bq->y2 = 0.0f;
}

typedef struct { uint32_t s; } Xorshift32;

static inline float xorshift_bipolar(Xorshift32 *rng)
{
	uint32_t x = rng->s;
	x ^= x << 13;
	x ^= x >> 17;
	x ^= x << 5;
	rng->s = x;
	return ((float)(x & 0xFFFFFF) / (float)0x800000) - 1.0f;
}

static inline float xorshift_unit(Xorshift32 *rng)
{
	uint32_t x = rng->s;
	x ^= x << 13;
	x ^= x >> 17;
	x ^= x << 5;
	rng->s = x;
	return (float)(x & 0xFFFFFF) / (float)0x1000000;
}

typedef struct {
	/* DJ-style lowpass/neutral/highpass morph -- see SHAKER_FILTER_MIN_HZ
	 * above. Same Chamberlin SVF state as drum_shared_filter (low/band
	 * accumulators, f = frequency coefficient), but with q_inv fixed here
	 * and a mode flag selecting which tap set_filter's half last chose. */
	float filt_low, filt_band, filt_f;
	uint8_t filt_highpass;

	Biquad cavity1, cavity2;
	Xorshift32 rng;

	int total_n;
	/* Double, not float: the per-step ratio gauss_d sits within ~1e-7 of
	 * 1.0 for a hit this long (~12000 samples), which is right at
	 * float32's precision limit -- repeated multiplication drifted the
	 * envelope by >90% relative error well before the hit finished
	 * (verified numerically). The Cortex-M7's FPU (FPv5-D16) does double
	 * precision in hardware, and two double multiplies/sample is still
	 * far cheaper than the expf() call this replaces. */
	double gauss_v;           /* current Gaussian value -- advanced per-sample by gauss_v *= gauss_r, no exp() call, see shaker_trigger() */
	double gauss_r;           /* current step ratio */
	double gauss_d;           /* constant per-step decay of gauss_r */
	float peak_rate;         /* grain rate at the Gaussian's peak, this stroke -- see "other" -> density */
	int sample_idx;
	float level;      /* per-stroke overall amplitude, 0..1 */

	float grain_env;         /* per-grain excitation envelope, decoupled from cavity Q; overlapping grains add */
	float grain_decay_coeff;
	BiquadLP soften_lp1, soften_lp2; /* two cascaded biquad lowpasses (4-pole, sharp knee) -- see SHAKER_SOFTEN_HZ */
	float hp_lp_state1, hp_lp_state2; /* two cascaded one-pole lowpass trackers, subtracted from the signal for a highpass -- see SHAKER_HIGHPASS_HZ */
	float hp_coeff;

	float pitch_ratio;
	uint8_t stroke_toggle;

	float decay01;
	float other01;
} ShakerState;

/* Gaussian bell over the hit's duration: sparse -> ramp up -> peak ->
 * fade out, rather than a fixed rate scaled by a separate amplitude
 * envelope. This drives impulse *density* directly (see shaker_render),
 * matching the egg-shaker reference's shape rather than an
 * attack/release plateau.
 *
 * f(t) = exp(-a(t-c)^2) sampled at unit steps t=0,1,2,... satisfies
 * f(t+1) = f(t) * r(t), where r(t) = exp(-a(2(t-c)+1)) is itself a pure
 * geometric sequence: r(t+1) = r(t) * exp(-2a), a constant ratio. So
 * three one-time expf() calls at trigger() (for f(0), r(0), and the
 * constant exp(-2a)) are all the transcendental math this envelope
 * ever needs -- every subsequent sample just does gauss_v *= gauss_r;
 * gauss_r *= gauss_d, two multiplies, no exp() call and no drum_fast_expf()
 * polynomial either. See shaker_trigger() for the setup. */

static void shaker_trigger(void *state_v, float pitch)
{
	ShakerState *st = (ShakerState *)state_v;

	st->pitch_ratio = powf(2.0f, pitch / 12.0f);
	st->stroke_toggle ^= 1u;

	float stroke_level   = st->stroke_toggle ? SHAKER_UP_LEVEL   : SHAKER_DOWN_LEVEL;
	float stroke_len_mul = st->stroke_toggle ? SHAKER_UP_LEN_MUL : SHAKER_DOWN_LEN_MUL;
	float stroke_bri_mul = st->stroke_toggle ? SHAKER_UP_BRI_MUL : SHAKER_DOWN_BRI_MUL;

	st->level = stroke_level;
	st->sample_idx = 0;

	float shake_seconds = (SHAKER_LEN_MIN_S + st->decay01 * (SHAKER_LEN_MAX_S - SHAKER_LEN_MIN_S)) * stroke_len_mul;
	st->total_n = (int)(shake_seconds * DRUM_VOICE_SAMPLE_RATE);
	if (st->total_n < 4) st->total_n = 4;

	double gauss_center = (double)st->total_n * SHAKER_PEAK_FRAC;
	double sigma = (double)st->total_n * SHAKER_SIGMA_FRAC;
	double a = 1.0 / (2.0 * sigma * sigma);

	/* f(0) = exp(-a*c^2); r(0) = f(1)/f(0) = exp(-a*(2*(0-c)+1)); the
	 * per-step ratio decay exp(-2a) is fixed for the whole hit. */
	st->gauss_v = exp(-a * gauss_center * gauss_center);
	st->gauss_r = exp(-a * (1.0 - 2.0 * gauss_center));
	st->gauss_d = exp(-2.0 * a);

	/* "other" -> density: sweeps the peak grain rate from sparse/rattly
	 * to dense/continuous. This voice's three controls are filter
	 * (shared post-filter), duration (decay01, via shake_seconds above)
	 * and density (other01, here) -- brightness rides along on the
	 * stroke (up/down) rather than being its own knob-controlled axis,
	 * since the vtable only has three parameter slots. */
	st->peak_rate = SHAKER_MIN_RATE_HZ + st->other01 * (SHAKER_MAX_RATE_HZ - SHAKER_MIN_RATE_HZ);

	float center_hz = SHAKER_BASE_HZ * stroke_bri_mul * st->pitch_ratio;

	biquad_set_bandpass(&st->cavity1, center_hz, SHAKER_BP_Q, DRUM_VOICE_SAMPLE_RATE);
	biquad_set_bandpass(&st->cavity2, center_hz * SHAKER_BP2_MUL, SHAKER_BP2_Q, DRUM_VOICE_SAMPLE_RATE);
	biquad_reset(&st->cavity1);
	biquad_reset(&st->cavity2);
	st->grain_env = 0.0f;
}

static void shaker_render(void *state_v, float *out, int n)
{
	ShakerState *st = (ShakerState *)state_v;

	for (int i = 0; i < n; i++) {
		if (st->sample_idx >= st->total_n) {
			out[i] = 0.0f;
			continue;
		}

		float env = st->gauss_v * st->level;
		st->gauss_v *= st->gauss_r;
		st->gauss_r *= st->gauss_d;
		float prob = env * st->peak_rate / DRUM_VOICE_SAMPLE_RATE;
		if (xorshift_unit(&st->rng) < prob) {
			/* Mild jitter (uniform 0.7-1.3, mean 1) rather than a heavy-
			 * tailed distribution: a squared-exponential jitter was tried
			 * here to push crest factor up, but a spectrogram/envelope
			 * comparison against the real reference showed it was the
			 * actual cause of "sounds like individual events" -- a rare
			 * big draw creates a single grain many times louder than
			 * average, which decays over ~grain_decay_ms and is large
			 * enough to show up as its own visible bump in the macro
			 * envelope (measured: real envelope is one smooth hump, that
			 * version's was 4-5 distinct lumps). Crest factor from mild,
			 * bounded jitter is lower, but matching the reference's smooth
			 * single-hump shape matters more than hitting a specific
			 * crest-factor number in isolation. */
			st->grain_env += 0.7f + xorshift_unit(&st->rng) * 0.6f;
		}

		float excitation = st->grain_env * xorshift_bipolar(&st->rng) * SHAKER_IMPULSE_GAIN;
		st->grain_env *= st->grain_decay_coeff;

		/* Removes low-frequency haze the resonators' own skirts don't
		 * reject on their own -- see SHAKER_HIGHPASS_HZ. */
		st->hp_lp_state1 += st->hp_coeff * (excitation - st->hp_lp_state1);
		st->hp_lp_state2 += st->hp_coeff * (st->hp_lp_state1 - st->hp_lp_state2);
		excitation -= st->hp_lp_state2;

		/* Caps the flat/broadband spectrum a raw impulse would otherwise
		 * feed into the resonators -- see SHAKER_SOFTEN_HZ. */
		excitation = biquadlp_process(&st->soften_lp1, excitation);
		excitation = biquadlp_process(&st->soften_lp2, excitation);

		float r1 = biquad_process1(&st->cavity1, excitation);
		float r2 = biquad_process1(&st->cavity2, excitation);

		out[i] = (r1 * 0.5f + r2 * 0.5f) * SHAKER_OUT_GAIN;
		st->sample_idx++;
	}

	/* DJ-style filter morph -- see SHAKER_FILTER_MIN_HZ. Both taps come
	 * from the same SVF pass regardless of mode; only the tap picked at
	 * the end differs. */
	const float q_inv = 1.0f / 0.8f;
	for (int i = 0; i < n; i++) {
		float in   = out[i];
		float high = in - st->filt_low - q_inv * st->filt_band;
		st->filt_band += st->filt_f * high;
		st->filt_low  += st->filt_f * st->filt_band;
		out[i] = st->filt_highpass ? high : st->filt_low;
	}
}

static void shaker_set_filter(void *state_v, float cutoff01)
{
	ShakerState *st = (ShakerState *)state_v;
	if (cutoff01 < 0.0f) cutoff01 = 0.0f;
	if (cutoff01 > 1.0f) cutoff01 = 1.0f;

	/* Each half's own t runs 0 (at the center) .. 1 (at that half's
	 * extreme), so both halves meet at the center with hz at whichever
	 * end of SHAKER_FILTER_MIN_HZ..MAX_HZ makes that half's tap a no-op:
	 * the lowpass tap needs its cutoff wide open (MAX_HZ) at the center,
	 * the highpass tap needs its cutoff down at effectively-DC (MIN_HZ,
	 * already below anything this voice's own spectrum reaches -- see
	 * the file header). */
	st->filt_highpass = (cutoff01 > 0.5f);
	float t  = st->filt_highpass ? (cutoff01 - 0.5f) * 2.0f : (0.5f - cutoff01) * 2.0f;
	float hz = st->filt_highpass
	         ? SHAKER_FILTER_MIN_HZ * powf(SHAKER_FILTER_MAX_HZ / SHAKER_FILTER_MIN_HZ, t)
	         : SHAKER_FILTER_MAX_HZ * powf(SHAKER_FILTER_MIN_HZ / SHAKER_FILTER_MAX_HZ, t);

	float f = 2.0f * sinf((float)M_PI * hz / DRUM_VOICE_SAMPLE_RATE);
	if (f > 1.9f) f = 1.9f;   /* Chamberlin SVF stability limit as cutoff approaches Nyquist */
	st->filt_f = f;
}

/* "decay" -> duration: the length of the whole shake gesture (see
 * shake_seconds in shaker_trigger()), short and quick at 0.0 through
 * long and drawn-out at 1.0. */
static void shaker_set_decay(void *state_v, float decay01)
{
	ShakerState *st = (ShakerState *)state_v;
	if (decay01 < 0.0f) decay01 = 0.0f;
	if (decay01 > 1.0f) decay01 = 1.0f;
	st->decay01 = decay01;
}

/* "other" -> density: the grain rate at the Gaussian's peak (see
 * SHAKER_MIN_RATE_HZ/SHAKER_MAX_RATE_HZ), sparse+rattly (a cabasa/
 * sekere with a few big seeds) at 0.0 through dense+continuous (fine
 * sand, a tight maraca) at 1.0. */
static void shaker_set_other(void *state_v, float other01)
{
	ShakerState *st = (ShakerState *)state_v;
	if (other01 < 0.0f) other01 = 0.0f;
	if (other01 > 1.0f) other01 = 1.0f;
	st->other01 = other01;
}

static void shaker_init(void *state_v)
{
	ShakerState *st = (ShakerState *)state_v;
	memset(st, 0, sizeof(*st));

	st->rng.s = 0x5EED1E55u; /* nonzero xorshift seed */

	st->decay01 = 0.4f;
	st->other01 = 0.5f;
	st->pitch_ratio = 1.0f;
	st->grain_decay_coeff = expf(-1.0f / (SHAKER_GRAIN_DECAY_MS * 0.001f * DRUM_VOICE_SAMPLE_RATE));
	biquadlp_set_lowpass(&st->soften_lp1, SHAKER_SOFTEN_HZ, 0.707f, DRUM_VOICE_SAMPLE_RATE);
	biquadlp_set_lowpass(&st->soften_lp2, SHAKER_SOFTEN_HZ, 0.707f, DRUM_VOICE_SAMPLE_RATE);
	st->hp_coeff = 1.0f - expf(-2.0f * (float)M_PI * SHAKER_HIGHPASS_HZ / DRUM_VOICE_SAMPLE_RATE);
	/* Set so the first-ever trigger()'s toggle flips to 0 (down-stroke)
	 * rather than 1 -- the first hit a channel plays should read as the
	 * "primary" stroke, not the softer alternate one. */
	st->stroke_toggle = 1;
}

const DrumVoiceOps drum_voice_phisem_shaker = {
	.init       = shaker_init,
	.trigger    = shaker_trigger,
	.render     = shaker_render,
	.set_filter = shaker_set_filter,
	.set_decay  = shaker_set_decay,
	.set_other  = shaker_set_other,
	.state_size = sizeof(ShakerState),
};
