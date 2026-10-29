/*
 * drum_voice_fm_ring.c
 *
 * Ride/metallic voice built from six FM operators wired into a feedback
 * ring, rather than the resonator banks the other cymbal voices use.
 *
 * The patch was dialled in by ear in an interactive bench and then
 * transcribed here verbatim (base 1777Hz, the ratios/levels/decays and
 * the modulation links below). Its shape is the interesting part: every
 * operator modulates exactly one other, closing a loop
 *
 *     OP1 -> OP6 -> OP5 -> OP4 -> OP3 -> OP2 -> OP1
 *
 * plus one extra chord, OP4 -> OP5, which turns the OP4/OP5 pair into a
 * tight two-cycle inside the larger ring. No operator modulates itself.
 *
 * That matters for cost and for stability. Feedback FM normally gets its
 * inharmonic density from per-operator self-modulation, which has to run
 * near an index of pi before it breaks up into noise -- past pi the map
 * y = sin(phi + b*y) stops being monotonic and the operator goes chaotic
 * rather than bright. Here the feedback is distributed around six hops
 * instead, so the loop as a whole produces the density while no single
 * operator is driven anywhere near that threshold (the largest index is
 * 0.541 turns on the OP4->OP5 chord; the ring hops sit at 0.21-0.26).
 * And because sin() is bounded, the ring cannot run away no matter how
 * the indices are set -- no passivity analysis, no Q clamping, none of
 * the stability work the modal and delay-network voices needed.
 *
 * Cost: six sines per sample, via drum_fast_sin_turns() rather than
 * libm. There is no delay memory at all, which is what makes this the
 * only one of the cymbal experiments that fits DRUM_VOICE_STATE_BYTES --
 * the modal ride needs 1240 bytes against a 768 budget, and a feedback
 * delay network of comparable density wanted ~61KB.
 *
 * Phase is carried in TURNS (0..1), not radians, because
 * drum_fast_sin_turns() folds its own range that way; the modulation
 * indices below are therefore pre-divided by 2*pi at table scope rather
 * than per sample.
 *
 * -----------------------------------------------------------------------------
 */

#include <math.h>
#include <string.h>

#include "drum_voice.h"
#include "drum_fast_math.h"

#define FM_NUM_OPS   6
#define FM_NUM_LINKS 7

#define FM_BASE_HZ   1777.0f

/* Operator frequency as a ratio of FM_BASE_HZ. The base itself is never
 * sounded -- every partial lands 4.5-8.2kHz, which is why this reads as
 * a cymbal rather than as six separate tones. */
static const float kRatio[FM_NUM_OPS] = {
	4.615f, 2.980f, 3.192f, 3.962f, 3.590f, 2.550f
};

/* Output level per operator. */
static const float kLevel[FM_NUM_OPS] = {
	0.29f, 0.17f, 0.11f, 0.20f, 0.22f, 0.29f
};

/* Envelope time constant per operator, seconds (amplitude falls to 1/e).
 * Scaled as a group by the decay knob -- see fm_set_decay(). */
static const float kTau[FM_NUM_OPS] = {
	0.26f, 0.36f, 0.26f, 0.28f, 0.22f, 0.37f
};

/* Right-channel phase offset per operator, in turns.
 *
 * An earlier version panned the operators instead -- amplitude-splitting
 * six partials across the image. That is cheaper and sums to mono
 * perfectly, but it does not actually widen: every partial still arrives
 * at both ears in phase, so the result reads as six things placed at six
 * spots rather than as a wide source. What creates width is a phase
 * difference between the ears, so each operator's right-channel copy is
 * rotated by its own fixed offset here. The offsets are irregular (not a
 * sweep) so the partials decorrelate from each other as well as L from R;
 * OP1 stays at 0 to keep an anchored centre.
 *
 * Trade-off, stated plainly: this is NOT mono-safe the way panning was.
 * L+R no longer reconstructs the mono mix -- each partial sums with its
 * own rotation, so a mono fold changes the relative partial levels. For a
 * cymbal that reads as a slight timbre shift rather than the hollow comb
 * a delay-based widener would give, because the rotation is constant per
 * partial rather than frequency-dependent. */
static const float kPhaseR[FM_NUM_OPS] = {
	0.00f, 0.31f, 0.62f, 0.17f, 0.48f, 0.79f
};

/* Modulation links: src operator, dst operator, index in TURNS
 * (radians/2pi). The ring plus the OP4->OP5 chord, seven links total --
 * stored sparsely because a full 6x6 matrix would be 36 multiply-adds
 * per sample to evaluate 7 non-zero terms. */
typedef struct { uint8_t src, dst; float turns; } FmLink;
static const FmLink kLinks[FM_NUM_LINKS] = {
	{ 0, 5, 0.47110f },   /* 2.96 rad */
	{ 1, 0, 0.23873f },   /* 1.50 */
	{ 2, 1, 0.24510f },   /* 1.54 */
	{ 3, 2, 0.26102f },   /* 1.64 */
	{ 3, 4, 0.54113f },   /* 3.40 -- the chord, the strongest index here */
	{ 4, 3, 0.20849f },   /* 1.31 */
	{ 5, 4, 0.23873f },   /* 1.50 */
};

/* Post filters, from the bench patch: 566Hz highpass at 24dB/oct (a ride
 * has essentially nothing below ~300Hz and this voice's operators would
 * otherwise put energy there via the ring's difference tones), and an
 * 8730Hz lowpass at 12dB/oct which the filter knob sweeps. */
#define FM_HP_HZ        566.0f
#define FM_LP_HZ       8730.0f
#define FM_LP_MIN_HZ   1200.0f
#define FM_LP_MAX_HZ  18000.0f

/* Envelope/decay knob range, as a multiplier on kTau above. Geometric,
 * and deliberately reciprocal (MIN*MAX == 1) so that the knob at centre
 * is exactly 1.0x -- i.e. mid-position reproduces the transcribed patch
 * rather than something 1.25x longer than what was auditioned. */
#define FM_DECAY_MIN   0.35f
#define FM_DECAY_MAX   2.857f
#define FM_DECAY_TO_N60 6.908f   /* ln(1000); level in dB = -8.686*t/tau */

/* Character knob range, as a multiplier on every modulation index. At 0
 * the ring is nearly unmodulated and the operators read as clean
 * partials; at 1 the loop is driven hard and the spectrum fills in. */
#define FM_INDEX_MIN   0.40f
#define FM_INDEX_MAX   2.50f

#define FM_OUT_GAIN    0.645f

/* Coefficients pre-normalized by a0 at setup; the per-sample path is
 * pure multiply-adds with no division. */
typedef struct { float b0, b1, b2, a1, a2; } BiqCoef;
typedef struct { float x1, x2, y1, y2; } BiqState;

static void biq_lowpass(BiqCoef *c, float freq, float q, float sr)
{
	if (freq > sr * 0.45f) freq = sr * 0.45f;
	float w0 = 2.0f * (float)M_PI * freq / sr;
	float cw = cosf(w0), alpha = sinf(w0) / (2.0f * q);
	float inv = 1.0f / (1.0f + alpha);
	c->b0 = ((1.0f - cw) * 0.5f) * inv;
	c->b1 = (1.0f - cw) * inv;
	c->b2 = c->b0;
	c->a1 = (-2.0f * cw) * inv;
	c->a2 = (1.0f - alpha) * inv;
}

static void biq_highpass(BiqCoef *c, float freq, float q, float sr)
{
	if (freq > sr * 0.45f) freq = sr * 0.45f;
	float w0 = 2.0f * (float)M_PI * freq / sr;
	float cw = cosf(w0), alpha = sinf(w0) / (2.0f * q);
	float inv = 1.0f / (1.0f + alpha);
	c->b0 = ((1.0f + cw) * 0.5f) * inv;
	c->b1 = (-(1.0f + cw)) * inv;
	c->b2 = c->b0;
	c->a1 = (-2.0f * cw) * inv;
	c->a2 = (1.0f - alpha) * inv;
}

static inline float biq_run(const BiqCoef *c, BiqState *s, float x)
{
	float y = c->b0 * x + c->b1 * s->x1 + c->b2 * s->x2
	                    - c->a1 * s->y1 - c->a2 * s->y2;
	s->x2 = s->x1; s->x1 = x;
	s->y2 = s->y1; s->y1 = y;
	return y;
}

typedef struct {
	float phase[FM_NUM_OPS];      /* turns, 0..1 */
	float rc[FM_NUM_OPS], rs[FM_NUM_OPS];   /* cos/sin of kPhaseR, precomputed */
	float out[FM_NUM_OPS];        /* previous sample, for the ring */
	float env[FM_NUM_OPS];
	float env_coef[FM_NUM_OPS];
	float inc[FM_NUM_OPS];        /* turns per sample */
	float index[FM_NUM_LINKS];    /* kLinks turns * character scaling */

	BiqCoef hp_c[2], lp_c;
	BiqState hp_l[2], hp_r[2], lp_l, lp_r;

	int   total_n;
	int   sample_idx;
	float pitch_ratio;
	float decay01, other01, filter01;
	uint32_t rng;
} FmState;

static inline float fm_rand01(uint32_t *s)
{
	uint32_t x = *s;
	x ^= x << 13; x ^= x >> 17; x ^= x << 5;
	*s = x;
	return (float)(x & 0xFFFFFF) / (float)0x1000000;
}

static void fm_retune(FmState *st)
{
	/* Geometric, so centre == 1.0x == the auditioned patch. */
	float decay_scale = FM_DECAY_MIN * powf(FM_DECAY_MAX / FM_DECAY_MIN, st->decay01);
	float idx_scale   = FM_INDEX_MIN * powf(FM_INDEX_MAX / FM_INDEX_MIN, st->other01);
	float longest = 0.0f;

	for (int i = 0; i < FM_NUM_OPS; i++) {
		float hz = FM_BASE_HZ * kRatio[i] * st->pitch_ratio;
		if (hz > DRUM_VOICE_SAMPLE_RATE * 0.49f) hz = DRUM_VOICE_SAMPLE_RATE * 0.49f;
		st->inc[i] = hz / DRUM_VOICE_SAMPLE_RATE;

		float tau = kTau[i] * decay_scale;
		st->env_coef[i] = drum_fast_expf(-1.0f / (tau * DRUM_VOICE_SAMPLE_RATE));
		if (tau > longest) longest = tau;
	}
	for (int k = 0; k < FM_NUM_LINKS; k++)
		st->index[k] = kLinks[k].turns * idx_scale;

	st->total_n = (int)(FM_DECAY_TO_N60 * longest * DRUM_VOICE_SAMPLE_RATE);
	if (st->total_n < 64) st->total_n = 64;
}

static void fm_set_filter(void *state_v, float cutoff01)
{
	FmState *st = (FmState *)state_v;
	if (cutoff01 < 0.0f) cutoff01 = 0.0f;
	if (cutoff01 > 1.0f) cutoff01 = 1.0f;
	st->filter01 = cutoff01;
	/* Knob sweeps the lowpass only; the highpass is structural (a ride
	 * has no low end) rather than a performance control. Two log segments
	 * meeting at FM_LP_HZ so that centre-detent is exactly the auditioned
	 * 8730Hz -- a single log sweep across the same endpoints would put
	 * mid-position at 4.6kHz and quietly ship a duller voice than the one
	 * that was signed off. */
	float hz = (cutoff01 <= 0.5f)
	         ? FM_LP_MIN_HZ * powf(FM_LP_HZ / FM_LP_MIN_HZ, cutoff01 * 2.0f)
	         : FM_LP_HZ     * powf(FM_LP_MAX_HZ / FM_LP_HZ, (cutoff01 - 0.5f) * 2.0f);
	biq_lowpass(&st->lp_c, hz, 0.7071f, DRUM_VOICE_SAMPLE_RATE);
}

static void fm_set_decay(void *state_v, float decay01)
{
	FmState *st = (FmState *)state_v;
	if (decay01 < 0.0f) decay01 = 0.0f;
	if (decay01 > 1.0f) decay01 = 1.0f;
	st->decay01 = decay01;
	fm_retune(st);
}

/* "other" -> how hard the ring is driven: clean partials at 0, dense and
 * metallic at 1. */
static void fm_set_other(void *state_v, float other01)
{
	FmState *st = (FmState *)state_v;
	if (other01 < 0.0f) other01 = 0.0f;
	if (other01 > 1.0f) other01 = 1.0f;
	st->other01 = other01;
	fm_retune(st);
}

static void fm_init(void *state_v)
{
	FmState *st = (FmState *)state_v;
	memset(st, 0, sizeof(*st));
	st->pitch_ratio = 1.0f;
	st->decay01 = 0.5f;
	st->other01 = 0.5f;
	st->rng = 0x9E3779B9u;
	for (int i = 0; i < FM_NUM_OPS; i++) {
		st->rc[i] = drum_fast_sin_turns(kPhaseR[i] + 0.25f);   /* cos */
		st->rs[i] = drum_fast_sin_turns(kPhaseR[i]);           /* sin */
	}

	/* 24dB/oct Butterworth highpass: two sections, Q pair 0.5412/1.3066. */
	biq_highpass(&st->hp_c[0], FM_HP_HZ, 0.5412f, DRUM_VOICE_SAMPLE_RATE);
	biq_highpass(&st->hp_c[1], FM_HP_HZ, 1.3066f, DRUM_VOICE_SAMPLE_RATE);

	fm_set_filter(st, 0.5f);
	fm_retune(st);
}

static void fm_trigger(void *state_v, float pitch)
{
	FmState *st = (FmState *)state_v;

	st->pitch_ratio = powf(2.0f, pitch / 12.0f);
	fm_retune(st);

	st->sample_idx = 0;
	for (int i = 0; i < FM_NUM_OPS; i++) {
		/* Random start phase per hit. The engine is otherwise fully
		 * deterministic -- every strike would be bit-identical -- and
		 * re-randomising the phases costs nothing while giving the
		 * hit-to-hit variation a real cymbal has. */
		st->phase[i] = fm_rand01(&st->rng);
		st->out[i] = 0.0f;
		st->env[i] = 1.0f;
	}
	memset(&st->hp_l, 0, sizeof(st->hp_l));
	memset(&st->hp_r, 0, sizeof(st->hp_r));
	memset(&st->lp_l, 0, sizeof(st->lp_l));
	memset(&st->lp_r, 0, sizeof(st->lp_r));
}

/* One sample of the ring. Returns the six operator outputs in o[] so the
 * caller can sum them mono or pan them; the expensive part (six sines)
 * happens exactly once either way. */
static inline void fm_step(FmState *st, float *o, float *q)
{
	float mod[FM_NUM_OPS] = {0};
	for (int k = 0; k < FM_NUM_LINKS; k++)
		mod[kLinks[k].dst] += st->index[k] * st->out[kLinks[k].src];

	for (int i = 0; i < FM_NUM_OPS; i++) {
		float th = st->phase[i] + mod[i];
		o[i] = drum_fast_sin_turns(th);
		/* Quadrature companion. Rotating a partial by a fixed angle needs
		 * both sin and cos of its instantaneous phase -- there is no way
		 * to get sin(th+d) from sin(th) alone. Only computed when the
		 * caller asks for it, so the mono path still costs six sines. */
		if (q) q[i] = drum_fast_sin_turns(th + 0.25f);
		st->phase[i] += st->inc[i];
		if (st->phase[i] >= 1.0f) st->phase[i] -= 1.0f;
	}
	for (int i = 0; i < FM_NUM_OPS; i++) {
		st->out[i] = o[i];
		float g = st->env[i] * kLevel[i];
		o[i] *= g;
		if (q) q[i] *= g;
		st->env[i] *= st->env_coef[i];
	}
}

static void fm_render(void *state_v, float *out, int n)
{
	FmState *st = (FmState *)state_v;
	float o[FM_NUM_OPS];

	for (int i = 0; i < n; i++) {
		if (st->sample_idx >= st->total_n) { out[i] = 0.0f; continue; }
		fm_step(st, o, NULL);
		float mix = o[0] + o[1] + o[2] + o[3] + o[4] + o[5];
		mix = biq_run(&st->hp_c[0], &st->hp_l[0], mix);
		mix = biq_run(&st->hp_c[1], &st->hp_l[1], mix);
		mix = biq_run(&st->lp_c,    &st->lp_l,    mix);
		out[i] = mix * FM_OUT_GAIN;
		st->sample_idx++;
	}
}

static void fm_render_stereo(void *state_v, float *outL, float *outR, int n)
{
	FmState *st = (FmState *)state_v;
	float o[FM_NUM_OPS];

	for (int i = 0; i < n; i++) {
		if (st->sample_idx >= st->total_n) { outL[i] = outR[i] = 0.0f; continue; }
		float q[FM_NUM_OPS];
		fm_step(st, o, q);
		float l = 0.0f, r = 0.0f;
		for (int k = 0; k < FM_NUM_OPS; k++) {
			l += o[k];
			/* sin(th + d) = sin(th)cos(d) + cos(th)sin(d) */
			r += o[k] * st->rc[k] + q[k] * st->rs[k];
		}
		l = biq_run(&st->hp_c[0], &st->hp_l[0], l);
		l = biq_run(&st->hp_c[1], &st->hp_l[1], l);
		l = biq_run(&st->lp_c,    &st->lp_l,    l);
		r = biq_run(&st->hp_c[0], &st->hp_r[0], r);
		r = biq_run(&st->hp_c[1], &st->hp_r[1], r);
		r = biq_run(&st->lp_c,    &st->lp_r,    r);
		outL[i] = l * FM_OUT_GAIN;
		outR[i] = r * FM_OUT_GAIN;
		st->sample_idx++;
	}
}

const DrumVoiceOps drum_voice_fm_ring = {
	.init          = fm_init,
	.trigger       = fm_trigger,
	.render        = fm_render,
	.render_stereo = fm_render_stereo,
	.set_filter    = fm_set_filter,
	.set_decay     = fm_set_decay,
	.set_other     = fm_set_other,
	.state_size    = sizeof(FmState),
};
