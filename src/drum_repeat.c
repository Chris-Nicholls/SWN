/*
 * drum_repeat.c - clock-synced beat repeat on the master output
 *
 * See drum_repeat.h. The final output is always being recorded into a
 * ring buffer. Engaging a repeat picks the most recent boundary of the
 * chosen division on the clock grid as the loop start; the first pass
 * through the loop is still live (it's being recorded as it plays), and
 * from the end of that pass recording freezes and the captured slice
 * loops. Releasing crossfades back to live over DRUM_REPEAT_FADE_FRAMES.
 *
 * -----------------------------------------------------------------------------
 */

#include "drum_repeat.h"
#include "drum_ui.h"
#include "globals.h"

/* 65536 stereo frames of 16-bit audio = 256kB in SRAM1 (otherwise
 * unused on the drum station), ~1.37s at 48kHz. A power of two so ring
 * positions are a mask. Divisions that don't fit at the current tempo
 * fall back to the longest one that does. */
#define DRUM_REPEAT_BUF_FRAMES		65536u
#define DRUM_REPEAT_BUF_MASK		(DRUM_REPEAT_BUF_FRAMES - 1u)

#define DRUM_REPEAT_FADE_FRAMES		64		/* ~1.3ms: release crossfade, and the de-click window at each loop seam */
#define DRUM_REPEAT_CYCLES_PER_FRAME	4500u	/* 216MHz / 48kHz */
#define DRUM_REPEAT_DEFAULT_PULSE_FRAMES	6000u	/* 120 BPM at 4ppqn, if no clock has been seen yet */

/* Division lengths in quarter-pulses (a pulse is a 16th at 4ppqn):
 * 1/2, 1/4, 1/8, 1/16, 1/32, 1/64. */
static const uint16_t kDivQuarterPulses[DRUM_REPEAT_NUM_DIVS] = { 32, 16, 8, 4, 2, 1 };

static SRAM1DATA int16_t repeat_buf[DRUM_REPEAT_BUF_FRAMES][2];

static volatile uint8_t	req_active = 0;
static volatile uint8_t	req_div    = DRUM_REPEAT_DEFAULT_DIV;

static uint32_t	frame_now = 0;		/* frame index of the next frame to process */
static uint8_t	active    = 0;		/* a loop is set up (may be fading out) */
static uint8_t	cur_div   = DRUM_REPEAT_DEFAULT_DIV;
static uint32_t	anchor    = 0;		/* frame the loop starts at */
static uint32_t	loop_len  = 0;		/* in frames */
static uint8_t	frozen    = 0;		/* recording stopped: the slice is captured */
static uint32_t	freeze_end = 0;		/* frame recording stopped at */
static float	wet       = 0.0f;	/* 0 = live, 1 = loop */

static volatile int8_t	shown_div   = -1;
static volatile float	shown_phase = 0.0f;

int8_t drum_repeat_active_div(void) { return shown_div; }
float  drum_repeat_phase(void)      { return shown_phase; }

void drum_repeat_request(uint8_t on, uint8_t div_idx)
{
	req_div    = (div_idx < DRUM_REPEAT_NUM_DIVS) ? div_idx : (DRUM_REPEAT_NUM_DIVS - 1);
	req_active = on;
}

static uint32_t pulse_frames(const DrumClockSnapshot *clk)
{
	uint32_t f = clk->valid ? clk->period_cycles / DRUM_REPEAT_CYCLES_PER_FRAME : 0u;
	return f ? f : DRUM_REPEAT_DEFAULT_PULSE_FRAMES;
}

/* Loop length for division `div` at this tempo, stepping to shorter
 * divisions until it fits the buffer (leaving a block of slack). */
static uint32_t div_len(uint8_t *div, uint32_t pframes)
{
	for (;;) {
		uint32_t len = (uint32_t)kDivQuarterPulses[*div] * pframes / 4u;
		if (len + 256u <= DRUM_REPEAT_BUF_FRAMES || *div == DRUM_REPEAT_NUM_DIVS - 1)
			return (len + 256u <= DRUM_REPEAT_BUF_FRAMES) ? len : DRUM_REPEAT_BUF_FRAMES - 256u;
		(*div)++;
	}
}

/* Most recent boundary of division `div` on the clock grid at or before
 * frame `now`. Boundaries count from the last reset (pulse 0), same as
 * every pattern does. */
static uint32_t grid_anchor(const DrumClockSnapshot *clk, uint8_t div, uint32_t now,
                            uint32_t block_start_cycles, uint32_t block_start_frame)
{
	if (!clk->valid)
		return now;

	uint32_t pframes = pulse_frames(clk);
	int32_t edge_offset = (int32_t)(clk->pulse_cycles - block_start_cycles) / (int32_t)DRUM_REPEAT_CYCLES_PER_FRAME;
	uint32_t pulse_frame = block_start_frame + (uint32_t)edge_offset;

	/* Position now, in quarter-pulses since the reset -- held within
	 * the current pulse, same as the pattern clock never runs ahead of
	 * an edge that hasn't arrived. */
	uint32_t since = now - pulse_frame;
	uint32_t q_in = (uint32_t)((uint64_t)since * 4u / pframes);
	if (q_in > 3u)
		q_in = 3u;
	uint64_t q_now = (uint64_t)clk->pulse * 4u + q_in;
	uint64_t d = kDivQuarterPulses[div];
	uint64_t q_b = (q_now / d) * d;

	int64_t off_q = (int64_t)q_b - (int64_t)clk->pulse * 4;	/* <= 0 when the boundary is before this pulse */
	int64_t off_frames = off_q * (int64_t)pframes / 4;
	uint32_t a = pulse_frame + (uint32_t)(int32_t)off_frames;

	/* Never anchor in the future, or further back than the buffer holds. */
	if ((int32_t)(now - a) < 0)
		a = now;
	return a;
}

void drum_repeat_process(int32_t *frames, uint32_t num_frames, uint32_t block_start_cycles)
{
	uint32_t block_start = frame_now;
	uint8_t want = req_active;
	uint8_t want_div = req_div;

	if (want && (!active || wet < 1.0f)) {
		DrumClockSnapshot clk;
		drum_clock_snapshot(&clk);
		if (!active) {
			/* Engage: anchor to the latest grid boundary. Everything
			 * since then is already in the buffer, so the loop's first
			 * pass plays out seamlessly while the rest is recorded. */
			cur_div  = want_div;
			loop_len = div_len(&cur_div, pulse_frames(&clk));
			anchor   = grid_anchor(&clk, cur_div, block_start, block_start_cycles, block_start);
			if (block_start - anchor >= loop_len)
				anchor = block_start;
			frozen = 0;
			active = 1;
		}
		wet = 1.0f;
	}

	if (active && want && want_div != cur_div) {
		DrumClockSnapshot clk;
		drum_clock_snapshot(&clk);
		uint8_t div = want_div;
		uint32_t len = div_len(&div, pulse_frames(&clk));
		cur_div = div;

		/* Shorter: keep the loop start, just loop less of it. Longer
		 * than what's been captured: take the new length ending where
		 * recording stopped -- that audio is all still in the buffer
		 * (recording ran right up to the freeze). */
		if (frozen && len > freeze_end - anchor)
			anchor = freeze_end - len;
		loop_len = len;
	}

	for (uint32_t i = 0; i < num_frames; i++) {
		uint32_t t = block_start + i;
		int32_t *f = &frames[i * 2];

		if (active && !frozen && (t - anchor) >= loop_len) {
			frozen = 1;
			freeze_end = t;
		}
		if (!(active && frozen)) {
			repeat_buf[t & DRUM_REPEAT_BUF_MASK][0] = (int16_t)(f[0] >> 8);
			repeat_buf[t & DRUM_REPEAT_BUF_MASK][1] = (int16_t)(f[1] >> 8);
		}

		if (!active)
			continue;

		uint32_t k = (t - anchor) % loop_len;
		uint32_t pos = (anchor + k) & DRUM_REPEAT_BUF_MASK;
		float lL = (float)((int32_t)repeat_buf[pos][0] * 256);
		float lR = (float)((int32_t)repeat_buf[pos][1] * 256);

		/* De-click each loop seam once it's actually looping. */
		if (frozen) {
			float w = 1.0f;
			if (k < DRUM_REPEAT_FADE_FRAMES)
				w = (float)k / DRUM_REPEAT_FADE_FRAMES;
			else if (loop_len - k < DRUM_REPEAT_FADE_FRAMES)
				w = (float)(loop_len - k) / DRUM_REPEAT_FADE_FRAMES;
			lL *= w;
			lR *= w;
		}

		if (!want) {
			wet -= 1.0f / DRUM_REPEAT_FADE_FRAMES;
			if (wet <= 0.0f) {
				wet = 0.0f;
				active = 0;
				frozen = 0;
			}
		}

		f[0] = (int32_t)((float)f[0] + (lL - (float)f[0]) * wet);
		f[1] = (int32_t)((float)f[1] + (lR - (float)f[1]) * wet);
	}

	frame_now = block_start + num_frames;

	if (active && want && loop_len) {
		shown_phase = (float)((frame_now - anchor) % loop_len) / (float)loop_len;
		shown_div   = (int8_t)cur_div;
	} else {
		shown_div = -1;
	}
}
