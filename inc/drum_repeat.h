/*
 * drum_repeat.h - clock-synced beat repeat on the master output
 *
 * Performance mode only, a DJ-style loop roll: pushing the browse
 * (sphere) encoder repeats the most recent 1/8 of the kit's final
 * output, looping it in time with the clock until the push is released;
 * turning while held steps the division through 1/2 .. 1/64 (see
 * read_beat_repeat() in drum_ui.c). The patterns keep running
 * underneath the whole time, so releasing drops straight back into the
 * live kit wherever it has got to.
 *
 * -----------------------------------------------------------------------------
 */

#pragma once

#include <stdint.h>

/* Division ladder, longest first: index 0 = 1/2 note ... 5 = 1/64. */
#define DRUM_REPEAT_NUM_DIVS		6
#define DRUM_REPEAT_DEFAULT_DIV		2	/* 1/8 -- what a push rolls at before any turn */

/* Main loop: request the repeat on/off and its division. The audio ISR
 * picks this up at its next block. */
void drum_repeat_request(uint8_t active, uint8_t div_idx);

/* Audio ISR: runs over one finished block of interleaved stereo output
 * (L, R, L, R ... as written to the codec, already limited), recording
 * it and, while a repeat is engaged, replacing it with the loop.
 * `block_start_cycles` is DWT->CYCCNT at the start of this audio ISR,
 * used to line the block up against the clock. */
void drum_repeat_process(int32_t *frames, uint32_t num_frames, uint32_t block_start_cycles);

/* For the ring display (main loop, loosely read): the division actually
 * looping (after any too-long-for-the-buffer fallback), or -1 when no
 * repeat is sounding, and how far through the current repeat the
 * playback is, 0..1. */
int8_t	drum_repeat_active_div(void);
float	drum_repeat_phase(void);
