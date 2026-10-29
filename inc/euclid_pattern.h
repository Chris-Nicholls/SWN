/*
 * euclid_pattern.h
 *
 * Standalone Euclidean-rhythm pattern engine (Bjorklund's algorithm).
 *
 * This module is intentionally dependency-free (only standard C headers)
 * so it can be compiled and unit tested on a host machine, independent of
 * the STM32 firmware build. It has no knowledge of the rest of the SWN
 * codebase — the caller is responsible for wiring it into the drum
 * voices / LED ring.
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
 * THE SOFTWARE.
 *
 * See http://creativecommons.org/licenses/MIT/ for more information.
 *
 * -----------------------------------------------------------------------------
 */

#pragma once

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Standalone module: kept independent of the firmware's own NUM_CHANNELS
 * define so this file has zero coupling to other headers. */
#define EUCLID_NUM_CHANNELS    6
#define EUCLID_MAX_STEPS       18

typedef struct o_euclid_channel_state {
    int         k;                  /* active steps, 0..n */
    int         n;                  /* total steps, 1..EUCLID_MAX_STEPS */
    int         rotation;           /* rotation offset, 0..n-1 */
    int         current_step;       /* 0..n-1 */
    uint32_t    pattern;            /* bit i set => step i is active (bit 0 = step 0) */

    /* Manual step edits, layered on top of the generated pattern: a
     * force_on step always plays, a force_off step never does, whatever
     * k/rotation generate there. Indexed in the pattern's own
     * (pre-rotation) step space, so edits rotate along with the pattern,
     * and by step number, so changing n hides edits past the new end
     * rather than erasing them -- they come back if n grows again. A
     * step is never in both masks. */
    uint32_t    force_on;
    uint32_t    force_off;
} EuclidChannelState;

void euclid_init(EuclidChannelState *st);

void euclid_set_k(EuclidChannelState *st, int k);
void euclid_set_n(EuclidChannelState *st, int n);
void euclid_set_rotation(EuclidChannelState *st, int rotation);

bool euclid_advance(EuclidChannelState *st);

/* Whether playback step `step` fires, manual edits included. */
bool euclid_step_active(const EuclidChannelState *st, int step);

/* Flips whether playback step `step` fires. Flipping a step back to
 * what the generated pattern does there clears its edit entirely
 * rather than forcing it, so toggling twice always leaves no trace. */
void euclid_toggle_step(EuclidChannelState *st, int step);

/* Same, but against a caller-supplied "what plays without edits" for
 * that step rather than this engine's own generated pattern -- for
 * callers layering the same edits over a different generator. */
void euclid_toggle_step_over(EuclidChannelState *st, int step, bool generated);

/* Edit state of playback step `step`: +1 forced on, -1 forced off, 0
 * unedited. */
int euclid_step_edit(const EuclidChannelState *st, int step);

void euclid_clear_edits(EuclidChannelState *st);

#ifdef __cplusplus
}
#endif
