/*
 * params_lfo_clk.h
 *
 * Author: Dan Green (danngreen1@gmail.com)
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

void read_ext_clk(void);

/* Raw external-clock edge feed for the drum engine, written by
 * read_ext_clk() (PWM_OUTS_TIM) and consumed by update_drum_triggers()
 * (OSC_TIM, lower priority). Every rising edge bumps ext_clk_edge_count,
 * including the very first one after power-up or after a stopped clock --
 * the drum engine counts pulses rather than predicting them from a
 * tempo estimate. ext_clk_edge_cycles is the DWT->CYCCNT timestamp of
 * the latest edge; ext_clk_period_cycles is the most recent valid
 * edge-to-edge interval (0 until one has been measured), used only to
 * place sub-pulse steps for multiplied channel rates. */
extern volatile uint32_t ext_clk_edge_count;
extern volatile uint32_t ext_clk_edge_cycles;
extern volatile uint32_t ext_clk_period_cycles;
