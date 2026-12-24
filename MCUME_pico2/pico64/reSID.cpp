/*
	Arduino SID
	Copyright (c) 2015 Frank Bösing
	This library is free software: you can redistribute it and/or modify
	it under the terms of the GNU General Public License as published by
	the Free Software Foundation, either version 3 of the License, or
	(at your option) any later version.
	This library is distributed in the hope that it will be useful,
	but WITHOUT ANY WARRANTY; without even the implied warranty of
	MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
	GNU General Public License for more details.
	You should have received a copy of the GNU General Public License
	along with this library.  If not, see <http://www.gnu.org/licenses/>.
	
	Diese Bibliothek ist freie Software: Sie können es unter den Bedingungen
	der GNU General Public License, wie von der Free Software Foundation,
	Version 3 der Lizenz oder (nach Ihrer Wahl) jeder neueren
	veröffentlichten Version, weiterverbreiten und/oder modifizieren.
	Diese Bibliothek wird in der Hoffnung, dass es nützlich sein wird, aber
	OHNE JEDE GEWÄHRLEISTUNG, bereitgestellt; sogar ohne die implizite
	Gewährleistung der MARKTFÄHIGKEIT oder EIGNUNG FÜR EINEN BESTIMMTEN ZWECK.
	Siehe die GNU General Public License für weitere Details.
	Sie sollten eine Kopie der GNU General Public License zusammen mit diesem
	Programm erhalten haben. Wenn nicht, siehe <http://www.gnu.org/licenses/>.

 */
#include "reSID.h"
#include <math.h>
#include <stdint.h>

#define CLOCKFREQ 985248

static float sid_clock = CLOCKFREQ, sid_rate = 22050, sid_block = 500;
void AudioPlaySID::begin(float samplerate, int blocksize)
{
	sidptr = &sid;
	this->reset();
	sid_rate = samplerate; sid_block = blocksize;
	sid.set_sampling_parameters(sid_clock, SAMPLE_FAST, samplerate); 
	csdelta = round(sid_clock / ((float)samplerate / blocksize));
	playing = true;
}

// PicoC64: the SID runs from the C64's clock, so NTSC notes are 3.8% higher than PAL ones
void AudioPlaySID::setClock(float clockfreq)
{
	sid_clock = clockfreq;
	sid.set_sampling_parameters(sid_clock, SAMPLE_FAST, sid_rate);
	csdelta = round(sid_clock / (sid_rate / sid_block));
}



void AudioPlaySID::stop(void)
{
	playing = false;	
}

/* PicoC64: $D418 (volume) writes with their C64 cycle, for sample playback ("digis").
 * The SID is emulated on core 1 in blocks, as the audio buffer needs more samples, while the
 * C64 runs on core 0 a frame at a time; a register written at once only takes effect at the
 * next block, so thousands of volume writes a second all collapsed into one per block. Core 0
 * queues each volume write with its cycle (cia_abs). Core 1 keeps a playback position in C64
 * cycles (digi_pos) some way behind cia_abs, and applies each write when the position gets there.
 * The position moves at digi_ratio C64 cycles per SID cycle, steered so that it follows the
 * C64's real speed: the audio clock is not exact, and a heavy game can run below 100%. The
 * ratio changes smoothly, so the writes keep their spacing. Other registers are still written
 * at once, so reads (voice 3 as a random number source) are unchanged. */
#define DIGI_Q 1024                       // queued volume writes (samples come every ~100 cycles)
#define DIGI_MARGIN 14000                 // smallest distance to keep behind the C64, cycles
#define DIGI_START 24000                  // distance after a restart
#define DIGI_LEADS 8                      // blocks looked back on (46 ms: over two frames)
extern uint32_t cia_abs;
static uint32_t digi_q[DIGI_Q];           // cycle (low 24 bits) << 8 | value
static volatile uint16_t digi_head = 0, digi_tail = 0;   // core 1 reads at head, core 0 adds at tail
static volatile bool digi_flush = true;   // set on core 0; core 1 empties the queue and restarts
static uint32_t digi_pos = 0, digi_frac = 0;             // playback position, C64 cycles (16.16)
static uint32_t digi_ratio = 65536;       // C64 cycles per SID cycle, 16.16
static float digi_integ = 0;
static int32_t digi_lead[DIGI_LEADS];
static uint8_t digi_li = 0;
#ifdef AUDIODIAG
// samples: slowest playback ratio (%), writes applied over 300 cycles late, restarts, since last asked
static volatile int dd_ratio = 100, dd_late, dd_restart;
void digi_diag(int *ratio, int *late, int *restarts) {
	*ratio = dd_ratio; *late = dd_late; *restarts = dd_restart;
	dd_ratio = 999; dd_late = 0; dd_restart = 0;
}
#endif

void AudioPlaySID::digi_write(uint32_t ts, uint8_t val)
{
	uint16_t t = digi_tail, n = (t + 1) & (DIGI_Q - 1);
	if (n == digi_head) {                  // full (core 1 stalled): the newest entry takes the new
		digi_q[(t - 1) & (DIGI_Q - 1)] = ts << 8 | val;   // value; it is far from the head
		return;
	}
	digi_q[t] = ts << 8 | val;
	__sync_synchronize();
	digi_tail = n;
}

static void digi_restart(uint32_t now)
{
	digi_pos = now - DIGI_START; digi_frac = 0;
#ifdef AUDIODIAG
	dd_restart++;
#endif
	for (int i = 0; i < DIGI_LEADS; i++) digi_lead[i] = DIGI_START;
}

// once a block: steer the playback position
static void digi_steer(void)
{
	uint32_t now = *(volatile uint32_t *)&cia_abs;
	int32_t lead = (int32_t)(now - digi_pos);
	if (digi_flush) {
		digi_head = digi_tail; digi_flush = false; digi_integ = 0;
		digi_restart(now); return;
	}
	if (lead < -2000 || lead > 90000) {    // the C64 stopped (menu) or raced ahead (turbo)
		digi_restart(now); return;
	}
	// the lead swings by up to a frame, as core 0 works a frame at a time and then waits: steer
	// by its smallest recent value
	digi_lead[digi_li] = lead; digi_li = (digi_li + 1) % DIGI_LEADS;
	int32_t m = digi_lead[0];
	for (int i = 1; i < DIGI_LEADS; i++) if (digi_lead[i] < m) m = digi_lead[i];
	float e = m - DIGI_MARGIN;
	// gentle near the target (the smallest value wobbles by a block), firm when running dry
	float p = e * 0.5e-6f;
	if (e < -4000) p += (e + 4000) * 8e-6f;
	else if (e > 12000) p += (e - 12000) * 4e-6f;
	digi_integ += p * 0.03f;
	if (digi_integ > 0.3f) digi_integ = 0.3f; else if (digi_integ < -0.5f) digi_integ = -0.5f;
	float r = 1.0f + p + digi_integ;
	if (r < 0.4f) r = 0.4f; else if (r > 1.4f) r = 1.4f;
	digi_ratio = (uint32_t)(r * 65536.0f);
#ifdef AUDIODIAG
	if ((int)(r * 100) < dd_ratio) dd_ratio = (int)(r * 100);
#endif
}

uint32_t digi_position(void) { return digi_pos; }

void AudioPlaySID::update(float samplerate, void * stream, int len) {
	// only update if we're playing
	if (!playing) return;

	short int *out = (short int *)stream;
	int pos = 0;
	digi_steer();
	while (pos < len) {
		cycle_count step = csdelta;            // more than a buffer's worth: stops when full
		if (digi_head != digi_tail) {
			__sync_synchronize();
			uint32_t q = digi_q[digi_head];
			int32_t when = (int32_t)((q & 0xffffff00) - (digi_pos << 8)) >> 8;   // C64 cycles to go
			if (when <= 0) {                   // due now (or late)
				sidptr->write(0x18, q & 0xff);
#ifdef AUDIODIAG
				if (when < -300) dd_late++;
#endif
				digi_head = (digi_head + 1) & (DIGI_Q - 1);
				continue;
			}
			if (when < 2 * step) {             // in SID cycles, rounded up
				uint32_t k = (((uint32_t)when << 16) - digi_frac + digi_ratio - 1) / digi_ratio;
				if ((cycle_count)k < step) step = k;
			}
		}
		cycle_count d = step;
		pos += sidptr->clock(d, out + pos, len - pos);
		uint64_t adv = (uint64_t)(uint32_t)(step - d) * digi_ratio + digi_frac;
		digi_pos += (uint32_t)(adv >> 16); digi_frac = adv & 0xffff;
		if (d > 0) break;                      // buffer full
	}
}

void AudioPlaySID::reset(void)
{
	sid.reset();
	digi_flush = true;                         // core 1 drops the queued volume writes (it owns the head)
}

// immediate write (everything but $D418 from the CPU; all registers from a state load)
void AudioPlaySID::setreg(int ofs, int val)
{
	sid.write(ofs, val);
	if (ofs == 0x18) digi_flush = true;        // a state load: queued volume writes are stale
}

