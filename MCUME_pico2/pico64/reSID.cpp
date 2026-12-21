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
 * C64 runs on core 0; a register written at once only takes effect at the next block, so
 * thousands of volume writes a second all collapsed into one per block. Core 0 queues each
 * volume write with its cycle (cia_abs); core 1 runs the SID up to that cycle, writes it, and
 * goes on. C64 time is mapped to SID time with a delay of DIGI_LAT cycles, which covers core 0
 * running a frame ahead or behind real time; the mapping follows drift once a buffer
 * and starts again after a gap or a big jump (menu, turbo, a slow frame). Other registers are
 * still written at once, so reads (voice 3 as a random number source) are unchanged. */
#define DIGI_Q 512                        // queued volume writes (about 60 ms of an 8 kHz digi)
#define DIGI_LAT 24000                    // C64 cycles of delay: about 1.2 frames
static uint32_t digi_ts[DIGI_Q];
static uint8_t digi_val[DIGI_Q];
static volatile uint16_t digi_head = 0, digi_tail = 0;   // core 1 reads at head, core 0 adds at tail
static uint32_t sid_now = 0;               // SID cycles run so far (core 1)
static uint32_t digi_offset = 0;           // C64 cycle - SID cycle
static bool digi_synced = false;
static uint32_t digi_idle = 0;             // SID cycles since the queue was last used
static volatile bool digi_flush = false;   // set by reset() on core 0; core 1 empties the queue

void AudioPlaySID::digi_write(uint32_t ts, uint8_t val)
{
	uint16_t t = digi_tail, n = (t + 1) & (DIGI_Q - 1);
	if (n == digi_head) {                  // full (core 1 stalled): the newest entry takes the new
		t = (t - 1) & (DIGI_Q - 1);        // value; it is far from the head core 1 is reading
		digi_ts[t] = ts;
		digi_val[t] = val;
		return;
	}
	digi_ts[t] = ts;
	digi_val[t] = val;
	__sync_synchronize();
	digi_tail = n;
}

void AudioPlaySID::update(float samplerate, void * stream, int len) {
	// only update if we're playing
	if (!playing) return;

	short int *out = (short int *)stream;
	int pos = 0;
	if (digi_flush) { digi_head = digi_tail; digi_synced = false; digi_flush = false; }
	// follow drift between the C64's pace and the audio clock (about 0.3%): once a buffer, keep
	// the newest queued write about DIGI_LAT cycles ahead of the SID
	if (digi_synced && digi_head != digi_tail) {
		__sync_synchronize();
		int32_t lead = (int32_t)(digi_ts[(digi_tail - 1) & (DIGI_Q - 1)] - digi_offset - sid_now);
		int32_t err = lead - DIGI_LAT;
		if (err > 2000 || err < -2000) digi_offset += err / 16;
	}
	while (pos < len) {
		bool have = digi_head != digi_tail;
		cycle_count step = csdelta;            // more than a buffer's worth: stops when full
		if (have) {
			__sync_synchronize();
			uint32_t ts = digi_ts[digi_head];
			if (!digi_synced || digi_idle > 4 * DIGI_LAT) { digi_offset = ts - (sid_now + DIGI_LAT); digi_synced = true; }
			int32_t when = (int32_t)(ts - digi_offset - sid_now);
			if (when < -DIGI_LAT || when > 4 * DIGI_LAT) {      // a jump: map it afresh
				digi_offset = ts - (sid_now + DIGI_LAT);
				when = DIGI_LAT;
			}
			digi_idle = 0;
			if (when <= 0) {                   // due now (or late)
				sidptr->write(0x18, digi_val[digi_head]);
				digi_head = (digi_head + 1) & (DIGI_Q - 1);
				continue;
			}
			if (when < step) step = when;
		}
		cycle_count d = step;
		int n = sidptr->clock(d, out + pos, len - pos);
		pos += n;
		uint32_t used = (uint32_t)(step - d);
		sid_now += used;
		if (!have) digi_idle += used;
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

