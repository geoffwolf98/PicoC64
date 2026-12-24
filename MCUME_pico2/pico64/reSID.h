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
#include "reSID/sid.h"
#include <stdint.h>

#ifndef play_sid_h_
#define play_sid_h_


class AudioPlaySID
{
public:
	AudioPlaySID(void) {  }
	void begin(float samplerate, int blocksize);
	void setClock(float clockfreq);   // PicoC64: SID clock, PAL 985248 or NTSC 1022727 Hz
	void setreg(int ofs, int val);
	// PicoC64: a write to $D418 (volume) at C64 cycle ts. Written at that exact point of the
	// sound (on core 1, in update) instead of at once, so sample playback through the volume
	// register ("digis": speech in Impossible Mission, drums) keeps its timing.
	void digi_write(uint32_t ts, uint8_t val);
	inline uint8_t getreg(int ofs) { return sid.read(ofs); }
	void reset(void);
	void stop(void);
	void update(float samplerate, void * stream, int len);	
	inline bool isPlaying(void) { return playing; }	
private:
	cycle_count csdelta;	
	volatile bool playing;
	SID sid;
	SID* sidptr;
};


// PicoC64: the C64 cycle that playback has reached (core 1, after AudioPlaySID::update)
uint32_t digi_position(void);
#endif
