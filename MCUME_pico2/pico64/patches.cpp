/*
	Copyright Frank Bösing, 2017

	This file is part of Teensy64.

    Teensy64 is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License, or
    (at your option) any later version.

    Teensy64 is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with Teensy64.  If not, see <http://www.gnu.org/licenses/>.

    Diese Datei ist Teil von Teensy64.

    Teensy64 ist Freie Software: Sie können es unter den Bedingungen
    der GNU General Public License, wie von der Free Software Foundation,
    Version 3 der Lizenz oder (nach Ihrer Wahl) jeder späteren
    veröffentlichten Version, weiterverbreiten und/oder modifizieren.

    Teensy64 wird in der Hoffnung, dass es nützlich sein wird, aber
    OHNE JEDE GEWÄHRLEISTUNG, bereitgestellt; sogar ohne die implizite
    Gewährleistung der MARKTFÄHIGKEIT oder EIGNUNG FÜR EINEN BESTIMMTEN ZWECK.
    Siehe die GNU General Public License für weitere Details.

    Sie sollten eine Kopie der GNU General Public License zusammen mit diesem
    Programm erhalten haben. Wenn nicht, siehe <http://www.gnu.org/licenses/>.

*/

#include <stdio.h>
#include <string.h>
#include "patches.h"
extern uint8_t kernal_ram[8192];   // pla.cpp: KERNAL loaded from the SD card
#include "vdrive.h"
#include "t64.h"
extern "C" {
#include "ff.h"
#include "tf_card.h"
}
// Write ASCII text to C64 screen RAM row (0-24) as screen codes
static void diagLine(int row, const char *t) {
	for (int i = 0; i < 40; i++) {
		char c = *t ? *t++ : ' ';
		if (c >= 'a' && c <= 'z') c -= 'a' - 1;
		else if (c >= 'A' && c <= 'Z') c -= 'A' - 1;
		else if (c == '@' || c < 0x20 || c > 0x3f) { if (!(c >= 1 && c <= 26)) c = 0x20; }
		cpu.RAM[0x0400 + row * 40 + i] = c;
	}
}
static void loadDiag(const char *name) {
	char ln[48];
	FILINFO fi;
	DIR d;
	FRESULT r1 = f_stat(name, &fi);
	FRESULT r2 = f_opendir(&d, "/");
	FRESULT r3 = f_opendir(&d, "c64");
	snprintf(ln, sizeof(ln), "NAME=%.30s", name);            diagLine(1, ln);
	snprintf(ln, sizeof(ln), "STAT=%d ROOT=%d C64DIR=%d", r1, r2, r3); diagLine(2, ln);
	snprintf(ln, sizeof(ln), "CMD0=%d CMD8=%d TYPE=%d", sd_diag_cmd0, sd_diag_cmd8, sd_diag_type); diagLine(0, ln);
	if (r3 == FR_OK) {
		int n = 0;
		while (n < 2 && f_readdir(&d, &fi) == FR_OK && fi.fname[0]) {
			snprintf(ln, sizeof(ln), "C64: %.34s", fi.fname); diagLine(3 + n, ln); n++;
		}
		f_closedir(&d);
	}
}

#include "emuapi.h"
#include "platform_config.h"


#define DIRECTORY ROMSDIR + "/\0"

static char filename[64];
static char buffer[2];

extern char * menuSelection(void);

void patchLOAD(void) {

int device;
int secondaryAddress;
uint16_t addr,size;

	device = cpu.RAM[0xBA];
	// PicoC64: a .T64 picked in the menu is the tape in the datasette
	if (device == 1 && t64_mounted()) {
		if (!t64_kernal_load()) cpu.pc = 0xf530;   // ?FILE NOT FOUND
		return;
	}
	// A mounted .d64 on drive 8/9 is served by the virtual drive through the ROM LOAD
	if (device != 1 && device != 8 || vdrive_mounted(device)) {
		//Jump to unpatched original address:
		cpu.pc = kernal_ram[cpu.pc - 0xe000 + 1] * 256 + kernal_ram[cpu.pc - 0xe000];
		return;
	};


#if XXX
	if (cpu.RAM[cpu.RAM[0xBC] * 256 + cpu.RAM[0xBB]] == '$' && cpu.RAM[0xB7] == 1) {
		//Directoy listing with LOAD "$"
		printf("Listing of ");
		printf(DIRECTORY);
		printf("\n");
		file = SD.open(DIRECTORY);
		int blocks, start, len;
		addr = cpu.RAM[0x2C] * 256 + cpu.RAM[0x2B];

		/*first line of BASIC listing */
		start = addr;
		cpu.RAM[addr++] = (start + 30) & 0xff;
		cpu.RAM[addr++] = (start + 30) >> 8;
		blocks = 0;
		cpu.RAM[addr++] = blocks & 0xff;
		cpu.RAM[addr++] = blocks >> 8;

		const char title[] = "\x12\"TEENSY64        \" FB " VERSION;
		strcpy((char * )&cpu.RAM[addr], title);
		addr = start + 30;

		while (true) {
			entry = file.openNextFile();
			if (! entry) {
				// no more files
				break;
			}
			int offset;
			if (!entry.isDirectory()) {

				/* Listing to BASIC-RAM */
				start = addr;
				offset = 0;

				//pointer to next line:
				cpu.RAM[addr++] = (start + 32) & 0xff;
				cpu.RAM[addr++] = (start + 32) >> 8;

				//# of blocks
				blocks = ceil((float)entry.size()/256.0f);
				cpu.RAM[addr++] = blocks & 0xff;
				cpu.RAM[addr++] = blocks >> 8;

				if (blocks < 100)   { cpu.RAM[addr++] = ' '; offset++;}
				if (blocks < 10)    { cpu.RAM[addr++] = ' '; offset++; }
			 	cpu.RAM[addr++] = ' ';

				//filename:
				cpu.RAM[addr++] = '"';
				char *s = (char * )&cpu.RAM[addr];
				entry.getName(s, 17);
				while(*s) {*s = toupper(*s); s++;}
				//strcpy((char * )&cpu.RAM[addr], entry.name());
				len = strlen((char * )&cpu.RAM[addr]);

				if (len > 16) len = 16;
				addr += len;
				cpu.RAM[addr++] = '"';

				//fill with space
				while ((addr-start) < (32)) { cpu.RAM[addr++] = ' ';}

				//display "PRG"
				addr = start + 23 + offset;
				cpu.RAM[addr++] = ' ';
				cpu.RAM[addr++] = 'P';
				cpu.RAM[addr++] = 'R';
				cpu.RAM[addr++] = 'G';

				//line-ending
				cpu.RAM[start+31] = 0;
				addr = start + 32;

				/* Listing to serial console */
				itoa (blocks,filename,10);
				len = strlen(filename);
				while (len < 4) { strcat(filename," "); len++; };
				strcat(filename, "\"");
				char nbuf[18] = {0};
				entry.getName(nbuf, 17);
				strcat(filename, nbuf);
				//strcat(filename, entry.getName());
				strcat(filename, "\"");
				len = strlen(filename);
				while (len < 18+4) { strcat(filename," "); len++; };
				strcat(filename," PRG   ");
				//printf(filename);

			}
			entry.close();
		}
		file.close();

        /*add last line to BASIC listing*/
		start = addr;
		cpu.RAM[addr++] = (start + 32) & 0xff;
		cpu.RAM[addr++] = (start + 32) >> 8;
		//# of blocks. todo : determine free space on sd card
		blocks = 65535;
		cpu.RAM[addr++] = blocks & 0xff;
		cpu.RAM[addr++] = blocks >> 8;
		if (blocks < 100) { cpu.RAM[addr++] = ' ';}
		if (blocks < 10)  { cpu.RAM[addr++] = ' ';}
		const char blockfree[] = "BLOCKS FREE.";

		strcpy((char * )&cpu.RAM[addr], blockfree);
		len = strlen(blockfree);
		addr += len;
		while ((addr-start) < (32)) { cpu.RAM[addr++] = ' ';}
		cpu.RAM[start+31] = 0;
		cpu.RAM[start+32] = 0;
		cpu.RAM[start+33] = 0;

		cpu.y = 0x49; //Offset for "LOADING"
		cpu.pc = 0xF12B; //Print and return
		return;
	} // end directory listing
#endif

	//$B7    : Length of file name or disk command
	//$BB-$BC: Pointer to current file name or disk command
  memset(filename,0,sizeof(filename));
  if ( cpu.RAM[0xB7] == 0) {
	strcpy(filename,menuSelection());
  }
  else {
	strncpy(filename, (char*)&cpu.RAM[cpu.RAM[0xBC] * 256 + cpu.RAM[0xBB]], cpu.RAM[0xB7] );
  }     
	secondaryAddress = cpu.RAM[0xB9];

  //Serial.println("loading");
	//printf("%s,%d,%d:", filename, device, secondaryAddress);
#ifdef EXTERNAL_SD  
  tft.stopDMA();
  //emu_resetSD();
  tft.fillScreenNoDma( RGBVAL16(0x00,0x00,0x00) );
#endif  
	if (filename[0] == '*' || filename[0] == '$') { cpu.pc = 0xf530; return; }
	// Try: name as typed, c64/name, name.PRG, c64/name.PRG
	{
		static char trial[80];
		const char * pre[2] = {"", ROMSDIR "/"};
		const char * suf[2] = {"", ".PRG"};
		for (int i = 0; i < 4; i++) {
			snprintf(trial, sizeof(trial), "%s%s%s", pre[i & 1], filename, suf[i >> 1]);
			if (emu_FileOpen(trial, "r+b")) { emu_FileClose(0); strcpy(filename, trial); break; }
		}
	}
	if (emu_FileOpen(filename, "r+b") == 0) {
		//Serial.println("not found");
		cpu.pc = 0xf530; //Jump to $F530
#ifdef EXTERNAL_SD  
    tft.startDMA(); 
#endif  
		return;
	}

	uint32_t fsize = emu_FileSize(filename);
	int f = emu_FileOpen(filename, "r+b");
	emu_FileRead(buffer, 2, f);
	addr = buffer[1] * 256 + buffer[0];
	// Refuse anything that is not a PRG fitting in the 64K address space (e.g. a .d64)
	if (fsize < 3 || (uint32_t)addr + (fsize - 2) > 0x10000) {
		emu_FileClose(f);
		cpu.pc = 0xf530; // ?FILE NOT FOUND
		return;
	}
	size = fsize;
	emu_FileRead((char*)&cpu.RAM[addr], size - 2, f);
	emu_FileClose(f);

	cpu.RAM[0xAF] = (addr + size - 2) & 0xff;
	cpu.RAM[0xAE] = (addr + size - 2) / 256;

	cpu.y = 0x49; //Offset for "LOADING"
	cpu.pc = 0xF12B; //Print and return
	emu_printf("loaded");
#ifdef EXTERNAL_SD  
  tft.startDMA(); 
#endif
	return;
}

void patchSAVE(void) {
	// KERNAL SAVE: A = zero-page pointer to start address, X/Y = end address
	int device = cpu.RAM[0xBA];
	if (vdrive_mounted(device) || (device != 1 && device != 8)) {
		// mounted image (or other device): run the ROM SAVE, served by the virtual drive
		cpu.pc = kernal_ram[cpu.pc - 0xe000 + 1] * 256 + kernal_ram[cpu.pc - 0xe000];
		return;
	}
	// No image: save as a .PRG file in the c64/ folder on the SD card
	uint16_t start = cpu.RAM[cpu.a] | (cpu.RAM[(uint8_t)(cpu.a + 1)] << 8);
	uint16_t end = cpu.x | (cpu.y << 8);
	char name[24] = {0};
	int len = cpu.RAM[0xB7]; if (len > 16) len = 16;
	memcpy(name, &cpu.RAM[cpu.RAM[0xBC] * 256 + cpu.RAM[0xBB]], len);
	char *p = name; if (*p == '@') p++;
	char *c = strchr(p, ':'); if (c) p = c + 1;
	static char path[64];
	if (!*p || end <= start) {
		cpu.pc = 0xF710; // ?MISSING FILE NAME
		return;
	}
	snprintf(path, sizeof(path), ROMSDIR "/%s%s", p, strchr(p, '.') ? "" : ".PRG");
	FIL f;
	UINT n;
	bool ok = f_open(&f, path, FA_CREATE_ALWAYS | FA_WRITE) == FR_OK;
	if (ok) {
		uint8_t hdr[2] = {(uint8_t)(start & 0xff), (uint8_t)(start >> 8)};
		ok = f_write(&f, hdr, 2, &n) == FR_OK && f_write(&f, &cpu.RAM[start], end - start, &n) == FR_OK;
		f_close(&f);
	}
	if (!ok) { cpu.pc = 0xF707; return; } // ?DEVICE NOT PRESENT
	// return to caller with carry clear
	uint8_t lo = cpu.RAM[0x100 + (uint8_t)(cpu.sp + 1)];
	uint8_t hi = cpu.RAM[0x100 + (uint8_t)(cpu.sp + 2)];
	cpu.sp += 2;
	cpu.pc = (lo | (hi << 8)) + 1;
	cpu.cpustatus &= ~0x01;
}
