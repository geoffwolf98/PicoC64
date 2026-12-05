#ifndef ZIPFILE_H
#define ZIPFILE_H
#include <stdint.h>
// .zip archives on the SD card (stored and deflated entries)
bool is_zip(const char *path);
// names of entries ending with one of exts (".D64|.G64|.PRG"); returns the count or -1
int zip_list(const char *zippath, const char *exts, char (*names)[96], int maxn);
// extract entry to outpath; work = 36 KB scratch (32 KB window + 4 KB input). 0 = ok
int zip_extract(const char *zippath, const char *entry, const char *outpath, uint8_t *work);
#endif
