#ifndef PICOC64_VSF_H
#define PICOC64_VSF_H
// VICE snapshot (.vsf) loading. Detection is by content, so a snapshot with
// the wrong extension (.d64, .prg, ...) is still recognised.
bool vsf_is_snapshot(const char *path);
// Restores CPU, RAM, CPU port, CIA1/2, VIC-II and SID from a C64 snapshot.
// Returns 0 on success or a VSF_ERR_* code (machine state is only touched
// once the file has been fully validated, except for read errors mid-RAM).
int vsf_load(const char *path);
const char *vsf_error(int e);
enum { VSF_OK = 0, VSF_ERR_OPEN, VSF_ERR_NOTVSF, VSF_ERR_MACHINE, VSF_ERR_MISSING, VSF_ERR_CART, VSF_ERR_READ };
#endif
