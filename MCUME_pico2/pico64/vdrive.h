#ifndef VDRIVE_H
#define VDRIVE_H
#include <stdint.h>
void vdrive_trap(uint16_t addr);
bool vdrive_mount(int dev, const char *path, bool readonly);
void vdrive_eject(int dev);
bool vdrive_mounted(int dev);
bool vdrive_readonly(int dev);
bool vdrive_set_readonly(int dev, bool ro);
const char *vdrive_path(int dev);
bool vdrive_create_blank(const char *path, const char *name);
void vdrive_reset_bus(void);
void kernal_patch_init(void);
void vdrive_set_truedrive(bool on);
#ifdef __cplusplus
extern "C" {
#endif
#include "ff.h"
#ifdef __cplusplus
}
#endif
FIL *vdrive_fil(int dev);
bool vdrive_is_g64(int dev);   // GCR image (true drive only)
bool vdrive_is_d81(int dev);   // 1581 image (virtual drive only)
uint32_t vdrive_activity(int *dev, int *track, bool *write, uint32_t *bytes);
#endif
