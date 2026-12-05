#ifndef _PLATFORM_CONFIG_H_
#define _PLATFORM_CONFIG_H_

#define PICOCALC       1
//#define PICOHYPERPET   1
//#define PICO2ZX   1

#ifdef PICOHYPERPET

#define KEYLAYOUT      KLAYOUT_UK

#define INVX           1
#define HAS_SND        1
#define USE_VGA        1
#define HAS_USBHOST    1
#define HAS_USBPIO     1
//#define ILI9341        1
//#define ST7789         1
//#define SWAP_JOYSTICK  1
//#define LOHRES         1
//#define ROTATE_SCREEN  1
//#define FLIP_SCREEN  1
//#define HAS_PSRAM      1

#endif // PICOHYPERPET

#ifdef PICOCALC
#define KEYLAYOUT      KLAYOUT_UK
#define ILI9488        1
#define HAS_SND        0
// Add your custom PICOCALC configuration here
// Examples:
// #define CUSTOM_RESOLUTION 1
// #define CALCULATOR_MODE 1
#endif // PICOCALC

#ifdef PICO2ZX

#define KEYLAYOUT      KLAYOUT_UK

#define INVX           1
#define HAS_SND        1
#define ST7789         1
//#define USE_VGA        1
#define HAS_USBHOST    1
#endif //PICO2ZX


#ifdef HAS_SND

#define SOUNDRATE 22050                           // sound rate [Hz]

//#define AUDIO_8BIT     1
#define AUDIO_1DMA      1


#ifdef AUDIO_8BIT
typedef uint8_t  audio_sample;
#else
typedef short  audio_sample;
#endif //AUDIO_8BIT

#endif //HAS_SND

#include "program_config.h"

#endif //_PLATFORM_CONFIG_H_
