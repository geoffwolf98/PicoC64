// PicoC64: 1541 drive noises. See disknoise.h.
#include "disknoise.h"
#include "reSID.h"

extern uint32_t cia_abs;
volatile uint8_t disknoise_level = 0;

// ---- events from core 0: C64 cycle (low 24 bits) << 8 | what
#define DN_Q 64
static uint32_t q[DN_Q];
static volatile uint8_t q_head = 0, q_tail = 0;
static volatile bool motor_now = false;                  // for noise switched on while it spins

void disknoise_event(uint8_t what) {
    if (what == DN_MOTOR_ON) motor_now = true;
    else if (what == DN_MOTOR_OFF) motor_now = false;
    if (!disknoise_level) return;
    uint8_t t = q_tail, n = (t + 1) % DN_Q;
    if (n == q_head) return;                             // full: one click fewer
    q[t] = cia_abs << 8 | what;
    __sync_synchronize();
    q_tail = n;
}

// ---- sounds. A click is two damped resonances (the frame and the head carriage) set off by a
// short burst of noise; the motor is filtered noise and a hum, swelling once a turn (300 rpm).
struct res_t { float a1, a2, y1, y2; };
static inline float ring(res_t &r, float x) {
    float y = x + r.a1 * r.y1 - r.a2 * r.y2;
    r.y2 = r.y1; r.y1 = y;
    return y;
}
// Pitched well above the real thing: the PicoCalc speakers have next to nothing below 400 Hz.
// a1 = 2 R cos w, a2 = R * R at 22050 Hz; R = exp(-1 / (decay in samples))
static res_t body = {1.96864f, 0.98500f, 0, 0};          // 450 Hz, 6 ms
static res_t head = {1.73807f, 0.96437f, 0, 0};          // 1700 Hz, 2.5 ms
static res_t stop = {1.98268f, 0.99097f, 0, 0};          // 320 Hz, 10 ms
static res_t whir = {1.79770f, 0.89281f, 0, 0};          // 1100 Hz, broad: motor noise
static float hit = 0, thud = 0;                          // what is left of the bursts
static float motor = 0;                                  // 0 to 1, spins up and down
static bool motor_on = false;
static uint32_t turn = 0, hum = 0, rnd = 0x1234567;

static inline float noise(void) { rnd = rnd * 1664525u + 1013904223u; return (int32_t)rnd * (1.0f / 2147483648.0f); }
static inline float tri(uint32_t ph) { int32_t v = (int32_t)ph; return (v < 0 ? -(float)v : (float)v) * (1.0f / 1073741824.0f) - 1.0f; }

static void strike(uint8_t what) {
    switch (what) {
        case DN_STEP: hit += 1.0f + 0.25f * noise(); break;
        case DN_KNOCK: hit += 1.4f; thud += 1.0f; break;
        case DN_MOTOR_ON: motor_on = true; break;
        case DN_MOTOR_OFF: motor_on = false; break;
    }
    if (hit > 2.5f) hit = 2.5f;
    if (thud > 1.5f) thud = 1.5f;
}

void disknoise_mix(int16_t *buf, int n) {
    static bool was = false;
    uint8_t level = disknoise_level;
    if (!level) {
        if (was) {                                       // switched off: forget everything
            q_head = q_tail; motor = hit = thud = 0; motor_on = was = false;
            body.y1 = body.y2 = head.y1 = head.y2 = stop.y1 = stop.y2 = whir.y1 = whir.y2 = 0;
        }
        return;
    }
    if (!was) { was = true; motor_on = motor_now; }
    if (q_head == q_tail && !motor_on && motor <= 0 && hit < 0.001f && thud < 0.001f &&
        body.y1 * body.y1 + body.y2 * body.y2 + stop.y1 * stop.y1 + stop.y2 * stop.y2 < 1e-3f) return;   // silent
    const float gain = level == 2 ? 1.0f : 0.45f;
    // the C64 cycle that sample i is playing (digi_position() is the end of this block)
    uint32_t pos = digi_position() - (uint32_t)n * 45;
    for (int i = 0; i < n; i++, pos += 45) {
        while (q_head != q_tail) {
            __sync_synchronize();
            uint32_t e = q[q_head];
            int32_t when = (int32_t)((e & 0xffffff00) - (pos << 8)) >> 8;
            if (when > 0 && when < 100000) break;        // not yet
            strike(e & 0xff);
            q_head = (q_head + 1) % DN_Q;
        }
        float w = noise(), s = 0;
        hit *= 0.93f; thud *= 0.985f;
        float x = hit * w;
        s += ring(body, x * 260.0f + hit * 90.0f) + ring(head, x * 900.0f);
        s += ring(stop, thud * (14.0f + 24.0f * w));
        if (motor_on) { if (motor < 1.0f) motor += 1.0f / 9000; }
        else if (motor > 0) { motor -= 1.0f / 13000; if (motor < 0) motor = 0; }
        if (motor > 0) {
            turn += (uint32_t)(5.0 * 4294967296.0 / 22050);
            hum += (uint32_t)((float)(4294967296.0 / 22050) * 600.0f * motor);
            float swell = 0.8f + 0.2f * tri(turn);
            s += motor * swell * (ring(whir, w * 260.0f) + 350.0f * tri(hum));
        }
        int32_t v = buf[i] + (int32_t)(s * gain);
        buf[i] = v > 32767 ? 32767 : v < -32768 ? -32768 : v;
    }
}
