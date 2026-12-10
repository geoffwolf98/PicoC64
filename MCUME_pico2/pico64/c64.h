extern void c64_Init(void);
extern void c64_Step(void);
extern void c64_Start(char * filename);
extern void c64_Input(int key);
extern void picoCalc_Input(int key);
extern void picoCalc_KeyEvent(int code, bool pressed);
extern int picoCalc_LastCode(void);
extern int picoCalc_ShiftLock(void);

extern void picoCalc_ReleaseAll(void);
extern void c64_ColdReset(void);
void c64_SetNTSC(bool on, bool reset);   // PAL/NTSC machine; reset = restart the C64 (needed for the KERNAL)
extern void c64_TypeKeys(const char *s, int n);
extern bool c64_AtPrompt(void);
