/* SB HOME (NEEDLE HOME until 0.6): a home screen for the UV-5R Mini on Open-UV5R-Mini, 1.0.26 and newer.
 * https://github.com/MegaTheLEGEND/Open-UV5R-Mini   (its keys follow SIMPLE HOME from UV-5R-Mini-Apps)
 *
 * The last 20 seconds of signal against noise over the selected channel, with the previous and the next one around it, or
 * over a tuning scale in VFO mode. The band of static is the noise this radio hears here with the squelch closed; what is over
 * it is the signal, in solid color: blue in the noise, yellow when scratchy, green when clear, so the colored part is the signal to noise
 * ratio, in dB at its right. The radio can't hear the noise under a signal, so the band holds its level until that ends.
 * WORD_DB, where it turns from one to the next, is a guess to be set by ear. Sending, the graph is the microphone level
 * (the chip's voice amplitude, REG_64). That scale is a guess, as in the firmware's own mic meter: nobody has measured it.
 *
 * # tapped changes the graph to a heat map and back. In it the level is absolute: a row's color is its dBm, whatever the noise
 * is. One line across all of it is the noise as it is now, and moves up and down with it; under a signal the radio can't hear
 * the noise, so it stays where it was. The choice is kept with the app.
 *
 * One side only: dual watch waits while this is open.
 *
 * Keys: UP/DN channel or step; digits a channel number or a frequency (* is the point, MENU or a pause sets it);
 * V/M channel or VFO; # held (as on the main screen) or * scan; # tapped the graph's look; * held the key lock; = held the monitor;
 * MENU the radio's menu; EXIT drops what was typed. Scanning: UP/DN the way, or on from a signal; 0 on from a signal; EXIT
 * back to where it started; any other key stops it there. */
#include "app/userapp.h"
#include "store/calib.h"
#include "radio/tones.h"
#include "app/input.h"
#include "board.h"
#include "driver/gpio.h"
#include "driver/bk4819.h"
#include "driver/extflash.h"

#define APP_HOME 1
#define APP_VERSION "0.12"

/* ---- generated: digits from Inter SemiBold (SIL Open Font License), the firmware's 9x12 letters */
static const uint16_t DIG_S_AT[13] = { 0, 139, 227, 330, 450, 561, 671, 821, 896, 1043, 1182, 1206, 1232 };
#define DIG_S_W 14
#define DIG_S_H 19
#define DIG_S_DOT 7
static const uint8_t DIG_S[1291] = {
	15,0,16,128,192,225,192,112,16,4,64,224,245,208,32,2,32,224,242,176,192,242,208,16,
	1,160,241,208,32,1,48,224,241,112,0,16,242,64,3,96,241,208,0,96,241,208,4,16,
	242,48,112,241,144,5,176,241,80,144,241,112,5,160,241,112,176,241,96,5,144,241,128,176,
	241,96,5,144,241,145,241,112,5,160,241,112,128,241,144,5,176,241,80,96,241,208,4,16,
	242,48,32,242,48,3,96,241,224,1,160,241,208,32,1,48,224,241,128,1,32,224,242,176,
	192,242,208,16,2,64,224,245,208,32,4,16,128,208,225,192,112,16,2,15,2,16,160,242,
	96,6,64,224,243,96,5,128,242,224,241,96,5,224,240,224,80,176,241,96,5,224,192,32,
	0,176,241,96,5,112,2,176,241,96,9,176,241,96,9,176,241,96,9,176,241,96,9,176,
	241,96,9,176,241,96,9,176,241,96,9,176,241,96,9,176,241,96,9,176,241,96,9,176,
	241,96,9,176,241,96,9,176,241,96,2,15,1,80,160,208,224,192,160,48,4,16,176,246,
	128,3,144,242,176,144,192,242,96,1,32,242,48,2,112,241,224,1,80,241,160,4,224,241,
	32,0,64,129,64,4,192,241,48,8,16,224,241,16,8,128,241,160,8,80,241,224,32,7,
	64,242,80,7,64,224,241,112,7,64,224,241,112,7,64,224,241,128,7,64,224,241,144,7,
	64,224,241,144,7,48,224,242,150,80,0,112,250,112,0,112,250,112,15,0,48,160,192,224,
	208,160,80,5,144,246,192,16,2,128,242,192,144,176,242,160,1,16,242,80,2,64,242,32,
	0,64,225,176,4,176,241,80,9,176,241,80,8,48,241,224,16,4,16,96,112,144,242,80,
	5,48,243,176,32,6,48,244,208,64,8,48,144,242,64,9,128,241,192,9,64,242,0,144,
	241,128,4,80,241,224,0,96,241,224,64,2,32,208,241,160,0,16,192,242,192,160,176,242,
	224,48,1,32,192,246,224,64,4,80,160,208,224,208,176,112,16,2,15,4,160,242,128,7,
	64,243,128,7,208,243,128,6,112,241,208,241,128,5,32,224,240,208,96,241,128,5,176,241,
	64,96,241,128,4,80,241,160,0,96,241,128,3,16,208,240,224,32,0,96,241,128,3,128,
	241,112,1,96,241,128,2,48,241,208,2,96,241,128,2,192,241,64,2,96,241,128,1,96,
	241,160,3,96,241,128,1,176,251,192,176,251,192,96,150,176,241,192,144,112,7,112,241,128,
	9,112,241,128,9,112,241,128,1,14,48,249,2,64,249,2,96,241,192,150,2,112,241,80,
	9,144,241,64,9,160,241,32,9,192,241,32,144,192,224,192,128,16,3,208,241,224,244,208,
	48,2,242,224,160,112,160,242,192,2,48,80,112,32,2,48,224,241,96,9,112,241,144,9,
	64,241,192,1,17,5,64,241,176,0,64,241,192,4,128,241,144,1,242,96,2,48,224,241,
	64,1,112,242,192,144,176,242,160,3,144,246,160,16,4,48,160,192,224,208,160,80,3,15,
	0,16,112,192,225,176,112,16,4,32,208,245,208,48,2,16,208,242,208,192,242,208,16,1,
	128,241,208,32,1,32,208,241,128,0,16,224,241,32,3,64,193,160,0,80,241,176,9,112,
	241,112,16,112,192,224,208,160,32,2,144,241,96,192,244,224,96,1,176,241,208,240,192,112,
	128,208,242,32,0,192,242,144,2,16,192,241,160,0,176,241,208,4,48,241,224,0,160,241,
	160,5,224,241,16,112,241,160,5,242,0,48,241,224,16,3,64,241,208,1,192,241,160,2,
	32,208,241,128,1,48,242,208,144,160,224,241,208,16,2,80,224,245,192,48,4,32,128,176,
	224,208,176,112,3,14,250,208,1,250,208,1,151,192,241,192,9,192,241,112,8,64,241,224,
	16,8,176,241,112,8,64,241,224,16,8,176,241,128,8,48,241,224,16,8,176,241,128,8,
	48,242,16,8,160,241,144,8,48,242,32,8,160,241,144,8,32,242,32,8,144,241,144,8,
	32,242,32,8,144,241,160,7,15,0,48,160,192,224,208,176,96,5,144,246,192,16,2,112,
	242,176,128,144,224,241,176,2,208,241,112,2,32,224,241,48,0,32,242,4,160,241,96,0,
	16,242,4,160,241,96,1,176,241,96,2,32,224,240,224,16,1,32,208,241,144,96,128,224,
	241,96,3,16,160,244,208,48,3,16,176,246,208,64,1,16,208,241,176,48,16,32,128,242,
	64,0,112,241,192,4,128,241,192,0,160,241,112,4,32,242,16,160,241,128,4,48,242,16,
	112,241,224,32,3,176,241,192,0,16,208,241,224,144,112,128,208,242,80,1,32,208,246,224,
	96,4,80,160,208,224,208,176,128,16,2,15,0,64,160,192,224,192,160,64,4,16,160,246,
	144,3,144,242,192,144,192,242,128,1,48,242,96,2,96,242,32,0,112,241,160,4,160,241,
	128,0,160,241,80,4,80,241,192,0,176,241,80,4,80,242,0,128,241,128,4,144,242,16,
	80,242,48,2,64,243,32,0,192,242,144,112,144,240,225,241,16,0,32,208,244,224,64,241,
	224,2,16,128,192,224,208,144,32,16,241,192,9,80,241,160,0,96,193,112,4,176,241,80,
	0,48,242,64,2,144,241,208,2,160,242,192,176,224,242,64,2,16,176,246,96,5,80,176,
	208,240,208,144,32,3,15,15,15,15,15,15,10,48,160,128,16,2,208,241,128,2,242,144,
	2,96,224,192,32,0,15,15,15,15,15,15,15,15,13,48,134,64,4,80,246,112,4,80,
	246,112,15,15,15,15,15,6,15,15,15,15,15,8,32,161,64,9,64,241,96,9,64,241,
	96,9,64,241,96,9,64,241,96,5,192,250,1,192,250,1,96,114,144,241,160,115,5,64,
	241,96,9,64,241,96,9,64,241,96,9,64,241,96,9,16,33,16,4,
};
static const uint16_t DIG_L_AT[13] = { 0, 154, 256, 373, 514, 634, 761, 923, 1015, 1181, 1341, 1372, 1401 };
#define DIG_L_W 16
#define DIG_L_H 22
#define DIG_L_DOT 8
static const uint8_t DIG_L[1469] = {
	15,3,96,176,208,240,224,176,96,16,5,48,208,246,208,64,3,48,224,249,64,2,192,242,
	208,112,64,96,192,242,208,16,0,96,242,208,16,2,16,192,242,128,0,192,242,48,4,32,
	242,208,0,242,208,6,176,242,48,242,128,6,112,242,96,242,112,6,80,242,128,242,80,6,
	64,242,144,242,64,6,32,242,160,242,80,6,48,242,144,242,112,6,80,242,128,242,128,6,
	96,242,96,242,208,6,176,242,48,192,242,48,4,32,242,208,0,96,242,208,16,2,16,176,
	242,128,1,208,242,208,112,64,96,192,242,224,16,1,48,224,249,64,3,48,208,246,224,64,
	6,96,176,208,240,224,176,112,16,3,15,5,16,160,243,32,7,64,208,244,32,6,128,246,
	32,5,144,242,208,192,242,32,5,160,241,144,16,144,242,32,5,160,224,80,1,144,242,32,
	5,112,32,2,144,242,32,10,144,242,32,10,144,242,32,10,144,242,32,10,144,242,32,10,
	144,242,32,10,144,242,32,10,144,242,32,10,144,242,32,10,144,242,32,10,144,242,32,10,
	144,242,32,10,144,242,32,10,144,242,32,10,144,242,32,2,15,3,48,144,192,225,176,144,
	32,5,16,144,247,144,16,3,176,249,144,2,112,242,208,80,32,48,112,224,242,80,1,208,
	241,224,16,3,48,242,176,0,32,242,128,5,192,241,224,0,16,130,48,5,160,241,224,11,
	208,241,192,10,96,242,96,9,48,224,241,208,9,32,224,241,224,32,8,32,224,242,80,8,
	48,224,242,96,8,48,224,242,96,8,48,224,242,80,8,64,224,242,80,8,64,243,80,8,
	80,243,128,39,17,253,80,32,253,80,32,253,80,15,3,32,128,176,208,224,192,160,80,6,
	128,247,176,32,3,144,249,208,16,1,96,242,224,112,48,32,80,192,242,144,1,192,241,224,
	48,3,16,208,241,224,1,208,225,160,5,144,242,32,10,144,242,16,9,16,208,241,208,8,
	16,80,208,242,64,5,16,245,208,64,6,16,244,192,64,7,16,225,244,208,48,9,32,128,
	242,224,32,10,96,242,160,10,16,242,208,80,178,80,5,16,242,224,64,242,192,16,4,128,
	242,176,0,192,242,208,112,64,48,80,176,243,80,0,32,224,250,112,2,48,176,247,224,112,
	5,64,144,176,225,192,160,112,16,2,15,7,192,243,48,8,112,244,48,7,32,245,48,7,
	176,245,48,6,96,242,176,242,48,5,16,224,241,160,96,242,48,5,160,241,224,32,96,242,
	48,4,64,242,96,0,96,242,48,3,16,208,241,192,1,96,242,48,3,144,242,48,1,96,
	242,48,2,48,242,128,2,96,242,48,2,192,241,208,3,96,242,48,1,112,242,64,3,96,
	242,48,1,242,144,4,96,242,48,1,254,208,254,208,254,208,40,128,242,64,33,8,112,242,
	48,10,112,242,48,10,112,242,48,1,15,1,144,250,160,2,176,250,160,2,192,250,160,2,
	224,241,144,55,32,2,242,112,10,32,242,80,10,48,242,48,10,80,242,32,64,144,192,208,
	176,112,16,3,96,242,160,245,208,48,2,128,251,48,1,112,224,241,192,80,32,16,64,192,
	242,192,3,16,48,5,192,242,80,10,48,242,144,11,242,176,11,242,176,0,208,225,160,5,
	48,242,144,0,192,242,48,4,192,242,64,0,80,242,224,112,33,80,192,242,160,2,144,249,
	224,16,3,128,247,176,32,5,32,128,176,208,240,208,160,80,3,15,4,80,160,208,240,208,
	176,112,16,5,16,176,246,224,80,3,16,192,249,80,2,160,242,208,128,80,96,176,242,224,
	32,0,64,242,192,16,3,128,242,112,0,160,242,32,5,162,128,0,224,241,160,10,48,242,
	96,0,32,128,176,208,192,128,32,2,96,242,64,96,245,224,112,1,112,242,128,248,112,0,
	128,244,160,48,16,48,144,243,32,128,243,112,4,112,242,160,112,242,208,6,208,241,224,80,
	242,160,6,160,242,32,242,160,6,160,242,0,224,241,208,6,224,241,208,0,128,242,128,4,
	128,242,144,0,16,224,242,160,64,32,64,160,242,224,16,1,64,250,64,3,64,224,246,208,
	64,5,16,112,176,224,240,224,176,112,3,15,0,192,252,128,0,192,252,128,0,192,252,128,
	0,32,56,144,242,96,9,16,224,241,208,10,128,242,96,9,16,224,241,208,10,128,242,96,
	9,16,224,241,208,10,128,242,96,9,16,224,241,208,10,128,242,80,9,32,242,208,10,144,
	242,80,9,32,242,192,10,144,242,80,9,32,242,192,10,144,242,80,9,32,242,192,10,144,
	242,80,9,32,242,192,8,15,3,32,128,176,208,224,192,160,80,6,128,247,192,48,3,128,
	249,224,32,1,64,242,224,96,32,0,48,176,242,192,1,144,242,80,4,192,242,32,0,176,
	242,5,112,242,64,0,160,242,5,112,242,32,0,80,242,96,4,192,241,208,2,176,241,224,
	112,32,16,48,176,242,64,2,16,144,247,208,80,4,48,144,245,224,96,16,3,128,244,224,
	243,208,48,1,128,242,192,48,1,16,112,224,241,224,33,242,192,16,4,80,242,160,96,242,
	112,6,224,241,224,128,242,96,6,224,242,80,242,192,5,64,242,224,16,208,242,176,48,1,
	16,112,224,242,112,0,48,224,244,224,244,160,2,48,192,247,224,128,5,64,144,176,208,224,
	192,160,112,16,2,15,3,48,144,208,225,208,144,48,5,16,128,247,160,16,3,176,249,192,
	2,112,242,224,112,49,96,224,242,128,0,16,224,241,224,32,3,16,224,241,224,16,80,242,
	112,5,96,242,96,112,242,48,5,32,242,160,112,242,48,5,16,242,208,64,242,96,5,80,
	243,32,242,224,16,3,16,208,243,0,144,242,208,80,17,80,208,244,0,16,224,247,208,160,
	242,1,32,176,245,192,32,176,241,224,3,96,176,209,176,96,1,208,241,176,10,32,242,128,
	32,178,96,5,128,242,48,0,224,241,224,32,3,80,242,192,1,128,242,224,128,80,96,160,
	243,48,2,176,249,112,3,16,160,246,224,96,6,48,144,192,225,192,128,32,3,15,15,15,
	15,15,15,15,15,9,48,112,64,3,64,242,112,2,144,242,192,2,112,242,176,2,16,160,
	224,192,32,1,15,15,15,15,15,15,15,15,15,15,15,15,2,248,112,5,248,112,5,248,
	112,15,15,15,15,15,15,15,2,15,15,15,15,15,15,5,128,145,48,11,208,241,80,11,
	208,241,80,11,208,241,80,11,208,241,80,11,208,241,80,5,80,252,208,0,80,252,208,0,
	80,252,208,6,208,241,80,11,208,241,80,11,208,241,80,11,208,241,80,11,208,241,80,11,
	128,161,48,15,5,
};
static const uint8_t LET[64][11] = {
	{0,0,0,0,0,0,0,0,0,0,0},
	{24,24,24,24,24,24,24,0,0,24,24},
	{102,102,102,36,0,0,0,0,0,0,0},
	{36,36,126,36,36,36,126,36,36,0,0},
	{16,60,82,80,48,28,18,18,82,60,16},
	{98,148,148,104,8,16,32,44,82,82,140},
	{56,108,108,56,48,90,206,204,204,118,0},
	{24,24,24,16,0,0,0,0,0,0,0},
	{12,24,48,48,48,48,48,48,48,24,12},
	{96,48,24,24,24,24,24,24,24,48,96},
	{0,0,16,84,56,124,56,84,16,0,0},
	{0,0,24,24,24,126,24,24,24,0,0},
	{0,0,0,0,0,0,0,24,24,16,32},
	{0,0,0,0,0,126,0,0,0,0,0},
	{0,0,0,0,0,0,0,0,0,24,24},
	{2,6,4,12,8,24,16,48,32,96,64},
	{60,102,195,199,203,211,227,195,195,102,60},
	{24,56,88,24,24,24,24,24,24,24,126},
	{60,102,195,3,6,12,24,48,96,192,255},
	{60,102,195,3,6,28,6,3,195,102,60},
	{6,14,30,54,102,198,198,255,6,6,6},
	{255,192,192,192,252,198,3,3,195,102,60},
	{28,48,96,192,252,198,195,195,195,102,60},
	{255,3,6,12,12,24,24,48,48,96,96},
	{60,102,195,195,102,60,102,195,195,102,60},
	{60,102,195,195,195,99,63,3,6,12,56},
	{0,0,24,24,0,0,0,24,24,0,0},
	{0,0,24,24,0,0,0,24,24,16,32},
	{0,2,6,12,24,48,24,12,6,2,0},
	{0,0,0,126,0,0,0,126,0,0,0},
	{0,64,96,48,24,12,24,48,96,64,0},
	{60,102,195,3,6,12,24,24,0,24,24},
	{60,102,195,195,219,219,219,222,192,102,60},
	{24,60,102,195,195,195,255,195,195,195,195},
	{252,198,195,195,198,252,198,195,195,198,252},
	{60,102,195,192,192,192,192,192,195,102,60},
	{248,204,198,195,195,195,195,195,198,204,248},
	{255,192,192,192,192,252,192,192,192,192,255},
	{255,192,192,192,192,252,192,192,192,192,192},
	{60,102,195,192,192,207,195,195,195,103,59},
	{195,195,195,195,195,255,195,195,195,195,195},
	{126,24,24,24,24,24,24,24,24,24,126},
	{31,6,6,6,6,6,6,6,198,108,56},
	{195,198,204,216,240,224,240,216,204,198,195},
	{192,192,192,192,192,192,192,192,192,192,255},
	{195,231,255,219,219,195,195,195,195,195,195},
	{195,227,227,211,211,203,203,199,199,195,195},
	{60,102,195,195,195,195,195,195,195,102,60},
	{252,198,195,195,195,198,252,192,192,192,192},
	{60,102,195,195,195,195,195,203,207,102,59},
	{252,198,195,195,198,252,216,204,198,195,195},
	{60,102,195,192,96,60,6,3,195,102,60},
	{255,24,24,24,24,24,24,24,24,24,24},
	{195,195,195,195,195,195,195,195,195,102,60},
	{195,195,195,195,195,195,195,102,102,60,24},
	{195,195,195,195,195,219,219,219,255,231,195},
	{195,195,102,102,60,24,60,102,102,195,195},
	{195,195,102,102,60,24,24,24,24,24,24},
	{255,3,6,12,24,24,48,96,192,192,255},
	{60,48,48,48,48,48,48,48,48,48,60},
	{64,96,32,48,16,24,8,12,4,6,2},
	{60,12,12,12,12,12,12,12,12,12,60},
	{24,60,102,195,0,0,0,0,0,0,0},
	{0,0,0,0,0,0,0,0,0,0,255},
};
/* ---- colors: the radio's theme, read at every full redraw */
static const MenuFeature_t *s_menu;
static uint16_t s_col[THEME_COUNT];
#define C(role) s_col[THEME_##role]

static void colors(void)
{
	static const uint16_t d[THEME_COUNT] = { THEME_DEFAULT_BG, THEME_DEFAULT_BAR, THEME_DEFAULT_TEXT, THEME_DEFAULT_DIM,
		THEME_DEFAULT_FAINT, THEME_DEFAULT_ACCENT, THEME_DEFAULT_INFO, THEME_DEFAULT_RX, THEME_DEFAULT_TX, THEME_DEFAULT_WARN };
	const ThemeFeature_t *t = (const ThemeFeature_t *)SYS_Feature(SYS_FEATURE_THEME, 1);

	for (unsigned i = 0; i < THEME_COUNT; i++)
		s_col[i] = t ? t->get(i) : d[i];
}

/* k of n parts of a, the rest b */
static uint16_t mix(uint16_t a, uint16_t b, unsigned k, unsigned n)
{
	unsigned r = ((a >> 11) * k + (b >> 11) * (n - k)) / n;
	unsigned g = ((a >> 5 & 63u) * k + (b >> 5 & 63u) * (n - k)) / n;
	unsigned u = ((a & 31u) * k + (b & 31u) * (n - k)) / n;

	return (uint16_t)(r << 11 | g << 5 | u);
}

/* ---- small things */
static void copy(char *d, const char *s, unsigned n)
{
	while (n-- > 1 && *s)
		*d++ = *s++;
	*d = 0;
}
static bool same(const char *a, const char *b)
{
	while (*a && *a == *b)
		a++, b++;
	return *a == *b;
}
static int len(const char *s)
{
	int n = 0;

	while (s[n])
		n++;
	return n;
}
/* small text whose right edge is x, over a cell of w characters */
static void right(const char *s, int x, int y, int w, uint16_t fg, uint16_t bg)
{
	char b[22];
	int n = len(s), o = 0;

	if (n > w)
		n = w;
	while (o < w - n)
		b[o++] = ' ';
	copy(b + o, s, (unsigned)n + 1u);
	UI_PrintString(b, (uint8_t)(x - 6 * w + 1), (uint8_t)y, fg, bg, 1);
}

/* smooth digits, kept as runs: 4 bits of cover, 4 of length - 1; the next x */
static int digits(const char *s, int x, int y, bool large, uint16_t fg, uint16_t bg)
{
	int w = large ? DIG_L_W : DIG_S_W, h = large ? DIG_L_H : DIG_S_H;

	for (; *s; s++) {
		int g = *s >= '0' && *s <= '9' ? *s - '0' : *s == '.' ? 10 : *s == '-' ? 11 : *s == '+' ? 12 : -1;
		int cw = g == 10 ? (large ? DIG_L_DOT : DIG_S_DOT) : w;
		const uint8_t *p;

		if (x + cw > 128)
			break;
		if (g < 0)
			ST7735S_FillRect((uint8_t)x, (uint8_t)y, (uint8_t)cw, (uint8_t)h, bg);
		else {
			p = large ? DIG_L + DIG_L_AT[g] : DIG_S + DIG_S_AT[g];
			ST7735S_SetWindow((uint8_t)x, (uint8_t)y, (uint8_t)cw, (uint8_t)h);
			for (int n = 0; n < cw * h; p++) {
				uint16_t c = mix(fg, bg, *p >> 4, 15);

				n += (*p & 15) + 1;
				for (int k = (*p & 15) + 1; k--; )
					ST7735S_PushPixel(c);
			}
			ST7735S_End();
		}
		x += cw;
	}
	return x;
}

/* the channel's name in the 9 x 12 letters, over a cell of n characters */
static void letters(const char *s, int x, int y, int n, uint16_t fg, uint16_t bg)
{
	for (; n--; x += 9) {
		char c = *s ? *s++ : ' ';

		if (c >= 'a' && c <= 'z')
			c -= 32;
		if (c < 32 || c > 95)
			c = '?';
		ST7735S_SetWindow((uint8_t)x, (uint8_t)y, 9, 12);
		for (int r = 0; r < 12; r++)
			for (int k = 0; k < 9; k++)
				ST7735S_PushPixel(r < 11 && k < 8 && LET[c - 32][r] & 0x80 >> k ? fg : bg);
		ST7735S_End();
	}
}

/* ---- the graph: the last 20 seconds, 80 columns of 250 ms at 0, 13; the numbers right of it */
#define GW   80
#define GH   42
#define GY   13
#define NX   81                          /* the numbers' cell: 81 to 127 */
#define G_LO (-130)                      /* the graph's bottom, dBm; its top is 70 dB up */
#define G_DB 70
enum { W_QUIET, W_NOISE, W_SCRATCHY, W_CLEAR, W_FULL, W_NONE };
static const uint8_t WORD_DB[] = { 0, 6, 12, 30 };   /* signal to noise from which it is NOISE, SCRATCHY, CLEAR, FULL */
static const char *const WORDS[] = { "NO SIG", "NOISE", "WEAK", "CLEAR", "STRONG", "" };

/* A column: heights in pixels, the noise's and the level's, and the word whose color the level over the noise has.
 * K_CUT is a change of channel, K_MIC a column of sending (the microphone, in top). */
enum { K_CUT = W_NONE + 1, K_MIC };
typedef struct { uint8_t low, top, kind; } Col_t;
static Col_t   s_cols[GW];               /* a ring; s_at is the oldest */
static uint8_t s_at;
static bool    s_moved;                  /* all of it is to be drawn */
static bool    s_heat;                   /* the heat map */

static uint16_t word_color(unsigned w)
{
	return w == W_CLEAR || w == W_FULL ? C(RX) : w == W_SCRATCHY ? C(WARN) : w == W_QUIET ? C(DIM) : C(INFO);
}

/* 1/16 dB over -160 dBm (raw RSSI x 8) to a height */
static uint8_t height(int v16)
{
	int h = ((v16 - (G_LO + 160) * 16) * GH + G_DB * 8) / (G_DB * 16);

	return (uint8_t)(h < 1 ? 1 : h > GH ? GH : h);
}

/* The noise is TV static: a gray for every pixel, from its place and s_frame, so that drawing a part of it again within a
 * frame changes nothing. Ten frames a second, none while the screen is dark. */
#define STATIC_MS 100u
static uint16_t s_frame, s_frame_ms;

static unsigned speck(unsigned x, unsigned h)            /* 0 to 7 */
{
	uint32_t v = (s_frame * 128u + x) * 128u + h;

	v *= 0x9E3779B1u;
	v ^= v >> 15;
	v *= 0x85EBCA77u;
	return v >> 29;
}

/* the screen's light, as the system's driver/backlight.c looks at it: driven, or dimmed (both pulls on) */
#ifndef SCREEN_LIT
#define SCREEN_LIT() lit()
static bool lit(void)
{
	const GPIO_Port_t *p = GPIO_PIN_TO_PORT(PIN_LCD_BACKLIGHT);
	uint32_t b = GPIO_PIN_TO_BIT(PIN_LCD_BACKLIGHT);

	return (p->OUT & b) || ((p->PU & b) && (p->PD & b));
}
#endif

/* The heat map's colors from the graph's bottom, -130 dBm, to about -67, 3.3 dB each. Like a thermal camera's, they get brighter
 * all the way, so the order can be seen without telling the hues apart. */
static const uint16_t HEAT[20] = {
	0x1846, 0x50F3, 0x70F2, 0x8912, 0xA911, 0xB94E, 0xC98B, 0xD9C8, 0xE266, 0xEAE5,
	0xF383, 0xF402, 0xFCA3, 0xFD23, 0xFDC4, 0xFE65, 0xFECA, 0xFF30, 0xFF95, 0xFFFA,
};
static uint8_t s_line;                   /* the noise now, a height; it moves only when all of the graph is drawn */

static uint16_t heat(const Col_t *k, int h)
{
	int i = h / 2;

	/* the dark row under the line keeps it apart from the bright colors */
	return h == s_line ? C(INFO) : h > k->top || h + 1 == s_line ? C(BG) : HEAT[i > 19 ? 19 : i];
}

/* columns x0 to the newest, up to a height, each pixel sent once, so nothing blinks */
static void graph(int x0, int to)
{
	static const uint8_t GRAY[8] = { 1, 1, 2, 3, 4, 6, 8, 11 };       /* of 16; the band's top row is not darker than 6 */
	uint16_t gray[8], dark[W_NONE + 1], line[W_NONE + 1];

	for (unsigned i = 0; i < 8; i++)
		gray[i] = mix(C(DIM), C(BG), GRAY[i], 16);
	for (unsigned i = 0; i <= W_NONE; i++)
		line[i] = i == W_QUIET ? word_color(W_NOISE) : word_color(i), dark[i] = mix(line[i], C(BG), 7, 16);
	ST7735S_SetWindow((uint8_t)x0, (uint8_t)(GY + GH - to), (uint8_t)(GW - x0), (uint8_t)to);
	for (int h = to; h > 0; h--)
		for (int x = x0; x < GW; x++) {
			const Col_t *k = &s_cols[(s_at + x) % GW];
			uint16_t c = C(BG);

			if (k->kind == K_CUT)
				c = h & 2 ? C(FAINT) : C(BG);
			else if (k->kind == K_MIC)
				c = h > k->top ? C(BG) : h == k->top ? C(TX) : mix(C(TX), C(BG), 7, 16);
			else if (s_heat)
				c = heat(k, h);
			else if (h <= k->low) {
				unsigned g = speck((unsigned)x, (unsigned)h);

				c = gray[h == k->low && g < 5 ? 5 : g];
			} else if (h <= k->top && (k->kind != W_QUIET || k->top > k->low + 1))   /* a dB or two over the noise is the noise */
				c = h + 1 >= k->top ? line[k->kind] : dark[k->kind];
			ST7735S_PushPixel(c);
		}
	ST7735S_End();
}

/* the next frame of the static: only as high as the noise is */
static void flicker(void)
{
	int to = 0;

	if (s_heat)                          /* nothing moves in it by itself */
		return;
	for (unsigned i = 0; i < GW; i++)
		if (s_cols[i].kind <= W_NONE && s_cols[i].low > to)
			to = s_cols[i].low;
	if (!to || !SCREEN_LIT())
		return;
	s_frame++;
	graph(0, to);
}

static void line_set(void);

static void push(Col_t c)
{
	s_cols[s_at] = c;
	s_at = (uint8_t)((s_at + 1) % GW);
	s_moved = true;
	line_set();
}

/* ---- the level */
static uint16_t s_floor[2];              /* the noise, raw RSSI x 64: below 300 MHz, above; 0 not known yet */
static uint16_t s_sum;                   /* the last readings, smoothed: raw x 8 */
static uint16_t s_still;                 /* ms without a signal, up to 1000 */
static uint16_t s_settle;                /* ms until the level counts again: after a retune or sending */
static int      s_mic;                   /* the microphone, a height on the graph */
static int      s_word;
static uint32_t s_freq;

/* the noise here, on the band of the shown frequency */
static uint16_t *noise(void) { return &s_floor[APP_Vfo()->freq >= 30000000u]; }
static void line_set(void) { s_line = *noise() ? height(*noise() / 8) : 0; }
/* the signal over it, 1/16 dB */
static int snr16(void)
{
	int d = (int)s_sum - (int)*noise() / 8;

	return d < 0 ? 0 : d;
}

static void level(RadioState_t st)
{
	const Vfo_t *v = APP_Vfo();
	uint16_t *f = noise(), raw = RADIO_Rssi();
	bool quiet;

	if (v->freq != s_freq) {
		s_freq = v->freq;
		s_sum = 0;
		s_settle = 300;
		if (!(s_menu && s_menu->scanning()))
			push((Col_t){ 0, 0, K_CUT });
	}
	if (s_settle) {
		s_settle = s_settle > 40u ? (uint16_t)(s_settle - 40u) : 0;
		return;
	}
	s_sum = s_sum ? (uint16_t)(s_sum - s_sum / 8u + raw) : (uint16_t)(raw * 8u);
	quiet = st == RADIO_RX || (!v->squelch && !RADIO_Carrier());
	s_still = !quiet ? 0 : s_still < 1000u ? (uint16_t)(s_still + 40u) : s_still;
	if (quiet) {                         /* down soon, up slowly: a weak signal under the squelch is not the noise */
		int d = (int)s_sum * 8 - (int)*f;
		if (!*f)
			*f = (uint16_t)(s_sum * 8u);
		else if (d < 0 || !v->rx_tone || !RADIO_Carrier())   /* a signal with another tone is not the noise */
			/* the heat map's line goes up in seconds; not in the first one after a signal, whose end is still in s_sum */
			*f = (uint16_t)((int)*f + d / (d < 0 ? 16 : s_heat && s_still >= 1000u ? 64 : 256));
	}
	if (st != RADIO_RX_OPEN)
		s_word = W_QUIET;
	else if (!*f)
		s_word = W_NONE;                 /* a signal since it opened: the noise is not known yet */
	else {
		int snr = snr16();

		if (s_word < W_NOISE || s_word > W_FULL)
			s_word = W_NOISE;
		while (s_word < W_FULL && snr >= WORD_DB[s_word] * 16)
			s_word++;
		while (s_word > W_NOISE && snr < WORD_DB[s_word - 1] * 16 - 16)     /* a dB lower to go back */
			s_word--;
	}
}

/* the newest column: what level() has just read */
static Col_t now_col(RadioState_t st)
{
	uint16_t n = *noise();
	Col_t c = { n ? height(n / 8) : 0, 0, (uint8_t)s_word };

	if (st == RADIO_TX)
		return (Col_t){ 0, (uint8_t)s_mic, K_MIC };
	if (s_sum && !s_settle)
		c.top = height(s_sum);
	return c;
}

/* the microphone: 6 dB for a doubling, 8 the least, as the firmware's own meter */
static int mic(void)
{
	unsigned a = BK4819_ReadRegister(0x64) & 0x7FFFu, b = 4;

	if (a < 8u)
		return 0;
	while (b < 15u && a >> b)
		b++;
	return (int)(((b - 3u) * 4u + ((a >> (b - 3u)) & 3u)) * GH / 48);
}

/* ---- what is shown */
typedef struct {
	uint32_t f;
	int16_t  ch;                         /* -1: VFO */
	uint8_t  st;                         /* RadioState_t */
	char     name[17], num[5], freq[10], tail[3], tags[13], status[9], note[20];
	bool     warn;                       /* typing */
} Show_t;
static Show_t   s_s;                     /* on the screen */
static int16_t  s_near = -2;             /* the channel the rows above and below were read for */
static uint8_t  s_near_zone;
static uint16_t s_draw_ms, s_meter_ms, s_bar_ms, s_note_ms, s_col_ms;
static bool     s_full, s_locked;
static uint32_t s_tx_from;
static char     s_note[20], s_title[16];

/* typed digits, of either kind */
static char     s_in[8];
static uint8_t  s_in_n, s_in_dot;        /* how many; how many are the MHz (0: three) */
static uint16_t s_in_ms;

static void in_clear(void) { s_in_n = s_in_dot = 0; s_in_ms = 0; }

static bool s_theirs;                    /* the note is a background app's */

static void say(const char *t)
{
	s_theirs = false;
	copy(s_note, t, sizeof s_note);
	s_note_ms = 2000;
}

/* ---- the graph's look, kept in the app's own flash. Written a second after the last tap, or on leaving. */
#define LOOK_KEY 0x31484253u             /* "SBH1" */
static uint16_t s_save_ms;               /* until it is written; 0: nothing to write */

static const StorageFeature_t *store(void) { return (const StorageFeature_t *)SYS_Feature(SYS_FEATURE_STORE, 1); }

static bool look_save(void)
{
	const StorageFeature_t *f = store();
	uint8_t b = s_heat;

	return !f || f->save(LOOK_KEY, &b, 1);
}

static void look_change(void)
{
	s_heat = !s_heat;
	s_moved = true;
	s_save_ms = 1000;
	say(s_heat ? "GRAPH: HEAT MAP" : "GRAPH: STANDARD");
}

static void in_set(void)
{
	uint32_t v = 0;
	unsigned n = APP_ChannelMode() ? s_in_n : (s_in_dot ? s_in_dot : 3u) + 5u;

	for (unsigned i = 0; i < n; i++)
		v = v * 10u + (i < s_in_n ? (uint32_t)(s_in[i] - '0') : 0u);
	if (APP_ChannelMode()) {
		if (!APP_TuneChannel((int)v - 1))
			say("INVALID CHANNEL"), RADIO_Beep(400, 120);
	} else if (!APP_TuneFreq(v))
		say("OUT OF RANGE"), RADIO_Beep(400, 120);
	in_clear();
}

/* "5M AGO": when the shown frequency was last heard */
static void ago(char *o, uint32_t f)
{
	Reception_t h;

	for (int i = 0; i < HEARD_MAX && APP_Heard(i, &h); i++)
		if (h.freq == f) {
			uint32_t s = (gAppsUptimeMs - h.end) / 1000u;

			o = PutInt(o, (int)(s < 60u ? s : s < 3600u ? s / 60u : s / 3600u));
			Put(o, s < 60u ? "S AGO" : s < 3600u ? "M AGO" : "H AGO");
			return;
		}
	Put(o, "NO SIG");
}

/* a reading in 1/16 dB as a number that holds still: it moves once the reading is 3/4 dB away */
static int steady(int *shown, int v16)
{
	int d = v16 - *shown * 16;

	if (d > 12 || d < -12)
		*shown = (v16 + (v16 < 0 ? -8 : 8)) / 16;
	return *shown;
}
static int s_dbm, s_snr, s_noise;        /* the ones that are shown */

/* S9 is -93 dBm, an S-unit 6 dB */
static void s_units(char *o)
{
	int dbm = s_sum / 16 - 160, u = 9 - (-93 - dbm + 5) / 6;

	if (dbm >= -93) {
		o = Put(o, "S9");
		if (dbm >= -83)
			*o++ = '+', PutInt(o, (dbm + 93) / 10 * 10);
	} else
		*o++ = 'S', PutInt(o, u < 0 ? 0 : u);
}

static void look(Show_t *w, RadioState_t st)
{
	const Vfo_t *v = APP_Vfo();
	bool tx = st == RADIO_TX, am = v->mod == MOD_AM || (v->mod == MOD_AUTO && v->freq >= 10800000u && v->freq < 13700000u);
	int ch = APP_Channel(), scan = s_menu ? s_menu->scanning() : 0;
	char b[14], *o;

	memset(w, 0, sizeof *w);
	w->st = (uint8_t)st;
	w->ch = (int16_t)ch;
	w->f = tx && v->tx_freq ? v->tx_freq : v->freq;
	if (ch >= 0) {
		const char *n = APP_ChannelName();

		copy(w->name, n && n[0] && n[0] != ' ' ? n : "CHANNEL", sizeof w->name);
		PutInt(w->num, ch + 1);
	}
	UI_FormatFreq(b, w->f);              /* "146.52000" */
	o = b;                               /* its end is after three decimals: 1240 MHz has a digit more */
	while (*o && *o != '.')
		o++;
	o += 4;
	copy(w->freq, b, (unsigned)(o - b) + 1u);
	if (ch < 0 || o[0] != '0' || o[1] != '0')
		copy(w->tail, o, 3);
	if (s_in_n && ch >= 0) {
		o = Put(w->name, "CH ");
		for (unsigned i = 0; i < 3; i++)
			*o++ = i < s_in_n ? s_in[i] : '_';
		*o = 0;
		w->num[0] = 0;
		w->warn = true;
	} else if (s_in_n) {
		unsigned mhz = s_in_dot ? s_in_dot : 3u, e = mhz + 3u;

		o = w->freq;
		for (unsigned i = 0; i < e; i++) {
			if (i == mhz)
				*o++ = '.';
			*o++ = i < s_in_n ? s_in[i] : '-';
		}
		*o = 0;
		for (unsigned i = 0; i < 2; i++)
			w->tail[i] = s_in_n > e + i ? s_in[e + i] : '-';
		w->warn = true;
	}
	o = Put(w->tags, v->wfm ? "WFM" : v->mod == MOD_USB ? "USB" : am ? "AM" : "FM");
	if (!v->wfm && v->mod != MOD_USB)
		o = Put(o, v->narrow ? " N" : " W");
	o = Put(o, v->rx_only ? " RX" : v->power == POWER_LOW ? " L" : " H");
	if (!v->rx_only && v->tx_freq && v->tx_freq != v->freq)
		*o++ = v->tx_freq > v->freq ? '+' : '-', *o = 0;
	o = Put(o, " SQ");
	PutInt(o, v->squelch);
	if (tx) {
		uint32_t s = (gAppsUptimeMs - s_tx_from) / 1000u;

		o = Put(w->status, "TX ");
		o = PutInt(o, (int)(s / 60u % 10u));
		*o++ = ':', *o++ = (char)('0' + s % 60u / 10u), *o++ = (char)('0' + s % 10u);
	} else if (scan == 1)
		Put(w->status, "SCAN");
	else if (st == RADIO_RX_OPEN)
		s_units(w->status);
	else
		ago(w->status, v->freq);
	if (s_note_ms)
		copy(w->note, s_note, sizeof w->note);
}

/* ---- the rows of the wheel */
static uint8_t s_zone_bits[125];

/* the next filled channel as UP/DOWN takes it: within the side's zone */
static int next_ch(int n, int dir, unsigned zone)
{
	Channel_t c;

	if (zone)
		for (int i = 0, k = n; i < (int)CHANNEL_COUNT; i++) {
			k = (k + dir + (int)CHANNEL_COUNT) % (int)CHANNEL_COUNT;
			if (s_zone_bits[k >> 3] >> (k & 7) & 1u && CHANNEL_Load((uint16_t)k, &c))
				return k;
		}
	return CHANNEL_Next(n, dir);
}

static void row(int y, int n)
{
	char b[22], *o = b;
	Channel_t c;

	if (n < 0 || n == s_s.ch || !CHANNEL_Load((uint16_t)n, &c)) {
		ST7735S_FillRect(0, (uint8_t)y, 128, 8, C(BG));
		return;
	}
	o = PutInt(o, n + 1);
	while (o < b + 4)
		*o++ = ' ';
	*o = 0;
	UI_PrintString(b, 2, (uint8_t)y, mix(C(DIM), C(BG), 2, 3), C(BG), 1);
	copy(b, c.name, 10);
	UI_PrintPadded(b, 26, (uint8_t)y, C(DIM), C(BG), 10);
	UI_FormatFreq(b, c.rx);
	b[7] = 0;
	UI_PrintString(b, 86, (uint8_t)y, C(DIM), C(BG), 1);
}

static void rows(int ch, bool force)
{
	const ZoneFeature_t *z = (const ZoneFeature_t *)SYS_Feature(SYS_FEATURE_ZONE, 1);
	unsigned zone = z ? z->get(APP_Side() == 'B') : 0;

	if (!force && ch == s_near && zone == s_near_zone)
		return;
	if (zone && (force || zone != s_near_zone))
		EXTFLASH_Read(0xC400u + 128u * (zone - 1u), s_zone_bits, sizeof s_zone_bits);   /* store/zones.h */
	s_near = (int16_t)ch;
	s_near_zone = (uint8_t)zone;
	row(57, next_ch(ch, -1, zone));
	row(118, next_ch(ch, +1, zone));
}

/* the tuning scale: a kHz a pixel, a tick every 5, a long one every 25, a number every 50 */
static void scale(uint32_t f)
{
	int khz = (int)((f + 50u) / 100u), k;

	ST7735S_SetWindow(0, 104, 128, 12);
	for (int y = 0; y < 12; y++)
		for (int x = 0; x < 128; x++) {
			k = khz + x - 64;
			ST7735S_PushPixel(x >= 63 && x <= 65 ? C(WARN) : k % 25 == 0 && y >= 1 && y < 10 ? C(TEXT)
			                  : k % 5 == 0 && y >= 1 && y < 6 ? mix(C(DIM), C(BG), 2, 3) : C(BG));
		}
	ST7735S_End();
	ST7735S_FillRect(0, 118, 128, 8, C(BG));
	for (k = (khz - 52) / 50 * 50; k <= khz + 52; k += 50) {
		int x = k - khz + 64 - 12;
		char b[5] = { '.', (char)('0' + k / 100 % 10), (char)('0' + k / 10 % 10), (char)('0' + k % 10), 0 };

		if (x >= 0 && x <= 104)
			UI_PrintString(b, (uint8_t)x, 118, C(DIM), C(BG), 1);
	}
}

/* ---- the card in the middle */
static void card(const Show_t *w, bool full)
{
	uint16_t edge = w->st == RADIO_TX ? C(TX) : w->st == RADIO_RX_OPEN ? C(RX) : C(ACCENT);
	uint16_t bg = mix(edge, C(BG), 5, 16), soft = mix(C(TEXT), bg, 2, 3);
	bool mr = w->ch >= 0;
	int y = mr ? 67 : 57, h = mr ? 48 : 46, end;

	if (full || w->st != s_s.st) {
		ST7735S_FillRect(0, (uint8_t)y, 3, (uint8_t)h, edge);
		ST7735S_FillRect(3, (uint8_t)y, 125, (uint8_t)h, bg);
		full = true;
	}
	if (mr && (full || !same(w->name, s_s.name) || !same(w->num, s_s.num))) {
		uint16_t c = w->warn ? C(WARN) : C(TEXT);

		if (len(w->name) <= 11)
			letters(w->name, 8, 70, 11, c, bg);
		else {
			ST7735S_FillRect(8, 70, 99, 12, bg);
			UI_PrintPadded(w->name, 8, 72, c, bg, 16);
		}
		right(w->num, 125, 72, 3, w->st == RADIO_RX ? C(INFO) : edge, bg);
	}
	if (full || !same(w->freq, s_s.freq) || !same(w->tail, s_s.tail) || w->warn != s_s.warn) {
		uint16_t c = w->warn && !mr ? C(WARN) : C(TEXT);

		if (mr) {
			end = digits(w->freq, 7, 84, false, c, bg);
			UI_PrintPadded(w->tail, (uint8_t)(end + 2), 95, soft, bg, 2);
		} else {
			bool four = len(w->freq) > 7;    /* 1240 MHz: the smaller digits, or they would not fit */

			if (four != (len(s_s.freq) > 7))
				ST7735S_FillRect(6, 62, 122, DIG_L_H, bg);
			end = digits(w->freq, 6, four ? 64 : 62, !four, c, bg);
			if (end < 114)               /* a short MHz being typed */
				ST7735S_FillRect((uint8_t)end, 62, (uint8_t)(114 - end), DIG_L_H, bg);
			right(w->tail, 126, 76, 2, soft, bg);
		}
	}
	y = mr ? 105 : 91;
	if (w->note[0]) {
		if (full || !same(w->note, s_s.note)) {
			ST7735S_FillRect(122, (uint8_t)y, 6, 8, bg);
			UI_PrintPadded(w->note, 8, (uint8_t)y, C(WARN), bg, 19);
		}
	} else if (full || s_s.note[0] || !same(w->tags, s_s.tags) || !same(w->status, s_s.status)) {
		ST7735S_FillRect(80, (uint8_t)y, 4, 8, bg);
		UI_PrintPadded(w->tags, 8, (uint8_t)y, soft, bg, 12);
		right(w->status, 125, y, 7, w->st == RADIO_RX ? soft : edge, bg);
	}
}

/* ---- the top bar: MEM or VFO, the tone, the level in dBm. While apps go on in the background, the system (KS13) has their
 * icons after the title: the tone is there instead of the word then, and the level without DBM. */
typedef struct {                         /* app/slot.h of KS13; NULL on older systems */
	uint16_t size, rev;
	int     (*take)(uint8_t slot, uint8_t icon, void **mem, uint32_t *len);
	uint8_t (*icons)(uint8_t x, uint8_t y, uint8_t room, uint16_t bg, bool all);
} SlotFeature_t;
static bool s_tight;                     /* there are icons */

static void bar(bool full)
{
	const SlotFeature_t *slots = (const SlotFeature_t *)SYS_Feature(54555u, 1);
	bool tight = slots && slots->icons(0, 0, 0, 0, false);   /* no room: only how wide they are */
	const Vfo_t *v = APP_Vfo();
	uint16_t t = v->tx_tone ? v->tx_tone : v->rx_tone;
	bool locked = s_menu && s_menu->keylock(-1);
	int scan = s_menu ? s_menu->scanning() : 0;
	bool tx = RADIO_State() == RADIO_TX, run = scan == 1;
	char tone[8] = "", b[16], *o;

	/* While it runs through the channels, neither their tones nor levels are shown: too fast to be read, and the bar would flicker.
	 * Beside the icons only a new title draws the bar again, as that clears all of it. */
	if (!run && TONE_Kind(t) != TONE_NONE)
		TONE_Format(tone, t);
	o = Put(b, scan ? "SCAN" : tight && tone[0] ? tone : APP_ChannelMode() ? "MEM" : "VFO");
	if (tone[0] && !tight)
		Put(Put(o, " "), tone);
	if (full || tight != s_tight || locked != s_locked || !same(b, s_title)) {
		bool whole = full || tight || tight != s_tight || locked != s_locked;

		s_tight = tight;
		s_locked = locked;
		copy(s_title, b, sizeof s_title);
		if (whole)
			UI_TitleBar(b, "");
		else {                           /* over what is there */
			UI_PrintPadded(b, 12, 2, C(TEXT), C(BAR), 10);
			ST7735S_FillRect(72, 2, 3, 8, C(BAR));
		}
	}
	if (locked)                          /* the padlock is where the level goes */
		return;
	o = b;
	*o = 0;
	if (tx)
		Put(o, "TX");
	else if (s_sum && !run) {
		o = PutInt(o, steady(&s_dbm, (int)s_sum - 160 * 16));
		if (!tone[0] && !tight)
			Put(o, " DBM");
	}
	/* "SCAN D023N" ends at x 71: four characters beside a tone, from 75. Not UI_TitleRight: it blanks its place first, which flickers at four times a second */
	right(b, tight ? 99 : 98, 2, tone[0] || tight ? 4 : 8, tx ? C(TX) : RADIO_State() == RADIO_RX_OPEN ? C(RX) : C(DIM), C(BAR));
}

/* ---- the numbers right of the graph: the signal over the noise in dB, or the noise, and the word */
static char s_big[6], s_word_on[10];
static uint8_t s_panel = 255;            /* which of them is there */

#define WORD_Y 47
static void middle(const char *t, int y, uint16_t fg)     /* up to 8 characters, about x 104; the word has the line's column too */
{
	int n = len(t), x = n == 8 ? GW : 105 - 3 * n, from = y == WORD_Y ? GW : NX;

	if (x > from)
		ST7735S_FillRect((uint8_t)from, (uint8_t)y, (uint8_t)(x - from), 8, C(BG));
	x = UI_PrintString(t, (uint8_t)x, (uint8_t)y, fg, C(BG), 1);
	if (x < 128)
		ST7735S_FillRect((uint8_t)x, (uint8_t)y, (uint8_t)(128 - x), 8, C(BG));
}

static void panel(RadioState_t st, bool full)
{
	int scan = s_menu ? s_menu->scanning() : 0;
	bool known = *noise() && s_sum && !s_settle;
	uint8_t p = st == RADIO_TX ? 2 : st == RADIO_RX_OPEN && known ? 1 : 0;
	const char *w = p == 2 ? "MIC" : scan == 1 ? "SCANNING" : st == RADIO_RX && s_word >= W_NONE ? "NO SIG" : WORDS[s_word];
	uint16_t c = p == 2 ? C(TX) : scan == 1 ? C(WARN) : word_color((unsigned)s_word);
	static uint16_t shown;               /* the word's color */
	char b[8] = "", *o = b;

	if (full || p != s_panel) {
		ST7735S_FillRect(NX, GY, 128 - NX, GH, C(BG));
		ST7735S_FillRect(GW, GY, 1, WORD_Y - 1 - GY, C(FAINT));
		s_big[0] = s_word_on[0] = 0;
		s_panel = p;
		full = true;
		if (p == 0)
			middle("NOISE", 20, C(DIM));
	}
	if (p == 1) {
		int v = steady(&s_snr, snr16());

		*o++ = '+';
		PutInt(o, v > 99 ? 99 : v);
	} else if (p == 0 && *noise())
		PutInt(o, steady(&s_noise, (int)*noise() / 8 - 160 * 16));
	else if (p == 0)
		Put(o, "-");
	if (full || !same(b, s_big) || c != shown) {
		if (p == 1) {
			int x = 104 - 7 * len(b);

			if (len(b) != len(s_big)) {
				ST7735S_FillRect(NX, 17, (uint8_t)(x - NX), DIG_S_H, C(BG));
				ST7735S_FillRect((uint8_t)(x + 14 * len(b)), 17, (uint8_t)(128 - x - 14 * len(b)), DIG_S_H, C(BG));
			}
			digits(b, x, 17, false, c, C(BG));
			middle("DB", 37, c);
		} else if (p == 0)
			middle(b, 31, C(TEXT));
		copy(s_big, b, sizeof s_big);
	}
	if (full || !same(w, s_word_on) || c != shown) {
		middle(w, WORD_Y, c);
		copy(s_word_on, w, sizeof s_word_on);
	}
	shown = c;
}

/* ---- scanning: the main screen's own scan, and its keys */
static const InputFeature_t *s_input;    /* the # key, claimed: the system keeps it as F otherwise */
static bool     s_hash_down, s_hash_done;
static uint32_t s_hash_at;
static uint16_t s_scan_ms;               /* since it was started, up to 300: over by then, there was nothing to scan */
static int      s_scan_dir, s_from_ch;   /* the way it goes; where it started, -1 in VFO mode */
static uint32_t s_from_f;

static void scan_go(int dir)
{
	if (!s_menu)
		return;
	if (!s_menu->scanning()) {
		s_scan_ms = 1;
		s_from_ch = APP_Channel();
		s_from_f = APP_Vfo()->freq;
	}
	in_clear();
	s_scan_dir = dir;
	s_menu->scan(dir);
	s_draw_ms = 1000;
}

/* a key while it scans; as on the main screen: UP/DOWN the way, or off a signal; 0 goes on
 * from a signal (the main screen also remembers it as skipped: an app has no way to that list); EXIT back to where it
 * started; any other key stops it where it is */
static void scan_key(KEY_Code_t k, int d, int dir)
{
	if (dir)
		scan_go(dir);
	else if (d == 0 && s_menu->scanning() == 2)
		scan_go(s_scan_dir);
	else {
		s_menu->scan(0);
		s_scan_ms = 0;
		if (k == KEY_ACT_EXIT) {
			if (s_from_ch >= 0)
				APP_TuneChannel(s_from_ch);
			else
				APP_TuneFreq(s_from_f);
			say("SCAN CANCELLED");
		}
	}
}

/* every tick: # held starts the scan, # pressed stops it, # tapped changes the graph's look.
 * Pressed with the screen dark it only lights it, as the other keys since 1.0.28 (a claimed key isn't kept back by the system): the system then has the whole screen drawn again, woke. */
static void scan_tick(RadioState_t st, bool woke)
{
	bool down;

	if (!s_input) {
		const InputFeature_t *in = (const InputFeature_t *)SYS_Feature(SYS_FEATURE_INPUT, INPUT_FEATURE_REV);

		if (in && in->claim(INPUT_BIT(KEY_HASH)))
			s_input = in;
	}
	if (s_scan_ms) {
		s_scan_ms = (uint16_t)(s_scan_ms + APP_TICK_MS);
		if (!s_menu->scanning() && s_from_ch >= 0 && APP_Channel() == s_from_ch && st == RADIO_RX) {
			say("NO SCAN CHANNELS");
			s_scan_ms = 0;
		} else if (s_scan_ms > 300u)
			s_scan_ms = 0;
	}
	if (!s_input)
		return;
	down = s_input->down() >> KEY_HASH & 1u;
	if (!down) {
		if (s_hash_down && !s_hash_done && gAppsUptimeMs - s_hash_at < KEY_LONG_MS)
			look_change();
		s_hash_down = false;
		return;
	}
	if (!s_hash_down) {
		s_hash_down = true;
		s_hash_at = gAppsUptimeMs;
		s_hash_done = woke;
		if (woke)
			return;
		if (st == RADIO_TX || (s_menu && s_menu->keylock(-1) > 0)) {
			s_hash_done = true;          /* its DTMF tone, or locked */
			if (st != RADIO_TX)
				say("LOCKED, HOLD *");
		} else if (s_menu && s_menu->scanning()) {
			s_menu->scan(0);
			s_scan_ms = 0;
			s_hash_done = true;
			s_draw_ms = 1000;
		}
	}
	if (st == RADIO_TX)
		s_hash_done = true;
	if (!s_hash_done && gAppsUptimeMs - s_hash_at >= KEY_LONG_MS) {
		s_hash_done = true;
		scan_go(1);
	}
}

/* ---- the app */
static void enter(void)
{
	s_menu = (const MenuFeature_t *)SYS_Feature(SYS_FEATURE_MENU, 1);
	s_panel = 255;
	s_heat = false;
	if (store()) {
		uint8_t b = 0;

		s_heat = store()->load(LOOK_KEY, &b, 1) && b == 1;
	}
	for (unsigned i = 0; i < GW; i++)
		s_cols[i] = (Col_t){ 0, 0, W_QUIET };
	s_near = -2;
	s_settle = 300;
	in_clear();
}

static void leave(void)
{
	if (s_save_ms)
		look_save();
	s_save_ms = 0;
	if (s_input)
		s_input->release(INPUT_BIT(KEY_HASH));
	s_input = 0;
}

static AppsResult_t key(KEY_Code_t k)
{
	int d = KEY_Digit(k), dir = k == KEY_ACT_UP ? 1 : k == KEY_ACT_DOWN ? -1 : 0;
	bool mr = APP_ChannelMode();

	s_draw_ms = 1000;                    /* show it at the next tick */
	if (k == KEY_EQUALS) {
		if (s_menu)
			s_menu->monitor();
		return APPS_STAY;
	}
	if (s_menu && s_menu->scanning()) {
		scan_key(k, d, dir);
		return APPS_STAY;
	}
	if (d >= 0) {
		if (s_in_n < sizeof s_in)
			s_in[s_in_n++] = (char)('0' + d);
		s_in_ms = 0;
		if (s_in_n >= (mr ? 3u : (s_in_dot ? s_in_dot : 3u) + 5u))
			in_set();
	} else if (k == KEY_STAR && s_in_n) {
		if (!mr && !s_in_dot && s_in_n <= 4)
			s_in_dot = s_in_n;
	} else if (k == KEY_STAR) {
		scan_go(1);
	} else if (k == KEY_ACT_MENU) {
		if (!s_in_n)
			return APPS_EXIT;            /* the home app: the radio's menu */
		in_set();
	} else if (k == KEY_ACT_EXIT) {
		if (!s_in_n && !(s_menu && s_menu->is_home()))
			return APPS_EXIT;
		in_clear();
	} else if (k == KEY_VM) {
		in_clear();
		APP_SetChannelMode(!mr);
	} else if (dir) {
		in_clear();
		APP_Step(dir);
	}
	return APPS_STAY;
}

/* What an app in the background says (a page, a weather alert) is for the main screen's bottom line: this one is in its place. */
typedef struct {                         /* app/ear.h of SWITCHBOARD 17; NULL on older systems */
	uint16_t size, rev;
	void    *listening[9];
	const char *(*said)(uint16_t *color);
} EarFeature_t;

static void background_says(void)
{
	const EarFeature_t *e = (const EarFeature_t *)SYS_Feature(54557u, 2);
	const char *t = e ? e->said(0) : 0;

	if (t && (s_theirs || !s_note_ms)) {
		say(t);
		s_theirs = true;
		s_note_ms = 400;
	}
}

static AppsResult_t tick(bool full)
{
	RadioState_t st = RADIO_State();
	uint16_t ms = APP_TICK_MS;
	const char *why = APP_TxRefused();
	Show_t w;

	scan_tick(st, full);
	if (why)
		say(why);
	background_says();
	if (s_note_ms)
		s_note_ms = s_note_ms > ms ? (uint16_t)(s_note_ms - ms) : 0;
	if (s_save_ms && st != RADIO_TX && (s_save_ms = s_save_ms > ms ? (uint16_t)(s_save_ms - ms) : 0) == 0 && !look_save())
		s_save_ms = 6000;                /* one save in 5 s is all the system takes */
	if (s_in_n && (s_in_ms = (uint16_t)(s_in_ms + ms)) >= 1500u) {   /* a pause sets it, once there is enough */
		if (APP_ChannelMode() || s_in_n >= (s_in_dot ? s_in_dot : 3u) + 3u)
			in_set();
		else if (s_in_ms >= 8000u)
			in_clear();
	}
	if (st == RADIO_TX && s_s.st != RADIO_TX && !s_tx_from)
		s_tx_from = gAppsUptimeMs | 1u;

	full = full || s_full || (APP_Channel() < 0) != (s_s.ch < 0);
	s_full = false;
	s_draw_ms = (uint16_t)(s_draw_ms + ms);
	s_meter_ms = (uint16_t)(s_meter_ms + ms);
	s_bar_ms = (uint16_t)(s_bar_ms + ms);
	s_col_ms = (uint16_t)(s_col_ms + ms);

	if (full || s_draw_ms >= 100u || st != s_s.st) {
		bool face = full || (st == RADIO_TX) != (s_s.st == RADIO_TX), hue = st != s_s.st;

		s_draw_ms = 0;
		if (full) {
			colors();
			ST7735S_FillRect(0, 11, 128, 117, C(BG));
		}
		look(&w, st);
		if (face) {
			if (st != RADIO_TX)
				s_tx_from = 0, s_settle = 300;
			s_mic = 0;
			s_word = st == RADIO_TX ? W_NONE : W_QUIET;
		}
		card(&w, full);
		if (full || hue)
			bar(full), s_bar_ms = 0;
		if (w.ch < 0 && (full || w.f != s_s.f))
			scale(w.f);
		s_s = w;                         /* row() looks at the channel */
		if (w.ch >= 0)
			rows(w.ch, full);            /* a new channel or zone */
		if (full)
			graph(0, GH);
		if (full || face || hue)
			panel(st, full);
	}
	if (s_bar_ms >= 250u) {
		s_bar_ms = 0;
		bar(false);
	}
	if (s_meter_ms >= 40u) {             /* 25 times a second */
		s_meter_ms = 0;
		if (st == RADIO_TX) {
			int m = mic();

			s_mic = m > s_mic ? (s_mic + m + 1) / 2 : s_mic > 0 ? s_mic - 1 : 0;
			if (s_mic > GH)
				s_mic = GH;
		} else
			level(st);
		s_cols[(s_at + GW - 1) % GW] = now_col(st);
		if (s_col_ms >= 250u) {          /* that one stays, a new one starts */
			s_col_ms = 0;
			push(now_col(st));
			panel(st, false);            /* the numbers four times a second, to be read */
		}
		graph(s_moved ? 0 : GW - 1, GH);
		s_moved = false;
	}
	if ((s_frame_ms = (uint16_t)(s_frame_ms + ms)) >= STATIC_MS) {
		s_frame_ms = 0;
		flicker();
	}
	return APPS_STAY;
}

/* The receiver is this screen's: dual watch waits, and a signal does not put the call bar over it. */
static bool own_rx(void) { return true; }

USER_APP_FULL("SB HOME", enter, key, tick, leave, false, true,
              "UP/DN  CHANNEL / STEP\n0-9  CHANNEL OR FREQ\nHOLD # OR TAP *  SCAN\n  UP/DN  CONTINUE\n  EXIT  CANCEL SCAN\nTAP #  GRAPH STYLE\nHOLD *  KEY LOCK\nV/M  CHANNEL / VFO\nHOLD =  MONITOR\nMENU  RADIO MENU\nGRAY/LINE: NOISE", own_rx);
