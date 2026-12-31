/* BEEP TEST: is the scratch in a beep the beep, or the radio chip being retuned under it? For Open-UV5R-Mini 1.0.27 and newer.
 * Receive only: nothing here transmits.
 *
 * The same 15 ms beep, about three times a second. Only what the radio chip does meanwhile changes:
 *   1  nothing: it stays on one frequency
 *   2  it moves on every few ms the way 1.0.28 does it, its audio output off and on again at each move
 *   3  it moves on just as often, with its audio output left on
 * LEVEL is what the chip reads meanwhile. 2 and 3 should read about the same: then the move works both ways. */
#include "app/userapp.h"
#include "driver/bk4819.h"

#define APP_VERSION "0.2"
#define APP_SYSTEM  "1.0.27"

#define FIRST 15053000u                  /* 150.53 to 173.49 MHz, 10 Hz units: NOISE FINDER's "162" */
#define STEP  287000u
#define SPOTS 9u

static uint8_t  s_way, s_spot, s_n;
static uint16_t s_sum, s_level;          /* the chip's raw level, half dB over -160 dBm; 0 not read yet */
static uint16_t s_reg37;
static uint32_t s_next, s_show;
static bool     s_redraw;

static void start(uint8_t way)
{
	s_way = way;
	s_n = 0;
	s_sum = s_level = 0;
	(void)RADIO_ProbeRssi(FIRST, 10000);     /* the chip is on, whatever was before */
	s_reg37 = BK4819_ReadRegister(0x37);
	s_next = gAppsUptimeMs + 300u;
	s_redraw = true;
}

static void reading(void)
{
	if (s_way != 1u) {
		s_spot = (uint8_t)((s_spot + 1u) % SPOTS);
		BK4819_SetFrequency(FIRST + s_spot * STEP);
		if (s_way == 2u) {
			BK4819_WriteRegister(0x37, s_reg37);
			BK4819_WriteRegister(0x30, 0x0000);
		} else {
			BK4819_WriteRegister(0x30, 0x0200);
		}
		BK4819_WriteRegister(0x30, 0xBFF1);
	}
	SYSTEM_DelayMs(4);
	s_sum = (uint16_t)(s_sum + BK4819_GetRSSI());
	if (++s_n >= 2u * SPOTS) {
		s_level = (uint16_t)(s_sum / s_n);
		s_sum = s_n = 0;
	}
}

static void enter(void)
{
	RADIO_ProbeBegin();
	start(1);
}
static void leave(void) { RADIO_ProbeEnd(); }

static AppsResult_t key(KEY_Code_t k)
{
	int d = KEY_Digit(k);

	if (k == KEY_ACT_EXIT)
		return APPS_EXIT;
	if (d >= 1 && d <= 3)
		start((uint8_t)d);
	return APPS_STAY;
}

static AppsResult_t tick(bool full)
{
	static const char *const NAME[3] = { "1 NO RETUNE", "2 RETUNE, OLD METHOD", "3 RETUNE, NEW METHOD" };
	char b[22];

	if (full || s_redraw) {
		s_redraw = false;
		Clear("BEEP TEST", "");
		for (unsigned i = 0; i < 3u; i++)
			Print((uint8_t)(1u + 2u * i), NAME[i], i + 1u == s_way ? COLOR_ACCENT : COLOR_DIM);
		Print(9, "PRESS 1, 2 OR 3", COLOR_TEXT);
		s_show = gAppsUptimeMs;
	}
	if ((int32_t)(gAppsUptimeMs - s_next) >= 0) {
		s_next = gAppsUptimeMs + 320u;
		s_show = gAppsUptimeMs + 200u;       /* the screen only between two beeps */
		RADIO_Beep(1000, 15);
	} else if (s_show && (int32_t)(gAppsUptimeMs - s_show) >= 0) {
		s_show = 0;
		if (s_level)
			Put(PutInt(Put(b, "LEVEL "), (int)s_level / 2 - 160), " DBM");
		else
			Put(b, "LEVEL ...");
		Print(7, b, COLOR_INFO);
	}
	for (unsigned i = 0; i < 3u; i++)
		reading();
	return APPS_STAY;
}

USER_APP("BEEP TEST", enter, key, tick, leave,
         "1  NO RETUNE\n"
         "2  RETUNE, OLD METHOD\n"
         "3  RETUNE, NEW METHOD\n"
         "EXIT  CLOSE APP\n"
         "ALL USE THE SAME BEEP");
