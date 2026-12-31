/* RX TEST: what the radio chip says about the signal it is receiving, live, to find out which of it a home screen can use.
 * For Open-UV5R-Mini 1.0.26 and newer. Receive only: nothing here keys the transmitter.
 *
 * LOUD is REG_6F's low byte, the level of the received audio: about 1 a dB on a UV-K5 (75 at 0.42 kHz of deviation, 90 at
 * 2.68 kHz, never over 91; github.com/bastetfurry/bk48x9-knowledge-base). NEW is how often it changes: it is read over and
 * over for 2 ms in every tick, and the changes seen are counted against the time spent looking.
 * OFF is REG_6D, the chip's automatic frequency correction: 1.405 Hz a count narrow, 2.81 wide by the same notes. With the
 * chip as the system sets it, it may only creep, so 2 and 3 try faster settings of REG_73. Leaving puts REG_73 back.
 * SIG, NOISE, GLITCH are REG_67, 65, 63. The trace is LOUD, 60 to 92, the last 2.5 seconds.
 *
 * Keys: 1 2 3 the correction's speed, = held the monitor, MENU holds the numbers for a photo, * clears LOW and HIGH, EXIT. */
#include "app/userapp.h"
#include "driver/bk4819.h"

#define APP_VERSION "0.2"
#define COLS   64u
#define TOP    94u
#define TALL   33u
#define LOW    60                        /* the trace's bottom and top, in LOUD's counts */
#define HIGH   92

static uint8_t  s_trace[COLS], s_at;     /* s_at: the oldest */
static uint8_t  s_loud, s_lo, s_hi, s_mode;
static uint16_t s_keep73, s_ms, s_num_ms, s_changes;
static uint32_t s_looked;                /* SYSTEM_Raw counts spent looking */
static uint16_t s_rate;
static bool     s_hold, s_new;

static void afc(uint8_t mode)
{
	uint16_t r = (uint16_t)((s_keep73 & ~0x10u) | (BK4819_ReadRegister(0x73) & 0x10u));   /* bit 4 is the system's (AM, USB) */

	s_mode = mode;
	if (mode >= 1)
		r |= 1u;                         /* settles in 0.5 to 1.5 s */
	if (mode >= 2)
		r &= (uint16_t)~0x400u;          /* and 12 times as fast */
	BK4819_WriteRegister(0x73, r);
}

static void clear(void) { s_lo = 255; s_hi = 0; }

static void enter(void)
{
	s_keep73 = BK4819_ReadRegister(0x73);
	clear();
	s_new = true;
}

static void leave(void)
{
	afc(0);
}

static AppsResult_t key(KEY_Code_t k)
{
	int d = KEY_Digit(k);

	if (k == KEY_ACT_EXIT)
		return APPS_EXIT;
	if (d >= 1 && d <= 3)
		afc((uint8_t)(d - 1));
	else if (k == KEY_ACT_MENU)
		s_hold = !s_hold;
	else if (k == KEY_STAR)
		clear();
	s_new = true;
	return APPS_STAY;
}

static char *put2(char *o, int v)        /* two digits */
{
	*o++ = (char)('0' + v / 10 % 10);
	*o++ = (char)('0' + v % 10);
	*o = 0;
	return o;
}

static void numbers(void)
{
	static const char *const AFC[3] = { "1 DEFAULT", "2 SETTLE", "3 FAST" };
	bool open = RADIO_State() == RADIO_RX_OPEN;
	int off = (int16_t)BK4819_ReadRegister(0x6D);
	int hz = off * (gVfo.narrow ? 1405 : 2810) / 1000, a = hz < 0 ? -hz : hz;
	char b[32], *o;

	o = Put(b, "SIG ");
	o = PutInt(o, (int)(RADIO_Rssi() / 2) - 160);
	o = Put(o, open ? " DBM  OPEN" : " DBM  CLOSED");
	Print(0, b, open ? COLOR_RX : COLOR_DIM);

	o = Put(b, "LOUD ");
	o = PutInt(o, s_loud);
	UI_PrintPadded(b, 2, 28, COLOR_TEXT, COLOR_BG, 8);
	o = Put(b, "LOW ");
	o = s_hi ? PutInt(o, s_lo) : Put(o, "-");
	o = Put(o, " HI ");
	PutInt(o, s_hi);
	UI_PrintPadded(b, 50, 28, COLOR_INFO, COLOR_BG, 13);

	o = Put(b, "UPDATES ");
	o = PutInt(o, s_rate);
	Put(o, "/S");
	Print(2, b, COLOR_INFO);

	o = Put(b, hz < 0 ? "OFF -" : "OFF +");
	o = PutInt(o, a / 1000);
	*o++ = '.';
	o = put2(o, a % 1000 / 10);
	o = Put(o, "K RAW ");
	PutInt(o, off);
	Print(3, b, COLOR_TEXT);

	o = Put(b, "AFC ");
	o = Put(o, AFC[s_mode]);
	o = Put(o, "  ");
	UI_FormatHex(o, BK4819_ReadRegister(0x73), 4);
	Print(4, b, COLOR_INFO);

	o = Put(b, "NOISE ");
	o = PutInt(o, BK4819_ReadRegister(0x65) & 0xFF);
	o = Put(o, "  GLITCH ");
	PutInt(o, BK4819_ReadRegister(0x63) & 0xFF);
	Print(5, b, COLOR_DIM);
}

static void title(void)
{
	UI_TitleRight(s_hold ? "HOLD" : gVfo.narrow ? "NARROW" : "WIDE", s_hold ? COLOR_WARN : COLOR_DIM);
}

static void trace(void)
{
	ST7735S_SetWindow(0, TOP, COLS * 2u, TALL);
	for (unsigned y = 0; y < TALL; y++)
		for (unsigned x = 0; x < COLS; x++) {
			unsigned h = s_trace[(s_at + x) % COLS];
			uint16_t c = TALL - y <= h ? COLOR_RX : y == TALL - 1u ? COLOR_FAINT : COLOR_BG;

			ST7735S_PushPixel(c);
			ST7735S_PushPixel(c);
		}
	ST7735S_End();
}

static void look(void)                   /* 2 ms of LOUD, counting its changes */
{
	uint32_t from = SYSTEM_Raw(), span = SYSTEM_TicksPerSec() / 500u, t;
	uint8_t was = (uint8_t)BK4819_ReadRegister(0x6F), top = was;
	unsigned most = 100;                 /* never stuck here, whatever the clock does */

	do {
		uint8_t v = (uint8_t)BK4819_ReadRegister(0x6F);

		if (v != was)
			s_changes++;
		was = v;
		if (v > top)
			top = v;
		t = SYSTEM_Raw() - from;
	} while (t < span && --most);
	s_looked += t;
	s_loud = was;
	if (RADIO_State() == RADIO_RX_OPEN) {
		if (was < s_lo)
			s_lo = was;
		if (top > s_hi)
			s_hi = top;
	}
}

static AppsResult_t tick(bool full)
{
	if (full) {
		Clear("RX TEST", "");
		s_new = true;
	}
	if (s_new)
		title();
	s_ms = (uint16_t)(s_ms + APP_TICK_MS);
	s_num_ms = (uint16_t)(s_num_ms + APP_TICK_MS);
	if (!s_hold && RADIO_State() != RADIO_TX) {
		look();
		if (s_looked >= SYSTEM_TicksPerSec() / 10u) {   /* a tenth of a second of looking */
			s_rate = (uint16_t)(s_changes * 10u);
			s_changes = 0;
			s_looked = 0;
		}
		if (s_ms >= 40u) {
			int h = (s_loud - LOW) * (int)TALL / (HIGH - LOW);

			s_ms = 0;
			s_trace[s_at] = (uint8_t)(h < 0 || RADIO_State() != RADIO_RX_OPEN ? 0 : h > (int)TALL ? (int)TALL : h);
			s_at = (uint8_t)((s_at + 1u) % COLS);
			trace();
		}
	}
	if (full)
		trace();
	if (full || s_new || (!s_hold && s_num_ms >= 200u)) {
		s_num_ms = 0;
		numbers();
	}
	s_new = false;
	return APPS_STAY;
}

USER_APP_RX("RX TEST", enter, key, tick, leave,
            "RECEIVE ONLY\n1 2 3  AFC SPEED\nHOLD =  MONITOR\nMENU  FREEZE DISPLAY\n*  RESET LOW, HI\nLOUD: AUDIO LEVEL\nUPDATES: READING RATE\nOFF: FREQUENCY OFFSET");
