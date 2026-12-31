/* MARQUEE: a try-out of the scrolling red band for weather alerts, after the crawl of the old WeatherStars. Nothing is received and
 * nothing is sent: the alerts are made up. It measures how long the radio takes for a frame.
 *
 *   MENU  the alert screen, the band on the normal screen      1-3  an example      UP DOWN  faster, slower      0  the times
 *
 * Built with, and in part taken from, Open UV-5R Mini: https://github.com/MegaTheLEGEND/Open-UV5R-Mini */
#include "app/userapp.h"

#define APP_VERSION "0.2"
#define APP_SYSTEM  "1.0.28"

static const uint8_t FONT[59][5] = {    /* the system's 5 x 7 font, space to Z: a column a byte */
	{ 0, 0, 0, 0, 0 }, { 0, 0, 95, 0, 0 }, { 0, 7, 0, 7, 0 }, { 20, 127, 20, 127, 20 }, { 36, 42, 127, 42, 18 }, { 35, 19, 8, 100, 98 },
	{ 54, 73, 85, 34, 80 }, { 0, 5, 3, 0, 0 }, { 0, 28, 34, 65, 0 }, { 0, 65, 34, 28, 0 }, { 20, 8, 62, 8, 20 }, { 8, 8, 62, 8, 8 },
	{ 0, 80, 48, 0, 0 }, { 8, 8, 8, 8, 8 }, { 0, 96, 96, 0, 0 }, { 32, 16, 8, 4, 2 }, { 62, 81, 73, 69, 62 }, { 0, 66, 127, 64, 0 },
	{ 66, 97, 81, 73, 70 }, { 33, 65, 69, 75, 49 }, { 24, 20, 18, 127, 16 }, { 39, 69, 69, 69, 57 }, { 60, 74, 73, 73, 48 }, { 1, 113, 9, 5, 3 },
	{ 54, 73, 73, 73, 54 }, { 6, 73, 73, 41, 30 }, { 0, 54, 54, 0, 0 }, { 0, 86, 54, 0, 0 }, { 8, 20, 34, 65, 0 }, { 20, 20, 20, 20, 20 },
	{ 0, 65, 34, 20, 8 }, { 2, 1, 81, 9, 6 }, { 50, 73, 121, 65, 62 }, { 126, 17, 17, 17, 126 }, { 127, 73, 73, 73, 54 }, { 62, 65, 65, 65, 34 },
	{ 127, 65, 65, 34, 28 }, { 127, 73, 73, 73, 65 }, { 127, 9, 9, 9, 1 }, { 62, 65, 73, 73, 122 }, { 127, 8, 8, 8, 127 }, { 0, 65, 127, 65, 0 },
	{ 32, 64, 65, 63, 1 }, { 127, 8, 20, 34, 65 }, { 127, 64, 64, 64, 64 }, { 127, 2, 12, 2, 127 }, { 127, 4, 8, 16, 127 }, { 62, 65, 65, 65, 62 },
	{ 127, 9, 9, 9, 6 }, { 62, 65, 81, 33, 94 }, { 127, 9, 25, 41, 70 }, { 70, 73, 73, 73, 49 }, { 1, 1, 127, 1, 1 }, { 63, 64, 64, 64, 63 },
	{ 31, 32, 64, 32, 31 }, { 63, 64, 56, 64, 63 }, { 99, 20, 8, 20, 99 }, { 7, 8, 112, 8, 7 }, { 97, 81, 73, 69, 67 },
};

/* ------------------------------------------------------------------ the band: 16 rows, letters twice the system font's size, corners rounded */
#define BAND_H 16u
#define RED_    RGB565(176, 0, 0)
#define EDGE    RGB565(248, 72, 56)
#define WHITE_  RGB565(255, 255, 255)
#define BLUE_   RGB565(16, 24, 112)
#define YELLOW_ RGB565(248, 216, 0)

static const char *s_text;
static unsigned    s_len;                /* characters */
static uint16_t    s_col[129];           /* the columns on the screen, a bit a row; 0: the one left of it, for the shadow */
static uint32_t    s_at;                 /* the text's column at the right edge */
static bool        s_whole;              /* draw everything anew */

static bool dot(int x, int y)            /* the text as the 5 x 7 font has it, 6 columns a letter */
{
	unsigned c;

	if (x < 0 || y < 0 || y > 6 || (unsigned)x >= s_len * 6u || x % 6 == 5)
		return false;
	c = (unsigned char)s_text[x / 6];
	c = c < 32u || c > 90u ? 0 : c - 32u;
	return FONT[c][x % 6] >> y & 1;
}

static uint16_t column(uint32_t at)      /* of the letters at twice the size; a corner is filled or cut as Scale2x does it */
{
	int x = (int)(at / 2u), side = at & 1u ? 1 : -1;
	uint16_t v = 0;

	for (int y = 0; y < 7; y++) {
		bool e = dot(x, y), near = dot(x + side, y), far = dot(x - side, y), up = dot(x, y - 1), dn = dot(x, y + 1);
		bool a = e, b = e;
		if (up != dn && near != far) {
			a = near == up ? near : e;
			b = near == dn ? near : e;
		}
		v |= (uint16_t)((a ? 1u : 0u) << (y * 2 + 1) | (b ? 2u : 0u) << (y * 2 + 1));
	}
	return v;
}

static void band_start(const char *text)
{
	s_text = text;
	for (s_len = 0; text[s_len]; s_len++)
		;
	s_at = 0;
	memset(s_col, 0, sizeof s_col);
}

static void band_move(unsigned n)        /* n columns to the left */
{
	n = n > 32u ? 32u : n;
	for (unsigned i = 0; i + n < 129u; i++)
		s_col[i] = s_col[i + n];
	for (unsigned i = 129u - n; i < 129u; i++) {
		s_col[i] = column(s_at++);
		if (s_at >= s_len * 12u + 150u)      /* the last letter has left the screen */
			s_at = 0;
	}
}

static void band_draw(uint8_t y0)
{
	ST7735S_SetWindow(0, y0, 128, BAND_H);
	for (unsigned y = 0; y < BAND_H; y++) {
		uint16_t back = y == 0 || y == BAND_H - 1u ? EDGE : RED_;
		for (unsigned x = 1; x < 129u; x++)
			ST7735S_PushPixel(s_col[x] >> y & 1u ? WHITE_ : y && s_col[x - 1u] >> (y - 1u) & 1u ? 0 : back);
	}
	ST7735S_End();
}

/* ------------------------------------------------------------------ examples */
static const struct { const char *l1, *l2, *l3, *where, *how, *text; } EX[3] = {
	{ "TORNADO", "WARNING", "", "NORTH  SOUTH", "FOR 45 MINUTES",
	  "TORNADO WARNING FOR NORTH AND SOUTH COUNTIES... IN EFFECT FOR 45 MINUTES... NATIONAL WEATHER SERVICE" },
	{ "SEVERE", "T-STORM", "WARNING", "NORTH  EAST", "FOR 1 HOUR",
	  "SEVERE THUNDERSTORM WARNING FOR NORTH AND EAST COUNTIES... IN EFFECT FOR 1 HOUR... NATIONAL WEATHER SERVICE" },
	{ "SNOW", "SQUALL", "WARNING", "NORTH  WEST", "FOR 30 MINUTES",
	  "SNOW SQUALL WARNING FOR NORTH AND WEST COUNTIES... IN EFFECT FOR 30 MINUTES... NATIONAL WEATHER SERVICE" },
};
static uint8_t s_ex;

static void middle(const char *t, uint8_t y, uint16_t color, uint16_t back, uint8_t scale)
{
	unsigned n = 0;

	while (t[n])
		n++;
	UI_PrintString(t, (uint8_t)(64u - n * 3u * scale + (scale > 1u)), y, color, back, scale);
}

static void alert_title(bool on)
{
	uint16_t back = on ? RED_ : BLUE_;

	ST7735S_FillRect(0, 0, 128, 14, back);
	middle("WEATHER ALERT", 4, on ? WHITE_ : YELLOW_, back, 1);
}

static void alert_screen(void)
{
	bool three = EX[s_ex].l3[0] != 0;
	uint8_t y = three ? 19 : 27;

	ST7735S_FillRect(0, 14, 128, 114, BLUE_);
	middle(EX[s_ex].l1, y, WHITE_, BLUE_, 2);
	middle(EX[s_ex].l2, (uint8_t)(y + 17), WHITE_, BLUE_, 2);
	if (three)
		middle(EX[s_ex].l3, (uint8_t)(y + 34), WHITE_, BLUE_, 2);
	middle(EX[s_ex].where, 73, YELLOW_, BLUE_, 1);
	middle(EX[s_ex].how, 83, YELLOW_, BLUE_, 1);
	middle("NOAA 162.550  EXIT", 117, RGB565(150, 170, 230), BLUE_, 1);
}
#define ALERT_Y 95u
#define MAIN_Y  112u                     /* the main screen's line for notes */

/* ------------------------------------------------------------------ the app */
static const uint8_t SPEED[] = { 33, 50, 67, 80, 100 };   /* columns a second */
static uint8_t  s_sp = 2, s_page;
static bool     s_times, s_flash;
static uint32_t s_last, s_flash_at, s_frames, s_us, s_worst, s_late, s_from;

static void start(void)
{
	s_whole = true;
	s_frames = s_us = s_worst = s_late = 0;
	s_from = s_last = gAppsUptimeMs;
}

static void main_look(void)              /* about what the main screen looks like */
{
	Clear("", "");
	UI_PrintString("A", 4, 16, COLOR_TEXT, COLOR_ACCENT, 1);
	UI_PrintString("2M CALL", 14, 16, COLOR_TEXT, COLOR_BG, 1);
	UI_PrintString("146.52000", 12, 40, COLOR_TEXT, COLOR_BG, 2);
	UI_PrintString("FM W L", 4, 72, COLOR_INFO, COLOR_BG, 1);
}

static void times(void)
{
	char b[40], *o;

	o = PutInt(Put(b, "FRAME "), (int)(s_frames ? s_us / s_frames : 0));
	o = PutInt(Put(o, " MAX "), (int)s_worst);
	Put(o, " US");
	UI_PrintPadded(b, 2, s_page ? 86 : 117, COLOR_WARN, s_page ? COLOR_BG : BLUE_, 21);
}

static AppsResult_t tick(bool full)
{
	uint32_t now = gAppsUptimeMs, n, t;

	if (full || s_whole) {
		if (s_page)
			main_look();
		else {
			alert_title(s_flash);
			alert_screen();
		}
		s_whole = false;
		band_draw(s_page ? MAIN_Y : ALERT_Y);
		s_last = now;
	}
	if (now - s_last < 20u)
		return APPS_STAY;
	n = (now - s_last) * SPEED[s_sp] / 1000u;
	if (!n)
		return APPS_STAY;
	s_last += n * 1000u / SPEED[s_sp];   /* what is left over counts for the next one */
	t = SYSTEM_Raw();
	band_move(n);
	band_draw(s_page ? MAIN_Y : ALERT_Y);
	t = (uint32_t)((uint64_t)(SYSTEM_Raw() - t) * 1000u / (SYSTEM_TicksPerSec() / 1000u));
	s_frames++;
	s_us += t;
	s_worst = t > s_worst ? t : s_worst;
	if (!s_page && now - s_flash_at >= 500u) {
		s_flash_at = now;
		s_flash = !s_flash;
		alert_title(s_flash);
	}
	if (s_times && s_frames % 32u == 0)
		times();
	return APPS_STAY;
}

static AppsResult_t key(KEY_Code_t k)
{
	int d = KEY_Digit(k);

	if (k == KEY_ACT_EXIT)
		return APPS_EXIT;
	if (k == KEY_ACT_MENU)
		s_page ^= 1u;
	else if (k == KEY_ACT_UP && s_sp + 1u < sizeof SPEED)
		s_sp++;
	else if (k == KEY_ACT_DOWN && s_sp)
		s_sp--;
	else if (d >= 1 && d <= 3) {
		s_ex = (uint8_t)(d - 1);
		band_start(EX[s_ex].text);
	} else if (d == 0)
		s_times = !s_times;
	start();
	return APPS_STAY;
}

static void enter(void)
{
	s_sp = 2;
	band_start(EX[0].text);
	start();
}

static void leave(void) { }

USER_APP("MARQUEE", enter, key, tick, leave,
         "ALERT BANNER DEMO\n"
         "MENU  BANNER POSITION\n"
         "1-3   SELECT EXAMPLE\n"
         "UP    FASTER\n"
         "DOWN  SLOWER\n"
         "0     FRAME TIMES\n"
         "SAMPLE DATA ONLY");
