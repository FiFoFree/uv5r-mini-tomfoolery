/* SQUELCH CHECK: what the radio chip's noise meter really reads, with no signal, a scratchy one and a clear one.
 * For Open-UV5R-Mini 1.0.27 and newer. Receive only: nothing here transmits, and no setting is changed.
 *
 * It stays on the frequency the radio is on. 1, 2 and 3 record 4 seconds each: lowest, average and highest noise (smoothed as the
 * squelch test build smooths it), the clicks and the level. Hold = to hear what is there with the squelch open. */
#include "app/userapp.h"
#include "driver/bk4819.h"

#define APP_VERSION "0.2"
#define APP_SYSTEM  "1.0.27"

#define REC_MS 4000u

typedef struct { uint16_t lo, hi, n; uint32_t noise, clicks, level; } Rec_t;
static Rec_t    s_rec[3];
static uint8_t  s_on;                    /* recording into s_rec[s_on - 1]; 0 not */
static uint32_t s_end, s_next, s_show;
static uint16_t s_slow, s_clicks, s_level;   /* 8ths */

static void enter(void)
{
	s_next = s_show = gAppsUptimeMs;
	s_slow = 0;
}
static void leave(void) { }

static AppsResult_t key(KEY_Code_t k)
{
	int d = KEY_Digit(k);

	if (k == KEY_ACT_EXIT)
		return APPS_EXIT;
	if (k == KEY_EQUALS) {
		const MenuFeature_t *m = (const MenuFeature_t *)SYS_Feature(SYS_FEATURE_MENU, MENU_FEATURE_REV);
		if (m)
			m->monitor();
	}
	if (d >= 1 && d <= 3 && !s_on) {
		s_on = (uint8_t)d;
		s_rec[d - 1] = (Rec_t){ .lo = 0xFFFFu };
		s_end = gAppsUptimeMs + REC_MS;
	}
	return APPS_STAY;
}

static void sample(void)
{
	uint16_t n = (uint16_t)((BK4819_ReadRegister(0x65) & 0x7Fu) * 8u), g = (uint16_t)((BK4819_ReadRegister(0x63) & 0xFFu) * 8u);
	uint16_t l = (uint16_t)(RADIO_Rssi() * 8u);

	s_slow = s_slow ? (uint16_t)((s_slow * 7u + n + 4u) / 8u) : n;
	s_clicks = (uint16_t)((s_clicks * 7u + g + 4u) / 8u);
	s_level = s_level ? (uint16_t)((s_level * 7u + l + 4u) / 8u) : l;
	if (s_on) {
		Rec_t *r = &s_rec[s_on - 1];
		if (s_slow < r->lo) r->lo = s_slow;
		if (s_slow > r->hi) r->hi = s_slow;
		r->noise += n / 8u;
		r->clicks += g / 8u;
		r->level += l / 8u;
		r->n++;
	}
}

static char *col(char *o, char *from, int at, int v)   /* a number that ends at a column */
{
	char t[12];
	int len = (int)(PutInt(t, v) - t);

	while (o - from < at - len)
		*o++ = ' ';
	return Put(o, t);
}
static int dbm(uint32_t raw) { return (int)raw / 2 - 160; }

static char     s_was[10][23];           /* the rows as they stand: only a changed one is drawn */
static void line(int row, const char *t, uint16_t color)
{
	bool same = s_was[row][0] == (char)(color ^ color >> 8);
	unsigned i = 0;

	s_was[row][0] = (char)(color ^ color >> 8);
	do {
		same = same && s_was[row][i + 1u] == t[i];
		s_was[row][i + 1u] = t[i];
	} while (t[i] && ++i < 21u);
	if (!same)
		Print(row, t, color);
}

static AppsResult_t tick(bool full)
{
	static const char *const NAME[3] = { "1 NO SIG", "2 WEAK", "3 CLEAR" };
	static const uint16_t COLOR[3] = { COLOR_INFO, COLOR_WARN, COLOR_RX };
	char b[32], *o;
	uint16_t r;

	if (full) {
		Clear("SQUELCH CHECK", "");
		memset(s_was, 0, sizeof s_was);
		s_show = gAppsUptimeMs;
	}
	if ((int32_t)(gAppsUptimeMs - s_next) >= 0) {
		s_next = gAppsUptimeMs + 10u;
		sample();
	}
	if (s_on && (int32_t)(gAppsUptimeMs - s_end) >= 0)
		s_on = 0;
	if ((int32_t)(gAppsUptimeMs - s_show) < 0)
		return APPS_STAY;
	s_show = gAppsUptimeMs + 200u;

	o = PutInt(b, (int)(APP_Vfo()->freq / 100000u));
	o = Put(o, ".");
	for (uint32_t d = 10000u, f = APP_Vfo()->freq % 100000u; d >= 100u; d /= 10u)
		o = PutInt(o, (int)(f / d % 10u));
	o = Put(o, APP_Vfo()->narrow ? " NARROW" : " WIDE");
	PutInt(Put(o, " SQ"), APP_Vfo()->squelch);
	line(0, b, COLOR_TEXT);
	o = PutInt(Put(b, "NOISE "), s_slow / 8);
	Put(o, BK4819_ReadRegister(0x0C) & 2u ? "  CHIP OPEN" : " CHIP CLOSED");
	line(1, b, BK4819_ReadRegister(0x0C) & 2u ? COLOR_RX : COLOR_DIM);
	o = Put(PutInt(b, dbm(s_level / 8u)), " DBM");
	PutInt(Put(o, "  CLICKS "), s_clicks / 8);
	line(2, b, COLOR_DIM);
	line(3, "NOISE      LOW AVG HI", COLOR_DIM);
	for (int i = 0; i < 3; i++) {
		Rec_t *q = &s_rec[i];
		o = Put(b, NAME[i]);
		if (q->n) {
			o = col(o, b, 14, q->lo / 8);
			o = col(o, b, 18, (int)(q->noise / q->n));
			o = col(o, b, 21, q->hi / 8);
		}
		line(4 + i, b, s_on == i + 1 ? COLOR_ACCENT : COLOR[i]);
	}
	for (int k = 0; k < 2; k++) {
		o = Put(b, k ? "DBM" : "CLICKS");
		for (int i = 0; i < 3; i++)
			if (s_rec[i].n)
				o = col(o, b, 11 + 5 * i, k ? dbm(s_rec[i].level / s_rec[i].n) : (int)(s_rec[i].clicks / s_rec[i].n));
		line(7 + k, b, COLOR_TEXT);
	}
	r = BK4819_ReadRegister(0x4F);
	if (s_on)
		PutInt(Put(b, "RECORDING "), (int)((s_end - gAppsUptimeMs) / 1000u) + 1);
	else {
		o = PutInt(Put(b, "LIMIT "), r & 0x7F);
		o = PutInt(Put(o, "/"), r >> 8 & 0x7F);
		o = PutInt(Put(o, " "), BK4819_ReadRegister(0x4E) & 0xFF);
		PutInt(Put(o, "/"), BK4819_ReadRegister(0x4D) & 0xFF);
	}
	line(9, b, s_on ? COLOR_ACCENT : COLOR_DIM);
	return APPS_STAY;
}

USER_APP_RX("SQUELCH CHK", enter, key, tick, leave,
            "1  RECORD NO SIGNAL\n"
            "2  RECORD WEAK\n"
            "3  RECORD CLEAR\n"
            "=  HOLD TO LISTEN\n"
            "EXIT  CLOSE APP");
