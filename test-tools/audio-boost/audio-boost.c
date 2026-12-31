/* AUDIO BOOST: can the radio chip make a quiet station louder, and can it tell how loud a station is? For Open-UV5R-Mini
 * 1.0.27 and newer. The app itself never transmits; PTT closes it first, with the boost off, and then does what it always does.
 *
 * MENU turns the boost on and off: bit 2 of the chip's register 43, "gain after FM demodulation, 0 or 6 dB" in the chip's
 * register list. The firmware leaves it off, and leaving the app turns it off again.
 *
 * LOUDNESS is register 6F, bits 0 to 7: "AF Tx/Rx input amplitude (dB)" in the register list. Measured by others on UV-K5
 * radios: 1 count a dB on the BK4819, 2 on the BK4829, and after the boost. Not known for the FD6818B of the NRFB radios.
 * If it works here, it goes up when the boost goes on, by about 6 or about 11.
 * 5 takes 6 dB off with the chip's fine gain: register 48, bits 4 to 9, about half a dB a place, which VOLUME in the radio's
 * menu sets (G in the second row: 63 is the most). It says whether that gain works on this chip and whether the loudness reading is
 * taken before or after it. 5, MENU or leaving puts it back. What is read meanwhile doesn't go into the table.
 * The table's figure is the level a tenth of the time is above, so pauses between words don't count, only while the
 * squelch is open and the noise meter (register 65) says there is a signal. NOISE is that meter's average: the squelch test
 * build goes by it. The last eight frequencies are kept when the app closes. */
#include "app/userapp.h"
#include "driver/bk4819.h"

#define APP_VERSION "0.3"
#define APP_SYSTEM  "1.0.27"

#define FILTER 0x43u
#define BOOST  0x0004u
#define GAIN   0x48u
#define PLACE  0x03F0u
#define CUT    12u                       /* places */
#define SIGNAL 36u                       /* the noise meter under this: a signal (the chip's squelch opens at 39 or so) */
#define ENOUGH 100u                      /* readings, 20 ms each, before there is a figure */
#define FULL   60000u
#define KEEP   8u
#define TAG    0x41423032u

typedef struct { uint32_t freq; uint8_t loud[2], noise[2]; } Row_t;   /* boost off, on; 0 = not measured */
static Row_t    s_list[KEEP];            /* the newest first */
static uint16_t s_hist[2][128];          /* readings by level, two counts a place */
static uint16_t s_n[2], s_noise[2];      /* how many; the noise meter, 8ths */
static uint32_t s_freq;                  /* what the figures are of */
static bool     s_want, s_is;            /* the boost: asked for; what the chip's register says */
static bool     s_cut;                   /* 6 dB off */
static uint16_t s_gain, s_low;           /* the gain register: the firmware's own value, and what was written over it (0 nothing) */
static bool     s_redraw, s_page;        /* s_page: the list is shown */
static uint8_t  s_top;                   /* the highest level since the screen was last drawn */
static uint32_t s_next, s_show, s_settle;

static void put(void)                    /* the firmware writes the register anew when it retunes, so this runs in every tick */
{
	uint16_t r = BK4819_ReadRegister(FILTER), w = (uint16_t)(s_want ? r | BOOST : r & ~BOOST);
	bool is;

	if (w != r) {
		BK4819_WriteRegister(FILTER, w);
		r = BK4819_ReadRegister(FILTER);
	}
	is = (r & BOOST) != 0;
	r = BK4819_ReadRegister(GAIN);
	if (!s_low || r != s_low)            /* the firmware's own, or it wrote it anew */
		s_gain = r;
	w = s_gain;
	if (s_cut) {
		uint16_t g = (uint16_t)((s_gain & PLACE) >> 4);
		w = (uint16_t)((s_gain & ~PLACE) | (g > CUT ? g - CUT : 0u) << 4);
	}
	if (w != r)
		BK4819_WriteRegister(GAIN, w);
	s_low = s_cut ? w : 0;
	if (is != s_is) {
		s_is = is;
		s_settle = gAppsUptimeMs + 300u;
		s_redraw = true;
	}
}

static uint8_t loud(int on)              /* 0: too few readings */
{
	uint32_t sum = 0;

	if (s_n[on] < ENOUGH)
		return 0;
	for (int i = 127; i > 0; i--)
		if ((sum += s_hist[on][i]) * 10u >= s_n[on])
			return (uint8_t)(i * 2);
	return 1;                            /* it reads nothing */
}

/* the figures into the list: a new one over the old one, each side by itself */
static void note(void)
{
	Row_t r = { .freq = s_freq };
	unsigned at = 0;

	if (s_n[0] < ENOUGH && s_n[1] < ENOUGH)
		return;
	while (at < KEEP - 1u && s_list[at].freq != s_freq)
		at++;
	if (s_list[at].freq == s_freq)
		r = s_list[at];
	for (; at; at--)
		s_list[at] = s_list[at - 1u];
	for (int i = 0; i < 2; i++)
		if (loud(i)) {
			r.loud[i] = loud(i);
			r.noise[i] = (uint8_t)(s_noise[i] / 8u);
		}
	s_list[0] = r;
}

static void fresh(void)
{
	memset(s_hist, 0, sizeof s_hist);
	s_n[0] = s_n[1] = 0;
	s_freq = APP_Vfo()->freq;
	s_settle = gAppsUptimeMs + 300u;
	s_redraw = true;
}

static const StorageFeature_t *store(void) { return (const StorageFeature_t *)SYS_Feature(SYS_FEATURE_STORE, 1); }

static void enter(void)
{
	const StorageFeature_t *f = store();

	if (!f || f->load(TAG, s_list, sizeof s_list) != sizeof s_list)
		memset(s_list, 0, sizeof s_list);
	s_next = s_show = gAppsUptimeMs;
	fresh();
}
static void leave(void)
{
	const StorageFeature_t *f = store();

	s_want = s_cut = false;
	put();
	if (s_n[0] >= ENOUGH || s_n[1] >= ENOUGH || s_list[0].freq) {
		note();
		if (f)
			(void)f->save(TAG, s_list, sizeof s_list);
	}
}

static AppsResult_t key(KEY_Code_t k)
{
	if (s_page || KEY_Digit(k) == 0) {
		if (!s_page)
			note();
		s_page = !s_page;
		s_redraw = true;
		return APPS_STAY;
	}
	if (k == KEY_ACT_EXIT)
		return APPS_EXIT;
	if (k == KEY_EQUALS) {
		const MenuFeature_t *m = (const MenuFeature_t *)SYS_Feature(SYS_FEATURE_MENU, MENU_FEATURE_REV);
		if (m)
			m->monitor();
	}
	if (k == KEY_ACT_MENU) {
		s_want = !s_want;
		s_cut = false;
		put();
		s_redraw = true;
	}
	if (KEY_Digit(k) == 5) {
		s_cut = !s_cut;
		s_settle = gAppsUptimeMs + 300u;
		put();
		s_redraw = true;
	}
	if (k == KEY_ACT_UP || k == KEY_ACT_DOWN)
		APP_Step(k == KEY_ACT_UP ? 1 : -1);
	return APPS_STAY;
}

static void sample(void)
{
	uint8_t v = (uint8_t)BK4819_ReadRegister(0x6F), n = (uint8_t)(BK4819_ReadRegister(0x65) & 0x7Fu);
	int on = s_is;

	if (v > s_top)
		s_top = v;
	if (RADIO_State() != RADIO_RX_OPEN) {
		s_settle = gAppsUptimeMs + 300u;
		return;
	}
	if ((int32_t)(gAppsUptimeMs - s_settle) < 0 || n >= SIGNAL || s_cut || s_n[on] >= FULL)
		return;
	s_noise[on] = s_n[on] ? (uint16_t)((s_noise[on] * 15u + n * 8u + 8u) / 16u) : (uint16_t)(n * 8u);
	s_hist[on][v / 2u]++;
	s_n[on]++;
}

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

static char *col(char *o, char *from, int at, int v)   /* a number that ends at a column; - for 0 */
{
	char t[12];
	int len = v ? (int)(PutInt(t, v) - t) : (int)(Put(t, "-") - t);

	while (o - from < at - len)
		*o++ = ' ';
	return Put(o, t);
}

static char *mhz(char *o, uint32_t f, uint32_t last)
{
	o = Put(PutInt(o, (int)(f / 100000u)), ".");
	for (uint32_t d = 10000u; d >= last; d /= 10u)
		o = PutInt(o, (int)(f % 100000u / d % 10u));
	return o;
}

static void numbers(void)
{
	char b[32], *o;
	const Vfo_t *v = APP_Vfo();
	bool air = v->freq >= 10800000u && v->freq < 13700000u;      /* MODULATION AUTO is AM there */
	bool fm = v->mod == MOD_FM || (v->mod == MOD_AUTO && !air), open = RADIO_State() == RADIO_RX_OPEN;

	Put(mhz(b, v->freq, 10u), !fm ? " NOT FM" : v->narrow ? " NARROW" : " WIDE");
	line(0, b, fm ? COLOR_TEXT : COLOR_WARN);
	o = Put(PutInt(b, (int)RADIO_Rssi() / 2 - 160), " DBM");
	o = Put(o, open ? "  OPEN " : "  CLOSED");
	PutInt(Put(o, "  G"), (s_gain & PLACE) >> 4);
	line(1, b, open ? COLOR_RX : COLOR_DIM);
	PutInt(Put(b, "LOUDNESS NOW "), s_top);
	line(4, b, open ? COLOR_TEXT : COLOR_DIM);
	s_top = 0;
	o = col(Put(b, "LOUDNESS"), b, 15, loud(0));
	col(o, b, 20, loud(1));
	line(6, b, COLOR_INFO);
	o = col(Put(b, "NOISE"), b, 15, s_n[0] < ENOUGH ? 0 : s_noise[0] / 8);
	col(o, b, 20, s_n[1] < ENOUGH ? 0 : s_noise[1] / 8);
	line(7, b, COLOR_DIM);
}

static void list(void)
{
	char b[32], *o;

	Print(0, "         LOUD  NOISE", COLOR_DIM);
	Print(1, "MHZ     OFF  ON OF ON", COLOR_DIM);
	for (unsigned i = 0; i < KEEP; i++) {
		const Row_t *r = &s_list[i];
		if (!r->freq)
			break;
		o = col(mhz(b, r->freq, 100u), b, 11, r->loud[0]);
		o = col(o, b, 15, r->loud[1]);
		o = col(o, b, 18, r->noise[0]);
		col(o, b, 21, r->noise[1]);
		Print((int)i + 2, b, i ? COLOR_TEXT : COLOR_INFO);
	}
}

static AppsResult_t tick(bool full)
{
	put();
	if (APP_Vfo()->freq != s_freq) {
		note();
		fresh();
	}
	if ((int32_t)(gAppsUptimeMs - s_next) >= 0) {
		s_next = gAppsUptimeMs + 20u;
		sample();
	}
	if (full || s_redraw) {
		static bool page;
		if (full || page != s_page) {
			page = s_page;
			Clear("AUDIO BOOST", "");
			memset(s_was, 0, sizeof s_was);
			if (s_page)
				list();
			else {
				Print(5, "BOOST         OFF  ON", COLOR_DIM);
				Print(8, "UP/DN CHANNEL  0 LIST", COLOR_DIM);
				Print(9, "MENU BOOST  5 -6 DB", COLOR_TEXT);
			}
		}
		s_redraw = false;
		if (!s_page)
			PrintBig(42, s_cut ? "-6 DB    " : s_is ? "BOOST ON " : "BOOST OFF", s_cut ? COLOR_RX : s_is ? COLOR_WARN : COLOR_INFO);
		s_show = gAppsUptimeMs;
	}
	if (!s_page && (int32_t)(gAppsUptimeMs - s_show) >= 0) {
		s_show = gAppsUptimeMs + 250u;
		numbers();
	}
	return APPS_STAY;
}

USER_APP_RX("AUDIO BOOST", enter, key, tick, leave,
            "MENU  BOOST ON/OFF\n"
            "5     CUT 6 DB\n"
            "UP    NEXT CHANNEL\n"
            "DOWN  PREV CHANNEL\n"
            "0     LIST\n"
            "=     OPEN SQUELCH\n"
            "EXIT  CLOSE APP");
