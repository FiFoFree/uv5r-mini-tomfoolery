/* LEVELER: evens out how loud stations are, live, with the volume knob as the upper limit. A test for the firmware.
 * For Open-UV5R-Mini 1.0.27 and newer. The app itself never transmits; PTT closes it first, with everything put back.
 *
 * What it works with, as read on one NRFB radio (AUDIO BOOST 0.2, 2026-12-29):
 *   register 6F, bits 0 to 7   how loud the received audio is; 14 more with the boost, on both stations tried
 *   register 43, bit 2         the boost, 6 dB in the chip's register list
 *   register 48, bits 4 to 9   the fine gain, about 0.45 dB a place, so a place is about one count of the meter
 * Everything here is in such counts, about 2.3 to a dB. Meter + gain is what comes out, and it is held at TARGET.
 *
 * The meter also hears hiss, pauses and pager tones. So:
 *   HISS   the level between the words, followed down fast and up slowly. Its share is taken out of what is read.
 *   VOICE  the average of the loud part: readings no more than 10 dB under the top of the last seconds. The meter is quick and
 *          drops far down between words (0.1 averaged those gaps in: NOAA read 93 where its speech is about 120). A steady
 *          tone doesn't count, and in a pause the gain stays where it is.
 *   TONE   pager tones come over far louder than the dispatcher. Anything 6 dB over the station's voice is turned down within
 *          20 ms, and a tone that holds still for 0.4 s to 3 dB under the voice. It stays down through the gap between two
 *          tones, and the first word lets go of it. Tones are kept out of VOICE, so the voice after them is as before.
 * The gain goes down in 40 ms steps, up in 100 ms steps. A station is remembered, so it starts at its own gain. */
#include "app/userapp.h"
#include "driver/bk4819.h"

#define APP_VERSION "0.5"
#define APP_SYSTEM  "1.0.27"

#define LOUD   0x6Fu
#define FILTER 0x43u
#define BOOST  0x0004u
#define LIFT   14                        /* what the boost adds to the meter */
#define GAIN   0x48u
#define PLACE  0x03F0u
#define MOST   63
#define LEAST  3
#define SIGNAL 36u                       /* the noise meter under this: a signal */
#define OVER   7                         /* 3 dB over the hiss */
#define MOVES  5                         /* speech moves at least this much within LOOK readings */
#define LOOK   16u
#define START  16u                       /* readings of voice before the gain follows, 20 ms each */
#define SURE   50u                       /* before they replace what is remembered of the station */
#define RANGE  24                        /* 10 dB: the loud part */
#define NEAR   40                        /* further under the voice than this is a gap */
#define DOWN   16                        /* 7 dB under the voice */
#define LOST   150u                      /* so many readings in a row without one over that, 3 s: another, quieter voice */
#define SWING  20                        /* if it moves this much */
#define HOLD   400u                      /* readings kept; then all count half */
#define FLAT   10u                       /* a tone: this many readings within MOVES of each other */
#define STILL  10u                       /* and as many again: turned down below the voice */
#define PEAK   14                        /* 6 dB: what a voice may go over TARGET */
#define NEXT   4                         /* and just after a tone, as there may be another */
#define UNDER  7                         /* 3 dB: a tone under TARGET */
#define AFTER  75u                       /* readings, 1.5 s: how long a tone is remembered in a gap */
#define PAUSE  25u                       /* and anything else too loud */
#define KEEP   8u
#define TAG    0x4C564C33u

typedef struct { uint32_t freq; uint8_t voice, hiss, gain, boost; } Row_t;
static struct { Row_t row[KEEP]; uint32_t target; } s_kept;     /* the newest first */
static uint32_t s_freq, s_next, s_show, s_settle, s_step;
static uint8_t  s_look[LOOK], s_at, s_filled;
static uint16_t s_count;                 /* a bit for each in s_look: it counts as voice, if no tone comes of it */
static uint8_t  s_still, s_after, s_hold, s_in;   /* readings: a tone, since it, a gap is waited out, voice again */
static uint8_t  s_tone;                  /* the last tone's level */
static int      s_cut;                   /* taken off the gain at the moment */
static int32_t  s_voice, s_hiss;         /* 16ths; s_voice 0: not known, s_hiss 0: not known */
static uint16_t s_hist[128], s_total;    /* the readings by level, two counts a place */
static uint16_t s_n, s_gap;              /* readings of voice; and how many in a row were gaps */
static uint8_t  s_row, s_top, s_what;    /* s_what: 0 quiet, 1 pause, 2 tone, 3 voice */
static uint16_t s_base, s_wrote;         /* the gain register: the firmware's own value, and what this app wrote over it (0 nothing) */
static int      s_gain;                  /* in use while leveling */
static bool     s_level, s_boost, s_page, s_redraw;

/* what the hiss adds to a reading that is 7, 8, ... counts over it (powers add) */
static const uint8_t SHARE[] = { 7, 6, 5, 5, 4, 4, 3, 3, 3, 3, 2, 2, 2, 2, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1 };

static int base_gain(void) { return (s_base & PLACE) >> 4; }

static int now_gain(void) { return s_gain - s_cut < 1 ? 1 : s_gain - s_cut; }

static void put(void)                    /* the firmware writes both registers anew when it retunes, so this runs in every tick */
{
	uint16_t g = BK4819_ReadRegister(GAIN), f = BK4819_ReadRegister(FILTER), w, v;

	if (!s_wrote || g != s_wrote)
		s_base = g;
	w = s_level ? (uint16_t)((s_base & ~PLACE) | now_gain() << 4) : s_base;
	v = (uint16_t)(s_level && s_boost ? f | BOOST : f & ~BOOST);
	if (w < g)                           /* the quieter one first */
		BK4819_WriteRegister(GAIN, w);
	if (v != f)
		BK4819_WriteRegister(FILTER, v);
	if (w > g)
		BK4819_WriteRegister(GAIN, w);
	s_wrote = s_level ? w : 0;
}

static void want(int *gain, bool *boost)
{
	int g = (int)s_kept.target - (int)((s_voice + 8) / 16);

	*boost = s_boost ? g > MOST - 8 : g > MOST;
	if (*boost)
		g -= LIFT;
	*gain = g > MOST ? MOST : g < LEAST ? LEAST : g;
}

static void boost_to(bool on)            /* what comes out stays the same */
{
	if (on == s_boost)
		return;
	s_boost = on;
	s_gain += on ? -LIFT : LIFT;
	s_gain = s_gain > MOST ? MOST : s_gain < LEAST ? LEAST : s_gain;
	s_settle = gAppsUptimeMs + 100u;
}

static void clear(void)
{
	memset(s_hist, 0, sizeof s_hist);
	s_total = s_gap = 0;
	s_count = 0;
}

static void average(void)                /* s_voice from the readings kept */
{
	uint32_t seen = 0, n = 0, sum = 0;
	int top = 127, v, over;

	while (top > 0 && (seen += s_hist[top]) * 20u < s_total)
		top--;                           /* a twentieth is above it */
	for (int i = 127; i >= 0 && i >= top - RANGE / 2; i--) {
		n += s_hist[i];
		sum += s_hist[i] * (uint32_t)(i * 2 + 1);
	}
	if (!n)
		return;
	v = (int)(sum * 16u / n);
	over = (v - s_hiss) / 16 - OVER;
	if (over < 0)
		over = 0;
	if (over < (int)sizeof SHARE)
		v -= SHARE[over] * 16;
	s_voice = v;
}

static void record(int x)                /* a reading of voice, LOOK readings ago */
{
	s_hist[x / 2]++;
	if (++s_total >= HOLD) {
		s_total = 0;
		for (unsigned i = 0; i < 128u; i++)
			s_total = (uint16_t)(s_total + (s_hist[i] /= 2u));
	}
	if (s_n < 1000u)
		s_n++;
	if (s_total >= SURE || s_n == s_total)
		average();
}

/* too loud for this station, or a tone: down at once. s_cut is for the reading now, whatever s_gain does */
static void limit(int x)
{
	bool gap = x * 16 < (s_n >= START ? s_voice - RANGE * 16 : s_hiss + OVER * 16);
	int most = (int)s_kept.target + (s_still >= STILL ? -UNDER : s_still || s_after ? NEXT : PEAK);
	int need = x + s_gain + (s_boost ? LIFT : 0) - most;

	if (s_still >= STILL) {
		s_after = AFTER;
		s_tone = (uint8_t)x;
	} else if (s_after)
		s_after--;
	if (need > s_cut) {
		s_cut = need;
		s_in = 0;
		if (s_hold < PAUSE)
			s_hold = PAUSE;
		return;
	}
	if (s_hold)
		s_hold--;
	if ((gap || x + MOVES < s_look[(s_at + LOOK - 2u) % LOOK]) && (s_after || s_hold)) {   /* a gap, or dying away into one */
		s_in = 0;
		return;
	}
	if (s_cut && ++s_in >= 2u) {
		s_cut -= 8;
		s_cut = s_cut > need ? s_cut : need;
		s_cut = s_cut > 0 ? s_cut : 0;
	}
}

static void measure(int x)               /* a reading, as it would be without the boost */
{
	int lo = 255, hi = 0, l = 255, h = 0, over;

	x = x > 255 ? 255 : x;
	if (s_count >> s_at & 1u) {
		s_count &= (uint16_t)~(1u << s_at);
		record(s_look[s_at]);
	}
	s_look[s_at] = (uint8_t)x;
	s_at = (uint8_t)((s_at + 1u) % LOOK);
	if (s_filled < LOOK)
		s_filled++;
	for (unsigned i = 0; i < s_filled; i++) {
		lo = s_look[i] < lo ? s_look[i] : lo;
		hi = s_look[i] > hi ? s_look[i] : hi;
		if (i < FLAT) {                  /* the newest */
			int y = s_look[(s_at + LOOK - 1u - i) % LOOK];
			l = y < l ? y : l;
			h = y > h ? y : h;
		}
	}
	if (!s_hiss || x * 16 < s_hiss)
		s_hiss = s_hiss ? s_hiss + (x * 16 - s_hiss) / 4 : x * 16 + 1;
	else if (hi - lo >= MOVES || s_what == 1u)
		s_hiss += 1;                     /* 3 counts a second; not under a tone */
	over = x - (int)(s_hiss / 16);
	s_still = s_filled < FLAT || h - l >= MOVES || over < OVER ? 0 : s_still < 255u ? (uint8_t)(s_still + 1u) : s_still;
	if (s_still >= 3u)
		s_count = 0;
	if (s_filled < LOOK || hi - lo < MOVES) {
		s_what = over >= OVER ? 2u : 1u;
		return;
	}
	if (s_n < START || x * 16 >= s_voice - DOWN * 16)
		s_gap = 0;
	else if (s_gap < LOST)
		s_gap++;
	else if (hi - lo >= SWING && over >= OVER) {
		clear();
		s_n = 0;
	}
	if (over < OVER || (s_n >= START && x * 16 < s_voice - NEAR * 16)) {
		s_what = 1;
		return;
	}
	s_what = 3;
	if (s_still < 3u)
		s_count |= (uint16_t)(1u << ((s_at + LOOK - 1u) % LOOK));
}

static void follow(void)
{
	bool b;
	int g;

	if (!s_level || !s_voice || s_n < START || (int32_t)(gAppsUptimeMs - s_step) < 0)
		return;
	want(&g, &b);
	boost_to(b);
	if (g != s_gain) {
		s_step = gAppsUptimeMs + (g < s_gain ? 40u : 100u);
		s_gain += g < s_gain ? -1 : 1;
	}
}

static void note(void)
{
	unsigned at = 0;
	Row_t r = { s_freq, 0, 0, 0, 0 };
	int g;
	bool b;

	if (s_n < START || !s_hiss)          /* nothing heard since it was tuned: its row stands */
		return;
	want(&g, &b);
	r.voice = (uint8_t)(s_voice / 16);
	r.hiss = (uint8_t)(s_hiss / 16);
	r.gain = (uint8_t)g;
	r.boost = b;
	while (at < KEEP - 1u && s_kept.row[at].freq != s_freq)
		at++;
	for (; at; at--)
		s_kept.row[at] = s_kept.row[at - 1u];
	s_kept.row[0] = r;
}

static void station(void)                /* another frequency, or the app opens */
{
	int g;
	bool b;

	s_freq = APP_Vfo()->freq;
	s_n = 0;
	clear();
	s_voice = s_hiss = 0;
	s_filled = s_what = s_still = s_after = s_hold = s_tone = 0;
	s_cut = 0;
	s_boost = false;
	s_gain = base_gain();
	for (unsigned i = 0; i < KEEP; i++)
		if (s_freq && s_kept.row[i].freq == s_freq) {
			s_voice = s_kept.row[i].voice * 16;
			s_n = START;
			want(&g, &b);
			s_boost = b;
			s_gain = g;
		}
	s_settle = gAppsUptimeMs + 200u;
	s_redraw = true;
}

static const StorageFeature_t *store(void) { return (const StorageFeature_t *)SYS_Feature(SYS_FEATURE_STORE, 1); }

static void enter(void)
{
	const StorageFeature_t *f = store();

	if (!f || f->load(TAG, &s_kept, sizeof s_kept) != sizeof s_kept || s_kept.target < 112u || s_kept.target > 220u) {
		memset(&s_kept, 0, sizeof s_kept);
		s_kept.target = 152;
	}
	put();
	s_level = true;
	s_next = s_show = s_step = gAppsUptimeMs;
	station();
}
static void leave(void)
{
	const StorageFeature_t *f = store();

	note();
	s_level = false;
	put();
	if (f && s_kept.row[0].freq)
		(void)f->save(TAG, &s_kept, sizeof s_kept);
}

static AppsResult_t key(KEY_Code_t k)
{
	int d = KEY_Digit(k);

	if (s_page || d == 0) {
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
		s_level = !s_level;
		s_settle = gAppsUptimeMs + 100u;
		put();
		s_redraw = true;
	}
	if (d == 1 && s_kept.target > 112u)
		s_kept.target -= 4u;
	if (d == 3 && s_kept.target < 204u)
		s_kept.target += 4u;
	if (k == KEY_ACT_UP || k == KEY_ACT_DOWN)
		APP_Step(k == KEY_ACT_UP ? 1 : -1);
	return APPS_STAY;
}

static bool is_fm(void)
{
	const Vfo_t *v = APP_Vfo();
	bool air = v->freq >= 10800000u && v->freq < 13700000u;      /* MODULATION AUTO is AM there */

	return v->mod == MOD_FM || (v->mod == MOD_AUTO && !air);
}

static void sample(void)
{
	int x = (int)(BK4819_ReadRegister(LOUD) & 0xFFu);

	if (RADIO_State() != RADIO_RX_OPEN || !is_fm()) {
		s_settle = gAppsUptimeMs + 200u;
		s_filled = s_what = s_still = s_after = s_hold = 0;
		s_count = 0;
		s_cut = 0;
		return;
	}
	if ((int32_t)(gAppsUptimeMs - s_settle) < 0 || (BK4819_ReadRegister(0x65) & 0x7Fu) >= SIGNAL)
		return;
	if (s_level && s_boost)
		x = x > LIFT ? x - LIFT : 0;
	if (x > s_top)
		s_top = (uint8_t)x;
	measure(x);
	if (s_still)
		s_what = 2;
	limit(x);
	follow();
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

static void numbers(unsigned which)      /* one row at a time: drawing all of them in one tick would hold up the readings */
{
	static const char *const WHAT[4] = { "", "  PAUSE", "  TONE", "  VOICE" };
	char b[40], *o;
	bool fm = is_fm(), open = RADIO_State() == RADIO_RX_OPEN;

	switch (which) {
	case 0:
		Put(mhz(b, s_freq, 10u), !fm ? " NOT FM" : APP_Vfo()->narrow ? " NARROW" : " WIDE");
		line(0, b, fm ? COLOR_TEXT : COLOR_WARN);
		break;
	case 1:
		o = Put(PutInt(b, (int)RADIO_Rssi() / 2 - 160), " DBM");
		Put(o, open ? "  OPEN" : "  CLOSED");
		line(1, b, open ? COLOR_RX : COLOR_DIM);
		break;
	case 2:
		Put(col(Put(b, "NOW"), b, 10, open ? s_top : 0), WHAT[open ? s_what : 0]);
		line(4, b, COLOR_DIM);
		s_top = 0;
		break;
	case 3:
		o = col(Put(b, "VOICE"), b, 10, s_n < START ? 0 : (int)(s_voice / 16));
		col(Put(o, "  NOIS"), b, 21, (int)(s_hiss / 16));
		line(5, b, COLOR_INFO);
		break;
	case 4:
		o = col(Put(b, "GAIN"), b, 10, s_level ? s_gain : base_gain());
		if (s_level && s_boost)
			o = Put(o, " +BOOST");
		if (s_level && s_cut)
			Put(PutInt(Put(o, " "), -s_cut), "");
		line(6, b, COLOR_TEXT);
		break;
	default:
		o = col(Put(b, "TARGET"), b, 10, (int)s_kept.target);
		col(Put(o, "  TONE"), b, 21, s_tone);
		line(7, b, COLOR_DIM);
	}
}

static void list(void)
{
	char b[40], *o;

	Print(0, "MHZ     VOICE NOIS GN", COLOR_DIM);
	for (unsigned i = 0; i < KEEP; i++) {
		const Row_t *r = &s_kept.row[i];
		if (!r->freq)
			break;
		o = col(mhz(b, r->freq, 100u), b, 12, r->voice);
		o = col(o, b, 17, r->hiss);
		o = col(o, b, 20, r->gain);
		if (r->boost)
			Put(o, "+");
		Print((int)i + 1, b, i ? COLOR_TEXT : COLOR_INFO);
	}
	Print(9, "+ = BOOST ON", COLOR_DIM);
}

static AppsResult_t tick(bool full)
{
	if (APP_Vfo()->freq != s_freq) {
		note();
		station();
	}
	if ((int32_t)(gAppsUptimeMs - s_next) >= 0) {
		s_next = gAppsUptimeMs + 20u;
		sample();
	}
	put();
	if (full || s_redraw) {
		static bool page;
		if (full || page != s_page) {
			page = s_page;
			Clear("LEVELER", "");
			memset(s_was, 0, sizeof s_was);
			if (s_page)
				list();
			else {
				Print(8, "1/3 TARGET    0 LIST", COLOR_DIM);
				Print(9, "MENU: LEVELING ON/OFF", COLOR_TEXT);
			}
		}
		s_redraw = false;
		if (!s_page)
			PrintBig(42, s_level ? "LEVEL ON " : "LEVEL OFF", s_level ? COLOR_RX : COLOR_WARN);
		s_show = gAppsUptimeMs;
	}
	if (!s_page && (int32_t)(gAppsUptimeMs - s_show) >= 0) {
		s_show = gAppsUptimeMs + 60u;
		numbers(s_row);
		s_row = (uint8_t)((s_row + 1u) % 6u);
	}
	return APPS_STAY;
}

USER_APP_RX("LEVELER", enter, key, tick, leave,
            "MENU  LEVELING ON/OFF\n"
            "UP    NEXT CHANNEL\n"
            "DOWN  PREV CHANNEL\n"
            "1     LOWER TARGET\n"
            "3     HIGHER TARGET\n"
            "0     LIST\n"
            "=     OPEN SQUELCH\n"
            "EXIT  CLOSE APP");
