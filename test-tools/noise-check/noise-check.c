/* NOISE CHECK: what the chip's noise meter (REG_65) reads with nobody transmitting, on VHF and UHF, wide and narrow, and
 * whether the noise squelch's limits fit those readings. For Open-UV5R-Mini 1.0.27 and newer.
 * Receive only: PTT is taken and does nothing while this is open. Everything is put back on EXIT.
 *
 * It runs by itself, one to two minutes: 12 frequencies on each band, each one wide and then narrow, set up by the radio's own
 * tuning so that the filter and the squelch limits are the real ones. The speaker is off meanwhile. A frequency with a
 * signal on it is left out: its noise is well under the middle one's of the same kind.
 *
 * LO AV HI: lowest, average and highest noise of the free frequencies, smoothed as the squelch smooths it. DBM: the level.
 * HOLD: up to this noise squelch 1 stays open (nsq_line in the firmware's radio.c). LO has to stay over it.
 *   OK     it does
 *   NEAR   it dips under it at times: squelch 1 may hang on a little longer than it should
 *   HISS   a frequency stays under it, or the chip itself takes the noise for a signal
 *   OFF    the readings are so near the chip's own limit that the new squelch leaves it all to the chip
 *
 * UP/DN: the frequencies one by one, and the run before (one with the antenna on, one with it off, say). MENU: again. */
#include "app/userapp.h"
#include "driver/bk4819.h"

#define APP_VERSION "0.2"
#define APP_SYSTEM  "1.0.27"

#define SPOTS   12
#define SETTLE  300u                     /* ms after tuning, and then */
#define WARM    16u                      /* readings before they count */
#define READS   90u                      /* readings that count, 10 ms apart */
#define BUSY    (3 * 8)                  /* noise this far under the middle one: a signal */
#define FEWEST  4                        /* free frequencies for a verdict */

static const uint32_t SPOT[2][SPOTS] = {
	{ 13843750u, 14171250u, 14346250u, 14843750u, 14966250u, 15233750u, 15453750u, 15788750u, 16133750u, 16466250u, 16833750u, 17221250u },
	{ 40343750u, 40971250u, 41328750u, 42143750u, 42866250u, 43333750u, 43821250u, 44728750u, 45143750u, 45633750u, 46421250u, 46866250u },
};
static const char NAME[4][8] = { "VHF WID", "VHF NAR", "UHF WID", "UHF NAR" };

typedef struct { uint16_t lo, avg, hi, level; uint8_t chip, opens; } Spot_t;   /* noise in 8ths; level raw; avg 0: not read */
enum { V_NONE, V_OK, V_NEAR, V_HISS, V_OFF, V_FEW };
typedef struct { uint16_t lo, avg, hi, level, hold; uint8_t free, verdict; } Case_t;

static Spot_t   s_spot[4][SPOTS];        /* the case: band * 2 + narrow */
static Case_t   s_case[2][4];            /* this run and the one before */
static uint8_t  s_run, s_at;             /* s_at: spot * 2 + narrow, both bands; 2 * 2 * SPOTS when done */
static uint8_t  s_page;
static uint16_t s_slow, s_n, s_open;
static uint32_t s_sum, s_level, s_next, s_draw;
static bool     s_redraw, s_claimed;
static Vfo_t    s_was;
static const InputFeature_t *s_input;
static const LightFeature_t *s_light;

#define ALL (4 * SPOTS)
enum { P_RESULT, P_VHF, P_UHF, P_BEFORE, PAGES };

/* ---- measuring */
static void tune(void)
{
	int band = s_at / (2 * SPOTS), i = s_at % (2 * SPOTS);

	gVfo.freq = SPOT[band][i / 2];
	gVfo.narrow = i & 1;
	RADIO_Apply();
	RADIO_ProbeBegin();                  /* the audio off and the firmware's squelch idle */
	s_n = s_slow = s_open = 0;
	s_sum = s_level = 0;
	s_next = gAppsUptimeMs + SETTLE;
}
static void start(void)
{
	memcpy(s_case[1], s_case[0], sizeof s_case[0]);
	memset(s_case[0], 0, sizeof s_case[0]);
	memset(s_spot, 0, sizeof s_spot);
	s_run++;
	s_at = 0;
	s_page = P_RESULT;
	s_redraw = true;
	tune();
}
/* one kind: the middle average, what is far under it left out, the rest put together, and the squelch's line */
static void judge(int c)
{
	Case_t *r = &s_case[0][c];
	uint16_t v[SPOTS], mid;
	uint32_t avg = 0, level = 0;
	int n = 0, chip = 0, under = 0, hiss = 0;

	for (int i = 0; i < SPOTS; i++) {
		int k = i;
		uint16_t a = s_spot[c][i].avg;

		while (k && v[k - 1] > a)
			v[k] = v[k - 1], k--;
		v[k] = a;
	}
	mid = v[SPOTS / 2];
	*r = (Case_t){ .lo = 0xFFFFu };
	for (int i = 0; i < SPOTS; i++) {
		Spot_t *s = &s_spot[c][i];

		if (s->avg + BUSY < mid) {
			s->avg |= 0x8000u;           /* left out */
			continue;
		}
		n++;
		avg += s->avg;
		level += s->level;
		chip = s->chip;
		if (s->lo < r->lo) r->lo = s->lo;
		if (s->hi > r->hi) r->hi = s->hi;
	}
	r->free = (uint8_t)n;
	r->avg = (uint16_t)(avg / (unsigned)n);
	r->level = (uint16_t)((level + (unsigned)n / 2u) / (unsigned)n);
	/* as nsq_line(13): 13/16 of the way from the chip's limit to the noise, at least 4 under the noise */
	r->hold = (uint16_t)(chip * 8);
	if (r->avg > chip * 8)
		r->hold = (uint16_t)(r->hold + (r->avg - chip * 8) * 13 / 16);
	if (r->hold + 32 > r->avg)
		r->hold = (uint16_t)(r->avg > 32 ? r->avg - 32 : 0);
	for (int i = 0; i < SPOTS; i++) {
		const Spot_t *s = &s_spot[c][i];

		if (s->avg & 0x8000u)
			continue;
		under += s->lo < r->hold;
		hiss += s->avg <= r->hold || s->opens;
	}
	r->verdict = n < FEWEST ? V_FEW : hiss ? V_HISS : r->avg < (chip + 8) * 8 ? V_OFF : under ? V_NEAR : V_OK;
}
static void measure(void)
{
	Spot_t *s = &s_spot[s_at / (2 * SPOTS) * 2 + (s_at & 1)][s_at % (2 * SPOTS) / 2];
	uint16_t n;

	if (s_at >= ALL || (int32_t)(gAppsUptimeMs - s_next) < 0)
		return;
	s_next = gAppsUptimeMs + 10u;
	n = (uint16_t)((BK4819_ReadRegister(0x65) & 0x7Fu) * 8u);
	s_slow = s_n ? (uint16_t)((s_slow * 7u + n + 4u) / 8u) : n;
	if (++s_n <= WARM)
		return;
	if (s_n == WARM + 1u)
		s->lo = s->hi = s_slow;
	if (s_slow < s->lo) s->lo = s_slow;
	if (s_slow > s->hi) s->hi = s_slow;
	s_sum += n;
	s_level += BK4819_ReadRegister(0x67) & 0x1FFu;
	s_open = (uint16_t)(s_open + (BK4819_ReadRegister(0x0C) >> 1 & 1u));
	if (s_n < WARM + READS)
		return;
	s->avg = (uint16_t)(s_sum / READS);
	s->level = (uint16_t)((s_level + READS / 2u) / READS);
	s->chip = (uint8_t)(BK4819_ReadRegister(0x4F) & 0x7Fu);
	s->opens = s_open >= READS / 10u;
	if (++s_at < ALL) {
		tune();
		return;
	}
	for (int c = 0; c < 4; c++)
		judge(c);
	s_redraw = true;
	RADIO_Beep(1500, 120);
}

/* ---- the screen: 12 lines of 9 pixels */
static void at(int row, const char *t, uint16_t color)
{
	UI_PrintPadded(t, 1, (uint8_t)(17 + 9 * row), color, COLOR_BG, 21);
}
static char *col(char *o, char *from, int end, int v)    /* a number that ends at a column */
{
	char t[12];
	int len = (int)(PutInt(t, v) - t);

	while (o - from < end - len)
		*o++ = ' ';
	return Put(o, t);
}
static int whole(unsigned eighths) { return (int)(eighths + 4u) / 8; }
static int dbm(unsigned raw) { return (int)(raw + 1u) / 2 - 160; }

static void draw_result(int before)
{
	static const char *const WORD[6] = { "", "OK", "NEAR", "FAIL", "OFF", "BUSY" };
	const Case_t *r = s_case[before];
	int worst = V_NONE;
	char b[32], *o;

	o = PutInt(Put(b, "NOISE RUN "), s_run - before);
	Clear(b, "");
	at(0, "        LO AV HI  DBM", COLOR_DIM);
	at(5, "        HOLD FREE", COLOR_DIM);
	for (int c = 0; c < 4; c++) {
		uint16_t color = r[c].verdict == V_OK ? COLOR_RX : r[c].verdict == V_NEAR || r[c].verdict == V_FEW ? COLOR_WARN : COLOR_TX;

		o = Put(b, NAME[c]);
		o = col(o, b, 10, whole(r[c].lo));
		o = col(o, b, 13, whole(r[c].avg));
		o = col(o, b, 16, whole(r[c].hi));
		col(o, b, 21, dbm(r[c].level));
		at(1 + c, b, COLOR_TEXT);
		o = Put(b, NAME[c]);
		o = col(o, b, 10, whole(r[c].hold));
		o = col(o, b, 13, r[c].free);
		o = PutInt(Put(o, "/"), SPOTS);
		while (o < b + 17)
			*o++ = ' ';
		Put(o, WORD[r[c].verdict]);
		at(6 + c, b, color);
		if (r[c].verdict == V_HISS || r[c].verdict == V_OFF)
			worst = V_HISS;
		else if (r[c].verdict != V_OK && worst != V_HISS)
			worst = r[c].verdict == V_FEW || worst == V_FEW ? V_FEW : V_NEAR;
	}
	at(10, worst == V_NONE ? "LIMITS OK" : worst == V_NEAR ? "LOW MARGIN" : worst == V_FEW ? "TOO FEW CLEAR FREQS" : "LIMITS NOT SUITABLE",
	   worst == V_NONE ? COLOR_RX : worst == V_HISS ? COLOR_TX : COLOR_WARN);
	at(11, "MENU RERUN  UP/DN PG", COLOR_DIM);
}
/* a band's frequencies: average noise and level, wide and then narrow; - after a noise that was left out, ! the chip opened */
static void draw_spots(int band)
{
	char b[32], *o;

	Clear(band ? "UHF FREQS" : "VHF FREQS", "");
	UI_PrintPadded("      WIDE    NARROW", 1, 16, COLOR_DIM, COLOR_BG, 21);
	for (int i = 0; i < SPOTS; i++) {
		uint32_t f = SPOT[band][i];
		bool out = false;

		o = PutInt(b, (int)(f / 100000u));
		*o++ = '.';
		*o++ = (char)('0' + f / 10000u % 10u);
		*o = 0;
		for (int n = 0; n < 2; n++) {
			const Spot_t *s = &s_spot[band * 2 + n][i];

			o = col(o, b, 8 + 8 * n, whole(s->avg & 0x7FFFu));
			o = Put(o, s->avg & 0x8000u ? "-" : s->opens ? "!" : "");
			o = col(o, b, 13 + 8 * n, dbm(s->level));
			out = out || (s->avg & 0x8000u);
		}
		UI_PrintPadded(b, 1, (uint8_t)(25 + 8 * i + i / 2), out ? COLOR_DIM : COLOR_TEXT, COLOR_BG, 21);
	}
}
static void draw_running(bool full)
{
	char b[32], *o;
	int band = s_at / (2 * SPOTS), i = s_at % (2 * SPOTS);

	if (full) {
		o = PutInt(Put(b, "NOISE RUN "), s_run);
		Clear(b, "");
		at(6, "TAKES 1-2 MINUTES.", COLOR_DIM);
		at(7, "BEEPS WHEN COMPLETE.", COLOR_DIM);
		at(9, "DO NOT CHANGE THE", COLOR_DIM);
		at(10, "ANTENNA MEANWHILE.", COLOR_DIM);
	}
	Put(PutInt(b, s_at * 100 / ALL), " %");
	PrintBig(26, b, COLOR_ACCENT);
	o = Put(b, NAME[band * 2 + (i & 1)]);
	*o++ = ' ';
	APPS_FormatMhz(o, SPOT[band][i / 2]);
	at(4, b, COLOR_TEXT);
}

/* ---- the app */
static void enter(void)
{
	s_input = (const InputFeature_t *)SYS_Feature(SYS_FEATURE_INPUT, INPUT_FEATURE_REV);
	s_light = (const LightFeature_t *)SYS_Feature(SYS_FEATURE_LIGHT, 1);
	s_claimed = s_input && s_input->claim(INPUT_PTT);
	APP_OwnSide();
	s_was = gVfo;
	APP_HoldSaves(true);
	gVfo.rx_only = true;
	gVfo.tx_freq = 0;
	gVfo.rx_tone = gVfo.tx_tone = 0;
	gVfo.wfm = false;
	gVfo.mod = MOD_FM;
	gVfo.squelch = 1;                    /* the chip's own squelch as at level 1 */
	start();
}
static void leave(void)
{
	uint8_t volume = gVfo.volume;

	gVfo = s_was;
	gVfo.volume = volume;
	RADIO_ProbeEnd();                    /* applies it */
	APP_HoldSaves(false);
	if (s_claimed)
		s_input->release(INPUT_PTT);
}
static AppsResult_t key(KEY_Code_t k)
{
	int pages = s_run > 1 ? PAGES : P_BEFORE;

	if (k == KEY_ACT_EXIT)
		return APPS_EXIT;
	if (s_at < ALL)
		return APPS_STAY;
	if (k == KEY_ACT_MENU)
		start();
	else if (k == KEY_ACT_UP || k == KEY_ACT_DOWN) {
		s_page = (uint8_t)((s_page + (k == KEY_ACT_DOWN ? 1 : pages - 1)) % pages);
		s_redraw = true;
	}
	return APPS_STAY;
}
static AppsResult_t tick(bool full)
{
	if (s_light)
		s_light->backlight(true);
	measure();
	full = full || s_redraw;
	if (s_at < ALL) {
		if (full || (int32_t)(gAppsUptimeMs - s_draw) >= 0) {
			s_draw = gAppsUptimeMs + 500u;
			draw_running(full);
		}
	} else if (full) {
		if (s_page == P_RESULT || s_page == P_BEFORE)
			draw_result(s_page == P_BEFORE);
		else
			draw_spots(s_page - P_VHF);
	}
	s_redraw = false;
	return APPS_STAY;
}

USER_APP_RX("NOISE CHECK", enter, key, tick, leave,
            "STARTS AUTOMATICALLY.\n"
            "MENU   RUN AGAIN\n"
            "UP/DN  CHANGE PAGE\n"
            "EXIT   CLOSE APP\n"
            "HOLD: MAX NOISE THAT\n"
            "KEEPS SQUELCH 1 OPEN.\n"
            "LO MUST EXCEED HOLD.");
