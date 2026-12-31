/* NOISE FINDER: walk around and find what makes radio noise, for Open-UV5R-Mini 1.0.27 and newer. Receive only: PTT is
 * taken and does nothing while this is open.
 * https://github.com/MegaTheLEGEND/Open-UV5R-Mini
 *
 * ALL BANDS shows how loud the noise is on eight bands at once. HUNT follows one of them: the level, whether it goes up or
 * down as you move, 19 seconds of history, and ticks that go faster and higher the closer you are.
 *
 * A reading is the middle one of nine frequencies spread over the band, so a station on one or two of them doesn't count.
 * YOURS is the frequency the radio was on, and that one alone, for a noise that is only there.
 *
 * ZERO: with the antenna off the radio hears little but itself. Those levels are kept, and after that every level is also shown as
 * dB over them: noise that comes in by the antenna. The dBm are the chip's own reading, not calibrated.
 *
 * Keys: MENU all bands or hunt; UP/DN the band (while listening, another frequency of it); * mark: the level now is what
 * the next ones are compared with, and the peak starts again; = listen, in AM, where a noise's buzz or whine is heard;
 * V/M the ticks on or off; 0 zero; EXIT back, then out. The screen stays lit while this is open. */
#include "app/userapp.h"

#define APP_VERSION "0.2"
#define APP_SYSTEM  "1.0.27"

/* ---- the bands: MHz for the screen, the first of the nine frequencies and the step to the next, 10 Hz units */
#define SPOTS 9
#define BANDS 8
static const struct { char name[6]; uint32_t f, step; } BAND[BANDS] = {
	{ "TUNED", 0, 0 },
	{ "52",     5031000u,   43000u },
	{ "127",   11843000u,  211000u },
	{ "144",   13861000u,  131000u },
	{ "162",   15053000u,  287000u },
	{ "221",   21723000u,   91000u },
	{ "345",   30213000u, 1067000u },
	{ "435",   42073000u,  331000u },
};

/* ---- levels are the chip's raw ones, half dB over -160 dBm; "x16" sixteen times that */
#define RAW(dbm) (((dbm) + 160) * 2)
static uint16_t s_lev[BANDS];            /* x16, smoothed; 0 not read yet */
static uint16_t s_slow;                  /* x16, the hunted band's, slower: hotter or colder */
static uint16_t s_mark, s_peak;          /* x16; 0 none yet */
static uint8_t  s_hist[128];             /* a ring of heights; s_at is the oldest */
static uint8_t  s_at;

#define KEY_ZERO 0x4E5A3031u             /* the record: "NZ01" */
typedef struct { uint32_t yours; uint8_t raw[BANDS]; } Zero_t;
static Zero_t   s_zero;                  /* raw 0: not measured */
static bool     s_unsaved;
static uint32_t s_save_at;

enum { P_ALL, P_HUNT, P_ASK, P_MEASURE, P_DONE };
static uint8_t  s_page, s_back;          /* s_back: where ZERO was opened */
static uint8_t  s_band, s_read, s_n;     /* hunted; being read; how many of its frequencies are */
static uint16_t s_got[SPOTS];
static uint8_t  s_spot;                  /* listening there: the middle one of the last reading */
static uint8_t  s_front;                 /* the front end the last reading used */
static uint16_t s_sum[BANDS];            /* ZERO's readings */
static uint8_t  s_rounds;
static bool     s_picked, s_listen, s_ticks, s_redraw, s_claimed, s_same;
static uint32_t s_next, s_col_at, s_tick_at, s_level_at;
static Vfo_t    s_was;
static uint16_t s_col[THEME_COUNT];
static const StorageFeature_t *s_store;
static const InputFeature_t   *s_input;
static const LightFeature_t   *s_light;
static uint8_t  s_lost;                  /* a key that went down and hasn't come to key() yet: its code + 1 */
static uint32_t s_lost_at, s_slow_at;
#define C(role) s_col[THEME_##role]

/* ---- small things */
static uint16_t mix(uint16_t a, uint16_t b, int k, int n)    /* k of n parts of a, the rest b */
{
	int r = ((a >> 11) * k + (b >> 11) * (n - k)) / n;
	int g = ((a >> 5 & 63) * k + (b >> 5 & 63) * (n - k)) / n;
	int u = ((a & 31) * k + (b & 31) * (n - k)) / n;

	return (uint16_t)(r << 11 | g << 5 | u);
}
/* blue, cyan, green, yellow, red: v of n */
static uint16_t heat(int v, int n)
{
	static const uint16_t H[5] = { RGB565(30, 80, 255), RGB565(0, 200, 230), RGB565(0, 220, 80), RGB565(255, 210, 0), RGB565(255, 40, 40) };
	int k = v * 4 / n;

	return v <= 0 ? H[0] : k >= 4 ? H[4] : mix(H[k + 1], H[k], v * 4 - k * n, n);
}
static int dbm(int x16) { return (x16 + 16) / 32 - 160; }
/* a difference, x16, as whole dB */
static int db(int d) { return (d + (d < 0 ? -16 : 16)) / 32; }
static char *signed_int(char *o, int v)
{
	if (v >= 0)
		*o++ = '+';
	return PutInt(o, v);
}
static void text(int x, int y, const char *s, int w, uint16_t c)
{
	UI_PrintPadded(s, (uint8_t)x, (uint8_t)y, c, C(BG), (uint8_t)w);
}
static uint32_t freq(int b, int i) { return b ? BAND[b].f + BAND[b].step * (uint32_t)i : s_was.freq; }
static int spots(int b) { return b ? SPOTS : 3; }            /* YOURS: three looks at the one frequency */

/* the radio's own noise on a band, raw; 0 not known. YOURS on another frequency than it was: the nearest band's */
static int zero_of(int b)
{
	uint32_t best = 0xFFFFFFFFu;
	int z = s_zero.raw[b];

	if (b || s_zero.yours == s_was.freq)
		return z;
	z = 0;
	for (int i = 1; i < BANDS; i++) {
		uint32_t m = freq(i, SPOTS / 2), d = m > s_was.freq ? m - s_was.freq : s_was.freq - m;

		if (d < best)
			best = d, z = s_zero.raw[i];
	}
	return z;
}
static bool zeroed(void) { return s_zero.raw[1] != 0; }

/* ---- the readings */
static uint8_t front_of(uint32_t f)      /* the same borders as the radio core's front ends */
{
	return f < 10800000u ? 0 : f < 13600000u ? 1 : f < 20000000u ? 2 : f < 30000000u ? 3 : f < 40000000u ? 4 : 5;
}
static void read_from(int b)
{
	s_read = (uint8_t)b;
	s_n = 0;
}
/* a band picked: its history, peak and mark start again */
static void hunt(int b)
{
	s_band = (uint8_t)b;
	s_lev[b] = s_slow = s_mark = s_peak = 0;
	memset(s_hist, 0, sizeof s_hist);
	read_from(b);
}
static void level(int b, unsigned raw)
{
	int x = (int)raw * 16, was = s_lev[b];

	s_lev[b] = (uint16_t)(was ? was + (x - was) / 3 : x);
	if (b != s_band || s_page != P_HUNT)
		return;
	if (!s_slow)
		s_slow = s_lev[b];
	if (!s_mark)
		s_mark = s_lev[b];
	if (s_lev[b] > s_peak)
		s_peak = s_lev[b];
}
static void zero_done(void)
{
	int more = 0;

	for (int b = 0; b < BANDS; b++) {
		int z = s_sum[b] / s_rounds;

		s_zero.raw[b] = (uint8_t)(z < 1 ? 1 : z > 255 ? 255 : z);
		more += s_lev[b] >= (z + 6) * 16;            /* 3 dB more just before, with the antenna */
	}
	s_zero.yours = s_was.freq;
	s_same = !more;
	s_unsaved = true;
	s_save_at = gAppsUptimeMs;
	memset(s_lev, 0, sizeof s_lev);
	s_page = P_DONE;
	s_redraw = true;
	RADIO_Beep(1500, 120);
}
static void band_done(void)
{
	uint8_t at[SPOTS];
	int n = spots(s_read), b = s_read;

	for (int i = 0; i < n; i++) {        /* sorted, keeping which is which */
		int k = i;

		while (k && s_got[at[k - 1]] > s_got[i])
			at[k] = at[k - 1], k--;
		at[k] = (uint8_t)i;
	}
	if (s_page == P_MEASURE)
		s_sum[b] = (uint16_t)(s_sum[b] + s_got[at[n / 2]]);
	else
		level(b, s_got[at[n / 2]]);
	if (b == s_band)
		s_spot = b ? at[n / 2] : 0;
	if (s_page == P_HUNT) {
		read_from(b);
		return;
	}
	b = (b + 1) % BANDS;
	read_from(b);
	if (b)
		return;
	if (s_page == P_MEASURE && ++s_rounds >= 6)
		zero_done();
	else if (s_page == P_ALL && !s_picked) {     /* the first look at all: the loudest is picked */
		int top = 0;

		for (int i = 1; i < BANDS; i++)
			if ((int)s_lev[i] - zero_of(i) * 16 > (int)s_lev[top] - zero_of(top) * 16)
				top = i;
		s_band = (uint8_t)top;
		s_picked = true;
	}
}
static void probe(void)
{
	for (int k = 0; k < 3; k++) {        /* about 11 ms */
		uint32_t f = freq(s_read, s_n);
		uint8_t fe = front_of(f);
		uint16_t r;

		if (fe != s_front) {             /* the other front end needs a moment */
			s_front = fe;
			if (!RADIO_ProbeRssi(f, 10000))
				RADIO_ProbeBegin();
			return;
		}
		r = RADIO_ProbeRssi(f, 3200);
		if (!r) {                        /* the receiver was taken away meanwhile */
			RADIO_ProbeBegin();
			return;
		}
		s_got[s_n++] = r;
		if (s_n >= spots(s_read)) {
			band_done();
			return;
		}
	}
}

/* ---- listening: in AM, on the frequency whose level was the middle one: the noise, rather than a station */
static void listen(bool on)
{
	s_listen = on;
	gVfo.mod = on ? MOD_AM : MOD_FM;     /* ProbeListen goes by it */
	RADIO_ProbeListen(on ? freq(s_band, s_spot) : 0);
	s_front = 0xFF;
	s_n = 0;
	s_level_at = gAppsUptimeMs + 300u;
	s_redraw = true;
}
static void listened(void)
{
	uint16_t r;

	if (gAppsUptimeMs < s_level_at)
		return;
	s_level_at = gAppsUptimeMs + 70u;
	r = RADIO_ProbeLevel();
	if (r)
		level(s_band, r);
	else {
		RADIO_ProbeBegin();
		RADIO_ProbeListen(freq(s_band, s_spot));
	}
}

/* ---- the ticks: from one a second at -125 dBm to 14 at -65; the pitch is by how far it is from the mark */
static void ticks(void)
{
	int d, every, hz;

	if (!s_ticks || s_listen || s_page != P_HUNT || !s_lev[s_band] || gAppsUptimeMs < s_tick_at)
		return;
	d = dbm(s_lev[s_band]) + 125;
	d = d < 0 ? 0 : d > 60 ? 60 : d;
	every = 70 + (60 - d) * (60 - d) * 930 / 3600;
	hz = 1000 + ((int)s_lev[s_band] - s_mark) * 60 / 32;
	RADIO_Beep((uint16_t)(hz < 300 ? 300 : hz > 2800 ? 2800 : hz), 15);
	s_tick_at = gAppsUptimeMs + (uint32_t)every;
}

/* ---- the screens */
#define GY 51
#define GH 42
#define G_LO (-130)                      /* the graph and the bars: 80 dB from here */
static int height(int x16, int full)
{
	int h = ((x16 - RAW(G_LO) * 16) * full + 1280) / (80 * 32);

	return h < 1 ? 1 : h > full ? full : h;
}
static void graph(void)
{
	int z = zero_of(s_band), base = z ? height(z * 16, GH) : 0, mark = s_mark ? height(s_mark, GH) : 0;

	ST7735S_SetWindow(0, GY, 128, GH);
	for (int h = GH; h > 0; h--) {
		uint16_t hot = heat(h, GH), low = mix(C(DIM), C(BG), 6, 16), line = mix(hot, C(BG), 9, 16);

		for (int x = 0; x < 128; x++) {
			int v = s_hist[(s_at + x) & 127];
			uint16_t c = h > v ? C(BG) : h <= base ? low : h == v ? hot : line;

			if (h == mark && x % 4 < 2)
				c = C(TEXT);
			ST7735S_PushPixel(c);
		}
	}
	ST7735S_End();
}
static void band_name(char *o, int b)    /* "162 MHZ", or the frequency: 155.000 */
{
	if (b)
		Put(Put(o, BAND[b].name), " MHZ");
	else
		APPS_FormatMhz(o, s_was.freq);
}
static void draw_hunt(bool full)
{
	int x = s_lev[s_band], z = zero_of(s_band), d = x - (int)s_slow;
	char b[24], *o;

	if (full) {
		band_name(b, s_band);
		Clear(b, s_listen ? "AUDIO" : s_ticks ? "TICKS" : "MUTED");
		text(2, 108, s_listen ? "UP/DN CHANGE FREQ" : "* MARK    = LISTEN", 21, C(DIM));
		text(2, 118, s_listen ? "= STOP" : "MENU ALL  UP/DN BAND", 21, C(DIM));
	}
	if (!x) {
		b[0] = 0;
		UI_PrintString("    ", 4, 15, C(TEXT), C(BG), 3);
		text(82, 15, "", 7, C(DIM));
		text(82, 28, "", 7, C(DIM));
	} else {
		PutInt(b, dbm(x));
		for (o = b; *o; o++)
			;
		while (o < b + 4)
			*o++ = ' ';
		*o = 0;
		UI_PrintString(b, 4, 15, heat(height(x, 80), 80), C(BG), 3);
		text(82, 15, "DBM", 7, C(DIM));
		text(82, 28, d > 40 ? "HIGHER" : d < -40 ? "LOWER" : "STEADY", 7, d > 40 ? C(TX) : d < -40 ? C(INFO) : C(DIM));
	}
	if (s_listen) {
		o = Put(b, "AM ");
		o = APPS_FormatMhz(o, freq(s_band, s_spot));
		Put(o, " MHZ");
	} else if (!z)
		Put(b, "0: SET NOISE BASELINE");
	else if (x)
		Put(signed_int(b, db(x - z * 16)), " DB OVER BASELINE");
	text(2, 41, b, 21, s_listen ? C(WARN) : z ? C(TEXT) : C(DIM));
	graph();
	b[0] = 0;
	if (x) {
		o = PutInt(Put(b, "PEAK "), dbm(s_peak));
		while (o < b + 10)
			*o++ = ' ';
		Put(signed_int(Put(o, "MARK "), db(x - s_mark)), " DB");
	}
	text(2, 97, b, 21, C(TEXT));
}
static void draw_all(bool full)
{
	bool z = zeroed();
	char b[24], *o;

	if (full) {
		Clear("ALL BANDS", z ? "DB" : "DBM");
		text(2, 118, "MENU LOCATE  0 BASE", 21, C(DIM));
	}
	for (int i = 0; i < BANDS; i++) {
		int y = 14 + 11 * i, x = s_lev[i], zero = zero_of(i) * 16, w = x ? height(x, 64) : 0, base = zero ? height(zero, 64) : 0;
		uint16_t bg = i == s_band ? mix(C(ACCENT), C(BG), 6, 16) : C(BG);

		UI_PrintPadded(BAND[i].name, 2, (uint8_t)y, i == s_band ? C(TEXT) : C(DIM), bg, 5);
		ST7735S_SetWindow(35, (uint8_t)y, 64, 7);
		for (int r = 0; r < 7; r++)
			for (int k = 1; k <= 64; k++)
				ST7735S_PushPixel(k > w ? mix(C(FAINT), C(BG), 8, 16) : k <= base ? mix(C(DIM), C(BG), 6, 16) : heat(k, 64));
		ST7735S_End();
		b[0] = 0;
		if (x) {
			if (zero)
				signed_int(b, db(x - zero));
			else
				PutInt(b, dbm(x));
		}
		text(104, y, b, 4, i == s_band ? C(TEXT) : C(DIM));
	}
	b[0] = 0;
	if (s_lev[s_band]) {
		band_name(b, s_band);
		for (o = b; *o; o++)
			;
		Put(PutInt(Put(o, "  "), dbm(s_lev[s_band])), " DBM");
	}
	text(2, 105, b, 21, C(TEXT));
}
static void draw_zero(bool full)
{
	char b[24];

	if (full) {
		Clear("BASELINE", "");
		if (s_page == P_ASK) {
			Print(1, "REMOVE THE ANTENNA.", C(TEXT));
			Print(3, "MEASURES THE RADIO'S", C(DIM));
			Print(4, "OWN NOISE LEVEL AS", C(DIM));
			Print(5, "THE 0 DB REFERENCE.", C(DIM));
			Print(8, "MENU MEASURE", C(TEXT));
			Print(9, "EXIT BACK", C(DIM));
		} else if (s_page == P_DONE) {
			Print(1, "BASELINE SAVED", C(RX));
			Print(2, "RECONNECT ANTENNA.", C(TEXT));
			if (s_same) {
				Print(4, "NOISE DID NOT DROP.", C(WARN));
				Print(5, "CHECK THAT ANTENNA", C(WARN));
				Print(6, "WAS REMOVED.", C(WARN));
			}
			Print(8, "MENU CONTINUE", C(TEXT));
			Print(9, "0    REPEAT", C(DIM));
		} else
			Print(1, "MEASURING", C(TEXT));
	}
	if (s_page == P_MEASURE) {
		Put(PutInt(b, (s_rounds * BANDS + s_read) * 100 / (6 * BANDS)), " %");
		Print(3, b, C(DIM));
	}
}

/* ---- the app */
static void page(int p)
{
	if (s_listen)
		listen(false);
	s_page = (uint8_t)p;
	s_redraw = true;
	if (p == P_HUNT)
		hunt(s_band);
	else if (p == P_ALL || p == P_MEASURE)
		read_from(0);
}
static void enter(void)
{
	static const uint16_t d[THEME_COUNT] = { THEME_DEFAULT_BG, THEME_DEFAULT_BAR, THEME_DEFAULT_TEXT, THEME_DEFAULT_DIM,
		THEME_DEFAULT_FAINT, THEME_DEFAULT_ACCENT, THEME_DEFAULT_INFO, THEME_DEFAULT_RX, THEME_DEFAULT_TX, THEME_DEFAULT_WARN };
	const ThemeFeature_t *t = (const ThemeFeature_t *)SYS_Feature(SYS_FEATURE_THEME, 1);

	for (unsigned i = 0; i < THEME_COUNT; i++)
		s_col[i] = t ? t->get(i) : d[i];
	s_store = (const StorageFeature_t *)SYS_Feature(SYS_FEATURE_STORE, 1);
	s_input = (const InputFeature_t *)SYS_Feature(SYS_FEATURE_INPUT, INPUT_FEATURE_REV);
	s_light = (const LightFeature_t *)SYS_Feature(SYS_FEATURE_LIGHT, 1);
	if (!s_store || s_store->load(KEY_ZERO, &s_zero, sizeof s_zero) != sizeof s_zero)
		memset(&s_zero, 0, sizeof s_zero);
	s_claimed = s_input && s_input->claim(INPUT_PTT);
	s_ticks = true;
	s_front = 0xFF;
	APP_OwnSide();
	s_was = gVfo;
	APP_HoldSaves(true);
	gVfo.rx_only = true;
	gVfo.tx_freq = 0;
	gVfo.rx_tone = gVfo.tx_tone = 0;
	gVfo.wfm = false;
	gVfo.mod = MOD_FM;                   /* AM FIX would lock the gain, and with it the level */
	gVfo.narrow = true;                  /* the same filter as in AM: the same levels while listening */
	RADIO_Apply();
	RADIO_ProbeBegin();
	page(P_ALL);
}
static void leave(void)
{
	uint8_t volume = gVfo.volume;

	if (s_unsaved && s_store)
		s_store->save(KEY_ZERO, &s_zero, sizeof s_zero);
	RADIO_ProbeListen(0);
	gVfo = s_was;
	gVfo.volume = volume;
	RADIO_ProbeEnd();                    /* applies it */
	APP_HoldSaves(false);
	if (s_claimed)
		s_input->release(INPUT_PTT);
}
/* The backlight's time runs on although the screen is kept lit here, and after it the radio takes the first key only as the
 * one that lights the screen. So a key that went down and up without coming to key() is given to it from here. */
static void edges(void)
{
	InputEdge_t e[4];
	uint8_t n;

	while (s_input && (n = s_input->edges(e, 4)) != 0)
		for (unsigned i = 0; i < n; i++) {
			if (e[i].contact >= INPUT_PTT_A || e[i].contact == KEY_LAMP || e[i].contact == KEY_HASH)
				continue;
			if (e[i].down)
				s_lost = (uint8_t)(e[i].contact + 1u), s_lost_at = 0;
			else if (s_lost == e[i].contact + 1u)
				s_lost_at = gAppsUptimeMs + 60u;
		}
}
static AppsResult_t key(KEY_Code_t k)
{
	int dir = k == KEY_ACT_UP ? 1 : k == KEY_ACT_DOWN ? -1 : 0;

	edges();
	s_lost = 0;
	if (s_page >= P_ASK) {
		if (k == KEY_ACT_EXIT || (k == KEY_ACT_MENU && s_page == P_DONE))
			page(s_back);
		else if ((k == KEY_ACT_MENU && s_page == P_ASK) || (k == KEY_0 && s_page == P_DONE)) {
			memset(s_sum, 0, sizeof s_sum);
			s_rounds = 0;
			page(P_MEASURE);
		}
		return APPS_STAY;
	}
	if (k == KEY_0) {
		s_back = s_page;
		page(P_ASK);
	} else if (s_page == P_ALL) {
		if (k == KEY_ACT_EXIT)
			return APPS_EXIT;
		if (k == KEY_ACT_MENU)
			page(P_HUNT);
		else if (dir) {                  /* UP is up the list */
			s_band = (uint8_t)((s_band - dir + BANDS) % BANDS);
			s_picked = true;
			s_next = 0;
		}
	} else if (k == KEY_ACT_EXIT && s_listen)
		listen(false);
	else if (k == KEY_ACT_EXIT || k == KEY_ACT_MENU)
		page(P_ALL);
	else if (k == KEY_EQUALS) {
		if (s_listen || s_lev[s_band])
			listen(!s_listen);
	} else if (k == KEY_STAR)
		s_mark = s_peak = s_slow = s_lev[s_band];
	else if (k == KEY_VM) {
		s_ticks = !s_ticks;
		s_redraw = true;
	} else if (dir && s_listen) {
		if (s_band)
			s_spot = (uint8_t)((s_spot + dir + SPOTS) % SPOTS);
		listen(true);
	} else if (dir) {
		hunt((s_band + dir + BANDS) % BANDS);
		s_redraw = true;
	}
	return APPS_STAY;
}
static AppsResult_t tick(bool full)
{
	uint32_t now = gAppsUptimeMs;

	edges();
	if (full)
		s_lost = 0;                      /* back from the help page: that was where the keys went */
	if (s_lost && s_lost_at && now >= s_lost_at && key((KEY_Code_t)(s_lost - 1u)) == APPS_EXIT)
		return APPS_EXIT;
	if (s_light)
		s_light->backlight(true);
	if (s_listen)
		listened();
	else if (s_page != P_ASK && s_page != P_DONE)
		probe();
	ticks();
	if (s_unsaved && s_store && now >= s_save_at) {  /* one save in 5 s is taken */
		s_unsaved = s_store->save(KEY_ZERO, &s_zero, sizeof s_zero) != sizeof s_zero;
		s_save_at = now + 5500u;
	}
	if (s_slow && now >= s_slow_at) {    /* some 1.5 s behind */
		s_slow_at = now + 100u;
		s_slow = (uint16_t)(s_slow + ((int)s_lev[s_band] - s_slow) / 16);
	}
	if (s_page == P_HUNT && now >= s_col_at) {
		s_col_at = now + 150u;
		s_hist[s_at] = (uint8_t)(s_lev[s_band] ? height(s_lev[s_band], GH) : 0);
		s_at = (s_at + 1) & 127;
	}
	full = full || s_redraw;
	if (full || now >= s_next) {
		s_redraw = false;
		s_next = now + 150u;
		if (s_page == P_HUNT)
			draw_hunt(full);
		else if (s_page == P_ALL)
			draw_all(full);
		else
			draw_zero(full);
	}
	return APPS_STAY;
}

USER_APP_RX("NOISE FINDER", enter, key, tick, leave,
            "MENU  ALL / LOCATE\nUP/DN  BAND\n*  MARK LEVEL\n=  LISTEN IN AM\nV/M  TICKS ON/OFF\n0  SET BASELINE\nEXIT  CLOSE APP\nDIRECTION: HOLD RADIO\nAT CHEST AND TURN.\nAT LOWEST READING THE\nSOURCE IS BEHIND YOU.");
