/* AUDIO SCOPE (SOUNDSCOPE until 0.2): a live picture of the sound the radio is receiving: a spectrum from 0 to 4 kHz with a waterfall under it.
 * For Open-UV5R-Mini 1.0.28. No wire and no soldering. The app itself never transmits; PTT closes it first.
 *
 * How it hears: the radio chip's audio and the right output of the processor's own sound converter meet just before the
 * volume knob. With that output let go of, the processor can listen at the same place, 24,000 times a second. Found by
 * cvhviz (Bandit firmware); the way used here is OK1CDJ's (sstv_dac.h in his SSTV app), tried there on NRFB radios:
 * only ONE of the output's two switches is turned off, as turning off both cuts off half of the wave on an NRFB.
 * Key beeps may not be heard while the app is open. Everything is put back on EXIT or PTT.
 *
 * Built with, and in part taken from, Open UV-5R Mini: https://github.com/MegaTheLEGEND/Open-UV5R-Mini
 *
 * What it does with it: a low-pass filter keeps every third sample (8,000 a second, in the sampler's interrupt), then
 * 256 of them at a time go through a Fourier transform. That gives 128 levels 31.25 Hz apart, one for each column. */
#include "app/userapp.h"
#include "bsp/ac695n.h"
#include "driver/bk4819.h"
#include "platform/jl_sdk/bt_le.h"
#include "platform/jl_sdk/fmrx.h"

void *malloc(size_t n);
void  free(void *p);

#define APP_VERSION "0.4"
#define APP_SYSTEM  "1.0.28"
#define APP_NEEDS   "WIRE_Start"

#define N       256u                     /* samples a transform */
#define HOP     128u                     /* a new one every 16 ms */
#define RING    512u                     /* 64 ms of sound: how long a tick may take */
#define COLS    128u
#define RANGE   48                       /* dB from the bottom to the top of the graph */
#define G_TOP   24u                      /* the graph: one dB a pixel */
#define AXIS    (G_TOP + RANGE)
#define ROWS    80u                      /* waterfall rows kept */
#define F_TOP   (AXIS + 11u)             /* the waterfall under the graph */
#define F_ROWS  32u
#define B_TOP   24u                      /* and alone, with the axis under it */
#define FRAMES  5u                       /* transforms a waterfall row: 80 ms */
#define CHECK   11000u                   /* samples in one check of the input: nearly half a second */

/* ------------------------------------------------------------------ the input */
#define SAR_CON  REG32(0x001E3100u)      /* the converter, as in driver/wire.c */
#define DAC_MUX  REG32(0x001E19ECu)      /* bits 24-30: the sound output's switches to channel 15, 0x73 all off */
#define DAC_DRV  REG32(0x001E19C4u)      /* the output's drivers */
#define OTHER1   REG32(0x001E0044u)      /* bit 18, 6 and 19 of these, and bit 0 of P33 4: channel 15's other sources */
#define OTHER2   REG32(0x001E1910u)
#define OTHER3   REG32(0x001E1964u)
#define RIGHT    (1u << 25 | 1u << 21)   /* the right output's two switches */
#define WORD15   0x0F4Au                 /* channel 15, 4 us a conversion */
#define REST     414                     /* where the input rests on an NRFB radio, of 1023 */

typedef struct {
	int16_t ring[RING];
	int32_t re[N], im[N];
	uint8_t map[ROWS][COLS / 2u];        /* 4 bits a point */
} Mem_t;

typedef struct { int32_t sum; uint32_t sq; uint16_t n, lo, hi, rest; } Check_t;   /* sum and sq: from rest */

static bool     s_on;
static uint8_t  s_way;                   /* 0: switch 21 off, 1: both */
static uint32_t s_was_drv, s_was_mux, s_was1, s_was2, s_was3;
static uint8_t  s_was_p33;
static const char *s_why;

/* All that the interrupt uses. While an app in the background runs, the system puts that app's variables where the first
 * bytes of this app's are, 256 at most (BG_RAM, app/app.c), and the interrupt comes then too: 0.3 wrote its samples into
 * TONE OUT's pointers, and the radio restarted. So nothing of the interrupt's is in the first 256 bytes: they stay empty. */
static struct {
	uint8_t  not_mine[256];
	Mem_t   *m;
	int16_t  fir[64];
	uint8_t  fir_at, third;
	int16_t  last;
	volatile uint32_t w;                 /* 8 kHz samples written */
	volatile uint32_t turns;             /* times the battery reading had taken the converter away */
	Check_t  chk;                        /* being added up, in the interrupt */
	volatile Check_t done;               /* the last whole one */
	volatile bool chk_new, chk_reset;
} s;

/* 63 taps, flat to 3.5 kHz, 38 dB down at 4.5 kHz and 60 at 5; half of them, the last is the middle */
static const int16_t FIR[32] = {
	7, -7, -25, -22, 16, 57, 48, -28, -106, -90, 42, 179, 156, -60, -285, -257,
	78, 436, 410, -96, -660, -653, 112, 1025, 1085, -125, -1766, -2108, 134, 4543, 8947, 10794
};

static void sar_point(void)
{
	SAR_CON = WORD15;
	SAR_CON |= 0x10u;
	SAR_CON |= 0x40u;
}

/* In the sampler's interrupt, 32 samples each time: (reading - 512) * 16. The system reads the battery with the same converter and
 * then turns it to the wire's pin: such a block isn't the receiver's, and the last good sample stands in for it (1.3 ms). */
static void tap(const int16_t *x, uint32_t n)
{
	bool good = (SAR_CON >> 8 & 15u) == 15u;

	if (!good) {
		sar_point();
		s.turns++;
	}
	if (s.chk_reset) {
		s.chk_reset = false;
		s.chk = (Check_t){ 0, 0, 0, 1023, 0, s.chk.rest ? s.chk.rest : REST };
	}
	for (uint32_t i = 0; i < n; i++) {
		int16_t v = good ? x[i] : s.last;
		int step = v / 16 + 512, d = step - s.chk.rest;

		s.last = v;
		s.fir[s.fir_at] = v;
		s.fir_at = (uint8_t)((s.fir_at + 1u) & 63u);
		if (good) {
			s.chk.sum += d;
			s.chk.sq += (uint32_t)(d * d);
			s.chk.lo = step < s.chk.lo ? (uint16_t)step : s.chk.lo;
			s.chk.hi = step > s.chk.hi ? (uint16_t)step : s.chk.hi;
			s.chk.n++;
		}
		if (++s.third == 3u) {
			unsigned a = s.fir_at + 1u, b = s.fir_at + 63u;   /* the oldest and the newest of the 63 */
			int32_t y = 0;

			s.third = 0;
			for (unsigned k = 0; k < 31u; k++, a++, b--)
				y += FIR[k] * (s.fir[a & 63u] + s.fir[b & 63u]);
			y += FIR[31] * s.fir[a & 63u];
			s.m->ring[s.w % RING] = (int16_t)(y >> 15);
			s.w++;
		}
	}
	if (s.chk.n >= CHECK) {
		s.done = s.chk;
		s.chk = (Check_t){ 0, 0, 0, 1023, 0, (uint16_t)(s.chk.rest + s.chk.sum / s.chk.n) };
		s.chk_new = true;
	}
}

static void let_go(void)
{
	DAC_DRV = (s_was_drv & ~RIGHT) | (s_way ? 0 : 1u << 25);
}

static bool input_start(void)
{
	uint8_t p;

	if (!(DAC_DRV & RIGHT) && gBtLe.step) {   /* opening it under Bluetooth can restart the radio (fmrx.c) */
		s_why = "TURN OFF BLUETOOTH";
		return false;
	}
	if (!FMRX_BeepPrepare() || (DAC_DRV & RIGHT) != RIGHT) {
		s_why = "AUDIO OUTPUT IN USE";
		return false;
	}
	s.last = (int16_t)((REST - 512) * 16);
	for (unsigned i = 0; i < 64u; i++)
		s.fir[i] = s.last;
	s.chk_reset = true;
	if (!WIRE_Start(tap)) {
		s_why = "AUDIO INPUT IN USE";
		return false;
	}
	s_was_drv = DAC_DRV;
	s_was_mux = DAC_MUX;
	s_was1 = OTHER1;
	s_was2 = OTHER2;
	s_was3 = OTHER3;
	s_was_p33 = p = P33_Read(4);
	if (p & 1u) P33_Write(4, (uint8_t)(p & ~1u));
	if (s_was1 & 1u << 18) OTHER1 &= ~(1u << 18);
	if (s_was2 & 1u << 6) OTHER2 &= ~(1u << 6);
	if (s_was3 & 1u << 19) OTHER3 &= ~(1u << 19);
	DAC_MUX = (DAC_MUX & ~(0x7Fu << 24)) | 0x71u << 24;
	let_go();
	s_on = true;                         /* the first block finds the converter on the wire's pin and turns it */
	return true;
}

static void input_stop(void)
{
	if (!s_on)
		return;
	s_on = false;
	WIRE_Stop();
	DAC_DRV |= s_was_drv & RIGHT;
	DAC_MUX = (DAC_MUX & ~(0x7Fu << 24)) | (s_was_mux & 0x7Fu << 24);
	if (s_was1 & 1u << 18) OTHER1 |= 1u << 18;
	if (s_was2 & 1u << 6) OTHER2 |= 1u << 6;
	if (s_was3 & 1u << 19) OTHER3 |= 1u << 19;
	if (s_was_p33 & 1u) P33_Write(4, s_was_p33);
}

/* ------------------------------------------------------------------ the spectrum */
static const int16_t SINE[65] = {        /* a quarter, 16384 = 1 */
	0, 402, 804, 1205, 1606, 2006, 2404, 2801, 3196, 3590, 3981, 4370, 4756, 5139, 5520, 5897, 6270, 6639, 7005, 7366, 7723,
	8076, 8423, 8765, 9102, 9434, 9760, 10080, 10394, 10702, 11003, 11297, 11585, 11866, 12140, 12406, 12665, 12916, 13160,
	13395, 13623, 13842, 14053, 14256, 14449, 14635, 14811, 14978, 15137, 15286, 15426, 15557, 15679, 15791, 15893, 15986,
	16069, 16143, 16207, 16261, 16305, 16340, 16364, 16379, 16384
};
static int32_t sine(unsigned a)          /* 256 a turn */
{
	unsigned k = a & 127u;
	int32_t v = SINE[k > 64u ? 128u - k : k];

	return a & 128u ? -v : v;
}

static uint32_t s_r;                     /* where the next transform starts */
static uint16_t s_lvl[COLS];             /* dB * 16, smoothed for the graph */
static uint16_t s_sum[COLS];             /* dB * 16, added up for a waterfall row */
static uint8_t  s_peak[COLS];            /* dB, falls slowly */
static uint8_t  s_frames, s_fall;
static uint8_t  s_newest;                /* the newest waterfall row */
static uint8_t  s_top;                   /* dB at the top of the graph */
static uint16_t s_hz, s_steady;          /* the strongest pitch, and for how many transforms it has stood still */
static bool     s_tone, s_new_graph, s_new_row;

static unsigned db16(uint32_t p)         /* 10 log10(p) * 16, within 0.3 dB */
{
	unsigned n = 0;

	if (!p)
		return 0;
	while (p >> n > 1u)
		n++;
	return ((n * 16u + ((n >= 4u ? p >> (n - 4u) : p << (4u - n)) & 15u)) * 771u) >> 8;
}

static void transform(void)              /* s.m->ring from s_r on, into dB * 16 in s.m->re */
{
	int32_t *re = s.m->re, *im = s.m->im, mean = 0;

	for (unsigned i = 0; i < N; i++)
		mean += s.m->ring[(s_r + i) % RING];
	mean /= (int32_t)N;
	for (unsigned i = 0; i < N; i++) {
		unsigned j = 0;
		for (unsigned b = 0; b < 8u; b++)
			j |= (i >> b & 1u) << (7u - b);
		re[j] = ((s.m->ring[(s_r + i) % RING] - mean) * ((16384 - sine(i + 64u)) / 2)) >> 11;   /* Hann, times 8 */
		im[j] = 0;
	}
	for (unsigned len = 2; len <= N; len *= 2u)
		for (unsigned k = 0; k < len / 2u; k++) {
			int32_t c = sine(k * (N / len) + 64u), s = -sine(k * (N / len));
			for (unsigned i = k; i < N; i += len) {
				unsigned j = i + len / 2u;
				int32_t x = (re[j] * c - im[j] * s) >> 14, y = (re[j] * s + im[j] * c) >> 14;
				re[j] = (re[i] - x) >> 1;
				im[j] = (im[i] - y) >> 1;
				re[i] = (re[i] + x) >> 1;
				im[i] = (im[i] + y) >> 1;
			}
		}
	for (unsigned i = 0; i < COLS; i++)
		re[i] = (int32_t)db16((uint32_t)(re[i] * re[i] + im[i] * im[i]));
	re[0] = re[1] = 0;                   /* the rest level's */
}

static void strongest(void)              /* a tone stands well over what is around it, and stands still */
{
	uint32_t sum = 0;
	unsigned k = 3;
	int a, b, c, bend, hz;

	for (unsigned i = 3; i < 122u; i++) {
		sum += s_lvl[i];
		if (s_lvl[i] > s_lvl[k])
			k = i;
	}
	a = s_lvl[k - 1u];
	b = s_lvl[k];
	c = s_lvl[k + 1u];
	bend = 2 * b - a - c;
	hz = (int)(k * 125u) + (bend > 0 ? (c - a) * 125 / (2 * bend) : 0);   /* 31.25 Hz a column */
	hz = (hz + 2) / 4;
	s_steady = hz - s_hz < 12 && s_hz - hz < 12 ? (uint16_t)(s_steady < 999u ? s_steady + 1u : s_steady) : 0;
	s_hz = (uint16_t)hz;
	s_tone = s_steady >= 8u && b > (s_top - RANGE + 6) * 16 && b > (int)(sum / 119u) + 16 * 16 && b > s_lvl[k - 3u] + 12 * 16 && b > s_lvl[k + 3u] + 12 * 16;
}

static void map_row(void)
{
	uint8_t *p;

	s_newest = (uint8_t)((s_newest + ROWS - 1u) % ROWS);
	p = s.m->map[s_newest];
	for (unsigned i = 0; i < COLS; i++) {
		int v = ((int)(s_sum[i] / FRAMES) - (s_top - RANGE) * 16) / (RANGE * 16 / 16);
		v = v < 0 ? 0 : v > 15 ? 15 : v;
		p[i / 2u] = (uint8_t)(i & 1u ? (p[i / 2u] & 15u) | v << 4 : v);
		s_sum[i] = 0;
	}
	s_frames = 0;
	s_new_row = true;
}

static bool listen(void)                 /* true: there was a transform's worth of new sound */
{
	uint32_t w = s.w;

	if (w - s_r > RING - 32u)
		s_r = w - N;                     /* a tick took too long: what was overwritten is left out */
	if (w - s_r < N)
		return false;
	transform();
	s_r += HOP;
	s_fall = (uint8_t)((s_fall + 1u) % 4u);
	for (unsigned i = 0; i < COLS; i++) {
		int v = s.m->re[i], d = v - s_lvl[i];
		s_lvl[i] = (uint16_t)(s_lvl[i] + (d > 0 ? (d + 1) / 2 : d / 5));
		s_sum[i] = (uint16_t)(s_sum[i] + v);
		if (s_lvl[i] / 16u >= s_peak[i])
			s_peak[i] = (uint8_t)(s_lvl[i] / 16u);
		else if (!s_fall && s_peak[i])
			s_peak[i]--;
	}
	strongest();
	s_new_graph = true;
	if (++s_frames >= FRAMES)
		map_row();
	return true;
}

/* ------------------------------------------------------------------ the screen */
static bool     s_hold, s_big, s_page, s_redraw, s_was_open;
static uint32_t s_freq, s_text, s_draw;
static uint16_t s_quiet, s_loud;         /* the input's swing with the squelch closed and open, in tenths of a step + 1 */
static uint8_t  s_turn;

static const uint16_t COLOR[16] = {
	RGB565(0, 0, 0), RGB565(0, 0, 40), RGB565(0, 0, 80), RGB565(0, 0, 120), RGB565(0, 20, 170), RGB565(0, 60, 200),
	RGB565(0, 110, 220), RGB565(0, 160, 200), RGB565(0, 200, 150), RGB565(0, 220, 80), RGB565(120, 230, 0),
	RGB565(200, 220, 0), RGB565(255, 190, 0), RGB565(255, 130, 0), RGB565(255, 60, 0), RGB565(255, 255, 255)
};

static bool is_open(void) { return RADIO_State() == RADIO_RX_OPEN; }

static void graph(void)
{
	int8_t h[COLS], p[COLS];
	int low = s_top - RANGE;

	for (unsigned i = 0; i < COLS; i++) {
		int v = s_lvl[i] / 16 - low, t = s_peak[i] - low;
		h[i] = (int8_t)(v < 0 ? 0 : v > RANGE ? RANGE : v);
		p[i] = (int8_t)(t < 1 ? 0 : t > RANGE ? RANGE : t);
	}
	ST7735S_SetWindow(0, G_TOP, COLS, RANGE);
	for (int y = RANGE; y > 0; y--) {
		uint16_t on = COLOR[4 + y * 10 / RANGE], off = y % 12 ? COLOR_BG : RGB565(24, 26, 32);   /* a line every 12 dB */
		for (unsigned i = 0; i < COLS; i++)
			ST7735S_PushPixel(y <= h[i] ? on : y == p[i] ? COLOR_DIM : off);
	}
	ST7735S_End();
}

static void waterfall(void)
{
	unsigned rows = s_big ? ROWS : F_ROWS;

	ST7735S_SetWindow(0, s_big ? B_TOP : F_TOP, COLS, (uint8_t)rows);
	for (unsigned y = 0; y < rows; y++) {
		const uint8_t *r = s.m->map[(s_newest + y) % ROWS];
		for (unsigned x = 0; x < COLS; x += 2u) {
			ST7735S_PushPixel(COLOR[r[x / 2u] & 15u]);
			ST7735S_PushPixel(COLOR[r[x / 2u] >> 4]);
		}
	}
	ST7735S_End();
}

static void axis(void)                   /* 1 kHz is 32 columns */
{
	uint8_t y = s_big ? B_TOP + ROWS : AXIS;

	for (unsigned k = 0; k <= 8u; k++)
		ST7735S_FillRect((uint8_t)(k < 8u ? k * 16u : 127u), y, 1, k & 1u ? 2 : 3, COLOR_DIM);
	UI_PrintString("0", 0, (uint8_t)(y + 3u), COLOR_DIM, COLOR_BG, 1);
	UI_PrintString("1", 30, (uint8_t)(y + 3u), COLOR_DIM, COLOR_BG, 1);
	UI_PrintString("2", 62, (uint8_t)(y + 3u), COLOR_DIM, COLOR_BG, 1);
	UI_PrintString("3", 94, (uint8_t)(y + 3u), COLOR_DIM, COLOR_BG, 1);
	UI_PrintString("4K", 116, (uint8_t)(y + 3u), COLOR_DIM, COLOR_BG, 1);
}

static char    s_line[2][24];
static uint16_t s_line_c[2];
static void line(unsigned which, uint8_t y, const char *t, uint16_t color)   /* only when it changed */
{
	unsigned i = 0;
	bool same = s_line_c[which] == color;

	do {
		same = same && s_line[which][i] == t[i];
		s_line[which][i] = t[i];
	} while (t[i] && ++i < 22u);
	s_line_c[which] = color;
	if (!same)
		UI_PrintPadded(t, 2, y, color, COLOR_BG, 21);
}

static char *mhz(char *o, uint32_t f)
{
	o = Put(PutInt(o, (int)(f / 100000u)), ".");
	for (uint32_t d = 10000u; d >= 10u; d /= 10u)
		o = PutInt(o, (int)(f % 100000u / d % 10u));
	return o;
}

static void texts(void)
{
	char b[40], *o;
	bool open = is_open();

	o = mhz(b, APP_Vfo()->freq);
	Put(o, s_hold ? "  HOLD" : open ? "  OPEN" : "  CLOSED");
	line(0, 13, b, s_hold ? COLOR_WARN : open ? COLOR_RX : COLOR_DIM);
	if (!s_hold && !open)
		line(1, 118, "=  OPEN SQUELCH", COLOR_DIM);
	else if (!s_hold && s_loud && s_loud <= 20u)
		line(1, 118, "NO AUDIO. 0: CHECK", COLOR_WARN);
	else {
		o = Put(b, s_tone ? "TONE " : "PEAK ");
		Put(PutInt(o, s_hz), " HZ");
		line(1, 118, b, s_tone ? COLOR_TEXT : COLOR_DIM);
	}
}

static uint32_t root(uint32_t v)
{
	uint32_t r = 0;

	for (uint32_t b = 1u << 15; b; b >>= 1)
		if ((r + b) * (r + b) <= v)
			r += b;
	return r;
}

static void check(void)                  /* the input's swing, twice a second */
{
	Check_t c;
	int32_t mean;
	uint32_t var;

	if (is_open() != s_was_open) {
		s_was_open = !s_was_open;
		s.chk_reset = true;
		s.chk_new = false;
	}
	if (!s.chk_new)
		return;
	s.chk_new = false;
	c = s.done;
	mean = c.sum / (int32_t)c.n;
	if (mean < -8 || mean > 8)           /* it rests elsewhere than thought: the next one is taken from there */
		return;
	var = c.sq / c.n - (uint32_t)(mean * mean);
	*(s_was_open ? &s_loud : &s_quiet) = (uint16_t)(root(var * 100u) + 1u);
	if (s_page)
		s_redraw = true;
}

static char *tenths(char *o, uint16_t v)
{
	if (!v)
		return Put(o, "-");
	v--;
	return PutInt(Put(PutInt(o, v / 10u), "."), v % 10u);
}

static void page(void)
{
	char b[40], *o;
	Check_t c = s.done;
	bool heard = s_loud > 30u && s_loud > 3u * s_quiet;

	Print(0, !s_loud ? "=  OPEN SQUELCH" : heard ? "RECEIVER AUDIO OK" : "NO AUDIO DETECTED",
	      !s_loud ? COLOR_DIM : heard ? COLOR_RX : COLOR_WARN);
	tenths(Put(b, "LEVEL, OPEN   "), s_loud);
	Print(2, b, COLOR_TEXT);
	tenths(Put(b, "LEVEL, CLOSED "), s_quiet);
	Print(3, b, COLOR_TEXT);
	o = Put(b, "IDLE LEVEL    ");
	if (c.n)
		PutInt(o, c.rest + (int)(c.sum / (int32_t)c.n));
	Print(4, b, COLOR_TEXT);
	o = Put(b, "MIN-MAX       ");
	if (c.n)
		PutInt(Put(PutInt(o, c.lo), "-"), c.hi);
	Print(5, b, c.n && (c.lo < 4u || c.hi > 1019u) ? COLOR_WARN : COLOR_TEXT);
	PutInt(Put(b, "INPUT RESETS  "), (int)(s.turns % 10000u));
	Print(6, b, COLOR_DIM);
	Print(8, s_way ? "5  MODE: BOTH OFF" : "5  MODE: 1 OFF (NRFB)", COLOR_DIM);
	Print(9, "0  BACK", COLOR_DIM);
}

/* ------------------------------------------------------------------ the app */
static void enter(void)
{
	s_top = 66;
	s_freq = APP_Vfo()->freq;
	s_was_open = is_open();
	s.m = (Mem_t *)malloc(sizeof *s.m);
	if (!s.m) {
		s_why = "NOT ENOUGH MEMORY";
		return;
	}
	memset(s.m, 0, sizeof *s.m);
	(void)input_start();
}

static void leave(void)
{
	input_stop();
	if (s.m)
		free(s.m);
	s.m = 0;
}

static AppsResult_t key(KEY_Code_t k)
{
	int d = KEY_Digit(k);

	if (k == KEY_ACT_EXIT) {
		if (!s_page)
			return APPS_EXIT;
		s_page = false;
		s_redraw = true;
	}
	if (!s_on)
		return APPS_STAY;
	if (k == KEY_EQUALS) {
		const MenuFeature_t *m = (const MenuFeature_t *)SYS_Feature(SYS_FEATURE_MENU, MENU_FEATURE_REV);
		if (m)
			m->monitor();
	}
	if (k == KEY_ACT_UP || k == KEY_ACT_DOWN)
		APP_Step(k == KEY_ACT_UP ? 1 : -1);
	if (d == 0) {
		s_page = !s_page;
		s_redraw = true;
	}
	if (s_page) {
		if (d == 5) {
			s_way = !s_way;
			let_go();
			s_loud = s_quiet = 0;
			s.chk_reset = true;
			s_redraw = true;
		}
		return APPS_STAY;
	}
	if (k == KEY_ACT_MENU)
		s_hold = !s_hold;
	if (k == KEY_VM) {
		s_big = !s_big;
		s_redraw = true;
	}
	if (d == 1 && s_top < 84u)           /* a higher top: everything looks lower */
		s_top += 6u;
	if (d == 3 && s_top > RANGE + 6)
		s_top -= 6u;
	if (d == 1 || d == 3)
		s_new_graph = true;
	return APPS_STAY;
}

static uint8_t s_drawn;                  /* what is on the screen: 0 nothing, 1 the picture, 2 the page */

static void frame(void)
{
	if (!s_on) {
		Clear("AUDIO SCOPE", "");
		Print(3, "AUDIO UNAVAILABLE:", COLOR_WARN);
		Print(4, s_why ? s_why : "", COLOR_TEXT);
		Print(9, "EXIT", COLOR_DIM);
		return;
	}
	if (s_page) {
		if (s_drawn != 2u)
			Clear("AUDIO SCOPE", "");
		s_drawn = 2;
		page();
		return;
	}
	s_drawn = 1;
	Clear("AUDIO SCOPE", "");
	memset(s_line, 0, sizeof s_line);
	axis();
	s_new_graph = s_new_row = true;
	s_text = s_draw = gAppsUptimeMs;
}

#ifdef SIM
static void sim(void)                    /* the emulator has no Timer 1 interrupt: as many blocks as the clock says */
{
	static uint32_t done;
	int16_t x[32];

	for (unsigned n = 0; n < 24u && (gAppsUptimeMs - done) * 3u >= 4u; n++) {
		done = gAppsUptimeMs - done > 200u ? gAppsUptimeMs : done;
		for (unsigned i = 0; i < 32u; i++)
			x[i] = (int16_t)(((int)(REG32(0x001E3104u) & 0x3FFu) - 512) * 16);
		tap(x, 32);
		done += 1u + (n % 3u == 2u);
	}
}
#endif

static AppsResult_t tick(bool full)
{
	if (full)
		s_drawn = 0;
	if (full || s_redraw) {
		s_redraw = false;
		frame();
	}
	if (!s_on)
		return APPS_STAY;
#ifdef SIM
	sim();
#endif
	if (DAC_DRV & (s_way ? RIGHT : 1u << 21))
		let_go();                        /* the system opened its sound output anew */
	if (APP_Vfo()->freq != s_freq) {
		s_freq = APP_Vfo()->freq;
		s_loud = 0;
		s.chk_reset = true;
	}
	check();
	if (s_page || s_hold) {
		s_r = s.w - (s.w < N ? s.w : N);
	} else {
		for (unsigned n = 0; n < 3u && listen(); n++)
			;
	}
	if (s_page)
		return APPS_STAY;
	if ((int32_t)(gAppsUptimeMs - s_text) >= 0) {
		s_text = gAppsUptimeMs + 200u;
		texts();
	} else if (s_new_row && s_turn) {    /* one of the two in a tick, so that no tick takes long */
		s_new_row = false;
		s_turn = 0;
		waterfall();
	} else if (s_new_graph && !s_big && (int32_t)(gAppsUptimeMs - s_draw) >= 0) {
		s_new_graph = false;
		s_draw = gAppsUptimeMs + 40u;
		s_turn = 1;
		graph();
	} else
		s_turn = 1;
	return APPS_STAY;
}

USER_APP_RX("AUDIO SCOPE", enter, key, tick, leave,
            "MENU  FREEZE DISPLAY\n"
            "V/M   FULL WATERFALL\n"
            "UP    NEXT CHANNEL\n"
            "DOWN  PREV CHANNEL\n"
            "1/3   GAIN -/+\n"
            "=     OPEN SQUELCH\n"
            "0     INPUT CHECK\n"
            "EXIT  CLOSE APP");
