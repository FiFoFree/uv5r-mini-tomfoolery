/* HISS CUT: turns the hiss down between the words, by the sound's spectrum. A test, for Open-UV5R-Mini 1.0.28.
 * No wire, no flashing. The app itself never transmits; PTT closes it first. Everything is put back on EXIT or PTT.
 *
 * The processor can hear the receiver (as SOUNDSCOPE does) but it can't play a cleaned copy while it listens, and the receiver's own
 * sound always goes to the speaker as well. So the processor only listens and decides; what it turns is the radio chip's own gain.
 *   - 62 times a second a spectrum of the last 32 ms is taken in 16 bands from 250 to 3250 Hz.
 *   - In each band the lowest level of the last seconds is the hiss there. Speech stands out of it in some bands, even when the
 *     loudness as a whole hardly moves. A tone stands out in one.
 *   - A band that stands out alone for 12 s without a break is a whine, and counts as hiss (0.2; in 0.1 it stopped the cutting).
 *   - Nothing stands out: the gain (register 48, bits 4 to 9) goes down by CUT dB, softly. Something does: it is back at once.
 * Hiss that lies under a word stays. TREBLE - bends the chip's 3 kHz stage (register 75) down all the time, for scratchy stations.
 * EXPANDER is the chip's own (register 31, bit 3), without the spectrum, to compare with.
 *
 * Key 0 measures what those settings really do on this radio: the hiss of an empty channel is a steady sound with every pitch
 * in it, so each setting's change shows in four bands. Nobody has measured registers 54, 55 and 75 on this chip (FD6818B).
 *
 * The input, the filter and the transform are SOUNDSCOPE's; the way to listen is OK1CDJ's (sstv_dac.h) and cvhviz's.
 * Built with, and in part taken from, Open UV-5R Mini: https://github.com/MegaTheLEGEND/Open-UV5R-Mini */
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

#define N      256u                      /* samples a transform, 31.25 Hz a bin */
#define HOP    128u                      /* a new one every 16 ms */
#define RING   512u
#define BANDS  16u
#define FIRST  8u                        /* bin: 250 Hz */
#define WIDE   6u                        /* bins a band */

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

typedef struct { int16_t ring[RING]; int32_t re[N], im[N]; } Mem_t;

static bool     s_on;
static uint32_t s_was_drv, s_was_mux, s_was1, s_was2, s_was3;
static uint8_t  s_was_p33;
static const char *s_why;

/* All that the interrupt uses. While an app in the background runs, the system puts that app's variables where the first
 * bytes of this app's are, 256 at most (BG_RAM, app/app.c), and the interrupt comes then too and would write into them.
 * So nothing of the interrupt's is in the first 256 bytes: they stay empty. */
static struct {
	uint8_t  not_mine[256];
	Mem_t   *m;
	int16_t  fir[64];
	uint8_t  fir_at, third;
	int16_t  last;
	volatile uint32_t w;                 /* 8 kHz samples written */
} irq;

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

/* In the sampler's interrupt, 32 samples each time: (reading - 512) * 16. The battery reading turns the converter away about once a
 * second: such a block isn't the receiver's, and the last good sample stands in for it (1.3 ms). */
static void tap(const int16_t *x, uint32_t n)
{
	bool good = (SAR_CON >> 8 & 15u) == 15u;

	if (!good)
		sar_point();
	for (uint32_t i = 0; i < n; i++) {
		int16_t v = good ? x[i] : irq.last;

		irq.last = v;
		irq.fir[irq.fir_at] = v;
		irq.fir_at = (uint8_t)((irq.fir_at + 1u) & 63u);
		if (++irq.third == 3u) {
			unsigned a = irq.fir_at + 1u, b = irq.fir_at + 63u;   /* the oldest and the newest of the 63 */
			int32_t y = 0;

			irq.third = 0;
			for (unsigned k = 0; k < 31u; k++, a++, b--)
				y += FIR[k] * (irq.fir[a & 63u] + irq.fir[b & 63u]);
			y += FIR[31] * irq.fir[a & 63u];
			irq.m->ring[irq.w % RING] = (int16_t)(y >> 15);
			irq.w++;
		}
	}
}

static void let_go(void)                 /* one switch only: both cut half of the wave off on an NRFB radio */
{
	DAC_DRV = (s_was_drv & ~RIGHT) | 1u << 25;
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
	irq.last = (int16_t)((REST - 512) * 16);
	for (unsigned i = 0; i < 64u; i++)
		irq.fir[i] = irq.last;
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

static unsigned db16(uint32_t p)         /* 10 log10(p) * 16, within 0.3 dB */
{
	unsigned n = 0;

	if (!p)
		return 0;
	while (p >> n > 1u)
		n++;
	return ((n * 16u + ((n >= 4u ? p >> (n - 4u) : p << (4u - n)) & 15u)) * 771u) >> 8;
}

static uint32_t s_r;                     /* where the next transform starts */
static uint16_t s_band[BANDS];           /* dB * 16, as it would be without the cut */

static void transform(void)              /* irq.m->ring from s_r on, into the bands */
{
	int32_t *re = irq.m->re, *im = irq.m->im, mean = 0;

	for (unsigned i = 0; i < N; i++)
		mean += irq.m->ring[(s_r + i) % RING];
	mean /= (int32_t)N;
	for (unsigned i = 0; i < N; i++) {
		unsigned j = 0;
		for (unsigned b = 0; b < 8u; b++)
			j |= (i >> b & 1u) << (7u - b);
		re[j] = ((irq.m->ring[(s_r + i) % RING] - mean) * ((16384 - sine(i + 64u)) / 2)) >> 11;   /* Hann, times 8 */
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
	for (unsigned b = 0; b < BANDS; b++) {
		uint32_t p = 0;
		for (unsigned i = FIRST + b * WIDE; i < FIRST + (b + 1u) * WIDE; i++)
			p += (uint32_t)(re[i] * re[i] + im[i] * im[i]);
		s_band[b] = (uint16_t)db16(p);
	}
}

/* ------------------------------------------------------------------ the chip's settings */
#define GAIN    0x48u
#define PLACE   0x03F0u
#define TREBLE  0x75u
#define BASS1   0x54u
#define BASS2   0x55u
#define GATE    0x28u
#define ENABLE  0x31u
#define EXPAND  0x0008u
#define SOFT    0x18E8u                  /* by the BK4819's law: 1 kHz -0.6 dB, 2 kHz -2.8, 3 kHz -6.3 */
#define PLACE16 7u                       /* a place of the gain in dB * 16: 0.43 dB */

enum { GAPS, GAPS_SOFT, EXPANDER, MODES };
static const uint8_t REGS[5] = { TREBLE, BASS1, BASS2, GATE, ENABLE };
static uint16_t s_own[5], s_is[5];       /* the firmware's values, and what is there now */
static uint16_t s_base, s_wrote;         /* the gain: the firmware's value, what the app wrote over it (0 nothing) */
static uint8_t  s_cut;                   /* places off the gain now */
static uint8_t  s_mode, s_depth = 28;    /* places */
static bool     s_active = true;
static struct { uint32_t at; uint8_t cut; } s_log[8];   /* when the gain changed, in samples */
static uint8_t  s_log_at;

static void set(unsigned i, uint16_t v)
{
	if (s_is[i] != v)
		BK4819_WriteRegister(REGS[i], v);
	s_is[i] = v;
}

static void settings(void)
{
	bool on = s_active;

	set(0, on && s_mode == GAPS_SOFT ? SOFT : s_own[0]);
	set(1, s_own[1]);
	set(2, s_own[2]);
	set(3, s_own[3]);
	set(4, on && s_mode == EXPANDER ? (uint16_t)(s_own[4] | EXPAND) : s_own[4]);
}

static void put(void)                    /* the firmware writes the gain anew when it retunes, so this runs in every tick */
{
	uint16_t g = BK4819_ReadRegister(GAIN), w;
	int p;

	if (!s_wrote || g != s_wrote)
		s_base = g;
	p = (int)((s_base & PLACE) >> 4) - s_cut;
	w = (uint16_t)((s_base & ~PLACE) | (p < 1 ? 1 : p) << 4);
	if (w != g)
		BK4819_WriteRegister(GAIN, w);
	s_wrote = w;
}

static void cut_to(unsigned c)
{
	unsigned most = (s_base & PLACE) >> 4;

	if (most && c > most - 1u)
		c = most - 1u;
	if (c == s_cut)
		return;
	s_cut = (uint8_t)c;
	put();
	s_log_at = (uint8_t)((s_log_at + 1u) % 8u);
	s_log[s_log_at].at = irq.w;
	s_log[s_log_at].cut = s_cut;
}

/* ------------------------------------------------------------------ hiss or not */
#define TURN    56u                      /* transforms the lowest is looked for in, twice: 0.9 to 1.8 s */
#define BIAS    40                       /* 2.5 dB: how far the lowest of hiss lies under its middle */
#define STANDS  32                       /* 2 dB over the hiss on average over the bands, or */
#define WHINE   750u                     /* a band that has stood out alone for so many transforms, 12 s: longer than any page */
#define LONE    160u                     /* four lone bursts lately */
#define ALONE   136                      /* 8.5 dB in one band: a word begins, or a tone */
#define STAYS   20                       /* with the gain up, this much keeps it up */
#define FAINT   (22 * 16)                /* a band this low is the converter's noise, not the receiver's */
#define WAIT    5u                       /* transforms it stays up after the last sound: 80 ms (0.1: 160, longer than most pauses) */
#define CLOSE   7u                       /* places a transform on the way down: 12 dB in 64 ms */

static uint16_t s_soft[BANDS];           /* dB * 16, smoothed: for the lowest, and the picture */
static uint16_t s_quick[BANDS];          /* less so: speech has to be seen to stop */
static uint16_t s_alone[BANDS];          /* transforms its lowest has stood over the bands beside it */
static uint16_t s_low[2][BANDS];         /* the lowest of the last turn and of this one */
static uint16_t s_hiss[BANDS];
static uint8_t  s_turn_n, s_up, s_heard;
static uint8_t  s_hits, s_lone;          /* transforms in a row with sound; lone ones lately, 40 each */
static int16_t  s_over;                  /* how far the sound stands over the hiss, dB * 16 */
static bool     s_new;
static uint8_t  s_top;                   /* the band that stands out most */
static uint16_t s_share;                 /* how much of the last 8 s or so the gain was down, 65535 = all */

static void forget(void)                 /* another station */
{
	memset(s_low, 0xFF, sizeof s_low);
	memset(s_hiss, 0, sizeof s_hiss);
	memset(s_alone, 0, sizeof s_alone);
	s_share = 0;
	s_turn_n = s_heard = s_hits = s_lone = 0;
	s_up = WAIT;
	cut_to(0);
}

static void judge(void)
{
	unsigned cut = s_cut;
	uint16_t raw[BANDS];
	bool steady = true, one = false;
	int sum = 0, best = -32768;

	for (unsigned k = 0; k < 8u; k++) {  /* the cut when this piece of sound began; steady: it didn't change since */
		unsigned i = (s_log_at + 8u - k) % 8u;
		cut = s_log[i].cut;
		if ((int32_t)(s_log[i].at + 24u - s_r) <= 0)
			break;
		steady = false;
	}
	for (unsigned b = 0; b < BANDS; b++) {
		raw[b] = s_band[b];
		s_band[b] = (uint16_t)(s_band[b] + cut * PLACE16);
		s_quick[b] = (uint16_t)(s_heard ? (s_quick[b] + s_band[b] + 1u) / 2u : s_band[b]);
		s_soft[b] = (uint16_t)(s_heard ? (s_soft[b] * 3u + s_band[b] + 2u) / 4u : s_band[b]);
	}
	if (s_heard < 255u)
		s_heard++;
	if (steady && s_heard > 6u) {
		for (unsigned b = 0; b < BANDS; b++)
			if (s_soft[b] < s_low[1][b])
				s_low[1][b] = s_soft[b];
		if (++s_turn_n >= TURN) {
			s_turn_n = 0;
			memcpy(s_low[0], s_low[1], sizeof s_low[0]);
			memset(s_low[1], 0xFF, sizeof s_low[1]);
		}
	}
	for (unsigned b = 0; b < BANDS; b++) {
		uint16_t v = s_low[0][b] < s_low[1][b] ? s_low[0][b] : s_low[1][b];
		s_hiss[b] = (uint16_t)(v == 0xFFFFu ? 0 : v + BIAS);
	}
	for (unsigned b = 0; b < BANDS; b++) {
		/* a tone that holds for seconds isn't hiss: it stands over the bands on both sides, where the edge of a filter doesn't */
		unsigned l = b >= 2u ? s_hiss[b - 2u] : 0, r = b + 2u < BANDS ? s_hiss[b + 2u] : 0, h = (l > r ? l : r) + (l && r ? 96u : 192u);
		int d;

		/* unless it goes on for longer than a page: then it's a whine from something nearby, and part of the noise */
		if (s_hiss[b] <= h)
			s_alone[b] = 0;
		else if (s_alone[b] < WHINE)
			s_alone[b]++;
		else
			h = s_hiss[b];
		d = s_quick[b] - (int)(s_hiss[b] < h ? s_hiss[b] : h);

		if (d > best) {
			best = d;
			s_top = (uint8_t)b;
		}
		if (raw[b] < FAINT)              /* on a clear station the converter's own noise: it doesn't go down with the gain */
			d = 0;
		if (d > ALONE)
			one = true;
		sum += d < 0 ? 0 : d > 192 ? 192 : d;
	}
	s_over = (int16_t)(sum / (int)BANDS);
	/* a weak station crackles: bursts of one transform. If there were a few of those lately, sound must last for two to count */
	if (one || s_over > (s_up ? STAYS : STANDS))
		s_hits = (uint8_t)(s_hits < 9u ? s_hits + 1u : s_hits);
	else {
		if (s_hits == 1u)
			s_lone = (uint8_t)(s_lone < 200u ? s_lone + 40u : 240u);
		s_hits = 0;
		if (s_lone)
			s_lone--;
	}
	if (s_hits >= (s_lone >= LONE ? 2u : 1u) || s_heard < 30u)
		s_up = WAIT;
	else if (s_up)
		s_up--;
	if (!s_active || s_mode == EXPANDER || s_up)
		cut_to(0);
	else if (s_cut != s_depth)
		cut_to(s_cut + CLOSE < s_depth ? s_cut + CLOSE : s_depth);
	s_share = (uint16_t)(s_share - s_share / 512u + (s_cut * 2u >= s_depth ? 127u : 0));
	s_new = true;
}

static bool is_fm(void)
{
	const Vfo_t *v = APP_Vfo();
	bool air = v->freq >= 10800000u && v->freq < 13700000u;      /* MODULATION AUTO is AM there */

	return v->mod == MOD_FM || (v->mod == MOD_AUTO && !air);
}

static bool is_open(void) { return RADIO_State() == RADIO_RX_OPEN; }

static uint16_t s_late;                  /* how often that happened */
static bool next(void)                   /* the next transform, if its sound is there */
{
	uint32_t w = irq.w;

	if (w - s_r > RING - 32u) {          /* a tick took too long: what was overwritten is left out */
		s_r = w - N;
		s_late = s_late < 999u ? (uint16_t)(s_late + 1u) : s_late;
	}
	if (w - s_r < N)
		return false;
	transform();
	return true;
}

static bool s_was_open;
static uint32_t s_freq;

static void work(void)
{
	bool open = is_open() && is_fm();

	if (APP_Vfo()->freq != s_freq) {
		s_freq = APP_Vfo()->freq;
		forget();
	}
	if (open != s_was_open) {            /* the first words of a call come at full loudness; what was learnt of the hiss stays */
		s_was_open = open;
		s_heard = 0;
		s_up = WAIT;
		cut_to(0);
		s_r = irq.w;
		s_new = true;
	}
	if (!open) {
		s_r = irq.w;
		return;
	}
	for (unsigned n = 0; n < 3u && next(); n++) {
		judge();
		s_r += HOP;
	}
}

/* ------------------------------------------------------------------ the measurement */
#define TESTS  7u
#ifdef SIM
#define SKIP   4u
#define TAKE   12u
#else
#define SKIP   10u                       /* transforms after a change: 160 ms */
#define TAKE   40u                       /* and then so many: 640 ms */
#endif

typedef struct { const char *name; uint8_t reg, cut; uint16_t v; } Test_t;
static const Test_t TEST[TESTS] = {
	{ "TRE-", 0, 0, SOFT },           /* index into REGS */
	{ "TRE+", 0, 0, 0xB34D },
	{ "BAS-", 1, 0, 0x9700 },
	{ "BAS+", 2, 0, 0x2FC0 },
	{ "EXPND", 4, 0, 0 },
	{ "GATE", 3, 0, 0x6B68 },
	{ "GAIN", 9, 28, 0 }
};
static uint32_t s_sum[4], s_ref[4];
static int16_t  s_got[TESTS][4];         /* dB * 16 */
static uint8_t  s_step, s_n, s_done;     /* step: even the setting as it is, odd the test */
static bool     s_page, s_run, s_redraw;

static void test_set(void)
{
	const Test_t *t = &TEST[s_step / 2u];

	for (unsigned i = 0; i < 5u; i++)
		set(i, (s_step & 1u) && t->reg == i ? (i == 4u ? (uint16_t)(s_own[4] | EXPAND) : t->v) : s_own[i]);
	cut_to(s_step & 1u ? t->cut : 0);
	s_n = 0;
	memset(s_sum, 0, sizeof s_sum);
}

static void test_end(void)
{
	s_run = false;
	cut_to(0);
	settings();
	forget();
	s_redraw = true;
}

static void test_work(void)
{
	static const uint8_t AT[4] = { 1, 4, 9, 14 };   /* bands around 530, 1090, 2030 and 2970 Hz: this one and the one before it */

	if (!is_open() || APP_Vfo()->freq != s_freq) {
		test_end();
		return;
	}
	for (unsigned n = 0; n < 3u && next(); n++) {
		s_r += HOP;
		if (++s_n <= SKIP)
			continue;
		for (unsigned i = 0; i < 4u; i++)
			s_sum[i] += (uint32_t)s_band[AT[i]] + s_band[AT[i] + 1u];
		if (s_n < SKIP + TAKE)
			continue;
		for (unsigned i = 0; i < 4u; i++)
			if (s_step & 1u)
				s_got[s_step / 2u][i] = (int16_t)((int)(s_sum[i] / (2u * TAKE)) - (int)s_ref[i]);
			else
				s_ref[i] = s_sum[i] / (2u * TAKE);
		s_step++;
		s_done = s_step / 2u;
		s_redraw = true;
		if (s_step >= 2u * TESTS)
			test_end();
		else
			test_set();
		return;
	}
}

/* ------------------------------------------------------------------ the screen */
static uint8_t  s_shown, s_part;
static uint32_t s_show, s_draw, s_text;
static uint32_t s_next;
static uint32_t s_drew, s_rest;          /* when something was drawn, and until when nothing is */

static void table(void)
{
	char b[40], *o;

	Print(0, "DB AT .5K  1K  2K  3K", COLOR_DIM);
	for (unsigned t = 0; t < TESTS; t++) {
		o = Put(b, TEST[t].name);
		for (unsigned i = 0; i < 4u && t < s_done; i++) {        /* each number ends at column 9, 13, 17 and 21 */
			int v = (s_got[t][i] + (s_got[t][i] < 0 ? -8 : 8)) / 16;
			char n[12];
			unsigned len = (unsigned)(PutInt(n, v) - n);

			while ((unsigned)(o - b) + len < 9u + 4u * i)
				*o++ = ' ';
			o = Put(o, n);
		}
		Print((int)t + 1, b, t < s_done ? COLOR_TEXT : COLOR_DIM);
	}
	Print(8, s_run ? "MEASURING, 12 S" : !is_open() ? "=  OPEN SQUELCH" : "5 START (NOISE ONLY)", s_run ? COLOR_WARN : COLOR_INFO);
	PutInt(Put(b, "0  BACK     LATE "), s_late);
	Print(9, b, COLOR_DIM);
}

#define G_TOP 58u
#define G_H   44u
static void graph(void)                  /* the bands, 8 columns each, 1 dB a pixel, with the hiss as a line */
{
	int low = 0;

	for (unsigned b = 0; b < BANDS; b++)
		low += s_hiss[b];
	low = low / (int)(16u * BANDS) - 12;
	ST7735S_SetWindow(0, G_TOP, BANDS * 8u, G_H);
	for (int y = (int)G_H - 1; y >= 0; y--)
		for (unsigned b = 0; b < BANDS; b++) {
			int v = s_soft[b] / 16 - low, h = s_hiss[b] / 16 - low;
			uint16_t c = y == h && s_hiss[b] ? COLOR_WARN : y < v && s_was_open ? (y > h ? COLOR_RX : COLOR_DIM) : COLOR_BG;
			for (unsigned x = 0; x < 8u; x++)
				ST7735S_PushPixel(x == 7u ? COLOR_BG : c);
		}
	ST7735S_End();
}

static const char *const MODE[MODES] = { "PAUSES", "PAUSES + LOW TREBLE", "CHIP EXPANDER" };

static int depth_db(unsigned places) { return (int)(places * PLACE16 + 8u) / 16; }

static uint8_t share(void) { return (uint8_t)((s_share + 327u) * 100u >> 16); }

static void depth_line(void)             /* the share of the time it cuts: near 100 on hiss alone, 10 to 30 on speech */
{
	char b[40], *o = Put(PutInt(Put(b, "DEPTH "), depth_db(s_depth)), " DB");

	s_shown = share();
	if (s_mode != EXPANDER && s_active)
		Put(PutInt(Put(o, "  CUT "), s_shown), "%");
	UI_PrintPadded(b, 2, 104, s_mode == EXPANDER ? COLOR_DIM : COLOR_TEXT, COLOR_BG, 21);
}

static void frame(void)
{
	char b[40];

	Clear("HISS CUT", "");
	if (!s_on) {
		Print(3, "AUDIO UNAVAILABLE:", COLOR_WARN);
		Print(4, s_why ? s_why : "", COLOR_TEXT);
		Print(9, "EXIT", COLOR_DIM);
		return;
	}
	if (s_page) {
		table();
		return;
	}
	PrintBig(14, s_active ? "CUT ON " : "CUT OFF", s_active ? COLOR_RX : COLOR_WARN);
	depth_line();
	Put(Put(b, "5 "), MODE[s_mode]);
	UI_PrintPadded(b, 2, 116, COLOR_TEXT, COLOR_BG, 21);
	s_new = true;
	s_show = s_draw = gAppsUptimeMs;
}

static bool state_line(void)             /* true: it had changed */
{
	static char was[24];
	static uint8_t age;
	static char kind;
	char b[40];
	bool same = true;
	uint16_t c = COLOR_DIM;

	if (!is_fm())
		Put(b, "FM ONLY");
	else if (!is_open())
		Put(b, "CLOSED  = OPEN SQL");
	else if (s_mode == EXPANDER || !s_active)
		Put(PutInt(Put(b, "ABOVE NOISE "), s_over / 16), " DB");
	else if (s_cut) {
		Put(PutInt(Put(b, "NOISE CUT "), depth_db(s_cut)), " DB");
		c = COLOR_INFO;
	} else {
		/* what holds it up: an unchanging pitch here is a whine */
		PutInt(Put(PutInt(Put(b, "SOUND "), s_over / 16), " DB AT "), (int)(((FIRST + s_top * WIDE) * 2u + WIDE - 1u) * 125u / 8u));
		c = COLOR_RX;
	}
	for (unsigned i = 0; i < sizeof was; i++) {
		same = same && was[i] == b[i];
		was[i] = b[i];
		if (!b[i])
			break;
	}
	if (!same && b[0] == 'S' && kind == 'S' && (int32_t)(gAppsUptimeMs - s_text) < 0) {
		was[0] = 0;
		return false;                    /* the numbers change all the time: three times a second will do */
	}
	if (!same || ++age > 20u) {
		kind = b[0];
		s_text = gAppsUptimeMs + 300u;
		age = 0;
		UI_PrintPadded(b, 2, 44, c, COLOR_BG, 21);
		return true;
	}
	return false;
}

/* ------------------------------------------------------------------ the app */
static void enter(void)
{
	s_freq = 0;
	for (unsigned i = 0; i < 5u; i++)
		s_own[i] = s_is[i] = BK4819_ReadRegister(REGS[i]);
	s_base = BK4819_ReadRegister(GAIN);
	irq.m = (Mem_t *)malloc(sizeof *irq.m);
	if (!irq.m) {
		s_why = "NOT ENOUGH MEMORY";
		return;
	}
	memset(irq.m, 0, sizeof *irq.m);
	if (input_start())
		settings();
}

static void leave(void)
{
	if (s_on) {
		s_active = s_run = false;
		cut_to(0);
		put();
		settings();
	}
	input_stop();
	if (irq.m)
		free(irq.m);
	irq.m = 0;
}

static AppsResult_t key(KEY_Code_t k)
{
	static const uint8_t DEPTH[4] = { 14, 21, 28, 40 };   /* 6, 9, 12 and 17 dB */
	int d = KEY_Digit(k);
	unsigned i = 0;

	if (k == KEY_ACT_EXIT && !s_page)
		return APPS_EXIT;
	if (!s_on)
		return APPS_STAY;
	if (k == KEY_ACT_EXIT || d == 0) {
		if (s_run)
			test_end();
		s_page = !s_page;
		s_redraw = true;
		return APPS_STAY;
	}
	if (k == KEY_EQUALS) {
		const MenuFeature_t *m = (const MenuFeature_t *)SYS_Feature(SYS_FEATURE_MENU, MENU_FEATURE_REV);
		if (m)
			m->monitor();
		s_redraw = s_page;
	}
	if (s_page) {
		if (d == 5 && !s_run && is_open()) {
			s_run = true;
			s_step = s_done = 0;
			s_late = 0;
			s_r = irq.w;
			test_set();
			s_redraw = true;
		}
		return APPS_STAY;
	}
	if (k == KEY_ACT_UP || k == KEY_ACT_DOWN)
		APP_Step(k == KEY_ACT_UP ? 1 : -1);
	if (k == KEY_ACT_MENU)
		s_active = !s_active;
	if (d == 5) {
		s_mode = (uint8_t)((s_mode + 1u) % MODES);
		forget();                        /* the hiss sounds different now */
	}
	if (d == 1 || d == 3) {
		while (i < 3u && DEPTH[i] < s_depth)
			i++;
		i = d == 3 ? (i < 3u ? i + 1u : 3u) : i ? i - 1u : 0;
		s_depth = DEPTH[i];
		if (s_cut > s_depth)
			cut_to(s_depth);
	}
	if (k == KEY_ACT_MENU || d == 5 || d == 1 || d == 3) {
		settings();
		s_redraw = true;
	}
	return APPS_STAY;
}

#ifdef SIM
static void sim(void)                    /* the emulator has no Timer 1 interrupt: 8 kHz samples straight in, as many as the clock says */
{
	static uint32_t done;

	SAR_CON = WORD15;
	if (gAppsUptimeMs - done > 60u)
		done = gAppsUptimeMs - 60u;
	for (unsigned i = (gAppsUptimeMs - done) * 8u; i; i--) {
		int v = (int)(REG32(0x001E3104u) & 0x3FFu) - REST;
		(void)REG32(0x001E3104u);
		(void)REG32(0x001E3104u);
		v *= 16;
		for (unsigned k = 0; k < s_cut; k++)
			v = v * 975 / 1024;          /* the gain acts on what is heard */
		irq.m->ring[irq.w % RING] = (int16_t)(v + (REST - 512) * 16);
		irq.w++;
	}
	done = gAppsUptimeMs;
}
#endif

static AppsResult_t tick(bool full)
{
	if (!s_on) {
		if (full)
			frame();
		return APPS_STAY;
	}
#ifdef SIM
	sim();
#endif
	if (DAC_DRV & 1u << 21)
		let_go();                        /* the system opened its sound output anew */
	put();
	if (s_run)
		test_work();
	else
		work();
	if (full || s_redraw) {
		s_redraw = false;
		if (full || !s_page || !s_run)
			frame();
		else
			table();
		return APPS_STAY;
	}
	if (s_page)
		return APPS_STAY;
	/* one thing in a tick, in turns, and then twice as long as it took without any: the gain mustn't wait for the picture */
	if (s_drew) {
		uint32_t took = gAppsUptimeMs - s_drew;
		s_drew = 0;
		s_rest = gAppsUptimeMs + 2u * (took < 250u ? took : 250u);
	}
	if ((int32_t)(gAppsUptimeMs - s_rest) < 0)
		return APPS_STAY;
	for (unsigned i = 0; i < 3u && !s_drew; i++) {
		s_part = (uint8_t)((s_part + 1u) % 3u);
		if (s_part == 0 && (int32_t)(gAppsUptimeMs - s_show) >= 0) {
			s_show = gAppsUptimeMs + 100u;
			if (state_line())
				s_drew = gAppsUptimeMs;
		} else if (s_part == 1u && s_new && (int32_t)(gAppsUptimeMs - s_draw) >= 0) {
			s_new = false;
			s_draw = gAppsUptimeMs + 100u;
			s_drew = gAppsUptimeMs;
			graph();
		} else if (s_part == 2u && s_shown != share() && (int32_t)(gAppsUptimeMs - s_next) >= 0) {
			s_next = gAppsUptimeMs + 1000u;
			s_drew = gAppsUptimeMs;
			depth_line();
		}
	}
	return APPS_STAY;
}

USER_APP_RX("HISS CUT", enter, key, tick, leave,
            "MENU  HISS CUT ON/OFF\n"
            "1/3   DEPTH -/+\n"
            "5     METHOD\n"
            "UP    NEXT CHANNEL\n"
            "DOWN  PREV CHANNEL\n"
            "=     OPEN SQUELCH\n"
            "0     FILTER TEST\n"
            "EXIT  CLOSE APP");
