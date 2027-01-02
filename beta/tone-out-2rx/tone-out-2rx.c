/* TONE OUT 2RX: TONE OUT for two paging channels at once, on both receivers of the radio. Receive only. A test version: TONE OUT
 * itself is a separate app and stays as it is. For SWITCHBOARD 16 and later. No wire, no soldering, no change to the firmware.
 *
 * The processor has an FM broadcast receiver of its own. Tuned past the broadcast band it hears 65.5 to 190 MHz, not UHF, and a good deal
 * worse than the main one. You give the app one or two paging channels; it picks the receiver for each:
 *   - VHF goes to the second receiver, so the main one stays on your channel. The first transmission there is heard by both, and if the
 *     second one doesn't get it well enough, the main one takes the channel. SETUP can say 2ND or MAIN instead of AUTO.
 *   - UHF goes to the main receiver, which then is not on your channel.
 * It works while it is open. PTT closes it, as with any app that has the receiver.
 *
 * A page is two steady tones, one after the other, or one of 4 s and more. Each new pair is kept; give it a name and turn its alert on.
 * The rest is as in TONE OUT, tone_out.py and radio_lists.py on the PC too. What it hears goes into the system's test log.
 *
 *   UP DOWN  choose      MENU  open it (1 name, 2 alert, 3 try the alert, 9 twice delete)      V/M  the log, all that are known, setup
 *   0  set the clock     *  the last tones, as measured      EXIT  back, leave
 *   SETUP: 0-9 on a channel's line: its frequency in kHz, six digits. MENU there: the radio's own channel, or none
 *
 * How the second receiver is tuned (the divider, the oscillator's banks and their window check), the narrow channel filter's 16 words and
 * the noise squelch were worked out by the blowfang project, and the code for them here is made from theirs:
 *   https://github.com/baitisj/blowfang  radios/uv5rmini/mod/fm_rx.h, fmprobe.c, hsfm.c
 *   MIT License, Copyright (c) 2026 baitisj and contributors. Permission is hereby granted, free of charge, to any person obtaining
 *   a copy of this software and associated documentation files (the "Software"), to deal in the Software without restriction,
 *   including without limitation the rights to use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies of the
 *   Software, and to permit persons to whom the Software is furnished to do so, subject to the following conditions: The above
 *   copyright notice and this permission notice shall be included in all copies or substantial portions of the Software. THE SOFTWARE
 *   IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF
 *   MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE
 *   LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN
 *   CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
 * The main receiver's sound is taken in as AUDIO SCOPE does it (cvhviz, OK1CDJ).
 * Built with, and in part taken from, Open UV-5R Mini: https://github.com/MegaTheLEGEND/Open-UV5R-Mini */

#ifndef TONE_HOST_TEST
#include "app/userapp.h"
#include "app/bcast.h"
#include "app/monitor.h"
#include "bsp/ac695n.h"
#include "driver/bk4819.h"
#include "platform/jl_sdk/bt_le.h"
#include "platform/jl_sdk/fmrx.h"

#define APP_VERSION "0.1"
#define APP_SYSTEM  "1.0.29b"
#define APP_NEEDS   "WIRE_Start"

void *malloc(size_t n);
void  free(void *p);

typedef struct { uint32_t ms; uint8_t app; char text[57]; } LogLine_t;   /* src/app/tlog.h of SWITCHBOARD */
typedef struct {
	uint16_t size, rev;
	void     (*put)(const char *text);
	uint32_t (*next)(void);
	const LogLine_t *(*get)(uint32_t n);
} Tlog_t;
#else
static char *Put(char *to, const char *s) { while (*s) *to++ = *s++; *to = 0; return to; }
static char *PutInt(char *to, int v) { return to + sprintf(to, "%d", v); }
#endif

/* =================================================================== measuring and learning (no radio parts: tested on a PC) */
#define RING     1024u                   /* 8 kHz samples: 128 ms */
#define N        256u                    /* in one look: 32 ms */
#define HOP      128u                    /* a look every 16 ms */
#define HOP_MS   16u
#define LOW      5u                      /* bins of 31.25 Hz counted: 156 Hz up */
#define PEAK_LO  8u                      /* and where a tone may be: 250 to 3200 Hz */
#define PEAK_HI  102u
#define QUIET    40                      /* a tone's least height, in 16ths of a converter step */
#define HOLE     12u                     /* looks a tone may be lost for and still be the same one: 0.19 s */
#define GAP      75u                     /* looks between the two tones of a page: 1.2 s */
#define RAW_MS   200u                    /* the shortest tone listed */
#define A_WEAK   600u                    /* ... under hiss: hiss alone looks like one for up to 0.5 s */
#define A_MS     300u                    /* the shortest first tone, and second one */
#define B_MS     500u
#define LONG_MS  4000u                   /* one tone alone, this long, is a page too */
#define KNOWN_MS 450u                    /* of the second tone: enough to know a page heard before */
#define STEADY   98u                     /* of 100: made-up pages reach 99 at 3 dB over the noise, a voice's vowels mostly 97 */
#define SAME_MS  60000u                  /* the same page again within this is still that one */
#define SETS     72u
#define LOGS     32u
#define RAWS     32u
#define NAME     14u

enum { SECOND, MAIN, RXS };              /* the receivers */
typedef struct {
	uint16_t a, b;                       /* tenths of a hertz; b 0: one long tone */
	uint8_t  a_ds, b_ds;                 /* tenths of a second */
	uint8_t  alert, count;
	char     name[NAME + 1];
} Set_t;
typedef struct {
	uint32_t up_s;                       /* seconds since power-on, meaningful in its own session */
	uint16_t min;                        /* of the day, + 1; 0 not known */
	uint8_t  set, session;
} Log_t;
enum { AUTO, USE_2ND, USE_MAIN };
enum { UNKNOWN, GOOD, GOOD_VHF, WEAK };  /* the second receiver there; GOOD_VHF: while the main one is not on UHF */
typedef struct {
	uint32_t f;                          /* 10 Hz; 0 none */
	uint16_t bw;                         /* REG_43 of the main receiver there; 0: wide */
	uint8_t  use, heard;                 /* what the user wants; what was found */
	uint8_t  hiss, more[3];              /* that in %: 100 is an empty channel */
} Chan_t;
typedef struct {                         /* what is stored */
	uint32_t magic;
	uint8_t  nset, nlog, session, spare; /* the log's newest is the last */
	Chan_t   ch[2];
	Log_t    log[LOGS];
	Set_t    set[SETS];
} Kept_t;
typedef struct { uint32_t at; uint16_t f, ms; } Raw_t;   /* at: ms since power-on of its end; ms / 10 */
typedef struct { uint32_t end; uint16_t f; uint32_t ms; } Tone_t;   /* end: a look's number */

typedef struct {                         /* one receiver's sound, and the tone in it */
	int16_t  ring[RING];
	volatile uint32_t w;
	uint32_t n, hop, hop_at;
	int      level;                      /* the loudest lately, 16ths of a step */
	bool     run, eaten, was_tone;       /* a tone is there; it belongs to a page already told; the look before had one */
	uint8_t  far;
	uint32_t first, last, nf;            /* looks */
	int32_t  rough, was_f;               /* the mean of the looks' own readings, tenths of a hertz */
	int64_t  pr, pi, pm;                 /* how far the phase turned from look to look, added up; and the lengths alone */
	int32_t  pre, pim;                   /* the look before, in this tone's bin */
	unsigned bin;
	uint32_t eat_until;
	uint16_t eat_f;
	bool     weak;                       /* hiss under it: the spectrum is smoothed over some looks, and less of it has to be the tone */
	uint32_t smooth[N / 2u];
	Tone_t   x, y;                       /* waiting for the next: ms 0 none */
} Det_t;
typedef struct {                         /* malloc: an app's own variables are 1,536 bytes at most */
	Det_t   d[RXS];
	int32_t re[N], im[N];
	uint32_t nraw;
	bool    dirty;
	Raw_t   raw[RAWS];
	Kept_t  k;
} Big_t;

static Big_t   *s_b;
static Det_t   *s_d;                     /* the one of them that is worked on */
#define s_w         (s_d->w)             /* 8 kHz samples written */
#define s_nraw      (s_b->nraw)
#define s_dirty     (s_b->dirty)
#define s_n         (s_d->n)
#define s_hop       (s_d->hop)
#define s_level     (s_d->level)
#define s_run       (s_d->run)
#define s_eaten     (s_d->eaten)
#define s_first     (s_d->first)
#define s_last      (s_d->last)
#define s_nf        (s_d->nf)
#define s_rough     (s_d->rough)
#define s_pr        (s_d->pr)
#define s_pi        (s_d->pi)
#define s_pm        (s_d->pm)
#define s_bin       (s_d->bin)
#define s_was_tone  (s_d->was_tone)
#define s_was_f     (s_d->was_f)
#define s_far       (s_d->far)
#define s_eat_until (s_d->eat_until)
#define s_eat_f     (s_d->eat_f)
#define s_x         (s_d->x)
#define s_y         (s_d->y)

static void t_log(const char *line);     /* a line for the test log */
static char *put_tone(char *o, unsigned v) { return PutInt(Put(PutInt(o, (int)(v / 10u)), "."), (int)(v % 10u)); }
static void page_heard(unsigned set, bool fresh);   /* the machine's side */

/* =================================================================== the two receivers' sound, in their interrupts */
#define HISS_MIN 32000u                  /* x16: an empty frequency until it has been measured */
#define RATE_2ND 601600u                 /* the second receiver's samples a second, until they have been counted */

/* All that the interrupts use. While an app in the background runs, its variables lie where the first 256 bytes of this app's are, and
 * the interrupts come then too: those bytes stay empty. */
static struct {
	uint8_t  not_mine[256];
	/* the second receiver */
	int16_t  fir[64];
	uint8_t  at, low;
	bool     open, there, loud;          /* there: the faintest signal that is of use; loud: on the speaker */
	uint16_t noisy;                      /* blocks since the signal was last good */
	int16_t  gate;
	int32_t  cur, prev, de, hp;
	uint32_t ph, step;                   /* 8 kHz out of 37.6: 65536 is one sample of the 8 */
	uint32_t base, nz, ref;              /* the noise now and that of an empty frequency, x16 */
	volatile uint32_t blocks, nz_sum, nz_n;
	volatile uint32_t beep;              /* its pitch: a turn is 2^32 */
	uint32_t beep_ph, t_sum, t_n;
	uint16_t t_was;
	bool     timing;
	/* the main one */
	int16_t  mfir[64], last;
	uint8_t  mat, third;
	volatile uint16_t lost;
	Det_t   *d;
} s;

/* 63 taps, half of them, the last is the middle. At 37,600 a second flat to 3.5 kHz and 53 dB down from 5.4 (every fourth is kept);
 * at 24,000 flat to 3.5, 60 dB down at 5 (every third) */
static const int16_t FIR_2ND[32] = {
	-4, 9, 27, 37, 26, -10, -60, -94, -84, -14, 94, 187, 199, 94, -105, -309, -398, -278, 45, 446, 715, 650, 176, -574, -1265, -1473,
	-859, 664, 2838, 5117, 6844, 7487
};
static const int16_t FIR_MAIN[32] = {
	7, -7, -25, -22, 16, 57, 48, -28, -106, -90, 42, 179, 156, -60, -285, -257,
	78, 436, 410, -96, -660, -653, 112, 1025, 1085, -125, -1766, -2108, 134, 4543, 8947, 10794
};

/* 63 of the 64 kept, from the one at `at` on (the oldest) */
static int32_t fir_out(const int16_t *x, unsigned at, const int16_t *h)
{
	unsigned a = at, b = at + 62u;
	int32_t y = 0;

	for (unsigned k = 0; k < 31u; k++, a++, b--)
		y += h[k] * ((x[a & 63u] + x[b & 63u]) >> 1);
	y += h[31] * (x[a & 63u] >> 1);
	return y >> 14;
}

static int16_t fit(int32_t v) { return (int16_t)(v > 32767 ? 32767 : v < -32768 ? -32768 : v); }

static void ring_in(Det_t *d, int32_t v)   /* the height a converter reading has: 16 a step, 8191 at most */
{
	d->ring[d->w % RING] = (int16_t)(v > 8191 ? 8191 : v < -8191 ? -8191 : v);
	d->w++;
}

static void squelch(uint32_t nz)         /* 1,175 times a second */
{
	s.nz = (uint32_t)((int32_t)s.nz + ((int32_t)(nz * 16u - s.nz) >> 3));
	if (s.nz > s.ref)
		s.ref = s.nz;
	if (!(++s.blocks & 1023u) && (s.ref -= s.ref >> 6) < s.base)
		s.ref = s.base;
	s.there = s.nz * 20u < s.ref * 17u;
	if (s.nz * 20u < s.ref * 13u) {      /* hiss under 65 %: pages are read from here on */
		if (s.low < 6u)
			s.low++;
		else
			s.open = true;
	} else
		s.low = 0;
	if (s.there)
		s.noisy = 0;
	else if (s.noisy < 300u)
		s.noisy++;
	else
		s.open = false;
}

/* In the FM receiver's interrupt: 512 samples of its demodulator, about 337 for each kHz off the tuned frequency. Out: 32 times left and
 * right. The mean step from one sample to the next is small on a carrier and large on hiss. */
#ifndef TONE_HOST_TEST
#define T1_CNT_NOW ((uint16_t)REG32(0x001E0504u))
#else
#define T1_CNT_NOW 0
#endif
static int32_t sine(unsigned a);

static void tap(const volatile int32_t *x, uint32_t n, int16_t *out)
{
	int32_t p = x[0];
	uint32_t nz = 0;
	bool on = s.loud && s.open;

	(void)n;
	if (s.timing) {
		uint16_t t = T1_CNT_NOW;
		if (s.t_n)
			s.t_sum += (uint16_t)(t - s.t_was);
		s.t_was = t;
		s.t_n++;
	}
	for (unsigned i = 0; i < 32u; i++) {
		int32_t a = 0, o;

		for (unsigned k = 0; k < 16u; k++) {
			int32_t v = *x++, d = v - p;
			nz += (uint32_t)(d < 0 ? -d : d);
			p = v;
			a += v;
		}
		a >>= 4;
		s.fir[s.at] = fit(a);
		s.at = (uint8_t)((s.at + 1u) & 63u);
		s.ph += s.step;
		if (s.ph >= 65536u) {            /* one of the 8,000 a second: it lies between the newest sample and the one before */
			int32_t y, z;

			s.ph -= 65536u;
			y = fir_out(s.fir, s.at + 1u, FIR_2ND);
			z = fir_out(s.fir, s.at, FIR_2ND);
			y -= (y - z) * (int32_t)(s.ph * 256u / s.step) / 256;
			s.de += ((y * 256 - s.de) / 256) * 54;   /* de-emphasis from 300 Hz */
			y = s.de >> 4;
			s.hp += ((y * 16 - s.hp) * 27) >> 8;     /* what is under 140 Hz goes: sub-audio tones */
			y -= s.hp >> 4;
			if (s.d)
				ring_in(s.d, y / 4);
			s.prev = s.cur;
			s.cur = fit(y * 2);
			s.gate = (int16_t)(on ? s.gate < 32 ? s.gate + 1 : 32 : s.gate ? s.gate - 1 : 0);
		}
		o = (s.prev + (s.cur - s.prev) * (int32_t)(s.ph >> 4) / 4096) * s.gate / 32;
		if (s.beep) {
			s.beep_ph += s.beep;
			o = sine(s.beep_ph >> 24) * 3 / 4;
		}
		*out++ = fit(o);
		*out++ = fit(o);
	}
	nz >>= 9;
	squelch(nz);
	s.nz_sum += nz;
	s.nz_n++;
}

static void core_start(Big_t *b)
{
	for (unsigned i = 0; i < 64u; i++)
		s.fir[i] = s.mfir[i] = 0;
	s.step = 65536u * 8000u / (RATE_2ND / 16u);
	s.base = s.nz = s.ref = HISS_MIN;
	s.noisy = 300;
	s.d = b->d;
}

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

static uint32_t root64(uint64_t v)
{
	uint32_t r = 0;

	for (uint32_t b = 1u << 30; b; b >>= 1)
		if ((uint64_t)(r + b) * (r + b) <= v)
			r += b;
	return r;
}

static int32_t turn(int64_t y, int64_t x)   /* the angle, 65536 a turn, -32768 to 32767; within 0.04 % of a turn */
{
	int64_t ax = x < 0 ? -x : x, ay = y < 0 ? -y : y, hi = ax > ay ? ax : ay, lo = ax > ay ? ay : ax;
	int32_t r, t;

	if (!hi)
		return 0;
	while (hi >= 1 << 18) {
		hi >>= 1;
		lo >>= 1;
	}
	r = (int32_t)lo * 4096 / (int32_t)hi;
	t = r * (8192 + 2847 * (4096 - r) / 4096) / 4096;
	if (ay > ax)
		t = 16384 - t;
	if (x < 0)
		t = 32768 - t;
	return y < 0 ? -t : t;
}

static void fft(int32_t *re, int32_t *im)
{
	for (unsigned i = 0, j = 0; i < N; i++) {
		if (i < j) {
			int32_t t = re[i];
			re[i] = re[j];
			re[j] = t;
		}
		for (unsigned m = N / 2u; m && !((j ^= m) & m); m >>= 1)
			;
	}
	for (unsigned len = 1; len < N; len *= 2u)
		for (unsigned k = 0; k < len; k++) {
			int32_t c = sine(k * (128u / len) + 64u) >> 4, s = -(sine(k * (128u / len)) >> 4);
			for (unsigned i = k; i < N; i += 2u * len) {
				unsigned j = i + len;
				int32_t r = (re[j] * c - im[j] * s) >> 10, q = (re[j] * s + im[j] * c) >> 10;
				re[j] = re[i] - r;
				im[j] = im[i] - q;
				re[i] += r;
				im[i] += q;
			}
		}
}

static uint64_t power(unsigned k)
{
	return (uint64_t)((int64_t)s_b->re[k] * s_b->re[k] + (int64_t)s_b->im[k] * s_b->im[k]);
}

#define WEAK_NEAR   14u                  /* % of the whole that the tone's five bins hold, at least; of hiss alone it is about 10 */
#define STEADY_WEAK 88u
#define HOLE_WEAK   25u

/* One tone and nothing else? Its pitch in tenths of a hertz, good to a few hertz, or 0. */
static int32_t one_tone(unsigned *bin)
{
	uint64_t sum = 0, top = 0, near = 0;
	uint32_t m, side;
	unsigned k = 0;
	int up;

	for (unsigned i = LOW - 2u; i < N / 2u; i++) {   /* a tone's power is up to 2^40 */
		uint32_t p = (uint32_t)(power(i) >> 10);
		s_d->smooth[i] = s_d->weak ? s_d->smooth[i] / 4u * 3u + p / 4u : p;
	}
	for (unsigned i = LOW; i < N / 2u - 1u; i++) {
		uint64_t p = s_d->smooth[i];
		sum += p;
		if (p > top) {
			top = p;
			k = i;
		}
	}
	m = root64(top << 10);
	{
		int lv = (int)(m / 64u);         /* a tone of height A gives 64 A in its bin */
		s_level = lv > s_level ? lv : s_level - (s_level - lv) / 64;
		if (lv < QUIET || k < PEAK_LO || k > PEAK_HI)
			return 0;
	}
	for (unsigned i = k - 2u; i <= k + 2u; i++)
		near += s_d->smooth[i];
	if (near * 100u < sum * (s_d->weak ? WEAK_NEAR : 55u))
		return 0;
	up = s_d->smooth[k + 1u] > s_d->smooth[k - 1u] ? 1 : -1;
	side = root64((uint64_t)s_d->smooth[(unsigned)((int)k + up)] << 10);
	*bin = k;                            /* Hann: the offset is (2 side - m) / (side + m) of a bin */
	return (int32_t)k * 3125 / 10 + up * (int32_t)(((int64_t)2 * side - m) * 3125 / 10 / (int64_t)(side + m));
}

static uint16_t pitch(void)              /* of the tone at the moment, from how its phase went on: tenths of a hertz */
{
	int32_t f = s_nf ? s_rough : 0, t;

	if (!s_pr && !s_pi)
		return (uint16_t)f;
	t = turn(s_pi, s_pr) * 625 / 65536;  /* 62.5 Hz a turn; whole turns from the rough reading */
	t += (f - t + (f > t ? 312 : -312)) / 625 * 625;
	return (uint16_t)t;
}

static unsigned steady(void)             /* 0 to 100: 100 is a pitch that doesn't move at all */
{
	int64_t r = s_pr, i = s_pi, m = s_pm;

	while (r > 1 << 28 || r < -(1 << 28) || i > 1 << 28 || i < -(1 << 28)) {
		r /= 2;
		i /= 2;
		m /= 2;
	}
	return m ? (unsigned)((int64_t)root64((uint64_t)(r * r + i * i)) * 100 / m) : 0;
}

static bool alike(uint16_t a, uint16_t b)   /* within 0.6 %, and 2 Hz: neighbours on the usual lists are 2.5 % apart */
{
	int d = (int)a - b, w = a / 160;

	w = w < 20 ? 20 : w;
	return d <= w && d >= -w;
}

static int find(uint16_t a, uint16_t b)
{
	const Kept_t *k = &s_b->k;

	for (unsigned i = 0; i < k->nset; i++)
		if (alike(k->set[i].a, a) && (b ? k->set[i].b && alike(k->set[i].b, b) : !k->set[i].b))
			return (int)i;
	return -1;
}

static void drop(unsigned i)             /* forget a page, and its lines in the log */
{
	Kept_t *k = &s_b->k;
	unsigned n = 0;

	for (unsigned j = i; j + 1u < k->nset; j++)
		k->set[j] = k->set[j + 1u];
	k->nset--;
	for (unsigned j = 0; j < k->nlog; j++)
		if (k->log[j].set != i) {
			Log_t l = k->log[j];
			if (l.set > i)
				l.set--;
			k->log[n++] = l;
		}
	k->nlog = (uint8_t)n;
	s_dirty = true;
}

static uint8_t ds(uint32_t ms) { return (uint8_t)(ms >= 25500u ? 255u : (ms + 50u) / 100u); }

static void learn(uint16_t a, uint32_t a_ms, uint16_t b, uint32_t b_ms)
{
	Kept_t *k = &s_b->k;
	int i = find(a, b);
	Set_t *s;

	if (i >= 0) {
		page_heard((unsigned)i, false);
		return;
	}
	if (k->nset >= SETS) {               /* full: the oldest one heard once and never named goes */
		for (i = 0; i < (int)SETS && (k->set[i].name[0] || k->set[i].alert || k->set[i].count > 1u); i++)
			;
		if (i == (int)SETS)
			return;
		drop((unsigned)i);
	}
	s = &k->set[k->nset];
	memset(s, 0, sizeof *s);
	s->a = a;
	s->b = b;
	s->a_ds = ds(a_ms);
	s->b_ds = ds(b_ms);
	page_heard(k->nset++, true);
}

static void pair(Tone_t *x, Tone_t *y)
{
	if (y->ms >= B_MS && !alike(x->f, y->f))   /* one tone with a hole in it isn't a page */
		learn(x->f, x->ms, y->f, y->ms);
	x->ms = y->ms = 0;
}

/* A page's tones come as A B, and often as A B A B of several departments in a row. When the first A was missed, B would pair with the
 * next A; a first tone clearly longer than the second gives that away, so then it waits for what comes next. */
static void tone_done(uint16_t f, uint32_t ms, uint32_t end)
{
	Tone_t t = { end, f, ms };

	if (ms >= LONG_MS) {
		if (s_x.ms && s_x.ms <= ms)      /* a long second tone */
			pair(&s_x, &t);
		else
			learn(f, ms, 0, 0);
		s_x.ms = s_y.ms = 0;
		return;
	}
	if (ms < (s_d->weak ? A_WEAK : A_MS))
		return;
	if (s_y.ms) {
		s_x = s_y;
		s_y.ms = 0;
	}
	if (!s_x.ms)
		s_x = t;
	else if (s_x.ms <= t.ms + 500u)
		pair(&s_x, &t);
	else
		s_y = t;
}

static void known(void)                  /* a page heard before is told while its second tone sounds */
{
	uint32_t ms = (s_last - s_first + 1u) * HOP_MS;
	uint16_t f;
	int i = -1;

	if (s_eaten || ms < KNOWN_MS)
		return;
	f = pitch();
	if (s_y.ms)
		i = find(s_y.f, f);
	if (i < 0 && s_x.ms)
		i = find(s_x.f, f);
	if (i < 0 && !s_x.ms && ms >= LONG_MS)
		i = find(f, 0);
	if (i < 0)
		return;
	s_eaten = true;
	s_eat_f = f;
	s_x.ms = s_y.ms = 0;
	page_heard((unsigned)i, false);
}

static uint32_t now_ms(void);

static void ended(void)
{
	uint32_t ms = (s_last - s_first + 1u) * HOP_MS;
	uint16_t f = pitch();

	s_run = false;
	if (ms < RAW_MS)
		return;
	if (ms >= 2u * RAW_MS || steady() >= (s_d->weak ? STEADY_WEAK : STEADY)) {
		char b[60];
		Put(PutInt(Put(PutInt(Put(put_tone(Put(Put(b, s_d == &s_b->d[MAIN] ? "MAIN" : "2ND"), " TONE "), f), " "), (int)ms), " MS STEADY "), (int)steady()),
		    steady() < (s_d->weak ? STEADY_WEAK : STEADY) ? " NOT USED" : s_eaten ? " OF THAT PAGE" : "");
		t_log(b);
	}
	if (steady() < (s_d->weak ? STEADY_WEAK : STEADY))
		return;                          /* a voice, nearly always */
	s_b->raw[s_nraw++ % RAWS] = (Raw_t){ now_ms() - (s_hop - s_last) * HOP_MS, f, (uint16_t)(ms / 10u > 65535u ? 65535u : ms / 10u) };
	if (!s_eaten)
		tone_done(f, ms, s_last);
}

static void begun(int32_t f, unsigned bin)
{
	s_run = true;
	s_first = s_last = s_hop;
	s_rough = f;
	s_nf = 1;
	s_pr = s_pi = s_pm = 0;
	s_bin = bin;
	s_far = 0;
	s_eaten = s_eat_f && (int32_t)(s_eat_until - s_hop) > 0 && alike(s_eat_f, (uint16_t)f);   /* the rest of one told */
}

static void waited(void)                 /* what waits for a second tone waits no longer */
{
	if (!s_run && s_x.ms && s_hop - (s_y.ms ? s_y.end : s_x.end) > GAP) {
		if (s_y.ms)
			pair(&s_x, &s_y);
		s_x.ms = s_y.ms = 0;
	}
}

static void look(void)                   /* the newest 256 samples up to s_n */
{
	int32_t *re = s_b->re, *im = s_b->im, mean = 0, f, d;
	unsigned bin = 0, n = 0;

	for (unsigned i = 0; i < N; i++)
		mean += re[i] = s_d->ring[(s_n - N + i) % RING];
	mean /= (int32_t)N;
	for (unsigned i = 0; i < N; i++) {
		re[i] = (re[i] - mean) * (16384 - sine(i + 64u)) >> 15;
		im[i] = 0;
	}
	fft(re, im);
	f = one_tone(&bin);
	s_hop++;
	waited();
	if (s_run) {
		d = f - s_rough;
		if (f && d < (s_nf < 4u ? 120 : 60) && d > (s_nf < 4u ? -120 : -60)) {
			if (s_was_tone && !s_far) {  /* turned by, from the look before */
				int64_t r = re[s_bin], i = im[s_bin], pr = s_d->pre, pi = s_d->pim;
				int64_t c = (r * pr + i * pi) >> 8, q = (i * pr - r * pi) >> 8;
				s_pr += c;
				s_pi += q;
				while (c > 1 << 24 || c < -(1 << 24) || q > 1 << 24 || q < -(1 << 24)) {
					c /= 2;
					q /= 2;
					n++;
				}
				s_pm += (int64_t)root64((uint64_t)(c * c + q * q)) << n;
			}
			s_nf++;
			s_rough += (f - s_rough) / (int32_t)(s_nf < 16u ? s_nf : 16u);
			s_last = s_hop;
			s_far = 0;
			known();
		} else if (f) {                  /* another one: twice alike, and it is the next tone */
			d = f - s_was_f;
			if (s_far && d < 160 && d > -160) {
				ended();
				begun(f, bin);
				s_first--;
			} else
				s_far = 1;
		} else {
			s_far = 0;
			if (s_hop - s_last > (s_d->weak ? HOLE_WEAK : HOLE))
				ended();
		}
	} else if (f)
		begun(f, bin);
	s_was_tone = f != 0;
	s_was_f = f;
	s_d->pre = re[s_bin];
	s_d->pim = im[s_bin];
}

static void listen(void)
{
	uint32_t w = s_w;

	if (w - s_n > RING - N) {            /* a tick took too long: what was overwritten is left out */
		uint32_t skip = (w - s_n) / HOP;
		s_n += skip * HOP;
		s_hop += skip;
		s_was_tone = false;
	}
	for (unsigned k = 0; k < 3u && w - s_n >= HOP; k++) {
		s_n += HOP;
		look();
	}
}

static void idle(uint32_t now)           /* no sound is taken: only the time goes on */
{
	uint32_t n = (now - s_d->hop_at) / HOP_MS;

	s_d->hop_at += n * HOP_MS;
	s_hop += n;
	if (s_run && s_hop - s_last > HOLE)
		ended();
	waited();
}

static void resume(void)                 /* the sound is taken from here on */
{
	s_n = s_w;
	s_was_tone = false;
}

#ifndef TONE_HOST_TEST
/* =================================================================== the tuner. Frequencies in 10 Hz, its sums in 500 Hz */
#define CLK_CON1 REG32(0x001E0010u)
#define WLA19    REG32(0x001E194Cu)      /* bit 16: full gain of the input amplifier; 17-18: its current, 3 or 2 */
#define WLA22    REG32(0x001E1958u)      /* bits 1-4: a gain, 0 to 8; 26-31: the oscillator's bank */
#define WLA23    REG32(0x001E195Cu)      /* bit 0: the bank's top bit; 7-10: the divider, a quarter of it */
#define WLA24    REG32(0x001E1960u)      /* bit 14: on again after a change; 19 and 25: the window check */
#define WLA26    REG32(0x001E1968u)
#define WLA27    REG32(0x001E196Cu)
#define WLA30    REG32(0x001E1978u)      /* bits 5-6: 0 locked, 2 the bank is too high, 1 too low */
#define FM_ADC   REG32(0x001F1708u)      /* bits 24-31: the level, about a dB each */
#define FM_CRAM  REG32(0x001F1718u)
#define FM_DRAM  REG32(0x001F1720u)
#define FM_VCO   REG32(0x001F1750u)
#define WINDOW   (1u << 25 | 1u << 19)
#define MHZ      2000u                   /* in the tuner's units */
#define IF_U     4286u                   /* the receiver's intermediate frequency, 2143 kHz */
#define F_MIN    6550000u
#define F_MAX    19000000u

static uint32_t s_bank_x;                /* the oscillator frequency the bank was chosen for, 0: none */
static uint8_t  s_bank;

static void wait_us(uint32_t us)         /* real time: SYSTEM_DelayUs counts loops, which the fast clock makes shorter */
{
	uint32_t from = SYSTEM_Raw(), n = SYSTEM_TicksPerSec() / 1000u * us / 1000u + 1u;

	while (SYSTEM_Raw() - from < n)
		;
}

static void vco(uint32_t bank, uint32_t x)
{
	uint32_t n = x / (48u * MHZ), r = x % (48u * MHZ), hi = (r << 12) / (48u * MHZ), frac;

	frac = hi << 12 | (((r << 12) % (48u * MHZ)) << 3) / (48u * MHZ / 512u);
	WLA22 = (WLA22 & 0x03FFFFFFu) | bank << 26;
	WLA23 = (WLA23 & ~1u) | (bank >> 6 & 1u);
	WLA26 = (WLA26 & ~0xFFF0u) | (n << 4 & 0xFFF0u);
	WLA27 = (WLA27 & 0xFF000000u) | frac;
	FM_VCO = n << 24 | frac;
	WLA24 &= ~0x4000u;
	wait_us(3);
	WLA24 |= 0x4000u;
	wait_us(100);
}

static uint32_t window(uint32_t bank, uint32_t x)
{
	uint32_t v;

	vco(bank, x);
	v = WLA30 | WLA30 | WLA30;
	return v >> 5 & 3u;
}

/* The bank whose window x is deepest in: about 50 ms. blowfang found 128 banks that together cover 3.77 to 4.61 GHz. */
static bool bank_search(uint32_t x)
{
	int best = -1;

	WLA24 |= WINDOW;
	wait_us(10);
	if (window(64, 3000u * MHZ) != 2u || window(64, 5000u * MHZ) != 1u) {
		WLA24 &= ~WINDOW;
		return false;                    /* the check doesn't tell */
	}
	for (uint32_t b = 0; b < 128u; b++) {
		int d = 0;

		if (window(b, x))
			continue;
		while (d < 8 && !window(b, x - (uint32_t)(d + 1) * 2u * MHZ) && !window(b, x + (uint32_t)(d + 1) * 2u * MHZ))
			d++;
		if (d > best) {
			best = d;
			s_bank = (uint8_t)b;
		}
	}
	WLA24 &= ~WINDOW;
	wait_us(10);
	return best >= 0;
}

static bool tune(uint32_t f)
{
	uint32_t lo = (f + 25u) / 50u - IF_U, dy = 0, far = 0xFFFFFFFFu, x;

	for (uint32_t d = 6; d <= 15u; d++) {
		uint32_t v = 4u * d * lo, a = v > 4130u * MHZ ? v - 4130u * MHZ : 4130u * MHZ - v;
		if (v >= 3780u * MHZ && v <= 4600u * MHZ && a < far) {
			far = a;
			dy = d;
		}
	}
	if (!dy)
		return false;
	x = 4u * dy * lo;
	if (!s_bank_x || (x > s_bank_x ? x - s_bank_x : s_bank_x - x) > MHZ) {
		s_bank_x = 0;
		if (!bank_search(x))
			return false;
		s_bank_x = x;
	}
	CLK_CON1 = (CLK_CON1 & ~0xC00000u) | 0x400000u;   /* intermediate frequency 2143 kHz */
	FM_ADC = (FM_ADC & ~0xCu) | 4u;
	WLA23 = (WLA23 & ~(0x38F00000u | 0x780u)) | 0x10200000u | dy << 7;
	WLA24 = (WLA24 & ~0x103FB8u) | 0x100620u;
	vco(s_bank, x);
	return true;
}

/* blowfang's n5: 64 taps, two in a word, the other half is the mirror. Passes 5 kHz either side, 3 dB down at 14, closed from 24. The
 * library's own (78 kHz) is loaded anew whenever the FM receiver is started. */
static void narrow_filter(void)
{
	static const uint32_t N5[16] = {
		0xFFC1FF5Au, 0xFFB4FFB9u, 0xFFB3FFB1u, 0xFFC6FFB9u, 0xFFF4FFD9u, 0x00410016u, 0x00B10075u, 0x014400F6u,
		0x01F30198u, 0x02B80254u, 0x0385031Eu, 0x044E03EBu, 0x050204ABu, 0x05940550u, 0x05F805CCu, 0x06240615u
	};
	uint32_t adc = FM_ADC;

	FM_ADC = 0;
	wait_us(2);
	for (unsigned i = 0; i < 256u; i++) {
		FM_DRAM = 0;
		wait_us(1);
	}
	for (unsigned i = 0; i < 16u; i++) {
		FM_CRAM = N5[i];
		wait_us(1);
	}
	FM_ADC = adc;
}

#define SAR_CON  REG32(0x001E3100u)
#define DAC_MUX  REG32(0x001E19ECu)
#define DAC_DRV  REG32(0x001E19C4u)
#define OTHER1   REG32(0x001E0044u)
#define OTHER2   REG32(0x001E1910u)
#define OTHER3   REG32(0x001E1964u)
#define RIGHT    (1u << 25 | 1u << 21)
#define WORD15   0x0F4Au
#define REST     ((414 - 512) * 16)

static const Tlog_t *s_log;
static const char   *s_why;
static uint32_t      s_clock;            /* the second of the day at power-on, + 1; 0 not set */
static void t_log(const char *line) { s_log->put(line); }

/* ------------------------------------------------------------------ time */
static uint32_t now_ms(void) { return gAppsUptimeMs; }

static uint32_t minute_at(uint32_t up_s) { return (s_clock - 1u + up_s) % 86400u / 60u; }

static void clock_set(uint32_t sec)      /* the second of the day it is now */
{
	Kept_t *k = &s_b->k;

	s_clock = (sec % 86400u + 86400u - gAppsUptimeMs / 1000u % 86400u) % 86400u + 1u;
	for (unsigned i = 0; i < k->nlog; i++)
		if (k->log[i].session == k->session)
			k->log[i].min = (uint16_t)(minute_at(k->log[i].up_s) + 1u);
	s_dirty = true;
}

/* ------------------------------------------------------------------ stored */
#define KEY 0x32544F54u                  /* "TOT2" */
_Static_assert(sizeof(Kept_t) <= 4076u, "what the system keeps for an app");
static uint32_t s_try_at;

static void store(void)
{
	const StorageFeature_t *st = (const StorageFeature_t *)SYS_Feature(SYS_FEATURE_STORE, 1);

	s_try_at = gAppsUptimeMs + 5500u;    /* one save in 5 s */
	s_b->k.magic = KEY;
	if (st && st->save(KEY, &s_b->k, sizeof s_b->k))
		s_dirty = false;
}

static void load(void)
{
	const StorageFeature_t *st = (const StorageFeature_t *)SYS_Feature(SYS_FEATURE_STORE, 1);
	Kept_t *k = &s_b->k;

	if (!st || st->load(KEY, k, sizeof *k) != sizeof *k || k->magic != KEY || k->nset > SETS || k->nlog > LOGS)
		memset(k, 0, sizeof *k);
	for (unsigned i = 0; i < k->nlog; i++)
		if (k->log[i].set >= k->nset)
			k->nlog = 0;
	for (unsigned i = 0; i < k->nset; i++)
		k->set[i].name[NAME] = 0;
	k->session++;
}

/* ------------------------------------------------------------------ the two receivers */
#define NONE     2u                      /* no channel */
#define GOOD_PC  33u                     /* hiss up to here with the main one on VHF: pages are read for certain (to 45 % in made-up tests) */
#define ANY_PC   12u                     /* ... and here: also with the main one on UHF, which costs it about 10 dB */
#define FAIR_PC  45u
#define UHF_FROM 24000000u               /* the main receiver's other way in */
#define TUNE_MS  60u                     /* the main one after tuning, before its noise reading counts */
#define TURN_MS  160u                    /* on one of two channels while nothing is there */
#define TEST_MS  3000u                   /* of signal: enough to tell how well the second one gets it */
#define SIGNAL   50u                     /* the main one's noise reading: 61 empty, 32 scratchy, 19 clear on a radio */

enum { S_OFF, S_EMPTY1, S_EMPTY2, S_RUN, S_FAIL };
static struct {
	uint8_t  step, second, parked, nmain, mains[2];   /* second, parked: the channel there; mains: all that the main one has to do */
	bool     probing, in, af, here, fm;  /* here: a signal on the main one where it is parked */
	uint32_t at, turn_at, here_at, since, tone_at, test_ms, test_at;
	uint32_t nz_sum, nz_n;
	uint16_t own_bw;
	uint32_t was_drv, was_mux, was1, was2, was3;
	uint8_t  was_p33;
	const char *why;
} r;
static struct { uint8_t on, rx; bool open; uint32_t at, seen; } play;   /* the dispatcher, after a page: on 1 */

static void amp(bool on)                 /* as IO_Amp, which apps don't have: the next one of its calls puts it right again */
{
	if (on)                              /* PB8: the speaker's amplifier */
		GPIOB->OUT |= 1u << 8;
	else
		GPIOB->OUT &= ~(1u << 8);
}

static void af(bool on)                  /* the main receiver's sound, for the sampler */
{
	uint16_t v = (uint16_t)(BK4819_ReadRegister(0x47) & ~0x0F00u);

	BK4819_WriteRegister(0x47, on ? (uint16_t)(v | 0x0100u) : v);
	r.af = on;
}

static void tap_main(const int16_t *x, uint32_t n)   /* in the sampler's interrupt: 32 samples, 24,000 a second */
{
	bool good = (SAR_CON >> 8 & 15u) == 15u;

	if (!good) {                         /* the battery reading had turned it away */
		SAR_CON = WORD15;
		SAR_CON |= 0x10u;
		SAR_CON |= 0x40u;
		s.lost++;
	}
	for (uint32_t i = 0; i < n; i++) {
		if (good)
			s.last = x[i];
		s.mfir[s.mat] = fit(s.last - REST);
		s.mat = (uint8_t)((s.mat + 1u) & 63u);
		if (++s.third == 3u) {
			s.third = 0;
			ring_in(&s.d[MAIN], fir_out(s.mfir, s.mat + 1u, FIR_MAIN));
		}
	}
}

static bool input_start(void)            /* the FM receiver has opened the sound output already */
{
	if (r.in)
		return true;
	if ((DAC_DRV & RIGHT) != RIGHT || !WIRE_Start(tap_main))
		return false;
	r.was_drv = DAC_DRV;
	r.was_mux = DAC_MUX;
	r.was1 = OTHER1;
	r.was2 = OTHER2;
	r.was3 = OTHER3;
	r.was_p33 = P33_Read(4);
	if (r.was_p33 & 1u) P33_Write(4, (uint8_t)(r.was_p33 & ~1u));
	if (r.was1 & 1u << 18) OTHER1 &= ~(1u << 18);
	if (r.was2 & 1u << 6) OTHER2 &= ~(1u << 6);
	if (r.was3 & 1u << 19) OTHER3 &= ~(1u << 19);
	DAC_MUX = (DAC_MUX & ~(0x7Fu << 24)) | 0x71u << 24;
	DAC_DRV = (r.was_drv & ~RIGHT) | 1u << 25;   /* one switch only: an NRFB radio */
	r.in = true;
	return true;
}

static void input_stop(void)
{
	if (!r.in)
		return;
	r.in = false;
	WIRE_Stop();
	DAC_DRV |= r.was_drv & RIGHT;
	DAC_MUX = (DAC_MUX & ~(0x7Fu << 24)) | (r.was_mux & 0x7Fu << 24);
	if (r.was1 & 1u << 18) OTHER1 |= 1u << 18;
	if (r.was2 & 1u << 6) OTHER2 |= 1u << 6;
	if (r.was3 & 1u << 19) OTHER3 |= 1u << 19;
	if (r.was_p33 & 1u) P33_Write(4, r.was_p33);
}

static const char *const RX_NAME[RXS] = { "2ND", "MAIN" };

static void main_gone(void)              /* no signal where the main one is, or it goes elsewhere */
{
	s_d = &s_b->d[MAIN];
	if (r.here)
		idle(gAppsUptimeMs);
	r.here = false;
	s_d = &s_b->d[SECOND];
}

static void park(unsigned ch)            /* the main receiver on a paging channel, the speaker silent */
{
	const Chan_t *c = &s_b->k.ch[ch];

	main_gone();
	if (!r.probing) {
		RADIO_ProbeBegin();
		r.probing = true;
	}
	(void)RADIO_ProbeRssi(c->f, 3000);
	BK4819_WriteRegister(0x43, c->bw ? c->bw : 0x3028u);
	BK4819_WriteRegister(0x51, 0);       /* no sub-audio */
	BK4819_WriteRegister(0x48, 0xB2BF);  /* the same gain always */
	af(true);
	amp(false);
	r.parked = (uint8_t)ch;
	r.turn_at = r.tone_at = gAppsUptimeMs;
}

static void unpark(void)                 /* and back on the user's own channel */
{
	main_gone();
	if (r.af)
		af(false);
	r.parked = NONE;
	if (r.probing)
		RADIO_ProbeEnd();
	r.probing = false;
	amp(true);                           /* as the open FM receiver has it */
}

static char *mhz(char *o, uint32_t f)
{
	o = Put(PutInt(o, (int)(f / 100000u)), ".");
	for (uint32_t d = 10000u; d >= 100u; d /= 10u)
		o = PutInt(o, (int)(f % 100000u / d % 10u));
	return o;
}

static bool reachable(uint32_t f) { return f >= F_MIN && f <= F_MAX; }

static void plan(void)                   /* which receiver has to do what */
{
	Kept_t *k = &s_b->k;
	uint8_t second = NONE, n = 0;
	bool to_main[2] = { false, false }, uhf;
	char b[60], *o;

	for (unsigned i = 0; i < 2u; i++) {
		const Chan_t *c = &k->ch[i];
		if (!c->f)
			continue;
		if (reachable(c->f) && c->use != USE_MAIN && second == NONE && (c->use == USE_2ND || c->heard != WEAK))
			second = (uint8_t)i;
		else
			to_main[i] = true;
	}
	if (second != NONE && k->ch[second].use == AUTO) {
		const Chan_t *c = &k->ch[second];
		uhf = to_main[second ^ 1u] ? k->ch[second ^ 1u].f >= UHF_FROM : APP_Vfo()->freq >= UHF_FROM;
		to_main[second] = c->heard == UNKNOWN || (c->heard == GOOD_VHF && uhf);
	}
	for (uint8_t i = 0; i < 2u; i++)
		if (to_main[i])
			r.mains[n++] = i;
	r.nmain = n;
	if (r.second != second) {
		s_d = &s_b->d[SECOND];
		idle(gAppsUptimeMs);
		s_run = false;
		s_x.ms = s_y.ms = 0;
		r.second = second;
		if (second != NONE && !tune(k->ch[second].f)) {
			t_log("2ND DOES NOT TUNE THERE");
			k->ch[second].heard = WEAK;
			if (k->ch[second].use == USE_2ND)
				k->ch[second].use = AUTO;
			r.second = NONE;
			plan();
			return;
		}
		s.nz = s.ref = s.base;
		s.open = false;
		resume();
	}
	r.test_ms = r.nz_sum = r.nz_n = 0;
	if (!n) {
		input_stop();
		unpark();
	} else {
		if (!input_start())
			r.why = "AUDIO INPUT IN USE";
		if (r.parked == NONE || (r.parked != r.mains[0] && (n < 2u || r.parked != r.mains[1])))
			park(r.mains[0]);
	}
	for (unsigned i = 0; i < 2u; i++)
		if (k->ch[i].f) {
			o = mhz(Put(PutInt(Put(b, "CH "), (int)i + 1), " "), k->ch[i].f);
			o = Put(o, second == i ? to_main[i] ? " 2ND+MAIN" : " 2ND" : " MAIN");
			Put(o, n == 2u && to_main[i] ? " BY TURNS" : "");
			t_log(b);
		}
}

static void tested(void)                 /* a channel was heard by both for long enough */
{
	Chan_t *c = &s_b->k.ch[r.second];
	uint32_t pc = r.nz_n ? r.nz_sum / r.nz_n * 1600u / s.base : 100u;
	char b[60];

	c->hiss = (uint8_t)(pc > 100u ? 100u : pc);
	c->heard = pc <= ANY_PC ? GOOD : pc <= FAIR_PC ? GOOD_VHF : WEAK;
	Put(PutInt(Put(mhz(Put(b, "2ND ON "), c->f), " HISS "), c->hiss), c->heard == GOOD ? "% GOOD" : c->heard == GOOD_VHF ? "% GOOD, NOT WITH UHF" : "% TOO WEAK");
	t_log(b);
	s_dirty = true;
	plan();
}

static void counts(bool take)            /* the second one's hiss while the main one has a signal there */
{
	uint32_t sum = s.nz_sum, n = s.nz_n;

	s.nz_sum = s.nz_n = 0;
	if (take) {
		r.nz_sum += sum;
		r.nz_n += n;
	}
}

static void main_tick(void)              /* parked */
{
	uint32_t now = gAppsUptimeMs;
	bool there, tone;

	if (r.in && (DAC_DRV & 1u << 21))
		DAC_DRV = (DAC_DRV & ~RIGHT) | 1u << 25;   /* the system opened its sound output anew */
	amp(false);
	if (now - r.turn_at < TUNE_MS)
		return;
	there = (BK4819_ReadRegister(0x65) & 0x7Fu) < SIGNAL;
	s_d = &s_b->d[MAIN];
	s_d->weak = false;
	if (there) {
		r.here_at = now;
		if (!r.here) {
			idle(now);
			resume();
			r.here = true;
			r.since = r.tone_at = r.test_at = now;
			counts(false);
		}
	} else if (r.here && now - r.here_at > 300u) {
		main_gone();
		r.turn_at = now - TURN_MS;
	}
	if (r.here) {
		listen();
		s_d->hop_at = now;
	} else
		idle(now);
	tone = s_run || s_x.ms || s_y.ms;
	s_d = &s_b->d[SECOND];
	if (play.on)                         /* a page just now */
		return;
	if (tone)
		r.tone_at = now;
	if (r.here && r.parked == r.second && s_b->k.ch[r.second].heard == UNKNOWN && there && now - r.since > 300u) {
		if (now - r.test_at < 50u) {     /* without the gaps */
			r.test_ms += now - r.test_at;
			counts(true);
		}
		r.test_at = now;
		if (r.test_ms >= TEST_MS) {
			tested();
			return;
		}
	}
	counts(false);
	if (r.nmain < 2u)
		return;
	if (!r.here ? now - r.turn_at >= TURN_MS : !tone && now - r.tone_at > 5000u) {   /* only talk: a look at the other one, every 5 s */
		park(r.mains[0] == r.parked ? r.mains[1] : r.mains[0]);
	}
}

static void second_tick(void)
{
	s_d = &s_b->d[SECOND];
	s_d->weak = s.nz * 10u > s.ref * 3u;
	if (r.second != NONE && s.open) {
		listen();
		s_d->hop_at = gAppsUptimeMs;
	} else {
		idle(gAppsUptimeMs);
		resume();
	}
}

static bool fm_start(void)
{
	FMRX_SetVolume(13);
	if (!FMRX_Open(98000, FMRX_DAC | FMRX_RX | FMRX_FAST)) {
		r.why = FMRX_TooFast() ? "WRONG CLOCK" : "AUDIO OUTPUT IN USE";
		FMRX_Close();
		SYSTEM_SetTicksPerSec(0);
		FMRX_BeepPrepare();
		return false;
	}
	r.fm = true;
	FMRX_Tap(tap);
	narrow_filter();
	s_bank_x = 0;
	return true;
}

static void fm_stop(void)
{
	if (!r.fm)
		return;
	r.fm = false;
	(void)FMRX_Tune(98000);              /* the library's own settings back in the tuner */
	FMRX_Close();
	SYSTEM_SetTicksPerSec(0);
	FMRX_BeepPrepare();                  /* the key beeps again */
}

/* While the empty frequencies are measured, Timer 1, which the sampler has afterwards, tells how long the FM receiver's blocks and the
 * system's ticks really are: 375,000 a second from the crystal. */
#define T1_CON REG32(0x001E0500u)
#define T1_CNT REG32(0x001E0504u)
#define T1_PRD REG32(0x001E0508u)

static void timing_start(void)
{
	T1_CON = 1u << 14;
	T1_CNT = 0;
	T1_PRD = 0xFFFFu;
	T1_CON = 1u | 2u << 2 | 3u << 4;
	s.t_sum = s.t_n = 0;
	s.timing = true;
}

static void timing_end(void)
{
	char b[60];
	uint32_t n, sum, rate = 0;

	s.timing = false;
	T1_CON = 1u << 14;
	n = s.t_n;
	sum = s.t_sum;
	if (n > 400u && sum)
		rate = (uint32_t)((uint64_t)(n - 1u) * 512u * 375000u / sum);
	if (rate > 590000u && rate < 620000u)
		s.step = (uint32_t)((uint64_t)65536u * 8000u * 16u / rate);
	Put(PutInt(Put(PutInt(Put(b, "2ND RATE "), (int)rate), " EMPTY "), (int)(s.base / 16u)), s.step == 65536u * 8000u / (RATE_2ND / 16u) ? " RATE NOT USED" : "");
	t_log(b);
}

static void receivers(void)              /* every tick */
{
	static const int32_t AWAY[2] = { 73000, -61000 };   /* 10 Hz: surely next to a channel, whatever it is */
	uint32_t now = gAppsUptimeMs, t = now - r.at, f;

	if (r.fm)
		BCAST_ClockCheck();
	switch (r.step) {
	case S_OFF:
		if (t < 200u)                    /* the picture first; what ran in the background has let go of the sound by then */
			return;
		if (!fm_start()) {
			if (t > 3000u) {
				r.step = S_FAIL;
				t_log(r.why);
			}
			return;
		}
		timing_start();
		/* fall through */
	case S_EMPTY1:
	case S_EMPTY2:
		if (r.step != S_OFF) {
			if (t < 300u) {
				counts(false);
				return;
			}
			if (t < 1000u)
				return;
			r.nz_sum = r.nz_n = 0;
			counts(true);
			f = r.nz_n ? r.nz_sum / r.nz_n * 16u : 0;
			if (r.step == S_EMPTY1 || f > s.base)
				s.base = f < 800u * 16u ? 800u * 16u : f;
			if (r.step == S_EMPTY2) {
				timing_end();
				r.step = S_RUN;
				plan();
				return;
			}
		}
		f = reachable(s_b->k.ch[0].f) ? s_b->k.ch[0].f : reachable(s_b->k.ch[1].f) ? s_b->k.ch[1].f : 15500000u;
		f = (uint32_t)((int32_t)f + AWAY[r.step == S_EMPTY1]);
		(void)tune(f > F_MAX ? F_MAX : f < F_MIN ? F_MIN : f);
		r.step++;
		r.at = now;
		return;
	case S_RUN:
		second_tick();
		if (r.parked != NONE && !play.on)
			main_tick();
		else
			counts(false);
		s_d = &s_b->d[SECOND];
		return;
	default:
		return;
	}
}

/* ------------------------------------------------------------------ the alert */
enum { P_LOG, P_ALL, P_OPT, P_ITEM, P_NAME, P_TIME, P_RAW, P_TEST, P_ALERT };
enum { IDLE, BEEPS, PLAYS };             /* play.on */
static uint8_t  s_page, s_back, s_row, s_item, s_digits, s_opt, s_beeps, s_ncalled, s_called[4];
static bool     s_blink;
static uint16_t s_scroll;
static uint32_t s_typed;
static uint8_t  s_sel, s_top;            /* chosen, and the first shown */
static uint32_t s_ask, s_next, s_called_at;
static uint32_t s_shown[10];
static TextEntry_t s_text;
static char     s_name[NAME + 1];

static void frame(void);

static void alarm(unsigned rx)           /* the main receiver's sound off, and six beeps: 0.8 s */
{
	if (play.open)
		RADIO_ProbeListen(0);
	play.open = false;
	input_stop();
	if (!r.probing) {
		RADIO_ProbeBegin();
		r.probing = true;
	}
	if (r.af)
		af(false);
	s.loud = false;
	play.on = BEEPS;
	play.rx = (uint8_t)rx;
	play.at = gAppsUptimeMs;
	s_beeps = 0;
	APP_Notify();
}

static void play_end(const char *why)
{
	if (why)
		t_log(why);
	s.loud = false;
	s.beep = 0;
	if (play.open)
		RADIO_ProbeListen(0);
	play.open = false;
	play.on = IDLE;
	if (r.step != S_RUN)
		return;
	if (r.nmain) {
		unsigned ch = r.parked != NONE ? r.parked : r.mains[0];
		(void)input_start();
		park(ch);
		s_d = &s_b->d[MAIN];
		idle(gAppsUptimeMs);
		if (s_run && s_eaten)            /* the tone that set it off may still sound */
			s_run = false;
		s_eat_until = s_hop + 25u;
		resume();
		s_d = &s_b->d[SECOND];
	} else
		unpark();
}

static void play_tick(void)
{
	uint32_t now = gAppsUptimeMs;
	bool there;

	if (!play.on)
		return;
	amp(true);
	if (play.on == BEEPS) {
		if (now - play.at < (s_beeps ? 130u : 60u))
			return;
		play.at = now;
		if (s_beeps < 6u) {
			s.beep = (uint32_t)((uint64_t)(s_beeps++ & 1u ? 1500u : 1000u) * 0x100000000ull / 37600u);
			return;
		}
		s.beep = 0;
		play.on = PLAYS;
		play.seen = now - 300u;
		if (play.rx == SECOND && r.second != NONE)
			s.loud = true;
		else if (play.rx == SECOND || r.parked == NONE) {
			play_end(0);
			return;
		}
	}
	there = play.rx == SECOND ? s.there : (BK4819_ReadRegister(0x65) & 0x7Fu) < SIGNAL;
	if (there)
		play.seen = now;
	if (play.rx == MAIN && play.open != (now - play.seen < 300u)) {   /* a squelch */
		play.open = !play.open;
		if (play.open) {
			Vfo_t *v = (Vfo_t *)(uintptr_t)APP_Vfo();
			const Chan_t *c = &s_b->k.ch[r.parked];
			Modulation_t m = v->mod;
			v->mod = MOD_FM;             /* an own channel on AM would have it heard as AM */
			RADIO_ProbeListen(c->f);
			v->mod = m;
			BK4819_WriteRegister(0x43, c->bw ? c->bw : 0x3028u);
		} else
			RADIO_ProbeListen(0);
	}
	if (now - play.seen > 1500u || now - play.at > 90000u)
		play_end("PLAY ENDED");
}

static void log_page(const Set_t *s, const char *how)
{
	char b[80], *o = put_tone(Put(b, "PAGE "), s->a);

	if (s->b)
		o = put_tone(Put(o, " "), s->b);
	o = Put(Put(Put(Put(o, " "), how), " "), RX_NAME[s_d == &s_b->d[MAIN]]);
	Put(Put(o, s->alert ? " ALERT " : " "), s->name);
	t_log(b);
}

static void page_heard(unsigned set, bool fresh)
{
	Kept_t *k = &s_b->k;
	Set_t *s = &k->set[set];
	uint32_t up = gAppsUptimeMs / 1000u;

	for (unsigned i = k->nlog; i && !fresh; i--) {   /* the page is often sent twice, and both receivers may have it */
		const Log_t *l = &k->log[i - 1u];
		if (l->session == k->session && l->set == set && up - l->up_s < SAME_MS / 1000u) {
			log_page(s, "REPEAT");
			return;
		}
	}
	if (k->nlog >= LOGS) {
		for (unsigned i = 1; i < LOGS; i++)
			k->log[i - 1u] = k->log[i];
		k->nlog--;
	}
	k->log[k->nlog++] = (Log_t){ up, (uint16_t)(s_clock ? minute_at(up) + 1u : 0), (uint8_t)set, k->session };
	if (s->count < 255u)
		s->count++;
	s_dirty = true;
	log_page(s, fresh ? "NEW" : "KNOWN");
	if (s_page == P_LOG && s_sel)        /* the choice stays on its line */
		s_sel++;
	if (!s->alert)
		return;
	for (unsigned i = 3; i; i--)
		s_called[i] = s_called[i - 1u];
	s_called[0] = (uint8_t)set;
	s_ncalled = s_ncalled < 4u ? (uint8_t)(s_ncalled + 1u) : 4u;
	s_called_at = up;
	alarm(s_d == &s_b->d[MAIN] ? MAIN : SECOND);
	if (s_page != P_NAME && s_page != P_TIME) {   /* typing goes on; it is shown after */
		s_page = P_ALERT;
		frame();
	}
}

/* ------------------------------------------------------------------ the screen: a row a tick, and only when it changed */
static char *put_n(char *o, const char *s, unsigned n)
{
	while (n-- && *s)
		*o++ = *s++;
	*o = 0;
	return o;
}

static char *put_2(char *o, unsigned v)
{
	*o++ = (char)('0' + v / 10u % 10u);
	*o++ = (char)('0' + v % 10u);
	*o = 0;
	return o;
}

static char *put_min(char *o, unsigned m) { return put_2(Put(put_2(o, m / 60u), ":"), m % 60u); }

static char *put_10(char *o, unsigned v) { return PutInt(Put(PutInt(o, (int)(v / 10u)), "."), (int)(v % 10u)); }

static char *pad(char *o, const char *b, unsigned n)
{
	while (o < b + n)
		*o++ = ' ';
	*o = 0;
	return o;
}

static char *put_who(char *o, const Set_t *s)
{
	if (s->name[0])
		return Put(o, s->name);
	o = put_10(o, s->a);
	return s->b ? put_10(Put(o, " "), s->b) : Put(o, " SINGLE");
}

static char *put_when(char *o, const Log_t *l)   /* 5 characters: 17:42, or how long ago */
{
	uint32_t ago = gAppsUptimeMs / 1000u - l->up_s;

	if (l->session != s_b->k.session)
		return l->min ? put_min(o, l->min - 1u) : Put(o, "OLD");
	if (ago >= 86400u)
		return Put(PutInt(o, (int)(ago / 86400u)), "D");
	if (l->min)
		return put_min(o, l->min - 1u);
	if (ago >= 5940u)
		return Put(PutInt(o, (int)(ago / 3600u)), "H");
	return Put(PutInt(o, (int)(ago / 60u)), "M");
}

static void put_row(unsigned r, const char *b, uint16_t color)
{
	uint32_t h = 2166136261u ^ color;

	for (const char *c = b; *c; c++)
		h = (h ^ (uint8_t)*c) * 16777619u;
	h = h ? h : 1u;
	if (s_shown[r] == h)
		return;
	s_shown[r] = h;
	Print((int)r, b, color);
}

static unsigned items(void) { return s_page == P_ALL ? s_b->k.nset : s_b->k.nlog; }

static unsigned set_at(unsigned i)       /* what a line of the list is about */
{
	return s_page == P_ALL ? i : s_b->k.log[s_b->k.nlog - 1u - i].set;
}

static unsigned tone_on(void)            /* the receiver that has a tone now, or RXS */
{
	unsigned x = RXS;

	for (unsigned i = 0; i < RXS; i++) {
		s_d = &s_b->d[i];
		if (s_run && (s_last - s_first) * HOP_MS >= 2u * RAW_MS && steady() >= STEADY_WEAK)
			x = i;
	}
	s_d = &s_b->d[SECOND];
	return x;
}

static uint16_t row_channel(unsigned i, char *o)   /* 21 characters: which receiver has it */
{
	const Chan_t *c = &s_b->k.ch[i];
	bool second = r.second == i, mains = false;

	for (unsigned k = 0; k < r.nmain; k++)
		mains |= r.mains[k] == i;
	if (!c->f) {
		Put(PutInt(o, (int)i + 1), i ? " NO 2ND CHANNEL" : " NO PAGING CHANNEL");
		return COLOR_DIM;
	}
	o = Put(mhz(Put(PutInt(o, (int)i + 1), " "), c->f), " ");
	if (r.step != S_RUN)
		return COLOR_DIM;
	if (second && mains && c->heard == UNKNOWN)
		o = Put(o, "TESTING 2ND");
	else
		o = Put(o, second ? mains ? "2ND+MAIN" : "2ND" : "MAIN");
	if (second && !mains && c->hiss && c->hiss > GOOD_PC)
		Put(o, " WEAK");
	return (second && s.open) || (r.here && r.parked == i) ? COLOR_RX : COLOR_INFO;
}

static uint16_t state(char *o)           /* what it costs, or what is going on */
{
	unsigned x;

	if (r.why || r.step != S_RUN) {
		Put(o, r.why ? r.why : "STARTING");
		return COLOR_WARN;
	}
	if (play.on) {
		Put(o, "PLAYING  EXIT: STOP");
		return COLOR_RX;
	}
	if ((x = tone_on()) != RXS) {
		s_d = &s_b->d[x];
		Put(Put(put_10(Put(o, "TONE "), pitch()), " HZ "), RX_NAME[x]);
		s_d = &s_b->d[SECOND];
		return COLOR_ACCENT;
	}
	if (!s_b->k.ch[0].f && !s_b->k.ch[1].f) {
		Put(o, "SET ONE IN SETUP");
		return COLOR_WARN;
	}
	Put(mhz(o, APP_Vfo()->freq), r.nmain ? " NOT HEARD" : " STILL HEARD");
	return r.nmain ? COLOR_WARN : COLOR_DIM;
}

static void row_list(unsigned row, char *b, uint16_t *color)
{
	const Kept_t *k = &s_b->k;
	unsigned i = s_top + row - 3u, n = items();
	char *o = b;

	if (row < 2u)
		*color = row_channel(row, b);
	else if (row == 2u)
		*color = state(b);
	else if (row == 9) {
		if (s_page == P_ALL)
			Put(o, "MENU OPEN V/M SETUP");
		else
			Put(o, s_clock ? "MENU OPEN  V/M LIST" : "0 CLOCK  MENU OPEN");
		*color = COLOR_DIM;
	} else if (!n) {
		if (row == 5u)
			Put(o, s_page == P_ALL ? "NO SAVED TONES" : "NO PAGES RECEIVED");
		*color = COLOR_DIM;
	} else if (i < n) {
		const Set_t *s = &k->set[set_at(i)];
		o = Put(o, i == s_sel ? ">" : " ");
		if (s_page == P_ALL)
			put_who(Put(o, s->alert ? "* " : "  "), s);
		else
			put_who(pad(put_when(o, &k->log[k->nlog - 1u - i]), b, 7), s);
		*color = i == s_sel ? COLOR_TEXT : s->alert ? COLOR_TX : s->name[0] ? COLOR_INFO : COLOR_DIM;
	}
}

enum { O_F1, O_R1, O_F2, O_R2, O_AGAIN, O_CLOCK, O_TONES, O_TEST, O_ALL };

static void row_opt(unsigned row, char *b, uint16_t *color)
{
	static const char *const USE[] = { "AUTO", "2ND", "MAIN" };
	const Chan_t *c = &s_b->k.ch[row >> 1 & 1u];
	char *o = Put(b, row == s_opt ? ">" : " ");

	*color = row == s_opt ? COLOR_TEXT : COLOR_INFO;
	switch (row) {
	case O_F1:
	case O_F2:
		o = Put(PutInt(Put(o, "CH "), (int)(row / 2u) + 1), "  ");
		if (s_digits && row == s_opt) {
			for (unsigned i = 0, d = 100000u; i < 6u; i++, d /= 10u) {
				if (i == 3u)
					o = Put(o, ".");
				o = i < s_digits ? PutInt(o, (int)(s_typed / d % 10u)) : Put(o, "-");
			}
			*color = COLOR_WARN;
		} else if (c->f)
			mhz(o, c->f);
		else
			Put(o, "NONE");
		break;
	case O_R1:
	case O_R2:
		o = Put(Put(o, " RECEIVER "), USE[c->use]);
		if (c->f && c->use == AUTO && reachable(c->f) && c->heard != UNKNOWN)
			Put(PutInt(Put(o, " "), c->hiss), "%");
		break;
	case O_AGAIN: Put(o, "TEST 2ND AGAIN"); break;
	case O_CLOCK: Put(o, "SET CLOCK"); break;
	case O_TONES: Put(o, "MEASURED TONES"); break;
	case O_TEST:  Put(o, "TEST LOG"); break;
	case 8:
		b[0] = 0;
		*color = COLOR_DIM;
		if (s_opt == O_F1 || s_opt == O_F2) {
			if (s_b->k.ch[s_opt / 2u].f)
				Put(b, "0-9 KHZ  MENU: NONE");
			else
				Put(mhz(Put(b, "0-9  MENU: "), APP_Vfo()->freq), "");
		} else if (s_opt == O_R1 || s_opt == O_R2)
			Put(b, "%: HISS, UP TO 45 OK");
		break;
	default: Put(b, "MENU SELECT  V/M LOG"); *color = COLOR_DIM; break;
	}
}

static unsigned log_cut(const char *s)    /* how much of a line fits next to the time, whole words */
{
	unsigned n = 0, c = 0;

	for (; s[n] && n < 15u; n++)
		if (s[n] == ' ')
			c = n;
	return s[n] && s[n] != ' ' && c ? c : n;
}

/* The test log, the newest at the bottom: two rows each, the time in the first */
static void row_test(unsigned r, char *b, uint16_t *color)
{
	uint32_t n = s_log->next(), t;
	const LogLine_t *l;
	char *o = b;

	*color = COLOR_DIM;
	if (r == 9u) {
		Put(o, "UP/DN SCROLL  EXIT");
		return;
	}
	if (r == 8u)
		return;
	l = n >= s_scroll + 4u - r / 2u ? s_log->get(n - s_scroll - 4u + r / 2u) : 0;
	if (!l) {
		if (r == 0u && !n)
			Put(o, "NO ENTRIES");
		return;
	}
	if (r & 1u) {
		n = log_cut(l->text);
		put_n(o, l->text + n + (l->text[n] == ' '), 21);
		*color = COLOR_TEXT;
		return;
	}
	t = l->ms / 1000u;
	put_n(Put(put_2(Put(put_2(o, t / 60u % 60u), ":"), t % 60u), " "), l->text, (int)log_cut(l->text));
	*color = COLOR_INFO;
}

static void row_item(unsigned r, char *b, uint16_t *color)
{
	const Kept_t *k = &s_b->k;
	const Set_t *s = &k->set[s_item];
	char *o = b;

	switch (r) {
	case 0: Put(o, s->name[0] ? s->name : "UNNAMED"); *color = s->name[0] ? COLOR_ACCENT : COLOR_DIM; break;
	case 1: Put(put_10(pad(put_10(Put(o, s->b ? "A  " : "   "), s->a), b, 10), s->a_ds), " S"); break;
	case 2:
		if (s->b)
			Put(put_10(pad(put_10(Put(o, "B  "), s->b), b, 10), s->b_ds), " S");
		else
			Put(o, "SINGLE LONG TONE");
		break;
	case 3:
		o = PutInt(Put(o, "COUNT "), s->count);
		for (unsigned i = k->nlog; i; i--)
			if (k->log[i - 1u].set == s_item) {
				put_when(Put(o, "  LAST "), &k->log[i - 1u]);
				break;
			}
		*color = COLOR_DIM;
		break;
	case 5: Put(o, "1  EDIT NAME"); break;
	case 6: Put(o, s->alert ? "2  ALERT: ON" : "2  ALERT: OFF"); *color = s->alert ? COLOR_RX : COLOR_TEXT; break;
	case 7: Put(o, "3  TEST ALERT"); break;
	case 8:
		if ((int32_t)(s_ask - gAppsUptimeMs) > 0) {
			Put(o, "9 AGAIN: DELETE");
			*color = COLOR_WARN;
		} else
			Put(o, "9  DELETE (TWICE)");
		break;
	case 9: Put(o, "EXIT BACK"); *color = COLOR_DIM; break;
	default: break;
	}
}

static void row_name(unsigned r, char *b, uint16_t *color)
{
	switch (r) {
	case 1: put_who(b, &(Set_t){ .a = s_b->k.set[s_item].a, .b = s_b->k.set[s_item].b }); *color = COLOR_DIM; break;
	case 3: TEXT_Line(&s_text, b, 21); *color = COLOR_ACCENT; break;
	case 5: Put(Put(b, "INPUT MODE: "), TEXT_ModeName(&s_text)); break;
	case 6: Put(b, "#  CHANGE MODE"); *color = COLOR_DIM; break;
	case 7: Put(b, "*  DELETE"); *color = COLOR_DIM; break;
	case 9: Put(b, "MENU SAVE  EXIT BACK"); *color = COLOR_DIM; break;
	default: break;
	}
}

static void row_time(unsigned r, char *b, uint16_t *color)
{
	if (r == 2)
		Put(b, "ENTER CURRENT TIME");
	else if (r == 4) {
		static const char *const EMPTY = "--:--";
		unsigned v = s_typed;
		b = Put(Put(b, "       "), EMPTY) - 5;
		for (int i = (int)s_digits - 1; i >= 0; i--, v /= 10u)
			b[i + (i > 1)] = (char)('0' + v % 10u);
		*color = COLOR_ACCENT;
	} else if (r == 6) {
		Put(b, "HHMM, 24-HOUR");
		*color = COLOR_DIM;
	} else if (r == 9) {
		Put(b, "EXIT BACK");
		*color = COLOR_DIM;
	}
}

static void row_raw(unsigned r, char *b, uint16_t *color)
{
	if (r < 9u) {
		if (r < s_nraw) {
			const Raw_t *t = &s_b->raw[(s_nraw - 1u - r) % RAWS];
			uint32_t ago = (gAppsUptimeMs - t->at) / 1000u;
			char *o = pad(put_10(b, t->f), b, 8);
			o = pad(Put(put_10(o, (t->ms + 5u) / 10u), " S"), b, 15);
			Put(ago < 100u ? PutInt(o, (int)ago) : PutInt(o, (int)(ago / 60u)), ago < 100u ? "S" : "M");
		} else if (r == 4u && !s_nraw) {
			Put(b, "NO TONES MEASURED");
			*color = COLOR_DIM;
		}
	} else {
		Put(b, "HZ      LENGTH AGO");
		*color = COLOR_DIM;
	}
}

static void row_alert(unsigned r, char *b, uint16_t *color)
{
	if (r == 0) {
		char *o = Put(b, "PAGE ");
		if (s_clock)
			put_min(Put(o, "AT "), minute_at(s_called_at));
		else
			Put(PutInt(o, (int)((gAppsUptimeMs / 1000u - s_called_at) / 60u)), " MIN AGO");
		*color = COLOR_WARN;
	} else if (r >= 6u && r < 9u) {
		if (r - 5u < s_ncalled)
			put_who(Put(b, "ALSO "), &s_b->k.set[s_called[r - 5u]]);
	} else if (r == 9u) {
		Put(b, "ANY KEY: ACKNOWLEDGE");
		*color = COLOR_DIM;
	} else
		b[0] = 1;                        /* the big name is there */
}

static void big_name(void)               /* in two lines of 10, at a space where there is one */
{
	Set_t *s = &s_b->k.set[s_called[0]];
	char b[32], c[12];
	unsigned n = 0, cut, at;

	put_who(b, s);
	while (b[n])
		n++;
	for (cut = n > 10u ? 10u : n; n > 10u && cut && b[cut] != ' '; cut--)
		;
	cut = cut ? cut : 10u;
	put_n(c, b, cut);
	PrintBig(36, c, COLOR_TX);
	if (n > cut) {
		at = cut + (b[cut] == ' ');
		put_n(c, b + at, 10);
		PrintBig(56, c, COLOR_TX);
	}
}

static void frame(void)
{
	static const char *const RIGHTS[] = { "LOG", "LIST", "SETUP", "", "NAME", "CLOCK", "TONES", "TEST", "" };

	Clear("TONE 2RX", RIGHTS[s_page]);
	memset(s_shown, 0, sizeof s_shown);
	s_row = 0;
	if (s_page == P_ALERT)
		big_name();
}

static void go(unsigned page)
{
	if (s_ncalled && page != P_NAME && page != P_TIME)
		page = P_ALERT;
	if (page <= P_ALL && page != s_page && s_page <= P_ALL)
		s_sel = s_top = 0;
	s_page = (uint8_t)page;
	s_ask = gAppsUptimeMs;
	frame();
}

static void draw(void)
{
	char b[64];
	uint16_t color = COLOR_TEXT;

	if (s_row >= 10u) {
		if ((int32_t)(gAppsUptimeMs - s_next) < 0)
			return;
		s_next = gAppsUptimeMs + 200u;
		s_row = 0;
	}
	if (!s_row && s_page <= P_ALL) {     /* the chosen one on the screen */
		unsigned n = items();
		if (s_sel >= n)
			s_sel = n ? (uint8_t)(n - 1u) : 0;
		if (s_sel < s_top)
			s_top = s_sel;
		if (s_sel > s_top + 5u)
			s_top = (uint8_t)(s_sel - 5u);
	}
	b[0] = 0;
	switch (s_page) {
	case P_OPT:   row_opt(s_row, b, &color); break;
	case P_TEST:  row_test(s_row, b, &color); break;
	case P_ITEM:  row_item(s_row, b, &color); break;
	case P_NAME:  row_name(s_row, b, &color); break;
	case P_TIME:  row_time(s_row, b, &color); break;
	case P_RAW:   row_raw(s_row, b, &color); break;
	case P_ALERT: row_alert(s_row, b, &color); break;
	default:      row_list(s_row, b, &color); break;
	}
	b[21] = 0;
	if (b[0] != 1)
		put_row(s_row, b, color);
	s_row++;
}

/* ------------------------------------------------------------------ over the cable, for tone_out.py: "!app tone", "!app tone set N",
 * "!app tone clock S", "!app tone name N TEXT", "!app tone alert N 0". Every line ends with a checksum, " *HH", as the cable flips bits. */
#if MON_ENABLE
static void send(char *b)
{
	unsigned x = 0;
	char *o = b;

	while (*o)
		x ^= (uint8_t)*o++;
	o = Put(o, " *");
	*o++ = "0123456789ABCDEF"[x >> 4 & 15u];
	*o++ = "0123456789ABCDEF"[x & 15u];
	*o = 0;
	MON_Line(b);
}

static bool word(const char **a, const char *w)
{
	const char *p = *a;

	while (*p == ' ')
		p++;
	while (*w && *p == *w)
		p++, w++;
	if (*w || (*p && *p != ' '))
		return false;
	*a = p;
	return true;
}

static uint32_t number(const char **a)
{
	uint32_t v = 0;

	while (**a == ' ')
		++*a;
	while (**a >= '0' && **a <= '9')
		v = v * 10u + (uint32_t)(*(*a)++ - '0');
	return v;
}

static char *num(char *o, uint32_t v) { return PutInt(Put(o, " "), (int)v); }

#define LIST_KIND "TONE"
#define LIST_MOST SETS
/* ---- A list from the PC (radio_lists.py). This part is the same in MINI SAT, ID SCANNER and TONE OUT. */
/*   list            answers "@list KIND ROWS MOST SAVED *HHHH" */
/*   list get I      "@row I TEXT *HHHH", up to 8 rows from I on */
/*   list begin N    then  list row I TEXT  for each, then  list end CRC : nothing changes before that, or if anything is wrong */
static bool        list_begin(unsigned n);              /* the app's own side of it */
static bool        list_row(const char *text);
static bool        list_end(void);
static unsigned    list_rows(void);
static void        list_text(char *b, unsigned i);
static uint32_t    s_lcrc;
static uint16_t    s_ln, s_lwant;
static bool        s_lopen;

static const char *list_word(const char *s, const char *w)   /* what follows w, or 0 */
{
	while (*w)
		if (*s++ != *w++)
			return 0;
	return *s && *s != ' ' ? 0 : *s ? s + 1 : s;
}

static bool list_num(const char **s, uint32_t *v)      /* a number, and the blank after it */
{
	uint32_t r = 0;
	const char *a = *s;

	for (; **s >= '0' && **s <= '9'; ++*s) {
		if (r > 429496728u)
			return false;
		r = r * 10u + (uint32_t)(**s - '0');
	}
	if (*s == a || (**s && **s != ' '))
		return false;
	if (**s)
		++*s;
	*v = r;
	return true;
}

static bool list_name(char *to, unsigned size, const char *s)   /* the rest of the line: 1 to size - 1 letters the screen has */
{
	unsigned n = 0;

	for (; s[n]; n++) {
		if (n + 1u >= size || s[n] < ' ' || s[n] > '_')
			return false;
		to[n] = s[n];
	}
	to[n] = 0;
	return n && s[0] != ' ' && s[n - 1u] != ' ';
}

static void list_say(char *b)                          /* the cable flips bits: a sum at the end, x = 31 x + letter */
{
	unsigned x = 0;
	char *o = b;

	while (*o)
		x = x * 31u + (uint8_t)*o++;
	o = Put(o, " *");
	for (int k = 12; k >= 0; k -= 4)
		*o++ = "0123456789ABCDEF"[x >> k & 15u];
	*o = 0;
	MON_Line(b);
}

static bool list_line(const char *s)
{
	char b[160];
	uint32_t i;
	const char *a = list_word(s, "list");

	if (!a)
		return false;
	if (!*a) {
		PutInt(Put(PutInt(Put(PutInt(Put(b, "@list " LIST_KIND " "), (int)list_rows()), " "), LIST_MOST), " "), !s_dirty);
		list_say(b);
		return true;
	}
	if ((s = list_word(a, "get")) != 0) {
		if (!list_num(&s, &i))
			return false;
		for (uint32_t e = i + 8u; i < e && i < list_rows(); i++) {
			list_text(Put(PutInt(Put(b, "@row "), (int)i), " "), i);
			list_say(b);
		}
		return true;
	}
	if ((s = list_word(a, "begin")) != 0) {
		s_lopen = list_num(&s, &i) && i <= LIST_MOST && list_begin(i);
		s_lwant = (uint16_t)i;
		s_ln = 0;
		s_lcrc = 0xFFFFFFFFu;
		return s_lopen;
	}
	if (!s_lopen)
		return false;
	if ((s = list_word(a, "row")) != 0) {
		if (!list_num(&s, &i))
			return false;
		if (i + 1u == s_ln)                            /* again: its answer was lost */
			return true;
		if (i != s_ln || i >= s_lwant || !list_row(s))
			return false;
		s_ln++;
		do {
			s_lcrc ^= *s ? (uint8_t)*s : 10u;
			for (int k = 0; k < 8; k++)
				s_lcrc = s_lcrc >> 1 ^ (s_lcrc & 1u ? 0xEDB88320u : 0u);
		} while (*s++);
		return true;
	}
	if ((s = list_word(a, "end")) != 0) {
		s_lopen = false;
		return list_num(&s, &i) && s_ln == s_lwant && i == ~s_lcrc && list_end();
	}
	return false;
}

static Set_t *s_in;                      /* a list on its way in */
/* its rows: A B A_DS B_DS ALERT NAME, pitches in tenths of a hertz, lengths in tenths of a second; NAME "-": none yet */
static bool list_begin(unsigned n)
{
	(void)n;
	if (!s_in)
		s_in = (Set_t *)malloc(SETS * sizeof(Set_t));
	return s_in != 0;
}

static bool list_row(const char *s)
{
	Set_t *t = &s_in[s_ln];
	uint32_t v[5];

	for (unsigned i = 0; i < 5; i++)
		if (!list_num(&s, &v[i]))
			return false;
	if (v[0] < 2500u || v[0] > 32000u || (v[1] && (v[1] < 2500u || v[1] > 32000u)) || v[2] > 255u || v[3] > 255u || v[4] > 1u)
		return false;
	for (unsigned i = 0; i < s_ln; i++)  /* two that can't be told apart */
		if (alike(s_in[i].a, (uint16_t)v[0]) && (v[1] ? s_in[i].b && alike(s_in[i].b, (uint16_t)v[1]) : !s_in[i].b))
			return false;
	memset(t, 0, sizeof *t);
	t->a = (uint16_t)v[0];
	t->b = (uint16_t)v[1];
	t->a_ds = (uint8_t)v[2];
	t->b_ds = (uint8_t)v[3];
	t->alert = (uint8_t)v[4];
	if (s[0] == '-' && !s[1])
		return true;
	return list_name(t->name, sizeof t->name, s);
}

static bool list_end(void)               /* the log's lines and the counts go along with their pages */
{
	Kept_t *k = &s_b->k;
	uint8_t to[SETS];
	unsigned n = 0;

	memset(to, 0xFF, sizeof to);
	for (unsigned i = 0; i < s_ln; i++) {
		int o = find(s_in[i].a, s_in[i].b);
		if (o >= 0 && to[o] == 0xFF) {
			to[o] = (uint8_t)i;
			s_in[i].count = k->set[o].count;
		}
	}
	for (unsigned i = 0; i < k->nlog; i++)
		if (to[k->log[i].set] != 0xFF) {
			k->log[n] = k->log[i];
			k->log[n].set = to[k->log[i].set];
			n++;
		}
	k->nlog = (uint8_t)n;
	memset(k->set, 0, sizeof k->set);
	memcpy(k->set, s_in, s_ln * sizeof(Set_t));
	k->nset = (uint8_t)s_ln;
	s_dirty = true;
	if (s_page == P_NAME)
		TEXT_End();
	if (s_page != P_ALL)                 /* what was open may be another one's now */
		s_page = P_LOG;
	s_sel = s_top = s_ncalled = 0;
	frame();
	return true;
}

static unsigned list_rows(void) { return s_b->k.nset; }
static void list_text(char *b, unsigned i)
{
	const Set_t *t = &s_b->k.set[i];

	b = PutInt(Put(PutInt(b, t->a), " "), t->b);
	b = PutInt(Put(PutInt(Put(b, " "), t->a_ds), " "), t->b_ds);
	Put(Put(PutInt(Put(b, " "), t->alert != 0), " "), t->name[0] ? t->name : "-");
}

static bool mon(const char *a)
{
	char b[120], *o;
	Kept_t *k;
	unsigned i;

	if (!s_b)
		return false;
	if (list_line(a))
		return true;
	if (!word(&a, "tone"))
		return false;
	k = &s_b->k;
	if (word(&a, "clock"))
		clock_set(number(&a));
	else if (word(&a, "alert")) {
		i = number(&a);
		if (i < k->nset)
			k->set[i].alert = number(&a) != 0;
		s_dirty = true;
	} else if (word(&a, "name")) {
		i = number(&a);
		if (*a == ' ')
			a++;
		if (i < k->nset) {
			unsigned n = 0;
			for (; n < NAME && a[n] >= ' ' && a[n] < 127; n++)
				k->set[i].name[n] = a[n] >= 'a' && a[n] <= 'z' ? (char)(a[n] - 32) : a[n];
			memset(k->set[i].name + n, 0, NAME + 1u - n);
		}
		s_dirty = true;
	} else if (word(&a, "log")) {        /* 16 lines from N on: set, seconds ago or -1, minute of the day or -1 */
		i = number(&a);
		for (unsigned e = i + 16u; i < e && i < k->nlog; i++) {
			const Log_t *l = &k->log[i];
			o = num(num(Put(b, "@log"), i), l->set);
			o = PutInt(Put(o, " "), l->session == k->session ? (int)(gAppsUptimeMs / 1000u - l->up_s) : -1);
			PutInt(Put(o, " "), (int)l->min - 1);
			send(b);
		}
		return true;
	} else if (word(&a, "raw")) {        /* 16 lines from the Nth newest on: tenths of a hertz, ms, ms ago */
		i = number(&a);
		for (unsigned e = i + 16u; i < e && i < s_nraw && i < RAWS; i++) {
			const Raw_t *t = &s_b->raw[(s_nraw - 1u - i) % RAWS];
			num(num(num(num(Put(b, "@raw"), i), t->f), t->ms * 10u), gAppsUptimeMs - t->at);
			send(b);
		}
		return true;
	} else if (word(&a, "set")) {        /* 16 lines from N on */
		i = number(&a);
		for (unsigned e = i + 16u; i < e && i < k->nset; i++) {
			const Set_t *s = &k->set[i];
			o = num(num(num(num(num(Put(b, "@set"), i), s->a), s->b), s->a_ds), s->b_ds);
			Put(Put(num(num(o, s->alert), s->count), " "), s->name);
			send(b);
		}
		return true;
	}
	o = num(num(num(Put(b, "@tone " APP_VERSION), k->nset), k->nlog), s_nraw < RAWS ? s_nraw : RAWS);
	num(num(num(o, s_clock != 0), r.step == S_RUN), (uint32_t)(s_b->d[SECOND].level > s_b->d[MAIN].level ? s_b->d[SECOND].level : s_b->d[MAIN].level));
	send(b);
	return true;
}
#endif

/* ------------------------------------------------------------------ the app */
static AppsResult_t tick(bool full)
{
	static uint32_t blink_at;
	const LightFeature_t *light;

	if (!s_b) {
		if (full) {
			Clear("TONE 2RX", "");
			Print(3, s_why ? s_why : "", COLOR_WARN);
		}
		return APPS_STAY;
	}
	if (full)
		frame();
	receivers();
	play_tick();
	if (s_dirty && !play.on && !r.here && !s.open && (int32_t)(gAppsUptimeMs - s_try_at) >= 0)
		store();                         /* not while something is heard: it takes a moment */
	if (s_ncalled && play.on != BEEPS && gAppsUptimeMs - blink_at >= 500u) {   /* until a key is pressed */
		blink_at = gAppsUptimeMs;
		s_blink = !s_blink;
		light = (const LightFeature_t *)SYS_Feature(SYS_FEATURE_LIGHT, 1);
		if (light)
			light->led(s_blink, RADIO_State() == RADIO_RX_OPEN);
	}
	draw();
	return APPS_STAY;
}

static void seen(void)
{
	const LightFeature_t *light = (const LightFeature_t *)SYS_Feature(SYS_FEATURE_LIGHT, 1);

	s_ncalled = 0;
	if (light)
		light->led(false, RADIO_State() == RADIO_RX_OPEN);
}

static void channel(unsigned i, uint32_t f, uint16_t bw)   /* a new one: what was found out about the old one goes */
{
	Chan_t *c = &s_b->k.ch[i];

	s_digits = 0;
	if (f && s_b->k.ch[i ^ 1u].f == f)
		return;
	memset(c, 0, sizeof *c);
	c->f = f;
	c->bw = bw;
	s_dirty = true;
	if (r.second == i)
		r.second = NONE;
	if (r.parked == i)
		r.parked = NONE;
	if (r.step == S_RUN)
		plan();
}

static bool main_reaches(uint32_t f) { return (f >= 10800000u && f <= 17400000u) || (f >= 20000000u && f <= 26000000u) || (f >= 35000000u && f <= 60000000u); }

static AppsResult_t choose(void)         /* MENU on an option */
{
	Kept_t *k = &s_b->k;
	Chan_t *c = &k->ch[s_opt / 2u & 1u];

	switch (s_opt) {
	case O_F1:
	case O_F2:
		if (c->f || s_digits)
			channel(s_opt / 2u, 0, 0);
		else
			channel(s_opt / 2u, APP_Vfo()->freq, r.own_bw);
		break;
	case O_R1:
	case O_R2:
		c->use = (uint8_t)((c->use + 1u) % 3u);
		if (c->use == USE_2ND && !reachable(c->f))
			c->use = USE_MAIN;
		s_dirty = true;
		if (r.step == S_RUN)
			plan();
		break;
	case O_AGAIN:
		k->ch[0].heard = k->ch[1].heard = UNKNOWN;
		k->ch[0].hiss = k->ch[1].hiss = 0;
		s_dirty = true;
		if (r.step == S_RUN)
			plan();
		go(P_LOG);
		break;
	case O_CLOCK:
		s_typed = s_digits = 0;
		go(P_TIME);
		break;
	case O_TONES: go(P_RAW); break;
	default:      s_scroll = 0; go(P_TEST); break;
	}
	return APPS_STAY;
}

static AppsResult_t key(KEY_Code_t k)
{
	int d = KEY_Digit(k);

	if (!s_b)
		return k == KEY_ACT_EXIT ? APPS_EXIT : APPS_STAY;
	s_next = gAppsUptimeMs;
	if (play.on) {                       /* the dispatcher */
		play_end("STOPPED BY KEY");
		if (s_page != P_ALERT)
			return APPS_STAY;
	}
	switch (s_page) {
	case P_OPT:
		if (k == KEY_ACT_UP)
			s_opt = (uint8_t)((s_opt + O_ALL - 1u) % O_ALL), s_digits = 0;
		else if (k == KEY_ACT_DOWN)
			s_opt = (uint8_t)((s_opt + 1u) % O_ALL), s_digits = 0;
		else if (k == KEY_ACT_MENU)
			return choose();
		else if (k == KEY_ACT_EXIT && s_digits)
			s_digits = 0;
		else if (k == KEY_ACT_EXIT || k == KEY_ACT_VM)
			s_digits = 0, go(P_LOG);
		else if (d >= 0 && (s_opt == O_F1 || s_opt == O_F2)) {
			s_typed = (s_digits ? s_typed : 0u) * 10u + (unsigned)d;
			if (++s_digits == 6u) {
				if (reachable(s_typed * 100u) || main_reaches(s_typed * 100u))
					channel(s_opt / 2u, s_typed * 100u, 0);
				s_digits = 0;
			}
		}
		break;
	case P_TEST:
		if (k == KEY_ACT_UP && s_scroll < 44u)
			s_scroll++;
		else if (k == KEY_ACT_DOWN && s_scroll)
			s_scroll--;
		else if (k == KEY_ACT_EXIT)
			go(P_OPT);
		break;
	case P_ALERT:
		seen();
		s_sel = s_top = 0;
		go(P_LOG);
		break;
	case P_NAME: {
		TextResult_t r = TEXT_Key(&s_text, k, gAppsUptimeMs);
		if (r == TEXT_DONE) {
			memcpy(s_b->k.set[s_item].name, s_name, sizeof s_name);
			s_dirty = true;
		}
		if (r != TEXT_EDITING)
			go(P_ITEM);
		break;
	}
	case P_TIME:
		if (k == KEY_ACT_EXIT)
			go(P_LOG);
		else if (d >= 0) {
			s_typed = s_typed * 10u + (unsigned)d;
			if (++s_digits == 4u) {
				if (s_typed / 100u < 24u && s_typed % 100u < 60u) {
					clock_set((s_typed / 100u * 60u + s_typed % 100u) * 60u);
					go(P_LOG);
				} else
					s_digits = 0, s_typed = 0;
			}
		}
		break;
	case P_RAW:
		if (k == KEY_ACT_EXIT || k == KEY_STAR || k == KEY_ACT_MENU)
			go(P_LOG);
		break;
	case P_ITEM: {
		Set_t *s = &s_b->k.set[s_item];
		if (k == KEY_ACT_EXIT || k == KEY_ACT_MENU)
			go(s_back);
		else if (d == 1) {
			memcpy(s_name, s->name, sizeof s_name);
			TEXT_Start(&s_text, s_name, NAME, TEXT_NAME);
			go(P_NAME);
		} else if (d == 2) {
			s->alert = !s->alert;
			s_dirty = true;
		} else if (d == 3 && !play.on && r.step == S_RUN) {
			s_called[0] = s_item;
			s_ncalled = 1;
			s_called_at = gAppsUptimeMs / 1000u;
			alarm(r.second != NONE ? SECOND : MAIN);
			s_page = P_ALERT;
			frame();
		} else if (d == 9) {
			if ((int32_t)(s_ask - gAppsUptimeMs) > 0) {
				drop(s_item);
				go(s_back);
			} else
				s_ask = gAppsUptimeMs + 3000u;
		}
		break;
	}
	default:
		if (k == KEY_ACT_EXIT)
			return APPS_EXIT;
		if (k == KEY_ACT_UP && s_sel)
			s_sel--;
		else if (k == KEY_ACT_DOWN && s_sel + 1u < items())
			s_sel++;
		else if (k == KEY_ACT_VM)
			go(s_page == P_LOG ? P_ALL : P_OPT);
		else if (k == KEY_STAR)
			go(P_RAW);
		else if (d == 0) {
			s_typed = s_digits = 0;
			go(P_TIME);
		} else if (k == KEY_ACT_MENU && s_sel < items()) {
			s_item = (uint8_t)set_at(s_sel);
			s_back = s_page;
			go(P_ITEM);
		}
	}
	s_row = 0;
	return APPS_STAY;
}

static void enter(void)
{
	s_log = (const Tlog_t *)SYS_Feature(54558u, 1);
	s_b = 0;
	s_in = 0;
	s_page = s_opt = s_sel = s_top = 0;
	s_next = s_ask = s_try_at = gAppsUptimeMs;
	if (!s_log) {
		s_why = "NEEDS SWITCHBOARD 16";
		return;
	}
	s_b = (Big_t *)malloc(sizeof(Big_t));
	if (!s_b) {
		s_why = "NOT ENOUGH MEMORY";
		return;
	}
	memset(s_b, 0, sizeof(Big_t));
	s_why = 0;
	core_start(s_b);
	s.last = REST;
	s_b->d[SECOND].hop_at = s_b->d[MAIN].hop_at = gAppsUptimeMs;
	s_d = s_b->d;
	load();
	r.step = S_OFF;
	r.at = gAppsUptimeMs;
	r.second = r.parked = NONE;
	r.own_bw = (uint16_t)(BK4819_ReadRegister(0x43) & ~4u);
	t_log("START TONE OUT 2RX " APP_VERSION);
	if (!s_b->k.ch[0].f && !s_b->k.ch[1].f)
		s_page = P_OPT;                  /* nothing to do before one is given */
#if MON_ENABLE
	gMonApp = mon;
#endif
}

static void leave(void)
{
	if (!s_b)
		return;
#if MON_ENABLE
	if (gMonApp == mon)
		gMonApp = 0;
#endif
	if (s_page == P_NAME)
		TEXT_End();
	if (play.open)
		RADIO_ProbeListen(0);
	play.open = false;
	play.on = IDLE;
	s.loud = false;
	s.beep = 0;
	input_stop();
	unpark();
	if (s.timing)
		T1_CON = 1u << 14;
	s.timing = false;
	fm_stop();                           /* no interrupt uses the memory from here on */
	s.d = 0;
	if (s_dirty)
		store();
	free(s_in);
	s_in = 0;
	free(s_b);
	s_b = 0;
}

USER_APP_RX("TONE OUT 2RX", enter, key, tick, leave,
            "TWO PAGING CHANNELS\n"
            "ON BOTH RECEIVERS\n"
            "V/M  PAGE LOG / LIST\n / SETUP\n"
            "SETUP: 0-9 CH IN KHZ\n"
            "0  SET CLOCK\n"
            "*  MEASURED TONES\n"
            "* IN LIST: ALERT ON\nENTRY PAGE:\n"
            "1  EDIT NAME\n"
            "2  ALERT ON/OFF\n"
            "3  TEST ALERT\n"
            "9  DELETE (TWICE)");
#endif
