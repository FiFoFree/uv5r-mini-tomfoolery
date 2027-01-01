/* SAME DECODER (SAME until 0.5): NOAA Weather Radio alert headers (Specific Area Message Encoding), receive only.
 * For Open-UV5R-Mini 1.0.28. No wire and no soldering.
 *
 * SAME is 520.83 bits/s, mark 2083.3 Hz, space 1562.5 Hz, bytes low bit first with no start or stop bits. An alert opens with
 * three bursts of 16 preamble bytes 0xAB and the header ZCZC-ORG-EEE-PSSCCC-PSSCCC+TTTT-JJJHHMM-LLLLLLLL- and ends with three
 * of preamble and NNNN.
 *
 * 0.3: the app listens to the receiver's audio itself and measures the two tones. (0.1 and 0.2 used the radio chip's own data
 * decoder, which noticed the weekly test of 2026-12-23 but gave nothing readable.) How it hears: the radio chip's audio and the
 * right output of the processor's sound converter meet just before the volume knob; with that output let go of, the processor can
 * listen there, 24,000 times a second. Found by cvhviz (Bandit firmware); the way used here is OK1CDJ's (sstv_dac.h in his SSTV
 * app). So the volume knob can be turned down. Key beeps may not be heard while the app is open. All is put back on EXIT.
 *
 * 0.3 read the weekly test of 2026-12-30 from its three bursts together, but only one of them was whole: a connected phone's
 * Bluetooth stopped the sampler for about 1 ms every 15 ms. 0.4 blanks those gaps, and counts only real ends.
 *
 * Each burst is found by its last 8 preamble bytes and ZCZC, even with some bits wrong, and its bits are kept with how sure
 * each one is. The bursts of an alert are also added together, which can read an alert none of them gives alone.
 * Green: two bursts gave the same text, or three added up to it. Amber: less than that.
 *
 * The first seconds of the tones are kept as sound (8 kHz, IMA ADPCM), for working out a miss: same_dump.py fetches it. The last
 * texts and the start of the sound are also stored, and are there after the radio was off.
 *
 * 0.7: with SWITCHBOARD 15 every county, marine zone and alert is named, * chooses the owner's counties (shown in green here and
 * used by WX WATCH), and a confirmed alert is handed to the system.
 *
 * 0.8: an app in the background (TONE OUT, WX WATCH) and the sampler no longer share memory (see irq): it could restart the radio.
 *
 *   MENU  the input check      UP DOWN  next, last channel      * counties      0 twice  clear      EXIT  leave
 *
 * Built with, and in part taken from, Open UV-5R Mini: https://github.com/MegaTheLEGEND/Open-UV5R-Mini */

#ifndef SAME_HOST_TEST
#include "app/userapp.h"
#include "app/monitor.h"
#include "bsp/ac695n.h"
#include "driver/bk4819.h"
#include "platform/jl_sdk/bt_le.h"
#include "platform/jl_sdk/fmrx.h"

#define APP_VERSION "0.8"
#define APP_SYSTEM  "1.0.28"
#define APP_NEEDS   "WIRE_Start"

void *malloc(size_t n);
void  free(void *p);
#endif

/* =================================================================== the decoder (no radio parts: tested on a PC) */
#define HDR_MAX  272u                    /* the longest header: 31 locations */
#define RING     2048u                   /* 8 kHz samples: 256 ms */
#define SOFT     1024u                   /* tone differences, 4 kHz */
#define BITS     ((HDR_MAX - 4u) * 8u)
#define PAT      96u                     /* bits looked for: 8 preamble bytes and ZCZC or NNNN */
#define BIT_256  1966u                   /* a bit in 4 kHz samples, times 256: 7.68 */
#define PRE_N    800u                    /* samples kept from before the tones were noticed: 100 ms */
#define TAIL_N   1600u                   /* and after them */
#define SEGS     8u
#define COPIES   3u
#define STORE    4076u                   /* what the system keeps for an app */
#define NEW_MS   20000u                  /* bursts further apart than this are of different alerts */

/* what is kept: the start of it is stored */
typedef struct {
	uint32_t magic;
	uint32_t hz10;                       /* the frequency, in 10 Hz */
	uint16_t bursts, eoms;               /* headers and ends noticed since the app was opened or cleared */
	uint16_t tone_ms;                    /* in the kept sound */
	uint8_t  agree, summed;              /* bursts that gave best; bursts added up for it (0: not read from the sum) */
	uint32_t len;                        /* bytes of sound */
	uint32_t seg[SEGS], seg_ms[SEGS];    /* where a new piece starts, and when */
	uint32_t nseg;
	char     best[HDR_MAX + 1];
	char     copy[COPIES][HDR_MAX + 1];  /* the last bursts as heard, right or wrong; '~' for what isn't a character */
	uint8_t  score[COPIES];              /* how well each one's start fitted, of 100 */
} Meta_t;

typedef struct {
	int16_t  ring[RING];
	int8_t   d[SOFT];
	int8_t   cur[BITS], sum[BITS];
	uint16_t off[PAT];
	Meta_t   m;
	uint8_t  snd[];
} Big_t;

static Big_t   *s_b;
static uint32_t s_cap;                   /* room for sound, bytes */
static uint32_t s_time;                  /* ms, by the samples */

static bool same_char(char c)
{
	return (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '-' || c == '+' || c == '/' || c == ' ';
}

static bool digits(const char *p, unsigned n)
{
	for (unsigned i = 0; i < n; i++)
		if (p[i] < '0' || p[i] > '9')
			return false;
	return true;
}

// ZCZC-ORG-EEE-PSSCCC[-PSSCCC ...]+TTTT-JJJHHMM-LLLLLLLL-
static bool same_valid(const char *b, unsigned n)
{
	unsigned i, locs = 0;

	if (n < 40u || b[4] != '-' || b[8] != '-' || b[12] != '-')
		return false;
	for (i = 5; i < 8u; i++)
		if (b[i] < 'A' || b[i] > 'Z')
			return false;
	for (i = 9; i < 12u; i++)
		if (!((b[i] >= 'A' && b[i] <= 'Z') || (b[i] >= '0' && b[i] <= '9')))
			return false;
	for (i = 13;;) {
		if (i + 7u > n || !digits(b + i, 6))
			return false;
		locs++;
		i += 6;
		if (b[i] == '+')
			break;
		if (b[i] != '-' || locs >= 31u)
			return false;
		i++;
	}
	i++;
	if (i + 13u > n || !digits(b + i, 4) || b[i + 4] != '-' || !digits(b + i + 5, 7) || b[i + 12] != '-')
		return false;
	i += 13;                             // the sender, up to the last '-'
	if (n - i < 2u || n - i > 9u || b[n - 1] != '-')
		return false;
	for (unsigned k = i; k < n - 1u; k++)
		if (b[k] == '-' || b[k] == '+')
			return false;
	return true;
}


static bool same_str(const char *a, const char *b)
{
	while (*a && *a == *b)
		a++, b++;
	return *a == *b;
}

static unsigned slen(const char *s)
{
	unsigned n = 0;
	while (s[n])
		n++;
	return n;
}

static void scopy(char *to, const char *from)
{
	unsigned i = 0;
	for (; from[i] && i < HDR_MAX; i++)
		to[i] = from[i];
	to[i] = 0;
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


static int s_mean16;                     /* the rest level, times 1024 */
static uint32_t s_ph[2];
static struct { int32_t c[2], s[2]; int32_t p; } s_win[15];
static int32_t  s_c[2], s_s[2], s_p;
static int32_t  s_amp;                   /* both tones together, smoothed over 4 ms, times 256 */
static uint8_t  s_wi;
static uint32_t s_n;                     /* 8 kHz samples taken */
static uint32_t s_q;                     /* how much of the sound is the two tones, 0 to 256, times 256, smoothed */
static bool     s_tone;
static uint32_t s_tone_end, s_tone_total;
static int      s_best_c, s_best_kind;   /* the best fit so far, and where */
static uint32_t s_best_n;
static bool     s_cap_on;
static uint8_t  s_cap_score;
static uint32_t s_at256;                 /* the next bit: 4 kHz sample times 256, from s_cap_n0 */
static uint32_t s_cap_n0;
static uint16_t s_nbits;
static uint8_t  s_nsum, s_ntext;
static uint32_t s_hash[6];
static uint32_t s_burst_ms;
static bool     s_any_burst, s_dirty, s_rec, s_rec_full, s_kept, s_old;
static uint32_t s_rec_left;
static int      s_pred, s_idx;
static uint32_t s_take_ms;

static int mag(int32_t a, int32_t b)
{
	int x, y, t;

	a >>= 14;
	b >>= 14;
	x = a < 0 ? -a : a;
	y = b < 0 ? -b : b;
	if (x < y) { t = x; x = y; y = t; }
	t = x - x / 8 + y / 2;
	return t > x ? t : x;
}

/* ---- the sound kept ---- */
static const int8_t ADJ[8] = { -1, -1, -1, -1, 2, 4, 6, 8 };
static const uint16_t STEP[89] = {
	7, 8, 9, 10, 11, 12, 13, 14, 16, 17, 19, 21, 23, 25, 28, 31, 34, 37, 41, 45, 50, 55, 60, 66, 73, 80, 88, 97, 107, 118, 130,
	143, 157, 173, 190, 209, 230, 253, 279, 307, 337, 371, 408, 449, 494, 544, 598, 658, 724, 796, 876, 963, 1060, 1166, 1282,
	1411, 1552, 1707, 1878, 2066, 2272, 2499, 2749, 3024, 3327, 3660, 4026, 4428, 4871, 5358, 5894, 6484, 7132, 7845, 8630, 9493,
	10442, 11487, 12635, 13899, 15289, 16818, 18500, 20350, 22385, 24623, 27086, 29794, 32767
};
static uint8_t s_half;                   /* 1: the first half of a byte is written */

static void keep(int x)
{
	Meta_t *m = &s_b->m;
	int step = STEP[s_idx], e = x - s_pred, dq = step >> 3;
	unsigned c = 0;

	if (m->len >= s_cap) {
		s_rec_full = true;
		return;
	}
	if (e < 0) { c = 8; e = -e; }
	if (e >= step) { c |= 4u; e -= step; dq += step; }
	if (e >= step >> 1) { c |= 2u; e -= step >> 1; dq += step >> 1; }
	if (e >= step >> 2) { c |= 1u; dq += step >> 2; }
	s_pred += c & 8u ? -dq : dq;
	s_pred = s_pred > 32767 ? 32767 : s_pred < -32768 ? -32768 : s_pred;
	s_idx += ADJ[c & 7u];
	s_idx = s_idx < 0 ? 0 : s_idx > 88 ? 88 : s_idx;
	if (!s_half)
		s_b->snd[m->len] = (uint8_t)c;
	else
		s_b->snd[m->len++] |= (uint8_t)(c << 4);
	s_half ^= 1u;
}

static void core_reset(void);
static void take_reset(void)
{
	Meta_t *m = &s_b->m;

	m->len = m->nseg = 0;
	m->tone_ms = 0;
	s_pred = s_idx = 0;
	s_half = 0;
	s_rec_full = s_old = s_kept = false;
}

static void rec_start(uint32_t n)        /* sample n isn't kept yet: the ones before it are */
{
	Meta_t *m = &s_b->m;

	if (s_rec)
		return;
	if (s_old)
		core_reset();                    /* what was stored before makes room on the screen; it stays stored until there is more */
	else if (m->len && s_time - s_take_ms > NEW_MS && m->tone_ms < 800u)
		take_reset();                    /* only a click or a word: room for the real thing */
	else if (m->len && s_time - s_take_ms > NEW_MS)
		s_kept = true;                   /* a whole alert is there: it stays, until cleared */
	if (s_kept || s_rec_full)
		return;
	s_take_ms = s_time;
	if (m->nseg < SEGS) {
		m->seg[m->nseg] = m->len * 2u + s_half;
		m->seg_ms[m->nseg++] = s_time;
	}
	s_rec = true;
	for (uint32_t i = n > PRE_N ? n - PRE_N : 0; i < n; i++)
		keep(s_b->ring[i % RING]);
}

/* ---- the text ---- */
static char text_char(const int8_t *b)   /* 0: not one that a header has */
{
	unsigned c = 0;

	for (unsigned k = 0; k < 8u; k++)
		c |= (b[k] > 0 ? 1u : 0u) << k;
	return same_char((char)c) ? (char)c : 0;
}

static unsigned read_text(const int8_t *bits, unsigned nbits, char *out, unsigned *good)   /* the length; out ends where a header does */
{
	unsigned n = 4, plus = 0, dash = 0;

	memcpy(out, "ZCZC", 4);
	*good = 0;
	for (unsigned i = 0; i + 8u <= nbits && n < HDR_MAX; i += 8u) {
		char c = text_char(bits + i);
		*good += c != 0;
		out[n++] = c ? c : '~';
		if (c == '+')
			plus = 1;
		else if (c == '-' && plus && ++dash == 3u)
			break;
	}
	out[n] = 0;
	return n;
}

static uint32_t hash(const char *s)
{
	uint32_t h = 2166136261u;
	while (*s)
		h = (h ^ (uint8_t)*s++) * 16777619u;
	return h;
}

static bool sure(const Meta_t *m) { return m->agree >= 2u || m->summed >= 3u; }

static void burst_done(void)
{
	Meta_t *m = &s_b->m;
	static char t[HDR_MAX + 1];
	unsigned good, n;
	bool ok;

	s_cap_on = false;
	n = read_text(s_b->cur, s_nbits, t, &good);
	if (n < 12u || good * 10u < (n - 4u) * 6u)
		return;                          /* not a header at all */
	if (s_any_burst && s_time - s_burst_ms > NEW_MS)
		s_nsum = s_ntext = 0;
	if (!s_nsum)
		memset(s_b->sum, 0, sizeof s_b->sum);
	s_any_burst = true;
	s_burst_ms = s_time;
	m->bursts++;
	for (unsigned i = COPIES - 1u; i; i--) {
		memcpy(m->copy[i], m->copy[i - 1u], sizeof m->copy[0]);
		m->score[i] = m->score[i - 1u];
	}
	scopy(m->copy[0], t);
	m->score[0] = s_cap_score;
	ok = same_valid(t, n);
	if (ok && s_ntext < 6u)
		s_hash[s_ntext++] = hash(t);
	for (unsigned i = 0; i < s_nbits; i++) {
		int v = s_b->sum[i] + s_b->cur[i] / 3;
		s_b->sum[i] = (int8_t)(v > 127 ? 127 : v < -127 ? -127 : v);
	}
	if (s_nsum < 9u)
		s_nsum++;
	if (ok && (s_nsum == 1u || !m->best[0] || !m->agree)) {
		scopy(m->best, t);
		m->summed = 0;
	}
	if (s_nsum >= 2u) {
		unsigned k = 0;
		n = read_text(s_b->sum, BITS, t, &good);
		for (unsigned i = 0; i < s_ntext; i++)
			k += s_hash[i] == hash(t);
		if (same_valid(t, n)) {
			scopy(m->best, t);
			m->summed = s_nsum;
			for (unsigned i = 0; i < (n - 4u) * 8u; i++)
				if (s_b->sum[i] < 10 && s_b->sum[i] > -10)
					m->summed = 1;       /* a bit that could be either: not sure */
		} else if (ok) {                 /* two alike beat an unreadable sum */
			for (unsigned i = k = 0; i < s_ntext; i++)
				k += s_hash[i] == hash(m->copy[0]);
			if (k >= 2u) {
				scopy(m->best, m->copy[0]);
				m->summed = 0;
			}
		}
	}
	if (ok || m->summed) {
		m->agree = 0;
		for (unsigned i = 0; i < s_ntext; i++)
			m->agree = (uint8_t)(m->agree + (s_hash[i] == hash(m->best)));
	}
	s_dirty = true;
}

static int soft_at(uint32_t at256)       /* between two of the 4 kHz values */
{
	uint32_t n = s_cap_n0 + (at256 >> 8);
	int f = (int)(at256 & 255u);

	return (s_b->d[n % SOFT] * (256 - f) + s_b->d[(n + 1u) % SOFT] * f) / 256;
}

static void bits(uint32_t n)             /* n: the newest 4 kHz value */
{
	while (s_cap_on && (int32_t)(n - (s_cap_n0 + (s_at256 >> 8) + 1u)) >= 0) {
		int v = soft_at(s_at256), was = s_nbits ? s_b->cur[s_nbits - 1u] : 1, mid;

		s_b->cur[s_nbits++] = (int8_t)v;
		if ((v > 0) != (was > 0)) {      /* a change: halfway there it should cross zero */
			mid = soft_at(s_at256 - BIT_256 / 2u);
			s_at256 = (mid > 0) == (was > 0) ? s_at256 + 16u : s_at256 - 16u;
		}
		s_at256 += BIT_256;
		if (s_nbits >= BITS || (s_nbits > 64u && !s_tone))   /* to the end of the tones: a wrong '+' or '-' may only look like it */
			burst_done();
	}
}

static void look(uint32_t n)             /* does the newest value end a preamble and ZCZC, or NNNN? */
{
	static const char *const END[2] = { "ZCZC", "NNNN" };
	int pre = 0, norm = 0, c[2] = { 0, 0 }, kind, fit;

	if (n < SOFT)
		return;
	for (unsigned i = 0; i < PAT; i++) { /* i: bits before the last */
		int v = s_b->d[(n - s_b->off[i]) % SOFT];
		unsigned k = PAT - 1u - i;
		norm += v < 0 ? -v : v;
		if (k < 64u)
			pre += 0xABu >> (k & 7u) & 1u ? v : -v;
		else {
			unsigned ch = (k - 64u) >> 3;
			c[0] += END[0][ch] >> (k & 7u) & 1 ? v : -v;
			c[1] += END[1][ch] >> (k & 7u) & 1 ? v : -v;
		}
	}
	kind = c[1] > c[0];
	fit = (pre + c[kind]) * 1000 / (norm + 1);
	if (fit >= 620 && fit > s_best_c && norm >= (int)PAT * 20 && c[kind] * 2 >= norm / 3) {   /* the letters fit too */
		s_best_c = fit;
		s_best_kind = kind;
		s_best_n = n;
	}
	if (s_best_c && n - s_best_n >= 140u) {   /* a letter or two early or late, the wrong one of the two can fit as well */
		if (s_best_kind) {
			if (!s_cap_on || (s_nbits < 200u && s_best_c / 10 > s_cap_score)) {
				s_cap_on = false;        /* what looked like a header's start was in this one's preamble */
				s_b->m.eoms++;
				s_dirty = true;
			}
		} else if (!s_cap_on || s_best_c / 10 >= s_cap_score) {
			s_cap_on = true;
			s_cap_score = (uint8_t)(s_best_c / 10);
			s_cap_n0 = s_best_n;
			s_at256 = BIT_256;
			s_nbits = 0;
		}
		s_best_c = 0;
	}
}

static void sample(int x)                /* one of 8,000 a second; it is in the ring already, as number s_n */
{
	int32_t xs;
	uint32_t n = s_n;

	if (!(n & 7u))
		s_time++;
	s_mean16 += (x * 1024 - s_mean16) >> 10;
	if (s_rec)
		keep(x);
	x -= s_mean16 >> 10;
	xs = x >> 3;
	for (unsigned t = 0; t < 2u; t++) {
		int32_t c = x * (sine((s_ph[t] >> 24) + 64u) >> 4), s = x * (sine(s_ph[t] >> 24) >> 4);
		s_c[t] += c - s_win[s_wi].c[t];
		s_s[t] += s - s_win[s_wi].s[t];
		s_win[s_wi].c[t] = c;
		s_win[s_wi].s[t] = s;
		s_ph[t] += t ? 1118481067u : 838860800u;
	}
	s_p += xs * xs - s_win[s_wi].p;
	s_win[s_wi].p = xs * xs;
	s_wi = (uint8_t)((s_wi + 1u) % 15u);
	if (n & 1u) {
		int lo = mag(s_c[0], s_s[0]), hi = mag(s_c[1], s_s[1]);
		uint32_t q = (uint32_t)(lo * lo + hi * hi) * 4u / ((((uint32_t)s_p * 15u) >> 9) + 1u);
		bool t;

		s_amp += (hi + lo) * 16 - s_amp / 16;   /* where little was heard, as in a gap, little is known */
		s_b->d[(n >> 1) % SOFT] = (int8_t)((hi - lo) * 100 / ((hi + lo) * 256 > s_amp ? hi + lo + 1 : s_amp / 256 + 1));
		if (s_p <= 15 * 4)
			q = 0;                       /* next to silence: a hum of one step isn't it */
		s_q = (uint32_t)((int32_t)s_q + ((int32_t)((q > 256u ? 256u : q) * 256u) - (int32_t)s_q) / 256);
		t = s_q > (s_tone ? 115u : 145u) * 256u;
		if (t && !s_tone)
			rec_start(n + 1u);
		s_tone = t;
		look(n >> 1);
		bits(n >> 1);
	}
	if (s_tone) {
		s_tone_end = n;
		if (!(n & 7u)) {
			s_tone_total++;
			if (s_rec && !s_rec_full)
				s_b->m.tone_ms++;
		}
	} else if (s_rec && n - s_tone_end > TAIL_N) {
		s_rec = false;
		if (s_b->m.tone_ms >= 800u)
			s_dirty = true;              /* worth storing, read or not */
	}
	s_n++;
}

static void core_reset(void)             /* s_b is there */
{
	memset(&s_b->m, 0, sizeof s_b->m);
	for (unsigned i = 0; i < PAT; i++)
		s_b->off[i] = (uint16_t)((i * BIT_256 + 128u) >> 8);
	take_reset();
	s_cap_on = s_any_burst = s_dirty = s_rec = false;
	s_nsum = s_ntext = 0;
	s_best_c = 0;
	s_tone_total = 0;
}

/* =================================================================== from the converter to 8 kHz, in the interrupt */
#define REST     414                     /* where the input rests on an NRFB radio, of 1023 */
#define CHECK    11000u                  /* samples in one check of the input: nearly half a second */
typedef struct { int32_t sum; uint32_t sq; uint16_t n, lo, hi, rest; } Check_t;   /* sum and sq: from rest */


/* All that the interrupt uses. While an app in the background runs, the system puts that app's variables where the first
 * bytes of this app's are, 256 at most (BG_RAM, app/app.c), and the interrupt comes then too and would write into them.
 * So nothing of the interrupt's is in the first 256 bytes: they stay empty. */
static struct {
	uint8_t  not_mine[256];
	Big_t   *ring;                       /* = s_b */
	int16_t  fir[64];
	uint8_t  fir_at, third;
	int16_t  last;
	volatile uint32_t w;                 /* 8 kHz samples written */
	Check_t  chk;                        /* being added up, in the interrupt */
	volatile Check_t done;               /* the last whole one */
	volatile bool chk_new, chk_reset;
	uint8_t  run;                        /* equal readings in a row */
	volatile uint32_t gaps;              /* stretches the sampler missed */
	volatile uint32_t turns;             /* times the battery reading had taken the converter away */
} irq;

/* 63 taps, flat to 3.5 kHz, 38 dB down at 4.5 kHz and 60 at 5; half of them, the last is the middle */
static const int16_t FIR[32] = {
	7, -7, -25, -22, 16, 57, 48, -28, -106, -90, 42, 179, 156, -60, -285, -257,
	78, 436, 410, -96, -660, -653, 112, 1025, 1085, -125, -1766, -2108, 134, 4543, 8947, 10794
};

/* 32 readings, 24,000 a second: (reading - 512) * 16. With Bluetooth connected its interrupt holds the sampler up, for about 1 ms
 * every 15 ms with a phone on the remote page (the weekly test of 2026-12-30), and the system puts the last reading in for the ones it
 * missed. Such a stretch is a stop in the tone and cost 0.3 the bits it fell on. Four or more equal readings in a row are taken for
 * one and the rest level goes in: that is no tone at all, so the bit is judged by what was heard of it. */
static void feed(const int16_t *x, uint32_t n, bool good)
{
	int16_t level = (int16_t)(((int)irq.chk.rest - 512) * 16);

	if (irq.chk_reset) {
		irq.chk_reset = false;
		irq.chk = (Check_t){ 0, 0, 0, 1023, 0, irq.chk.rest ? irq.chk.rest : REST };
		level = (int16_t)(((int)irq.chk.rest - 512) * 16);
	}
	for (uint32_t i = 0; i < n; i++) {
		int16_t v = x[i];
		int step = v / 16 + 512, d = step - irq.chk.rest;

		if (good) {
			irq.chk.sum += d;
			irq.chk.sq += (uint32_t)(d * d);
			irq.chk.lo = step < irq.chk.lo ? (uint16_t)step : irq.chk.lo;
			irq.chk.hi = step > irq.chk.hi ? (uint16_t)step : irq.chk.hi;
			irq.chk.n++;
		}
		irq.run = v == irq.last && good ? (uint8_t)(irq.run < 200u ? irq.run + 1u : irq.run) : 0;
		irq.last = v;
		if (irq.run == 3u) {               /* the ones before it too, but the first: that was a reading */
			irq.fir[(irq.fir_at - 1u) & 63u] = irq.fir[(irq.fir_at - 2u) & 63u] = level;
			irq.gaps++;
		}
		irq.fir[irq.fir_at] = !good || irq.run >= 3u ? level : v;
		irq.fir_at = (uint8_t)((irq.fir_at + 1u) & 63u);
		if (++irq.third == 3u) {
			unsigned a = irq.fir_at + 1u, b = irq.fir_at + 63u;   /* the oldest and the newest of the 63 */
			int32_t y = 0;

			irq.third = 0;
			for (unsigned k = 0; k < 31u; k++, a++, b--)
				y += FIR[k] * (irq.fir[a & 63u] + irq.fir[b & 63u]);
			y += FIR[31] * irq.fir[a & 63u];
			irq.ring->ring[irq.w % RING] = (int16_t)(y >> 15);
			irq.w++;
		}
	}
	if (irq.chk.n >= CHECK) {
		irq.done = irq.chk;
		irq.chk = (Check_t){ 0, 0, 0, 1023, 0, (uint16_t)(irq.chk.rest + irq.chk.sum / irq.chk.n) };
		irq.chk_new = true;
	}
}

#ifndef SAME_HOST_TEST
/* ------------------------------------------------------------------ the system's lists (SWITCHBOARD 15: src/app/places.h, post.h) */
typedef struct {
	uint32_t code;
	uint8_t  kind, center;
	char     area[3], name[96];
	int32_t  lat, lon;
} Place_t;
typedef struct {
	uint16_t size, rev;
	bool     (*find)(uint32_t code, Place_t *p);
	char    *(*label)(uint32_t code, char *b);     /* "COOK, IL", 21 characters at most */
	unsigned (*areas)(void);
	unsigned (*area)(unsigned a, const char **name, uint8_t *number);
	bool     (*nth)(unsigned a, unsigned n, Place_t *p);
	unsigned (*near)(int32_t lat, int32_t lon, unsigned n, uint32_t *codes, uint16_t *km);
	uint8_t  (*alert)(const char *code, char *name);
	unsigned (*mine)(uint32_t *codes);             /* the counties chosen, 9 at most */
	bool     (*set_mine)(const uint32_t *codes, unsigned n);
	int      (*ours)(const char *header);          /* 1 for one of them, 0 not, -1 none is chosen */
	void     (*pick)(void);                        /* the page to choose them */
	bool     (*pick_key)(uint8_t key);
	void     (*pick_draw)(void);
} Places_t;
typedef struct {
	uint16_t size, rev;
	void    (*listen)(uint32_t kinds);
	int     (*post)(uint8_t kind, uint8_t ver, uint8_t what, uint16_t ttl_s, const void *data, uint8_t len);
	bool    (*next)(void *out);
	void    (*answer)(uint16_t id, uint8_t state);
	uint8_t (*state)(uint16_t id);
	int     (*alert)(const char *header);          /* 1 new, -2 known already */
	unsigned (*alerts)(void *out, unsigned max);
	bool    (*seen)(const char *header);           /* only asks */
} Posts_t;
static const Places_t *s_pl;                     /* 0: an older system */
static bool s_pick;                              /* the page is open */

static void lists_find(void)
{
	s_pl = (const Places_t *)SYS_Feature(54556u, 1);
	s_pick = false;
}

static bool known_already(const char *header, bool sure_)    /* the system remembers alerts, and tells who asks for them */
{
	const Posts_t *p = (const Posts_t *)SYS_Feature(54551u, 2);

	/* one heard once only may be damaged: it is not remembered */
	return p && (sure_ ? p->alert(header) == -2 : p->seen(header));
}

static uint32_t place_at(const char *h, unsigned i)   /* the i-th place of a header; no place has a code of 1,000,000 */
{
	uint32_t v = 0;

	for (h += 13; ; h += 7) {
		if (!i--) {
			for (unsigned k = 0; k < 6u; k++)
				v = v * 10u + (uint32_t)(h[k] - '0');
			return v;
		}
		if (h[6] != '-')
			return 1000000u;
	}
}

static char *put_place(char *o, uint32_t code)
{
	if (s_pl)
		s_pl->label(code, o);
	else
		UI_FormatDec(o, code, 6);
	while (*o)
		o++;
	return o;
}

/* choosing counties: true, the key was for that page */
static bool pick_takes(KEY_Code_t k, void (*back)(void))
{
	if (!s_pick) {
		if (k != KEY_STAR || !s_pl)
			return false;
		s_pick = true;
		s_pl->pick();
	} else if (!s_pl->pick_key((uint8_t)k)) {
		s_pick = false;
		back();
	}
	return true;
}

/* ------------------------------------------------------------------ the input */
#define SAR_CON  REG32(0x001E3100u)      /* the converter, as in driver/wire.c */
#define DAC_MUX  REG32(0x001E19ECu)      /* bits 24-30: the sound output's switches to channel 15, 0x73 all off */
#define DAC_DRV  REG32(0x001E19C4u)      /* the output's drivers */
#define OTHER1   REG32(0x001E0044u)      /* bit 18, 6 and 19 of these, and bit 0 of P33 4: channel 15's other sources */
#define OTHER2   REG32(0x001E1910u)
#define OTHER3   REG32(0x001E1964u)
#define RIGHT    (1u << 25 | 1u << 21)   /* the right output's two switches */
#define WORD15   0x0F4Au                 /* channel 15, 4 us a conversion */



static bool     s_on;
static uint32_t s_was_drv, s_was_mux, s_was1, s_was2, s_was3;
static uint8_t  s_was_p33;
static const char *s_why;
static void sar_point(void)
{
	SAR_CON = WORD15;
	SAR_CON |= 0x10u;
	SAR_CON |= 0x40u;
}

/* In the sampler's interrupt. The system reads the battery with the same converter and then turns it to the wire's pin: such a block
 * isn't the receiver's (1.3 ms). */
static void tap(const int16_t *x, uint32_t n)
{
	bool good = (SAR_CON >> 8 & 15u) == 15u;

	if (!good) {
		sar_point();
		irq.turns++;
	}
	feed(x, n, good);
}

static void let_go(void)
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
	irq.ring = s_b;
	irq.last = (int16_t)((REST - 512) * 16);
	for (unsigned i = 0; i < 64u; i++)
		irq.fir[i] = irq.last;
	irq.chk_reset = true;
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


/* ------------------------------------------------------------------ what it hears */
static uint16_t s_swing, s_top;          /* the last half second's swing in tenths of a step, + 1; the most of the last seconds */
static uint8_t  s_noise;                 /* the chip's noise meter: about 60 with no signal, 20 with a clear one */
static uint32_t s_freq, s_lost;

static uint32_t root(uint32_t v)
{
	uint32_t r = 0;

	for (uint32_t b = 1u << 15; b; b >>= 1)
		if ((r + b) * (r + b) <= v)
			r += b;
	return r;
}


static void check(void)
{
	Check_t c;
	int32_t mean;

	if (!irq.chk_new)
		return;
	irq.chk_new = false;
	c = irq.done;
	mean = c.sum / (int32_t)c.n;
	s_noise = (uint8_t)((s_noise + (BK4819_ReadRegister(0x65) & 0x7Fu) + 1u) / 2u);
	if (mean < -8 || mean > 8)           /* it rests elsewhere than thought: the next one is taken from there */
		return;
	s_swing = (uint16_t)(root((c.sq / c.n - (uint32_t)(mean * mean)) * 100u) + 1u);
	s_top = s_swing > s_top ? s_swing : (uint16_t)(s_top - (s_top - s_swing) / 8u);
}

/* ------------------------------------------------------------------ stored */
#define KEY 0x334D4153u                  /* "SAM3" */
static bool s_stored;

static uint32_t room(void)
{
	const StorageFeature_t *f = (const StorageFeature_t *)SYS_Feature(SYS_FEATURE_STORE, 2);
	uint32_t n = f && f->size >= sizeof *f ? f->capacity() : 0;
	return n > STORE ? STORE : n;
}

static void store(void)                  /* the texts and as much of the sound as fits */
{
	uint32_t n = sizeof(Meta_t) + s_b->m.len, r = room();

	s_dirty = false;
	if (!r || r < sizeof(Meta_t))
		return;
	s_b->m.magic = KEY;
	s_b->m.hz10 = s_freq;
	if (((const StorageFeature_t *)SYS_Feature(SYS_FEATURE_STORE, 2))->save(KEY, &s_b->m, n > r ? r : n))
		s_stored = true;
	else
		s_dirty = true;                  /* within 5 s of the last one: later */
}

static void load(void)
{
	uint32_t r = room(), n;

	if (r < sizeof(Meta_t))
		return;
	n = ((const StorageFeature_t *)SYS_Feature(SYS_FEATURE_STORE, 2))->load(KEY, &s_b->m, r);
	if (n < sizeof(Meta_t) || s_b->m.magic != KEY || s_b->m.nseg > SEGS) {
		core_reset();
		return;
	}
	if (s_b->m.len > n - sizeof(Meta_t))
		s_b->m.len = n - sizeof(Meta_t);
	s_b->m.best[HDR_MAX] = 0;
	for (unsigned i = 0; i < COPIES; i++)
		s_b->m.copy[i][HDR_MAX] = 0;
	s_old = s_stored = true;
}

/* ------------------------------------------------------------------ listening */
static void tune(void)
{
	s_freq = APP_Vfo()->freq;
	RADIO_ProbeListen(s_freq);           /* parked there, wide, with the squelch open */
	s_noise = 60;
	s_swing = s_top = 0;
	irq.chk_reset = true;
	irq.chk_new = false;
}

static void listen(void)
{
	uint32_t w = irq.w;

	if (w - s_n > RING - PRE_N) {        /* a tick took too long: what was overwritten is left out */
		s_lost += w - s_n;
		s_n = w & ~7u;
		s_cap_on = false;
		s_best_c = 0;
	}
	for (unsigned k = 0; k < 480u && s_n != w; k++)
		sample(s_b->ring[s_n % RING]);
}

/* ------------------------------------------------------------------ the screen: a row a tick, and only when it changed */
static bool     s_page;
static uint8_t  s_row;
static uint32_t s_shown[10], s_ask;
static uint32_t s_next;

static char *put_n(char *o, const char *s, unsigned n)
{
	while (n-- && *s)
		*o++ = *s++;
	*o = 0;
	return o;
}

static char *put_mhz(char *o, uint32_t f10)   // 10 Hz units -> "162.550"
{
	uint32_t khz = (f10 + 50u) / 100u;
	o = PutInt(o, (int)(khz / 1000u));
	*o++ = '.';
	*o++ = (char)('0' + khz / 100u % 10u);
	*o++ = (char)('0' + khz / 10u % 10u);
	*o++ = (char)('0' + khz % 10u);
	*o = 0;
	return o;
}


// the header's fields: [0] ORG, [1] EEE, [2] the first location, [3] after '+' (TTTT), [4] JJJHHMM, [5] the sender
static bool fields(const char *h, const char *f[6])
{
	unsigned i;

	if (!h[0])
		return false;
	f[0] = h + 5;
	f[1] = h + 9;
	f[2] = h + 13;
	for (i = 13; h[i] && h[i] != '+'; i++)
		;
	if (!h[i])
		return false;
	f[3] = h + i + 1;
	f[4] = h + i + 6;
	f[5] = h + i + 14;
	return true;
}


static char *tenths(char *o, uint16_t v)
{
	if (!v)
		return Put(o, "-");
	v--;
	return PutInt(Put(PutInt(o, v / 10u), "."), v % 10u);
}


static void put_row(unsigned r, const char *b, uint16_t color)
{
	uint32_t h = hash(b) ^ (uint32_t)color * 40503u;

	h = h ? h : 1u;
	if (s_shown[r] == h)
		return;
	s_shown[r] = h;
	Print((int)r, b, color);
}

static uint16_t hears(char *o)           /* the line that says whether it works */
{
	if (!s_top) {
		Put(o, "WAITING FOR AUDIO");
		return COLOR_DIM;
	}
	if (s_top <= 30u) {
		Put(o, "NO AUDIO DETECTED");
		return COLOR_WARN;
	}
	if (s_noise >= 45u) {
		Put(o, "NOISE ONLY, NO SIGNAL");
		return COLOR_WARN;
	}
	Put(o, s_noise >= 30u ? "RECEIVING, WEAK" : "RECEIVING, CLEAR");
	return COLOR_RX;
}

static void row_check(unsigned r, char *b, uint16_t *color)
{
	Check_t c = irq.done;
	char *o = b;

	switch (r) {
	case 0: *color = hears(b); break;
	case 2: tenths(Put(o, "AUDIO LEVEL   "), s_swing); break;
	case 3: tenths(Put(o, "AUDIO PEAK    "), s_top); break;
	case 4:
		o = Put(o, "IDLE LEVEL    ");
		if (c.n)
			PutInt(o, c.rest + (int)(c.sum / (int32_t)c.n));
		break;
	case 5:
		o = Put(o, "MIN-MAX       ");
		if (c.n)
			PutInt(Put(PutInt(o, c.lo), "-"), c.hi);
		*color = c.n && (c.lo < 4u || c.hi > 1019u) ? COLOR_WARN : COLOR_TEXT;
		break;
	case 6: PutInt(Put(o, "NOISE         "), s_noise); break;
	case 1: PutInt(Put(o, "GAPS          "), (int)(irq.gaps % 1000000u)); *color = COLOR_DIM; break;
	case 7:
		o = PutInt(Put(o, "LOST          "), (int)(s_lost / 8u % 100000u));
		Put(o, " MS");
		*color = COLOR_DIM;
		break;
	case 8:
		o = PutInt(Put(o, "MAX RECORDING "), (int)(s_cap / 4000u));
		o = PutInt(Put(o, "."), (int)(s_cap / 400u % 10u));
		Put(o, " S");
		*color = COLOR_DIM;
		break;
	case 9: Put(o, "MENU  BACK"); *color = COLOR_DIM; break;
	default: break;
	}
}

static void row_main(unsigned r, char *b, uint16_t *color)
{
	const Meta_t *m = &s_b->m;
	const char *f[6];
	bool have = fields(m->best, f);
	char *o = b;
	unsigned n;

	switch (r) {
	case 0:
		o = put_mhz(o, s_freq);
		Put(o, s_tone ? "  TONES" : "");
		*color = s_tone ? COLOR_ACCENT : COLOR_INFO;
		break;
	case 1: *color = hears(b); break;
	case 2:
		o = PutInt(Put(o, "BURSTS "), m->bursts);
		o = PutInt(Put(o, "  ENDS "), m->eoms);
		*color = m->bursts ? COLOR_TEXT : COLOR_DIM;
		break;
	case 3:
		n = m->len / 400u;               /* tenths of a second */
		o = PutInt(Put(o, "RECORDED "), (int)(n / 10u));
		o = PutInt(Put(o, "."), (int)(n % 10u));
		Put(o, s_rec ? " S REC" : s_stored && !s_dirty ? " S SAVED" : " S");
		*color = s_rec ? COLOR_TX : COLOR_DIM;
		break;
	case 4:
		if (have) {
			if (s_pl)
				s_pl->alert(f[1], b);
			else
				put_n(Put(b, "EVENT "), f[1], 3);
			*color = f[1][0] == 'R' && f[1][2] == 'T' ? COLOR_ACCENT : COLOR_TX;   /* RWT, RMT: a test */
		} else {
			Put(b, m->bursts ? "BURSTS UNREADABLE" : "WAITING FOR ALERT");
			*color = m->bursts ? COLOR_WARN : COLOR_DIM;
		}
		break;
	case 5:
		if (have) {
			o = f[0][0] == 'W' ? Put(o, "NWS") : put_n(o, f[0], 3);
			if (s_old)
				Put(o, "  SAVED");
			else if (m->agree >= 2u)
				PutInt(Put(o, "  MATCH "), m->agree);
			else if (m->summed > 1u)
				PutInt(Put(o, "  COMBINED "), m->summed);
			else if (m->summed)
				Put(o, "  TENTATIVE");
			else
				Put(o, "  1 BURST");
			*color = s_old ? COLOR_DIM : sure(m) ? COLOR_RX : COLOR_WARN;
		}
		break;
	case 6:
	case 7:
		if (have) {                      /* the places, two at a time, for 2 s when there are more */
			unsigned at = 0;
			uint32_t code;

			for (n = 0; place_at(m->best, n) < 1000000u; n++)
				;
			if (n > 2u)
				at = gAppsUptimeMs / 2000u % ((n + 1u) / 2u) * 2u;
			at += r - 6u;
			if (at < n) {
				char one[24];

				code = place_at(m->best, at);
				put_place(o, code);
				put_n(Put(one, "ZCZC-WXR-TOR-"), m->best + 13 + 7u * at, 6);
				one[19] = '+';
				one[20] = 0;
				if (s_pl && s_pl->ours(one) == 1)
					*color = COLOR_RX;
			}
		}
		break;
	case 8:
		if (have) {                      /* JJJHHMM issued (UTC), TTTT valid for: "DAY365 16:03Z +00:15" */
			o = put_n(Put(o, "DAY"), f[4], 3);
			o = put_n(Put(o, " "), f[4] + 3, 2);
			o = put_n(Put(o, ":"), f[4] + 5, 2);
			o = put_n(Put(o, "Z +"), f[3], 2);
			put_n(Put(o, ":"), f[3] + 2, 2);
		}
		break;
	default:
		if ((int32_t)(s_ask - gAppsUptimeMs) > 0) {
			Put(b, "0 AGAIN: CLEAR ALL");
			*color = COLOR_WARN;
		} else {
			Put(b, s_pl ? "MENU MORE  * COUNTIES" : "MENU CHECK  0 CLEAR");
			*color = COLOR_DIM;
		}
	}
}

static void draw(void)
{
	char b[64];
	uint16_t color = COLOR_TEXT;

	if (s_row >= 10u) {
		if ((int32_t)(gAppsUptimeMs - s_next) < 0)
			return;
		s_next = gAppsUptimeMs + 250u;
		s_row = 0;
	}
	b[0] = 0;
	if (s_page)
		row_check(s_row, b, &color);
	else
		row_main(s_row, b, &color);
	b[21] = 0;
	put_row(s_row, b, color);
	s_row++;
}

/* ------------------------------------------------------------------ over the cable: "!app same", "!app same snd N"
 * Every line ends with a checksum, " *HH": the exclusive or of the characters before it, as the cable flips bits. */
#if MON_ENABLE
static char *hex(char *o, unsigned v, unsigned digits_)
{
	while (digits_--)
		*o++ = "0123456789ABCDEF"[v >> (digits_ * 4u) & 15u];
	*o = 0;
	return o;
}

static void send(char *b)
{
	unsigned x = 0;
	char *o = b;

	while (*o)
		x ^= (uint8_t)*o++;
	hex(Put(o, " *"), x, 2);
	MON_Line(b);
}

static void send_text(const char *what, unsigned i, const char *t)
{
	char b[96];

	for (unsigned k = 0, n = slen(t); k < n; k += 60u) {
		char *o = PutInt(Put(b, what), (int)i);
		o = PutInt(Put(o, " "), (int)k);
		put_n(Put(o, " "), t + k, 60);
		send(b);
	}
}

static bool mon(const char *a)
{
	char b[160], *o;
	Meta_t *m;

	while (*a == ' ')
		a++;
	if (!s_b || !(a[0] == 's' && a[1] == 'a' && a[2] == 'm' && a[3] == 'e'))
		return false;
	m = &s_b->m;
	a += 4;
	while (*a == ' ')
		a++;
	if (a[0] == 's' && a[1] == 'n' && a[2] == 'd') {   /* 512 bytes of the sound from N x 512 on */
		uint32_t at = 0;
		for (a += 3; *a == ' '; a++)
			;
		while (*a >= '0' && *a <= '9')
			at = at * 10u + (uint32_t)(*a++ - '0');
		at *= 512u;
		for (uint32_t end = at + 512u; at < end && at < m->len; at += 32u) {
			o = Put(hex(Put(b, "@d "), at, 4), " ");
			for (uint32_t k = at; k < at + 32u && k < m->len; k++)
				o = hex(o, s_b->snd[k], 2);
			send(b);
		}
		return true;
	}
	o = PutInt(Put(b, "@same 0.4 freq10 "), (int)s_freq);
	o = PutInt(Put(o, " old "), s_old);
	o = PutInt(Put(o, " bursts "), m->bursts);
	o = PutInt(Put(o, " ends "), m->eoms);
	o = PutInt(Put(o, " agree "), m->agree);
	PutInt(Put(o, " summed "), m->summed);
	send(b);
	o = PutInt(Put(b, "@input swing "), s_swing);
	o = PutInt(Put(o, " most "), s_top);
	o = PutInt(Put(o, " noise "), s_noise);
	o = PutInt(Put(o, " rest "), irq.done.rest);
	o = PutInt(Put(o, " lo "), irq.done.lo);
	o = PutInt(Put(o, " hi "), irq.done.hi);
	o = PutInt(Put(o, " turns "), (int)irq.turns);
	o = PutInt(Put(o, " lost "), (int)s_lost);
	PutInt(Put(o, " gaps "), (int)irq.gaps);
	send(b);
	o = PutInt(Put(b, "@tones ms "), (int)s_tone_total);
	o = PutInt(Put(o, " now_ms "), (int)s_time);
	PutInt(Put(o, " kept_ms "), m->tone_ms);
	send(b);
	o = Put(b, "@pieces");
	for (unsigned i = 0; i < m->nseg; i++)
		o = PutInt(Put(PutInt(Put(o, " "), (int)m->seg[i]), ":"), (int)m->seg_ms[i]);
	send(b);
	send_text("@best ", 0, m->best);
	for (unsigned i = 0; i < COPIES; i++)
		if (m->copy[i][0]) {
			PutInt(Put(PutInt(Put(b, "@fit "), (int)i), " "), m->score[i]);
			send(b);
			send_text("@copy ", i, m->copy[i]);
		}
	PutInt(Put(b, "@sound "), (int)m->len);
	send(b);
	return true;
}
#endif

/* ------------------------------------------------------------------ the app */
static void frame(void)
{
	Clear("SAME DECODER", "");
	memset(s_shown, 0, sizeof s_shown);
	s_row = 0;
	if (!s_on) {
		Print(3, "AUDIO UNAVAILABLE:", COLOR_WARN);
		Print(4, s_why ? s_why : "", COLOR_TEXT);
		Print(9, "EXIT", COLOR_DIM);
	}
}

#ifdef SIM
static void sim(void)                    /* the emulator has no Timer 1 interrupt: as many blocks as the clock says */
{
	static uint32_t done;
	int16_t x[32];

	for (unsigned n = 0; n < 60u && (gAppsUptimeMs - done) * 3u >= 4u; n++) {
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
	if (full && s_pick)                  /* the screen was used by the system: from the start */
		s_pl->pick();
	else if (full)
		frame();
	if (!s_on)
		return APPS_STAY;
#ifdef SIM
	sim();
#endif
	if (DAC_DRV & 1u << 21)
		let_go();                        /* the system opened its sound output anew */
	check();
	listen();
	if (s_dirty && !s_tone && !s_cap_on && !s_rec && s_n - s_tone_end > 6u * 8000u) {
		if (s_b->m.best[0] && sure(&s_b->m) && !s_old)
			(void)known_already(s_b->m.best, true);
		store();
	}
	if (s_pick)
		s_pl->pick_draw();
	else
		draw();
	return APPS_STAY;
}

static AppsResult_t key(KEY_Code_t k)
{
	if (s_on && pick_takes(k, frame))
		return APPS_STAY;
	if (k == KEY_ACT_EXIT) {
		if (!s_page || !s_on)
			return APPS_EXIT;
		s_page = false;
		frame();
		return APPS_STAY;
	}
	if (!s_on)
		return APPS_STAY;
	if (k == KEY_ACT_MENU) {
		s_page = !s_page;
		frame();
	} else if (k == KEY_ACT_UP || k == KEY_ACT_DOWN) {
		APP_Step(k == KEY_ACT_UP ? 1 : -1);
		tune();
	} else if (KEY_Digit(k) == 0 && !s_page) {
		if ((int32_t)(s_ask - gAppsUptimeMs) > 0) {
			core_reset();
			s_stored = false;
			s_ask = gAppsUptimeMs;
		} else
			s_ask = gAppsUptimeMs + 3000u;
	}
	s_row = 0;
	return APPS_STAY;
}

static void enter(void)
{
	void *spare;

	lists_find();
	s_mean16 = (REST - 512) * 16 * 1024;
	s_ask = s_next = gAppsUptimeMs;
	APP_HoldSaves(true);
	APP_OwnSide();
	if (!FMRX_BeepPrepare()) {           /* it takes memory too: first */
		s_why = "AUDIO OUTPUT IN USE";
		return;
	}
	for (s_cap = 14336u; s_cap >= 2048u; s_cap -= 1024u) {   /* as much sound as fits, with some memory left over */
		s_b = (Big_t *)malloc(sizeof(Big_t) + s_cap);
		spare = s_b ? malloc(2048u) : 0;
		if (spare) {
			free(spare);
			break;
		}
		if (s_b)
			free(s_b);
		s_b = 0;
	}
	if (!s_b) {
		s_why = "NOT ENOUGH MEMORY";
		return;
	}
	memset(s_b, 0, sizeof(Big_t));
	core_reset();
	load();
	if (!input_start())
		return;
	RADIO_ProbeBegin();
	tune();
#if MON_ENABLE
	gMonApp = mon;
#endif
}

static void leave(void)
{
#if MON_ENABLE
	gMonApp = 0;
#endif
	if (s_on) {
		input_stop();
		RADIO_ProbeEnd();
		if (s_dirty)
			store();
	}
	if (s_b)
		free(s_b);
	s_b = 0;
	APP_HoldSaves(false);
}

USER_APP_RX("SAME DECODER", enter, key, tick, leave,
            "NOAA ALERT HEADERS\n"
            "MENU  INPUT CHECK\n"
            "UP    NEXT CHANNEL\n"
            "DOWN  PREV CHANNEL\n"
            "0     CLEAR (TWICE)\n"
            "*     COUNTIES\n"
            "EXIT  CLOSE APP\n"
            "GREEN: VERIFIED BY\n2 MATCHING BURSTS\n"
            "OR A COMBINED DECODE");
#endif
