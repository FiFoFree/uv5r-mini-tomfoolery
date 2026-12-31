/* WX WATCH: a test of a background weather watch, receive only. For Open-UV5R-Mini 1.0.28 and later. Nothing is flashed.
 *
 * The radio stays on its channel. Every 2.5 s it goes to a NOAA channel for about 0.15 s, with the speaker off, and looks for the
 * tones of a SAME header or the 1050 Hz alarm tone. When NOAA is silent it waits up to 1.15 s for the sound to come back, as the
 * silence may be the one between two headers. During a call it only looks for the 1050 Hz tone, every 6 s. When it finds something
 * it stays, reads the header, sounds an alarm for its own county and plays the message.
 *
 * It measures what the plan has to know: how long the sound takes to settle after changing frequency, how much of the time is
 * spent away, how long the gap in a call is, and false alarms. The numbers are kept when the app is closed; 0 twice clears them.
 *
 * 0.5: with SWITCHBOARD 15 the counties are chosen with *, names come from the system's lists, and an alert the system knows
 * already doesn't sound the alarm again. With no county chosen every alert counts. On older systems every alert counts, unless HERE is set.
 *
 * Main page:  1-7 the NOAA channel, 8 the strongest   * counties   MENU next page   9 try the alarm   0 twice clear   EXIT leave
 *
 * The decoder and the audio input are those of SAME 0.4 (cvhviz found the input, OK1CDJ's way of using it).
 * Built with, and in part taken from, Open UV-5R Mini: https://github.com/MegaTheLEGEND/Open-UV5R-Mini */

#ifndef SAME_HOST_TEST
#include "app/userapp.h"
#include "bsp/ac695n.h"
#include "driver/bk4819.h"
#include "platform/jl_sdk/bt_le.h"
#include "platform/jl_sdk/fmrx.h"

#define APP_VERSION "0.5"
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
static int16_t  s_fir[64];
static uint8_t  s_fir_at, s_third, s_run;   /* s_run: equal readings in a row */
static int16_t  s_last;
static int32_t  s_rest = (REST - 512) * 16 * 2048;   /* the mean reading over 85 ms, times 2048 */
static volatile uint32_t s_w;            /* 8 kHz samples written */
static volatile uint32_t s_gaps;         /* stretches the sampler missed; quiet moments count too */

/* 63 taps, flat to 3.5 kHz, 38 dB down at 4.5 kHz and 60 at 5; half of them, the last is the middle */
static const int16_t FIR[32] = {
	7, -7, -25, -22, 16, 57, 48, -28, -106, -90, 42, 179, 156, -60, -285, -257,
	78, 436, 410, -96, -660, -653, 112, 1025, 1085, -125, -1766, -2108, 134, 4543, 8947, 10794
};

/* Readings, 24,000 a second: (reading - 512) * 16. As in SAME 0.4: with a phone connected, Bluetooth's interrupt holds the sampler
 * up for about 0.5 to 0.8 ms every 15 ms, and the system repeats the last reading. Four or more equal ones in a row are taken for one,
 * and the mean goes in for the rest: no tone at all, so a bit is judged by what was heard of it. */
static void feed(const int16_t *x, uint32_t n, bool good)
{
	for (uint32_t i = 0; i < n; i++) {
		int16_t v = x[i], level = (int16_t)(s_rest / 2048);

		s_run = v == s_last && good ? (uint8_t)(s_run < 200u ? s_run + 1u : s_run) : 0;
		if (good) {
			s_last = v;
			s_rest += v - level;
		}
		if (s_run == 3u) {               /* the ones before it too, but the first: that was a reading */
			s_fir[(s_fir_at - 1u) & 63u] = s_fir[(s_fir_at - 2u) & 63u] = level;
			s_gaps++;
		}
		s_fir[s_fir_at] = !good || s_run >= 3u ? level : v;
		s_fir_at = (uint8_t)((s_fir_at + 1u) & 63u);
		if (++s_third == 3u) {
			unsigned a = s_fir_at + 1u, b = s_fir_at + 63u;   /* the oldest and the newest of the 63 */
			int32_t y = 0;

			s_third = 0;
			for (unsigned k = 0; k < 31u; k++, a++, b--)
				y += FIR[k] * (s_fir[a & 63u] + s_fir[b & 63u]);
			y += FIR[31] * s_fir[a & 63u];
			s_b->ring[s_w % RING] = (int16_t)(y >> 15);
			s_w++;
		}
	}
}

/* =================================================================== one look at the sound (no radio parts: tested on a PC) */
typedef struct { uint8_t q, lo, t; uint16_t rms; } Look_t;   /* percent of the sound in the SAME tones, in the weaker of them, at 1050 Hz */

static uint32_t root(uint32_t v)
{
	uint32_t r = 0;

	for (uint32_t b = 1u << 15; b; b >>= 1)
		if ((r + b) * (r + b) <= v)
			r += b;
	return r;
}

static uint8_t part(uint32_t v, uint32_t whole)
{
	uint32_t p = v / (whole / 100u + 1u);
	return (uint8_t)(p > 100u ? 100u : p);
}

/* n samples of the ring from number at on; n is a multiple of 160, at most 960 */
static Look_t look_at(uint32_t at, unsigned n)
{
	static const uint32_t W[3] = { 838860800u, 1118481067u, 563714458u };   /* 1562.5, 2083.33 and 1050 Hz at 8 kHz */
	Look_t r = { 0, 0, 0, 0 };
	uint32_t p = 0, e[2] = { 0, 0 }, low = 0xFFFFFFFFu, ph = 0;
	int32_t mean = 0, c[2] = { 0, 0 }, s[2] = { 0, 0 }, ct = 0, st = 0;

	for (unsigned i = 0; i < n; i++)
		mean += s_b->ring[(at + i) % RING];
	mean /= (int32_t)n;
	for (unsigned i = 0; i < n; i++) {
		int32_t x = (s_b->ring[(at + i) % RING] - mean) >> 3;
		uint32_t a;

		p += (uint32_t)(x * x);
		for (unsigned k = 0; k < 2u; k++) {
			a = W[k] * i >> 24;
			c[k] += x * (sine(a + 64u) >> 4);
			s[k] += x * (sine(a) >> 4);
		}
		a = ph >> 24;
		ph += W[2];
		ct += x * (sine(a + 64u) >> 4) >> 3;
		st += x * (sine(a) >> 4) >> 3;
		if (i % 16u == 15u) {            /* half a bit is 7.7 samples: 16 is about a bit */
			for (unsigned k = 0; k < 2u; k++) {
				c[k] >>= 10;
				s[k] >>= 10;
				e[k] += (uint32_t)(c[k] * c[k] + s[k] * s[k]) >> 8;
				c[k] = s[k] = 0;
			}
		}
		if (i % 160u == 159u) {
			ct >>= 10;
			st >>= 10;
			a = (uint32_t)(ct * ct + st * st);
			low = a < low ? a : low;
			ct = st = 0;
		}
	}
	p = p / n + 1u;                      /* the mean square, of eighths */
	r.rms = (uint16_t)root(p);
	/* a tone of amplitude A: 16 samples add up to 8A, 160 to 80A / 8 = 10A; its mean square is A x A / 2 */
	for (unsigned k = 0; k < 2u; k++)
		e[k] = e[k] / (n / 16u) * 2u;    /* x 256 / 128 */
	r.q = part(e[0] + e[1], p);
	r.lo = part(e[0] < e[1] ? e[0] : e[1], p);
	r.t = part(low / 200u, p);
	return r;
}

enum { NONE, QUIET, TONE, SAME };
static unsigned kind_of(Look_t r, unsigned quiet)
{
	if (r.rms <= quiet)
		return QUIET;
	if (r.t >= 60u)
		return TONE;
	return r.q >= 50u && r.lo >= 8u ? SAME : NONE;
}
/* =================================================================== the watch (no radio parts either) */
#define EVERY    2500u                   /* ms from check to check */
#define EVERY_C  6000u                   /* in a call: only for the 1050 Hz tone, which lasts 8 s or more */
#define SETTLE   320u                    /* samples at 8 kHz not believed after a change of frequency: 40 ms */
#define WINDOW   800u                    /* looked at: 100 ms */
#define AGAIN    960u                    /* and once more to be sure: 120 ms */
#define DEAD     9200u                   /* the longest wait in dead air: 1.15 s */
#define BINS     28u                     /* of 5 ms, for how long the sound takes to settle */
#define PLAY_MS  150000u

static bool hw_away(void);               /* to the NOAA channel, speaker off, the ring filling from sample s_w on */
static void hw_home(void);               /* back to the radio's channel */
static bool hw_busy(void);               /* a call on it */
static unsigned hw_noise(void);          /* the chip's noise meter */
static void hw_alarm(void);              /* begins the alarm; the machine goes on in ALARM until hw_alarming() is false */
static bool hw_alarming(void);
static bool hw_play(void);               /* the NOAA channel on the speaker, the ring filling */
static uint32_t hw_ms(void);
static int  hw_ours(const char *h);      /* as is_ours(); -1: no county is chosen */
static bool hw_known(const char *h, bool sure_);/* an alert the system had before */

typedef struct {                         /* kept: at most 256 bytes */
	uint32_t checks, away, watched;      /* ms */
	uint32_t incall, dead, nostation;
	uint16_t suspects, tones, heads, alarms;
	uint32_t gap_n, gap_ms;
	uint16_t gap_max, away_max;
	uint32_t bin_n, bin[BINS];
	uint16_t level[12];                  /* checks by loudness: under 2, 4, 8 ... */
	char     what[4];                    /* the last alert's event */
	uint8_t  toned, ours, sure, places;
	uint32_t at;                         /* and when, ms watched */
} Stats_t;
static Stats_t  s_st;

enum { HOME, CHECK, DEADAIR, SURE, CATCH, ALARM, PLAY };
static uint8_t  s_state, s_looks;        /* s_looks: short looks left, where dead air can't be told from a weak station */
static bool     s_call, s_was_call, s_force;
static uint32_t s_t0, s_from, s_due, s_left, s_step_at, s_gap_at, s_look_n, s_quiet_n;
static uint16_t s_floor, s_past;         /* the quietest it gets, times 8; the last 16 checks: a bit each, 1 dead air */
static uint8_t  s_first;                 /* what was seen first */
static Look_t   s_seen;
static uint8_t  s_meter;

static unsigned quiet_line(void) { return s_floor / 8u * 3u / 2u + 2u; }

static unsigned ones(unsigned v)
{
	unsigned n = 0;
	for (; v; v &= v - 1u)
		n++;
	return n;
}

static void go_home(uint32_t next)
{
	uint32_t now;

	hw_home();
	now = hw_ms();
	s_st.away += now - s_left;
	if (now - s_left > s_st.away_max && s_state != ALARM && s_state != PLAY && s_state != CATCH)
		s_st.away_max = (uint16_t)(now - s_left);
	s_gap_at = s_was_call ? s_left : 0;
	s_state = HOME;
	s_due = now + next;
}

/* the first sample after which all the rest are about as loud as at the end, ms; 0: not enough checks yet */
static unsigned settled(void)
{
	uint32_t ref = 0;
	unsigned i;

	if (s_st.bin_n < 40u)
		return 0;
	for (i = BINS / 2u; i < BINS; i++)
		ref += s_st.bin[i];
	ref /= BINS - BINS / 2u;
	for (i = BINS; i && s_st.bin[i - 1u] * 5u >= ref * 3u && s_st.bin[i - 1u] * 3u <= ref * 5u; i--)
		;
	return i * 5u + 5u;
}

static void bins(void)
{
	for (unsigned b = 0; b < BINS; b++) {
		int32_t mean = 0;
		uint32_t e = 0;
		for (unsigned i = 0; i < 40u; i++)
			mean += s_b->ring[(s_t0 + b * 40u + i) % RING];
		mean /= 40;
		for (unsigned i = 0; i < 40u; i++) {
			int32_t x = (s_b->ring[(s_t0 + b * 40u + i) % RING] - mean) >> 3;
			e += (uint32_t)(x * x);
		}
		s_st.bin[b] += root(e / 40u);
	}
	s_st.bin_n++;
}

static void begin_catch(uint32_t from)   /* the decoder reads from this sample on */
{
	int32_t mean = 0;

	for (unsigned i = 0; i < 256u; i++)
		mean += s_b->ring[(from + i) % RING];
	core_reset();
	memset(s_win, 0, sizeof s_win);
	s_c[0] = s_c[1] = s_s[0] = s_s[1] = s_p = 0;
	s_wi = 0;
	s_q = 0;
	s_tone = false;
	s_amp = 0;
	s_mean16 = mean * 4;
	s_n = from & ~7u;
	s_tone_end = s_n;
}

static void listen(void)
{
	uint32_t w = s_w;

	if (w - s_n > RING - 64u) {          /* a tick took too long */
		s_n = w & ~7u;
		s_cap_on = false;
		s_best_c = 0;
	}
	for (unsigned k = 0; k < 640u && s_n != w; k++)
		sample(s_b->ring[s_n % RING]);
}

/* for systems before SWITCHBOARD 15. 00000: every alert counts. Or your own county's FIPS code, state and county */
static const char HERE[] = "00000";

/* is it for here? Whole state and whole country count too. The first digit is a part of the county */
static bool is_ours(const char *h)
{
	unsigned n = 0;
	bool ours = HERE[0] == '0' && HERE[1] == '0';

	for (const char *p = h + 13; *p >= '0' && *p <= '9'; p += 7) {
		bool state = p[1] == HERE[0] && p[2] == HERE[1], all = p[3] == '0' && p[4] == '0' && p[5] == '0';
		n++;
		ours |= state && (all || (p[3] == HERE[2] && p[4] == HERE[3] && p[5] == HERE[4]));
		ours |= all && p[1] == '0' && p[2] == '0';
		if (p[6] != '-')
			break;
	}
	(void)n;
	return ours;
}

#ifdef SAME_HOST_TEST
static int  hw_ours(const char *h) { return is_ours(h); }
static bool hw_known(const char *h, bool sure_) { (void)h; (void)sure_; return false; }
#endif

static char     s_heard[HDR_MAX + 1];    /* the last header, for the screen: its places */
static bool     s_again;                 /* and that it was known already */

static void decide(bool toned)
{
	const Meta_t *m = &s_b->m;
	bool have = m->best[0] != 0;

	/* 0.9 s of the header's tones and no end of message: a header too noisy to read. Better a needless alarm than none */
	if (!have && !toned && (s_tone_total < 900u || m->eoms)) {
		s_st.suspects++;
		go_home(EVERY);
		return;
	}
	s_st.heads = (uint16_t)(s_st.heads + have);
	s_st.tones = (uint16_t)(s_st.tones + toned);
	memcpy(s_st.what, have ? m->best + 9 : "???", 3);
	s_st.what[3] = 0;
	s_st.places = 0;
	if (have)
		for (const char *p = m->best + 13; *p >= '0' && *p <= '9'; p += 7) {
			s_st.places++;
			if (p[6] != '-')
				break;
		}
	s_st.toned = toned;
	s_st.ours = have ? hw_ours(m->best) : 2;   /* 255: every county counts */
	s_st.sure = have && sure(m);
	s_again = have && hw_known(m->best, s_st.sure);
	memcpy(s_heard, m->best, sizeof s_heard);
	s_st.at = s_st.watched;
	if (have && (!s_st.ours || s_again)) {
		go_home(EVERY);
		return;
	}
	s_st.alarms++;
	s_state = ALARM;
	hw_alarm();
}

static void step(void)                   /* every tick */
{
	uint32_t now = hw_ms(), got;
	unsigned k;

	s_st.watched += now - s_step_at;
	s_step_at = now;
	switch (s_state) {
	case HOME:
		s_call = hw_busy();
		if (s_gap_at && (s_call || now - s_gap_at > 1500u)) {
			if (s_call) {                /* the call is heard again */
				uint32_t g = now - s_gap_at;
				s_st.gap_n++;
				s_st.gap_ms += g;
				s_st.gap_max = g > s_st.gap_max ? (uint16_t)g : s_st.gap_max;
			}
			s_gap_at = 0;
		}
		if (s_call && !s_was_call && !s_force && (int32_t)(s_due - now) < 500)
			s_due = now + 500u;          /* a call has just begun */
		if (s_call != s_was_call && !s_call && s_due - now > EVERY && (int32_t)(s_due - now) > 0)
			s_due = now + EVERY;
		if (!s_gap_at)
			s_was_call = s_call;
		if ((int32_t)(now - s_due) < 0)
			return;
		s_left = now;
		if (!hw_away()) {
			s_due = now + 500u;
			return;
		}
		s_t0 = s_w;
		s_from = s_t0 + SETTLE;
		s_state = CHECK;
		return;
	case CHECK:
		if ((int32_t)(s_w - s_from) < (int32_t)WINDOW)
			return;
		s_seen = look_at(s_from, WINDOW);
		s_meter = (uint8_t)hw_noise();
		if (!s_looks)
			s_st.checks++;
		if (!s_floor || s_seen.rms * 8u < s_floor)
			s_floor = (uint16_t)(s_seen.rms * 8u > 60000u ? 60000u : s_seen.rms * 8u + 1u);
		else
			s_floor = (uint16_t)(s_floor + s_floor / 64u + (s_floor < 60000u));
		for (k = 0; k < 11u && s_seen.rms >> (k + 1u); k++)
			;
		s_st.level[k]++;
		k = kind_of(s_seen, quiet_line());
		if (k == NONE && !s_was_call && (kind_of(look_at(s_from, 480), quiet_line()) == SAME ||
		                                 kind_of(look_at(s_from + 320u, 480), quiet_line()) == SAME))
			k = SAME;                    /* a header began or ended meanwhile */
		if (!s_looks)
			s_past = (uint16_t)(s_past << 1 | (k == QUIET));
		if (k == NONE && s_meter < 45u && s_st.bin_n < 60000u)
			bins();
		if (s_was_call) {
			s_st.incall++;
			if (k != TONE) {
				go_home(EVERY_C);
				return;
			}
		}
		if (k == TONE || k == SAME) {
			s_looks = 0;
			s_first = (uint8_t)k;
			s_from += WINDOW;
			s_state = SURE;
			return;
		}
		if (k == QUIET && s_meter >= 45u && !s_looks) {
			s_st.nostation++;            /* hiss at its quietest: no station to wait for */
			go_home(EVERY);
			return;
		}
		if (k == QUIET && !s_looks)
			s_st.dead++;
		if (k == QUIET && ones(s_past) <= 9u && !s_looks) {
			s_from += WINDOW;
			s_quiet_n = s_from;
			s_state = DEADAIR;
			return;
		}
		if (k == QUIET && !s_looks)
			s_looks = 3;                 /* mostly quiet: a weak station. Two more short looks */
		if (s_looks)
			s_looks--;
		if (k != QUIET)
			s_looks = 0;
		go_home(s_looks ? 300u : EVERY - 150u);
		return;
	case DEADAIR:
		if ((int32_t)(s_w - s_from) < 480)
			return;
		s_seen = look_at(s_from, 480);
		k = kind_of(s_seen, quiet_line());
		s_from += 480u;
		if (k == QUIET) {
			if (s_from - s_quiet_n >= DEAD)
				go_home(EVERY);
			return;
		}
		if (s_from - s_quiet_n > 480u * 40u) {
			go_home(EVERY);
			return;
		}
		s_state = SURE;                  /* sound again: the part just looked at may be half dead air */
		s_first = NONE;
		return;
	case SURE:
		got = s_first == NONE ? 800u : AGAIN;
		if ((int32_t)(s_w - s_from) < (int32_t)got)
			return;
		s_seen = look_at(s_from, got);
		k = kind_of(s_seen, quiet_line());
		if (k == NONE && s_first == SAME)
			k = kind_of(look_at(s_from + got - 480u, 480), quiet_line());
		if (k == QUIET && s_first == SAME) {   /* a header that just ended: the next one comes in a second */
			s_from += got;
			s_quiet_n = s_from;
			s_state = DEADAIR;
			return;
		}
		if (k != SAME && k != TONE) {
			s_st.suspects = (uint16_t)(s_st.suspects + (s_first != NONE));
			go_home(EVERY);
			return;
		}
		if (k == TONE && s_first == TONE) {
			core_reset();
			decide(true);
			return;
		}
		if (k == TONE) {                 /* after dead air: look once more */
			s_first = TONE;
			s_from += got;
			return;
		}
		begin_catch(s_from + got - 1900u);   /* as far back as the ring goes: the header may have just begun */
		s_look_n = s_from + got;
		s_first = 0;
		s_state = CATCH;
		return;
	case CATCH:
		listen();
		while ((int32_t)(s_w - s_look_n) >= 480 && s_state == CATCH) {
			k = kind_of(look_at(s_look_n, 480), quiet_line());
			s_look_n += 480u;
			s_first = k == TONE ? s_first + 1u : 0;
			if (s_first >= 3u) {
				decide(true);
				return;
			}
		}
		if (s_tone || s_cap_on)
			return;
		got = s_n - s_tone_end;          /* since the tones ended */
		if ((s_tone_total < 250u && got > 11200u) || (int32_t)got > (int32_t)(s_b->m.best[0] ? 32000 : 36000))
			decide(false);
		return;
	case ALARM:
		if (hw_alarming())
			return;
		if (!hw_play()) {
			go_home(EVERY);
			return;
		}
		begin_catch(s_w);
		s_from = now;
		s_quiet_n = 0;
		s_state = PLAY;
		return;
	default:
		listen();
		if (s_b->m.eoms && !s_quiet_n)
			s_quiet_n = now;
		if ((s_quiet_n && now - s_quiet_n > 3000u) || now - s_from > PLAY_MS)
			go_home(EVERY);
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

static int hw_ours(const char *h) { return s_pl ? s_pl->ours(h) : is_ours(h); }
static bool hw_known(const char *h, bool sure_) { return known_already(h, sure_); }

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
static volatile uint32_t s_turns;        /* times the battery reading had taken the converter away */

static void sar_point(void)
{
	SAR_CON = WORD15;
	SAR_CON |= 0x10u;
	SAR_CON |= 0x40u;
}

/* In the sampler's interrupt, 32 samples each time: (reading - 512) * 16. The system reads the battery with the same converter and
 * then turns it to the wire's pin: such a block isn't the receiver's (1.3 ms). */
static void tap(const int16_t *x, uint32_t n)
{
	bool good = (SAR_CON >> 8 & 15u) == 15u;

	if (!good) {
		sar_point();
		s_turns++;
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
	s_run = 0;
	for (unsigned i = 0; i < 64u; i++)
		s_fir[i] = (int16_t)(s_rest / 2048);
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


/* ------------------------------------------------------------------ the radio side of the watch */
static const uint32_t WX[7] = { 16255000u, 16240000u, 16247500u, 16242500u, 16245000u, 16250000u, 16252500u };
static uint8_t  s_ch, s_page, s_row, s_beeps;
static uint32_t s_key_at, s_ask, s_next, s_saved_at, s_beep_at, s_shown[10];
static bool     s_new;
#ifdef SIM
static uint32_t s_sim;
#endif

static uint32_t hw_ms(void) { return gAppsUptimeMs; }
static bool hw_busy(void) { return RADIO_State() == RADIO_RX_OPEN; }
static unsigned hw_noise(void) { return BK4819_ReadRegister(0x65) & 0x7Fu; }

static bool listen_on(void)
{
#ifdef SIM
	s_sim = gAppsUptimeMs;
#endif
	if (!s_on && !input_start())
		return false;
	s_why = 0;
	return true;
}

static bool hw_away(void)
{
	if (RADIO_State() == RADIO_TX || gAppsUptimeMs - s_key_at < 400u)   /* a key's sound uses the output the input needs */
		return false;
	RADIO_ProbeBegin();
	if (!listen_on()) {
		RADIO_ProbeEnd();
		return false;
	}
	(void)RADIO_ProbeRssi(WX[s_ch], 100);
	BK4819_WriteRegister(0x43, 0x3028);  /* wide */
	BK4819_WriteRegister(0x51, 0);       /* no sub-audio */
	BK4819_WriteRegister(0x48, 0xB2BF);  /* always the same gain, whatever the volume setting, AUTO VOLUME or HISS CUT did */
	BK4819_WriteRegister(0x47, (uint16_t)((BK4819_ReadRegister(0x47) & ~0x0F00u) | 0x0100u));   /* its sound on; the speaker stays off */
	return true;
}

static void hw_home(void)
{
	input_stop();
	RADIO_ProbeEnd();
}

static void hw_alarm(void)
{
	input_stop();
	BK4819_WriteRegister(0x47, (uint16_t)(BK4819_ReadRegister(0x47) & ~0x0F00u));
	s_beeps = 8;
	s_beep_at = gAppsUptimeMs;
	s_new = true;
	APP_Notify();
}

static bool hw_alarming(void)
{
	if ((int32_t)(gAppsUptimeMs - s_beep_at) < 0)
		return true;
	if (!s_beeps)
		return false;
	s_beeps--;
	RADIO_Beep(s_beeps & 1u ? 1000 : 1500, 250);
	s_beep_at = gAppsUptimeMs + 350u;
	return true;
}

static bool hw_play(void)
{
	Modulation_t m = gVfo.mod;

	gVfo.mod = MOD_FM;             /* a side on AM would be heard as AM here */
	RADIO_ProbeListen(WX[s_ch]);
	gVfo.mod = m;
	(void)listen_on();
	return true;
}

static void strongest(void)
{
	uint16_t sum[7] = { 0 };

	RADIO_ProbeBegin();
	(void)RADIO_ProbeRssi(WX[0], 20000);
	for (unsigned n = 0; n < 21u; n++) {
		SYSTEM_WatchdogClear();
		sum[n % 7u] = (uint16_t)(sum[n % 7u] + RADIO_ProbeRssi(WX[n % 7u], n < 7u ? 30000 : 15000));
	}
	RADIO_ProbeEnd();
	s_ch = 0;
	for (unsigned i = 1; i < 7u; i++)
		if (sum[i] > sum[s_ch])
			s_ch = (uint8_t)i;
}

/* ------------------------------------------------------------------ kept */
#define KEY 0x31585754u                  /* "TWX1" */
_Static_assert(sizeof(Stats_t) <= 256u, "what is kept");

static const StorageFeature_t *shelf(void)
{
	const StorageFeature_t *f = (const StorageFeature_t *)SYS_Feature(SYS_FEATURE_STORE, 1);
	return f && f->size >= offsetof(StorageFeature_t, save) + sizeof f->save ? f : 0;
}

static void store(void)
{
	const StorageFeature_t *f = shelf();

	if (!f || f->save(KEY, &s_st, sizeof s_st)) {
		s_new = false;
		s_saved_at = gAppsUptimeMs;
	}
}

static void forget(void)
{
	memset(&s_st, 0, sizeof s_st);
	s_floor = s_past = 0;
	s_new = true;
}

/* ------------------------------------------------------------------ the screen: a row a tick, and only when it changed */
static char *put_n(char *o, const char *s, unsigned n)
{
	while (n-- && *s)
		*o++ = *s++;
	*o = 0;
	return o;
}

static char *put_time(char *o, uint32_t ms)   /* 2H05M */
{
	uint32_t m = ms / 60000u;

	if (m >= 60u) {
		o = Put(PutInt(o, (int)(m / 60u)), "H");
		if (m % 60u < 10u)
			*o++ = '0';
	}
	return Put(PutInt(o, (int)(m % 60u)), "M");
}

static char *put_of(char *o, uint32_t part_, uint32_t whole)   /* 8.5% */
{
	uint32_t t = whole > 1000u ? part_ / (whole / 1000u) : 0;

	return Put(PutInt(Put(PutInt(o, (int)(t / 10u)), "."), (int)(t % 10u)), "%");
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

static uint16_t row_main(unsigned r, char *b)
{
	static const char *const DOING[] = { "MONITORING", "MONITORING", "MONITORING", "VERIFYING SIGNAL", "RECEIVING HEADER", "ALARM", "PLAYING  EXIT: STOP" };
	char *o = b;
	uint32_t khz = WX[s_ch] / 100u;
	uint32_t mine[9];
	unsigned n;

	switch (r) {
	case 0:
		o = PutInt(Put(o, "NOAA "), (int)(khz / 1000u));
		o = PutInt(Put(o, "."), (int)(khz % 1000u));
		Put(o, !s_st.checks || !s_meter ? "" : s_meter >= 45u ? "  NOISE" : s_meter >= 30u ? "  WEAK" : "  CLEAR");
		return COLOR_INFO;
	case 1:
		Put(o, s_why && s_state == HOME ? s_why : s_state <= SURE && s_was_call ? "CALL IN PROGRESS" : DOING[s_state]);
		return s_state >= CATCH ? COLOR_TX : COLOR_RX;
	case 2: PutInt(Put(o, "CHECKS       "), (int)s_st.checks); return COLOR_TEXT;
	case 3: put_time(Put(o, "MONITORED    "), s_st.watched); return COLOR_TEXT;
	case 4: put_of(Put(o, "OFF CHANNEL  "), s_st.away, s_st.watched); return COLOR_TEXT;
	case 5: PutInt(Put(o, "FALSE CHECKS "), s_st.suspects); return COLOR_TEXT;
	case 6:
		if (!s_st.what[0]) {
			Put(o, "NO ALERTS RECEIVED");
			return COLOR_DIM;
		}
		if (s_pl && s_st.what[0] != '?')
			s_pl->alert(s_st.what, o);
		else
			put_n(Put(o, s_st.what[0] != '?' ? "EVENT " : s_st.toned ? "TONE, NO HEADER" : "HEADER UNREADABLE"), s_st.what, s_st.what[0] == '?' ? 0 : 3);
		return COLOR_ACCENT;
	case 7:
		if (!s_st.what[0]) {             /* the counties, one after the other */
			n = s_pl ? s_pl->mine(mine) : 0;
			if (n)
				put_place(o, mine[gAppsUptimeMs / 2000u % n]);
			else
				Put(o, s_pl || (HERE[0] == '0' && HERE[1] == '0') ? "ALL COUNTIES" : HERE);
			return COLOR_TEXT;
		}
		if (s_heard[0])                  /* its places, one after the other */
			put_place(o, place_at(s_heard, gAppsUptimeMs / 2000u % (s_st.places ? s_st.places : 1u)));
		else if (s_st.places)
			PutInt(Put(o, "COUNTIES     "), s_st.places);
		else
			Put(o, "COUNTY UNKNOWN");
		return s_st.ours ? COLOR_TX : COLOR_DIM;
	case 8:
		if (!s_st.what[0])
			break;
		o = put_time(o, s_st.watched - s_st.at);
		o = Put(o, " AGO ");
		if (s_again)
			Put(o, "REPEAT");
		else
			Put(o, !s_st.ours ? "NOT LOCAL" : s_st.sure ? "CONFIRMED" : s_st.toned ? "TONE" : "UNCONF");
		return COLOR_TEXT;
	default:
		if ((int32_t)(s_ask - gAppsUptimeMs) > 0) {
			Put(o, "0 AGAIN: CLEAR ALL");
			return COLOR_WARN;
		}
		Put(o, s_pl ? "MENU MORE  * COUNTIES" : "MENU MORE  9 TEST");
	}
	return COLOR_DIM;
}

static uint16_t row_more(unsigned r, char *b)
{
	char *o = b;
	unsigned n = settled();

	switch (r) {
	case 0:
		if (n)
			Put(PutInt(Put(o, "SETTLE TIME  "), (int)n), " MS");
		else
			Put(PutInt(Put(o, "SETTLING     "), (int)s_st.bin_n), " OF 40");
		return n ? n <= 45u ? COLOR_RX : COLOR_WARN : COLOR_DIM;
	case 1: Put(PutInt(Put(o, "OFF CH MAX   "), s_st.away_max), " MS"); break;
	case 2: put_of(Put(o, "NO AUDIO     "), s_st.dead * 1000u, s_st.checks * 1000u); break;
	case 3: PutInt(Put(o, "NOISE ONLY   "), (int)s_st.nostation); break;
	case 4: PutInt(Put(o, "DURING CALLS "), (int)s_st.incall); break;
	case 5: Put(PutInt(Put(o, "CALL GAP     "), s_st.gap_n ? (int)(s_st.gap_ms / s_st.gap_n) : 0), " MS"); break;
	case 6: Put(PutInt(Put(o, "GAP MAX      "), s_st.gap_max), " MS"); break;
	case 7: PutInt(Put(PutInt(Put(o, "AUDIO "), s_seen.rms), "  FLOOR "), (int)quiet_line()); break;
	case 8: PutInt(Put(PutInt(Put(o, "NOISE "), s_meter), "  RST "), (int)(s_turns % 100000u)); break;
	default: Put(o, "MENU MORE"); return COLOR_DIM;
	}
	return COLOR_TEXT;
}

static void graph(void)                  /* the sound after a change of frequency, 5 ms a bar */
{
	uint32_t top = 1;

	Clear("WX WATCH", "");
	for (unsigned i = 0; i < BINS; i++)
		top = s_st.bin[i] > top ? s_st.bin[i] : top;
	for (unsigned i = 0; i < BINS; i++) {
		uint32_t h = s_st.bin[i] / (top / 80u + 1u);
		h = h > 80u ? 80u : h;
		if (h)
			ST7735S_FillRect((uint8_t)(8u + i * 4u), (uint8_t)(100u - h), 3, (uint8_t)h, i < SETTLE / 40u ? COLOR_WARN : COLOR_RX);
	}
	ST7735S_FillRect(8, 101, 112, 1, COLOR_FAINT);
	UI_PrintString("0", 8, 104, COLOR_DIM, COLOR_BG, 1);
	UI_PrintString("40", 38, 104, COLOR_DIM, COLOR_BG, 1);
	UI_PrintString("100 MS", 86, 104, COLOR_DIM, COLOR_BG, 1);
	UI_PrintString("YELLOW: DISCARDED", 8, 116, COLOR_DIM, COLOR_BG, 1);
}

static void frame(void)
{
	memset(s_shown, 0, sizeof s_shown);
	s_row = 0;
	if (s_page == 2u)
		graph();
	else
		Clear("WX WATCH", "TEST");
}

static void draw(void)
{
	char b[64];
	uint16_t color;

	if (s_page == 2u)
		return;
	if (s_row >= 10u) {
		if ((int32_t)(gAppsUptimeMs - s_next) < 0)
			return;
		s_next = gAppsUptimeMs + 250u;
		s_row = 0;
	}
	b[0] = 0;
	color = s_page ? row_more(s_row, b) : row_main(s_row, b);
	b[21] = 0;
	put_row(s_row, b, color);
	s_row++;
}

/* ------------------------------------------------------------------ the app */
#ifdef SIM
static void sim(void)                    /* the emulator has no Timer 1 interrupt: as many blocks as the clock says */
{
	int16_t x[32];

	for (unsigned n = 0; n < 60u && (gAppsUptimeMs - s_sim) * 3u >= 4u; n++) {
		s_sim = gAppsUptimeMs - s_sim > 200u ? gAppsUptimeMs : s_sim;
		for (unsigned i = 0; i < 32u; i++)
			x[i] = (int16_t)(((int)(REG32(0x001E3104u) & 0x3FFu) - 512) * 16);
		tap(x, 32);
		s_sim += 1u + (n % 3u == 2u);
	}
}
#endif

static AppsResult_t tick(bool full)
{
	if (full && s_pick)                  /* the screen was used by the system: from the start */
		s_pl->pick();
	else if (full)
		frame();
	if (!s_b)
		return APPS_STAY;
#ifdef SIM
	if (s_on)
		sim();
#endif
	if (s_on && DAC_DRV & 1u << 21)
		let_go();                        /* the system opened its sound output anew */
	step();
	if (s_state == HOME && (s_new || gAppsUptimeMs - s_saved_at > 600000u) && gAppsUptimeMs - s_saved_at > 6000u)
		store();
	if (s_pick && s_state >= ALARM) {    /* the alarm is more urgent than that page */
		s_pick = false;
		frame();
	}
	if (s_pick)
		s_pl->pick_draw();
	else
		draw();
	return APPS_STAY;
}

static AppsResult_t key(KEY_Code_t k)
{
	int d = KEY_Digit(k);

	s_key_at = gAppsUptimeMs;
	if (!s_b)
		return k == KEY_ACT_EXIT ? APPS_EXIT : APPS_STAY;
	if (s_state >= ALARM) {
		if (k == KEY_ACT_EXIT)
			go_home(EVERY);
		return APPS_STAY;
	}
	if (s_pick || (k == KEY_STAR && s_state != CATCH)) {
		if (s_state != HOME && s_state != CATCH)
			go_home(600);
		if (pick_takes(k, frame))
			return APPS_STAY;
	}
	if (k == KEY_ACT_EXIT) {
		if (!s_page)
			return APPS_EXIT;
		s_page = 0;
		frame();
		return APPS_STAY;
	}
	if (s_state != HOME && s_state != CATCH)
		go_home(600);                    /* a key ends a check */
	if (k == KEY_ACT_MENU) {
		s_page = (uint8_t)((s_page + 1u) % 3u);
		frame();
	} else if (d >= 1 && d <= 8 && s_state == HOME) {
		if (d == 8)
			strongest();
		else
			s_ch = (uint8_t)(d - 1);
		s_floor = s_past = 0;
		s_looks = 0;
		s_due = gAppsUptimeMs + 600u;
	} else if (d == 9 && s_state == HOME) {   /* the alarm, then NOAA until EXIT */
		s_left = gAppsUptimeMs;
		s_was_call = false;
		RADIO_ProbeBegin();
		s_state = ALARM;
		hw_alarm();
	} else if (d == 0 && !s_page) {
		if ((int32_t)(s_ask - gAppsUptimeMs) > 0) {
			forget();
			s_ask = gAppsUptimeMs;
		} else
			s_ask = gAppsUptimeMs + 3000u;
	}
	return APPS_STAY;
}

static void enter(void)
{
	const StorageFeature_t *f = shelf();

	lists_find();
	s_heard[0] = 0;
	s_again = false;
	s_ask = s_next = s_key_at = s_saved_at = s_step_at = gAppsUptimeMs;
	s_due = gAppsUptimeMs + 1500u;
	APP_HoldSaves(true);
	APP_OwnSide();
	if (!FMRX_BeepPrepare()) {           /* it takes memory too: first */
		Print(3, "AUDIO OUTPUT IN USE", COLOR_WARN);
		return;
	}
	s_b = (Big_t *)malloc(sizeof(Big_t));
	if (!s_b)
		return;
	memset(s_b, 0, sizeof(Big_t));
	core_reset();
	if (f && f->load(KEY, &s_st, sizeof s_st) != sizeof s_st)
		memset(&s_st, 0, sizeof s_st);
	strongest();
}

static void leave(void)
{
	if (s_b) {
		if (s_state != HOME)
			hw_home();
		store();
		free(s_b);
	}
	s_b = 0;
	APP_HoldSaves(false);
}

USER_APP_RX("WX WATCH", enter, key, tick, leave,
            "NOAA MONITOR (TEST)\n"
            "MENU  STATISTICS\n"
            "1-7   NOAA CHANNEL\n"
            "8     STRONGEST CH\n"
            "9     TEST ALARM\n"
            "*     COUNTIES\n"
            "0     CLEAR (TWICE)\n"
            "EXIT  STOP / CLOSE\n"
            "PTT   CLOSE APP");
#endif
