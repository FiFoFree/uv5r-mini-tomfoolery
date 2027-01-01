/* WX WATCH: a background weather watch, receive only. For SWITCHBOARD 16 and later (Open-UV5R-Mini with background slots).
 *
 * MODE WHEN IDLE: the radio stays on its channel, and after a minute without a call, a key or transmitting it goes to a NOAA channel
 * every 2.5 s for about 0.15 s, with the speaker off, and looks for the tones of a SAME header or the 1050 Hz alarm tone. When NOAA is
 * silent it looks four times within 1.5 s, as the silence may be the one between two headers. Never during a call.
 * MODE STAY ON WX: the receiver stays on the NOAA channel, silent until an alert. A key or PTT takes it back; it returns after 15 s.
 * When it finds something it stays, reads the header, sounds an alarm for the chosen counties and plays the message. EXIT leaves it
 * running in the listening slot; any key ends the message then.
 *
 * Everything it hears and decides goes into the system's test log: each burst as it was read, right or wrong, how well it fitted,
 * the sum of the bursts, the decision. TEST LOG shows it, testlog.py on the PC saves it.
 *
 * The decoder is SAME DECODER's.
 * Built with, and in part taken from, Open UV-5R Mini: https://github.com/MegaTheLEGEND/Open-UV5R-Mini */

#ifndef SAME_HOST_TEST
#include "app/userapp.h"
#include "driver/bk4819.h"

#define APP_VERSION "0.7"
#define APP_SYSTEM  "1.0.29b"

/* ------------------------------------------------------------------ the system's side: src/app/ear.h, tlog.h, slot.h of SWITCHBOARD */
typedef struct {
	int16_t          *ring;
	uint32_t          len;
	volatile uint32_t w, gaps;
} EarSound_t;
enum { EAR_PEEK = 1, EAR_CALLS = 2, EAR_NARROW = 4 };
enum { EAR_AWAY = 1, EAR_OPEN = 2, EAR_TAP = 4, EAR_LOUD = 8, EAR_BEEPS = 16 };
enum { EAR_BUSY = -1, EAR_NOTHING, EAR_THERE };
typedef struct {
	uint16_t size, rev;
	int      (*look)(uint32_t f, uint8_t how, EarSound_t *s);
	void     (*back)(void);
	bool     (*play)(void);
	bool     (*beep)(uint16_t hz, uint16_t ms);
	uint32_t (*state)(void);
	uint32_t (*load)(uint32_t key, void *to, uint32_t len);
	uint32_t (*save)(uint32_t key, const void *from, uint32_t len);
	void     (*say)(const char *text, uint16_t color);
	const char *(*why)(void);
} Ear_t;
typedef struct { uint32_t ms; uint8_t app; char text[57]; } LogLine_t;
typedef struct {
	uint16_t size, rev;
	void     (*put)(const char *text);
	uint32_t (*next)(void);
	const LogLine_t *(*get)(uint32_t n);
} Tlog_t;
typedef struct {
	uint16_t size, rev;
	int     (*take)(uint8_t slot, uint8_t icon, void **mem, uint32_t *len);
} Slots_t;
#else
typedef struct { int16_t *ring; uint32_t len; volatile uint32_t w, gaps; } EarSound_t;
static char *Put(char *to, const char *s) { while (*s) *to++ = *s++; *to = 0; return to; }
static char *PutInt(char *to, int v) { return to + sprintf(to, "%d", v); }
#endif

/* =================================================================== the decoder (no radio parts: tested on a PC) */
#define HDR_MAX  272u                    /* the longest header: 31 locations */
#define RING     2048u                   /* 8 kHz samples: 256 ms */
#define SOFT     1024u                   /* tone differences, 4 kHz */
#define BITS     ((HDR_MAX - 4u) * 8u)
#define PAT      96u                     /* bits looked for: 8 preamble bytes and ZCZC or NNNN */
#define BIT_256  1966u                   /* a bit in 4 kHz samples, times 256: 7.68 */
#define COPIES   3u
#define NEW_MS   20000u                  /* bursts further apart than this are of different alerts */

typedef struct {
	uint16_t bursts, eoms;               /* headers and ends noticed since core_reset() */
	uint8_t  agree, summed;              /* bursts that gave best; bursts added up for it (0: not read from the sum) */
	char     best[HDR_MAX + 1];
	char     copy[COPIES][HDR_MAX + 1];  /* the last bursts as heard, right or wrong; '~' for what isn't a character */
	uint8_t  score[COPIES];              /* how well each one's start fitted, of 100 */
} Meta_t;

typedef struct { uint8_t q, lo, t; uint16_t rms; } Look_t;   /* percent of the sound in the SAME tones, in the weaker of them, at 1050 Hz */

#define BINS     28u                     /* of 5 ms, for how long the sound takes to settle */
typedef struct {                         /* kept */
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
	uint8_t  nocalls, ch, stay, spare;   /* nocalls: of 0.6, not used; the channel + 1, 0: the strongest; stay: new in 0.7 */
} Stats_t;

/* All of it is in the listening slot's memory: an app in the background has only 256 bytes of its own, and they are exchanged with the
 * open app's. The names below stand for what is there. */
typedef struct {
	uint32_t magic;
	/* the decoder */
	uint32_t time, ph[2];
	int      mean16;
	struct { int32_t c[2], s[2]; int32_t p; } win[15];
	int32_t  c[2], s[2], p;
	int32_t  amp;                        /* both tones together, smoothed over 4 ms, times 256 */
	uint32_t n;                          /* 8 kHz samples taken */
	uint32_t q;                          /* how much of the sound is the two tones, 0 to 256, times 256, smoothed */
	uint32_t tone_end, tone_total;
	int      best_c, best_kind;          /* the best fit so far, and where */
	uint32_t best_n;
	uint32_t at256;                      /* the next bit: 4 kHz sample times 256, from cap_n0 */
	uint32_t cap_n0, hash[6], burst_ms;
	uint16_t nbits;
	uint8_t  wi, cap_score, nsum, ntext;
	bool     tone, cap_on, any_burst, dirty;
	char     line[HDR_MAX + 1];
	/* the watch */
	uint8_t  state, looks;               /* looks: short looks left, where dead air can't be told from a weak station */
	uint8_t  first, meter, station;      /* what was seen first; the chip's noise meter; how it was last logged */
	bool     call, was_call, force, again;
	uint16_t floor, past;                /* the quietest it gets, times 8; the last 16 checks: a bit each, 1 dead air */
	uint32_t t0, from, due, left, step_at, gap_at, look_n, quiet_n;
	Look_t   seen;
	Stats_t  st;
	char     heard[HDR_MAX + 1];         /* the last header, for the screen: its places */
	uint8_t  ch, beeps;
	bool     isnew;                      /* worth storing */
	uint32_t key_at, saved_at, beep_at, said_at, told_at;
	uint32_t used_at, hush, inuse;       /* hush: the tone after an alert that was no alarm, until then */
	                                     /* the radio was last in use; ms of watching not done for that */
	uint8_t  hits;                       /* STAY: looks in a row with the 1050 Hz tone */
	bool     waits;
	EarSound_t in;
	/* the buffers */
	int8_t   d[SOFT];
	int8_t   cur[BITS], sum[BITS];
	uint16_t off[PAT];
	Meta_t   m;
	int16_t  ring[RING];
} Watch_t;
static Watch_t *s_b;
#define s_time       (s_b->time)
#define s_ph         (s_b->ph)
#define s_mean16     (s_b->mean16)
#define s_win        (s_b->win)
#define s_c          (s_b->c)
#define s_s          (s_b->s)
#define s_p          (s_b->p)
#define s_amp        (s_b->amp)
#define s_n          (s_b->n)
#define s_q          (s_b->q)
#define s_tone_end   (s_b->tone_end)
#define s_tone_total (s_b->tone_total)
#define s_best_c     (s_b->best_c)
#define s_best_kind  (s_b->best_kind)
#define s_best_n     (s_b->best_n)
#define s_at256      (s_b->at256)
#define s_cap_n0     (s_b->cap_n0)
#define s_hash       (s_b->hash)
#define s_burst_ms   (s_b->burst_ms)
#define s_nbits      (s_b->nbits)
#define s_wi         (s_b->wi)
#define s_cap_score  (s_b->cap_score)
#define s_nsum       (s_b->nsum)
#define s_ntext      (s_b->ntext)
#define s_tone       (s_b->tone)
#define s_cap_on     (s_b->cap_on)
#define s_any_burst  (s_b->any_burst)
#define s_dirty      (s_b->dirty)
#define s_state      (s_b->state)
#define s_looks      (s_b->looks)
#define s_first      (s_b->first)
#define s_meter      (s_b->meter)
#define s_call       (s_b->call)
#define s_was_call   (s_b->was_call)
#define s_force      (s_b->force)
#define s_again      (s_b->again)
#define s_floor      (s_b->floor)
#define s_past       (s_b->past)
#define s_t0         (s_b->t0)
#define s_from       (s_b->from)
#define s_due        (s_b->due)
#define s_left       (s_b->left)
#define s_step_at    (s_b->step_at)
#define s_gap_at     (s_b->gap_at)
#define s_look_n     (s_b->look_n)
#define s_quiet_n    (s_b->quiet_n)
#define s_seen       (s_b->seen)
#define s_st         (s_b->st)
#define s_heard      (s_b->heard)
#define s_ch         (s_b->ch)
#define s_beeps      (s_b->beeps)
#define s_new        (s_b->isnew)
#define s_key_at     (s_b->key_at)
#define s_saved_at   (s_b->saved_at)
#define s_beep_at    (s_b->beep_at)
#define s_used_at    (s_b->used_at)
#define s_waits      (s_b->waits)
#define s_w          (s_b->in.w)

static void hw_log(const char *line);    /* a line for the test log, 56 characters at most */

static char *put_kv(char *o, const char *k, uint32_t v) { return PutInt(Put(o, k), (int)v); }

static void log_text(const char *mark, const char *t)   /* a header is longer than a line: 48 characters each */
{
	char b[60], *o;

	while (*t) {
		o = Put(b, mark);
		for (unsigned i = 0; i < 48u && *t; i++)
			*o++ = *t++;
		*o = 0;
		hw_log(b);
	}
}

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

static void core_reset(void);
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
	char *t = s_b->line, b[60];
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
	hw_log((put_kv(put_kv(put_kv(put_kv(put_kv(b, "BURST ", m->bursts), " FIT ", m->score[0]), " VALID ", ok), " ALIKE ", m->agree), " SUM ", m->summed), b));
	log_text("RX ", m->copy[0]);
	if (m->summed && !ok)
		log_text("SUM ", m->best);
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
				hw_log("END OF MESSAGE");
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
		s_tone = t;
		look(n >> 1);
		bits(n >> 1);
	}
	if (s_tone) {
		s_tone_end = n;
		if (!(n & 7u))
			s_tone_total++;
	}
	s_n++;
}

static void core_reset(void)             /* s_b is there */
{
	memset(&s_b->m, 0, sizeof s_b->m);
	for (unsigned i = 0; i < PAT; i++)
		s_b->off[i] = (uint16_t)((i * BIT_256 + 128u) >> 8);
	s_cap_on = s_any_burst = s_dirty = false;
	s_nsum = s_ntext = 0;
	s_best_c = 0;
	s_tone_total = 0;
}

/* =================================================================== one look at the sound (no radio parts: tested on a PC) */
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
#define IDLE_MS  60000u                  /* WHEN IDLE: this long without a call, a key or transmitting */
#define IDLE_ST  15000u                  /* STAY ON WX: back to the weather channel */
#define RENEW    120000u                 /* the system lends the receiver for 3 minutes at most */
#define EVERY_C  6000u                   /* in a call: only for the 1050 Hz tone, which lasts 8 s or more */
#define SETTLE   320u                    /* samples at 8 kHz not believed after a change of frequency: 40 ms */
#define WINDOW   800u                    /* looked at: 100 ms */
#define AGAIN    960u                    /* and once more to be sure: 120 ms */
#define RELOOK   4u
#define DEAD     9200u                   /* the longest wait in dead air: 1.15 s */
#define PLAY_MS  150000u

static bool hw_away(void);               /* to the NOAA channel, speaker off, the ring filling from sample s_w on */
static bool hw_lost(void);               /* it was there, and the system has taken the receiver back */
static void hw_home(void);               /* back to the radio's channel */
static bool hw_busy(void);               /* a call on it */
static bool hw_used(void);               /* a key, transmitting, a scan: the radio is in use */
static void hw_kept(void);               /* the receiver is home: a moment to store */
static unsigned hw_noise(void);          /* the chip's noise meter */
static void hw_alarm(void);              /* begins the alarm; the machine goes on in ALARM until hw_alarming() is false */
static bool hw_alarming(void);
static bool hw_play(void);               /* the NOAA channel on the speaker, the ring filling */
static uint32_t hw_ms(void);
static int  hw_ours(const char *h);      /* as is_ours(); -1: no county is chosen */
static bool hw_known(const char *h, bool sure_);/* an alert the system had before */

enum { HOME, CHECK, DEADAIR, SURE, STAY, CATCH, ALARM, PLAY };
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

/* only for a system without the county list. 00000: every alert counts. Or your own county's FIPS code, state and county */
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

static void stay(uint32_t from)          /* on the weather channel, and there from now on */
{
	s_from = from;
	s_b->hits = 0;
	s_state = STAY;
}

static void decide(bool toned)
{
	const Meta_t *m = &s_b->m;
	bool have = m->best[0] != 0;

	/* 0.9 s of the header's tones and no end of message: a header too noisy to read. Better a needless alarm than none */
	if (!have && !toned && (s_tone_total < 900u || m->eoms)) {
		if (!m->eoms) {
			s_st.suspects++;
			hw_log("NO HEADER FOUND");
		}
		if (s_st.stay)
			stay(s_w);
		else
			go_home(EVERY);
		return;
	}
	if (!have && toned && (int32_t)(s_b->hush - hw_ms()) > 0) {
		hw_log("TONE OF THAT ALERT");
		if (s_st.stay)
			stay(s_w);
		else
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
	{
		char b[60], *o = put_kv(Put(Put(b, "ALERT "), s_st.what), " PLACES ", s_st.places);
		o = Put(o, s_st.toned ? " TONE" : s_st.sure ? " CONFIRMED" : " UNCONF");
		o = Put(o, s_st.ours == 1u ? " LOCAL" : s_st.ours ? "" : " NOT LOCAL");
		Put(o, s_again ? " REPEAT" : have && !s_st.ours ? "" : " ALARM");
		hw_log(b);
	}
	if (have && (!s_st.ours || s_again)) {
		s_b->hush = hw_ms() + 30000u;    /* its 1050 Hz tone is no alarm either */
		if (s_st.stay)
			stay(s_w);
		else
			go_home(EVERY);
		return;
	}
	s_st.alarms++;
	if (s_st.stay) {                     /* lent anew: playing takes up to 2.5 minutes */
		hw_home();
		(void)hw_away();
	}
	s_state = ALARM;
	hw_alarm();
}

static void seen_line(const char *what)  /* a look: percent in the SAME tones, in the weaker, at 1050 Hz, loudness */
{
	char b[60];

	hw_log((put_kv(put_kv(put_kv(put_kv(Put(b, what), " Q ", s_seen.q), " LOW ", s_seen.lo), " T ", s_seen.t), " RMS ", s_seen.rms), b));
}

static void step(void)                   /* every tick */
{
	uint32_t now = hw_ms(), got, dt = now - s_step_at;
	unsigned k;

	s_st.watched += dt;
	s_step_at = now;
	if (s_state != HOME && hw_lost()) {  /* a key, PTT or something else that goes first */
		if (s_state != CHECK)
			hw_log("INTERRUPTED");
		go_home(s_state >= ALARM ? EVERY : 600u);
	}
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
		if (s_call || hw_used())
			s_used_at = now;
		got = now - s_used_at;
		if (s_force)
			s_waits = false;
		else if (got < (s_st.stay ? IDLE_ST : IDLE_MS)) {
			if (!s_waits)
				hw_log("PAUSED: RADIO IN USE");
			s_waits = true;
			s_b->inuse += dt;
			return;
		} else if (s_waits) {
			s_waits = false;
			hw_log("MONITORING");
		}
		if ((int32_t)(now - s_due) < 0)
			return;
		s_left = now;
		if (!hw_away()) {
			s_due = now + 70u;           /* not in step with dual watch, which looks at the other side every 0.5 s */
			return;
		}
		s_t0 = s_w;
		s_from = s_t0 + SETTLE;
		if (s_force) {
			s_force = false;
			hw_log("TEST ALARM");
			s_state = ALARM;
			hw_alarm();
			return;
		}
		if (s_st.stay)
			stay(s_from);
		else
			s_state = CHECK;
		return;
	case STAY:                           /* without a break: 60 ms at a time */
		if (s_w - s_from > RING - 64u)   /* a tick took too long */
			s_from = s_w - 480u;
		while ((int32_t)(s_w - s_from) >= 480) {
			s_seen = look_at(s_from, 480);
			if (!s_floor || s_seen.rms * 8u < s_floor)
				s_floor = (uint16_t)(s_seen.rms * 8u > 60000u ? 60000u : s_seen.rms * 8u + 1u);
			else if (s_w / 80000u != s_quiet_n) {   /* and up again, a little every 10 s */
				s_quiet_n = s_w / 80000u;
				s_floor = (uint16_t)(s_floor + s_floor / 64u + (s_floor < 60000u));
			}
			s_from += 480u;
			k = kind_of(s_seen, quiet_line());
			s_b->hits = k == TONE ? (uint8_t)(s_b->hits + 1u) : 0;
			if (s_b->hits >= 8u && (int32_t)(s_b->hush - now) > 0)
				s_b->hits = 0;           /* the tone of an alert that was no alarm */
			if (s_b->hits >= 8u) {
				seen_line("TONE 1050");
				core_reset();
				decide(true);
				return;
			}
			if (k == SAME) {
				seen_line("SAME TONES");
				begin_catch(s_from - 1900u);
				s_look_n = s_from;
				s_first = 0;
				s_state = CATCH;
				return;
			}
		}
		if (now - s_left < RENEW || s_b->hits)
			return;
		s_meter = (uint8_t)hw_noise();
		hw_home();                       /* for a moment */
		s_st.away += now - s_left;
		hw_kept();
		s_left = hw_ms();
		if (!hw_away())
			go_home(70);
		else
			stay(s_w + SETTLE);
		return;
	case CHECK:
		if ((int32_t)(s_w - s_from) < (int32_t)WINDOW)
			return;
		s_seen = look_at(s_from, WINDOW);
		s_meter = (uint8_t)hw_noise();
		if (!s_looks)
			s_st.checks++;
		k = s_meter >= 45u ? 3u : s_meter >= 30u ? 2u : 1u;
		if (k != s_b->station) {
			char b[60];
			s_b->station = (uint8_t)k;
			hw_log((put_kv(put_kv(Put(b, k == 3u ? "STATION NOISE" : k == 2u ? "STATION WEAK" : "STATION CLEAR"), " METER ", s_meter), " RMS ", s_seen.rms), b));
		}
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
			seen_line(k == TONE ? "TONE 1050" : "SAME TONES");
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
		if (k == QUIET && !s_looks)
			s_looks = RELOOK;            /* a pause, maybe between two headers: short looks, as waiting there would cut a call */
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
			if (s_first != NONE)
				seen_line("FALSE");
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
		if ((s_quiet_n && now - s_quiet_n > 3000u) || now - s_from > PLAY_MS) {
			hw_log(s_quiet_n ? "PLAY ENDED" : "PLAY TIME LIMIT");
			go_home(EVERY);
		}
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
static const Posts_t *s_posts;
static const Ear_t   *s_ear;
static const Tlog_t  *s_log;
static const char    *s_why;
static bool s_pick;                              /* the page is open */

static void lists_find(void)
{
	s_pl = (const Places_t *)SYS_Feature(54556u, 1);
	s_posts = (const Posts_t *)SYS_Feature(54551u, 2);
	s_ear = (const Ear_t *)SYS_Feature(54557u, 1);
	s_log = (const Tlog_t *)SYS_Feature(54558u, 1);
	s_pick = false;
}

static bool known_already(const char *header, bool sure_)    /* the system remembers alerts, and tells who asks for them */
{
	const Posts_t *p = s_posts;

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

/* ------------------------------------------------------------------ the radio side of the watch */
static const uint32_t WX[7] = { 16255000u, 16240000u, 16247500u, 16242500u, 16245000u, 16250000u, 16252500u };
enum { P_MAIN, P_MENU, P_STAT, P_GRAPH, P_LOG };
static uint8_t  s_page, s_row, s_sel;
static bool     s_quit;                  /* CLOSE APP: not to the background */
static uint16_t s_scroll;
static uint32_t s_ask, s_next, s_shown[10];

static uint32_t hw_ms(void) { return gAppsUptimeMs; }
static bool hw_busy(void) { return s_ear->state() & EAR_OPEN; }
static bool hw_lost(void) { return !(s_ear->state() & EAR_AWAY); }
static unsigned hw_noise(void) { return BK4819_ReadRegister(0x65) & 0x7Fu; }
static void hw_log(const char *line) { s_log->put(line); }
static void hw_home(void) { s_ear->back(); }

static bool hw_away(void)
{
	if (s_ear->look(WX[s_ch], s_force ? EAR_CALLS : 0, &s_b->in) == EAR_THERE)
		return true;
	s_why = s_ear->why();
	return false;
}

/* Nobody tells a background app about keys: but the system refuses the receiver for 0.4 s after each one, while transmitting, in a
 * scan, with FM RADIO. look(0) asks for nothing else. It refuses too while dual watch looks at the other side: that is no use of the
 * radio, and APP_Vfo() is somewhere else then. */
static bool hw_used(void)
{
	static const void *own;              /* where the side is when dual watch isn't looking */
	static uint32_t since;               /* 0: not refused */
	int r;

	if (RADIO_State() == RADIO_TX)
		return true;
	r = s_ear->look(0, 0, &s_b->in);
	if (r == EAR_THERE)                  /* a call, just now */
		s_ear->back();
	if (r != EAR_BUSY) {
		own = APP_Vfo();
		since = 0;
	} else if (own && own != APP_Vfo())
		since = 0;
	else if (!since)
		since = gAppsUptimeMs | 1u;
	return r == EAR_THERE || (since && gAppsUptimeMs - since >= 150u);
}

static void say_it(void)                 /* on the main screen, when this one isn't open */
{
	char b[48];
	unsigned n = s_heard[0] && s_st.places ? s_b->said_at++ % (s_st.places + 1u) : 0;

	b[0] = 0;
	if (n)
		put_place(b, place_at(s_heard, n - 1u));
	else if (s_pl && s_st.what[0] && s_st.what[0] != '?')
		s_pl->alert(s_st.what, b);
	else
		Put(b, "WEATHER ALERT");
	b[21] = 0;
	s_ear->say(b, n ? COLOR_TEXT : COLOR_TX);
	s_b->told_at = gAppsUptimeMs;
}

static void hw_alarm(void)
{
	s_beeps = 8;
	s_beep_at = gAppsUptimeMs;
	s_b->said_at = 0;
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
	(void)s_ear->beep(s_beeps & 1u ? 1000 : 1500, 250);
	s_beep_at = gAppsUptimeMs + 350u;
	return true;
}

static bool hw_play(void) { return s_ear->play(); }

static void strongest(void)
{
	uint16_t sum[7] = { 0 };

	s_ear->back();
	if (RADIO_State() == RADIO_TX)
		return;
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

static void store(void)
{
	s_st.ch = (uint8_t)(s_ch + 1u);
	if (s_ear->save(KEY, &s_st, sizeof s_st)) {
		s_new = false;
		s_saved_at = gAppsUptimeMs;
	}
}

static void forget(void)
{
	memset(&s_st, 0, offsetof(Stats_t, nocalls));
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
	static const char *const DOING[] = { "MONITORING", "MONITORING", "MONITORING", "VERIFYING SIGNAL", "STAYING ON WX", "RECEIVING HEADER", "ALARM", "PLAYING  EXIT: STOP" };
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
		Put(o, s_why && s_state == HOME ? s_why : s_call && s_state == HOME ? "PAUSED: CALL" : DOING[s_state]);
		if (s_waits && s_state == HOME && !s_call)
			Put(PutInt(Put(b, "STARTS IN "), (int)(((s_st.stay ? IDLE_ST : IDLE_MS) - (gAppsUptimeMs - s_used_at)) / 1000u + 1u)), " S");
		return s_state >= CATCH ? COLOR_TX : s_waits && s_state == HOME ? COLOR_DIM : COLOR_RX;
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
				Put(o, "ALL COUNTIES");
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
		Put(o, "MENU SETUP");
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
	case 4: put_time(Put(o, "RADIO IN USE "), s_b->inuse); break;
	case 5:
	case 6: break;
	case 7: PutInt(Put(PutInt(Put(o, "AUDIO "), s_seen.rms), "  FLOOR "), (int)quiet_line()); break;
	case 8: PutInt(Put(PutInt(Put(o, "NOISE "), s_meter), "  GAPS "), (int)(s_b->in.gaps % 100000u)); break;
	default: Put(o, "MENU GRAPH  EXIT BACK"); return COLOR_DIM;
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

enum { M_CHANNEL, M_COUNTIES, M_MODE, M_START, M_TEST, M_STATS, M_LOG, M_CLOSE, M_ALL };

static uint16_t row_menu(unsigned r, char *b)
{
	char *o = Put(b, r == s_sel ? ">" : " ");

	switch (r) {
	case M_CHANNEL:  o = PutInt(Put(o, "CHANNEL  "), (int)(WX[s_ch] / 100000u)); PutInt(Put(o, "."), (int)(WX[s_ch] / 100u % 1000u)); break;
	case M_COUNTIES: Put(o, "COUNTIES"); break;
	case M_MODE:     Put(o, s_st.stay ? "MODE  STAY ON WX" : "MODE  WHEN IDLE"); break;
	case M_START:    Put(o, APP_AtBoot(-1) & 1 ? "AUTO START    ON" : "AUTO START    OFF"); break;
	case M_TEST:     Put(o, "TEST ALARM"); break;
	case M_STATS:    Put(o, "STATISTICS"); break;
	case M_LOG:      Put(o, "TEST LOG"); break;
	case M_CLOSE:    Put(o, "CLOSE APP"); break;
	case M_ALL:      b[0] = 0; break;
	default: Put(b, "MENU SELECT EXIT BACK"); return COLOR_DIM;
	}
	return r == s_sel ? COLOR_TEXT : COLOR_INFO;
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
static uint16_t row_log(unsigned r, char *b)
{
	uint32_t n = s_log->next(), t;
	const LogLine_t *l;
	char *o = b;

	if (r == 9u) {
		Put(o, "UP/DN SCROLL  EXIT");
		return COLOR_DIM;
	}
	if (r == 8u)
		return COLOR_DIM;
	l = n >= s_scroll + 4u - r / 2u ? s_log->get(n - s_scroll - 4u + r / 2u) : 0;
	if (!l) {
		if (r == 0u && !n)
			Put(o, "NO ENTRIES");
		return COLOR_DIM;
	}
	if (r & 1u) {
		n = log_cut(l->text);
		put_n(o, l->text + n + (l->text[n] == ' '), 21);
		return COLOR_TEXT;
	}
	t = l->ms / 1000u;
	*o++ = (char)('0' + t / 600u % 6u);
	*o++ = (char)('0' + t / 60u % 10u);
	*o++ = ':';
	*o++ = (char)('0' + t / 10u % 6u);
	*o++ = (char)('0' + t % 10u);
	*o++ = ' ';
	put_n(o, l->text, (int)log_cut(l->text));
	return COLOR_INFO;
}

static void frame(void)
{
	static const char *const RIGHT[] = { "", "SETUP", "STATS", "", "LOG" };

	memset(s_shown, 0, sizeof s_shown);
	s_row = 0;
	s_next = gAppsUptimeMs;
	if (s_page == P_GRAPH)
		graph();
	else
		Clear("WX WATCH", RIGHT[s_page]);
}

static void draw(void)
{
	char b[64];
	uint16_t color;

	if (s_page == P_GRAPH)
		return;
	if (s_row >= 10u) {
		if ((int32_t)(gAppsUptimeMs - s_next) < 0)
			return;
		s_next = gAppsUptimeMs + 250u;
		s_row = 0;
	}
	b[0] = 0;
	color = s_page == P_MENU ? row_menu(s_row, b) : s_page == P_STAT ? row_more(s_row, b) : s_page == P_LOG ? row_log(s_row, b) : row_main(s_row, b);
	b[21] = 0;
	put_row(s_row, b, color);
	s_row++;
}

/* ------------------------------------------------------------------ the app */
#define MAGIC 0x36585754u                /* the slot's memory is ours, as this version lays it out */

static void hw_kept(void)
{
	if ((s_new || gAppsUptimeMs - s_saved_at > 600000u) && gAppsUptimeMs - s_saved_at > 6000u) {
		char b[60];

		if (!s_new)                      /* every 10 minutes */
			hw_log((put_kv(put_kv(put_kv(put_kv(Put(b, "STAT"), " CHECKS ", s_st.checks), " AWAY S ", s_st.away / 1000u), " FALSE ", s_st.suspects),
			               " IN USE S ", s_b->inuse / 1000u), b));
		store();
	}
}

static void run(void)                    /* open or in the background */
{
	step();
	if (s_state == HOME)
		hw_kept();
}

static void behind(bool on)              /* the background's tick; false: it has to end or to wait */
{
	if (!on) {
		s_state = HOME;                  /* the receiver is back already */
		s_due = gAppsUptimeMs + 1500u;
		s_step_at = gAppsUptimeMs;
		s_gap_at = 0;
		if (s_new)
			store();
		return;
	}
	if (gAppsUptimeMs - s_step_at > 2000u)
		s_step_at = gAppsUptimeMs;       /* it has waited: that time was not watched */
	run();
	if (s_state >= ALARM && gAppsUptimeMs - s_b->told_at > 2500u)
		say_it();
	else if (s_state == STAY && gAppsUptimeMs - s_b->told_at > 6000u) {   /* the radio's own channel isn't heard */
		char b[32];

		PutInt(Put(PutInt(Put(b, "ON WEATHER "), (int)(WX[s_ch] / 100000u)), "."), (int)(WX[s_ch] / 100u % 1000u));
		s_ear->say(b, COLOR_INFO);
		s_b->told_at = gAppsUptimeMs;
	}
}

static AppsResult_t tick(bool full)
{
	if (!s_b) {
		if (full) {
			Clear("WX WATCH", "");
			Print(3, s_why ? s_why : "", COLOR_WARN);
		}
		return APPS_STAY;
	}
	if (full && s_pick)                  /* the screen was used by the system: from the start */
		s_pl->pick();
	else if (full)
		frame();
	run();
	if ((s_pick || s_page) && s_state >= ALARM) {   /* the alarm is more urgent than that page */
		s_pick = false;
		s_page = P_MAIN;
		frame();
	}
	if (s_pick)
		s_pl->pick_draw();
	else
		draw();
	return APPS_STAY;
}

static void test_alarm(void)             /* the alarm, then NOAA until EXIT: once the key's beep is over */
{
	if (s_state != HOME)
		go_home(600);
	s_force = true;
	s_due = gAppsUptimeMs + 500u;
}

static void channel(int d)               /* 0 to 6, 7: the strongest */
{
	if (d == 7)
		strongest();
	else
		s_ch = (uint8_t)d;
	s_floor = s_past = 0;
	s_looks = 0;
	s_b->station = 0;
	s_new = true;
	s_due = gAppsUptimeMs + 600u;
}

static AppsResult_t choose(void)         /* MENU on an option */
{
	switch (s_sel) {
	case M_CHANNEL:  channel((s_ch + 1) % 7); break;
	case M_COUNTIES: (void)pick_takes(KEY_STAR, frame); break;
	case M_MODE:
		s_st.stay = !s_st.stay;
		s_new = true;
		break;
	case M_START:    (void)APP_AtBoot(!(APP_AtBoot(-1) & 1)); break;
	case M_TEST:     s_page = P_MAIN; frame(); test_alarm(); break;
	case M_STATS:    s_page = P_STAT; frame(); break;
	case M_LOG:      s_page = P_LOG; s_scroll = 0; frame(); break;
	default:         s_quit = true; return APPS_EXIT;
	}
	return APPS_STAY;
}

static AppsResult_t key(KEY_Code_t k)
{
	int d = KEY_Digit(k);

	if (!s_b)
		return k == KEY_ACT_EXIT ? APPS_EXIT : APPS_STAY;
	if (s_state >= ALARM) {
		if (k == KEY_ACT_EXIT) {
			hw_log("STOPPED BY KEY");
			go_home(EVERY);
		}
		return APPS_STAY;
	}
	s_next = gAppsUptimeMs;
	if (s_pick || (k == KEY_STAR && s_page <= P_MENU && s_state != CATCH)) {
		if (s_state != HOME && s_state != CATCH)
			go_home(600);
		if (pick_takes(k, frame))
			return APPS_STAY;
	}
	if (k == KEY_ACT_EXIT) {
		if (!s_page)
			return APPS_EXIT;
		s_page = s_page == P_GRAPH ? P_STAT : s_page == P_MENU ? P_MAIN : P_MENU;
		frame();
		return APPS_STAY;
	}
	if (s_page == P_MENU) {
		if (k == KEY_ACT_UP)
			s_sel = (uint8_t)((s_sel + M_ALL - 1u) % M_ALL);
		else if (k == KEY_ACT_DOWN)
			s_sel = (uint8_t)((s_sel + 1u) % M_ALL);
		else if (k == KEY_ACT_MENU)
			return choose();
		return APPS_STAY;
	}
	if (s_page == P_LOG) {
		if (k == KEY_ACT_UP && s_scroll < 44u)
			s_scroll++;
		else if (k == KEY_ACT_DOWN && s_scroll)
			s_scroll--;
		return APPS_STAY;
	}
	if (k == KEY_ACT_MENU) {
		s_page = s_page == P_STAT ? P_GRAPH : s_page == P_GRAPH ? P_STAT : P_MENU;
		frame();
	} else if (s_page)
		return APPS_STAY;
	else if (d >= 1 && d <= 8 && s_state != CATCH) {
		if (s_state != HOME)
			go_home(600);
		channel(d - 1);
	} else if (d == 9 && s_state != CATCH)
		test_alarm();
	else if (d == 0) {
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
	const Slots_t *slots = (const Slots_t *)SYS_Feature(54555u, 1);
	void *mem = 0;
	uint32_t len = 0, n;
	char b[60];

	lists_find();
	s_b = 0;
	s_quit = false;
	s_page = s_sel = 0;
	s_ask = s_next = gAppsUptimeMs;
	if (!slots || !s_ear || !s_log) {
		s_why = "NEEDS SWITCHBOARD 16";
		return;
	}
	n = (uint32_t)slots->take(1u, 3u, &mem, &len);   /* the listening slot, a cloud */
	if ((int)n != 1 || len < sizeof(Watch_t)) {
		s_why = (int)n ? "NOT ENOUGH MEMORY" : 0;
		return;                          /* 0: the system asks whether to replace what is there */
	}
	s_why = 0;
	s_b = (Watch_t *)mem;
	if (s_b->magic == MAGIC)             /* back from the background: as it was */
		return;
	memset(s_b, 0, sizeof(Watch_t));
	s_b->magic = MAGIC;
	s_b->in.ring = s_b->ring;
	s_b->in.len = RING;
	core_reset();
	n = s_ear->load(KEY, &s_st, sizeof s_st);
	if (n < offsetof(Stats_t, nocalls))
		memset(&s_st, 0, sizeof s_st);
	s_saved_at = s_step_at = s_used_at = s_b->hush = gAppsUptimeMs;
	s_due = gAppsUptimeMs + 1500u;
	if (s_st.ch >= 1u && s_st.ch <= 7u)
		s_ch = (uint8_t)(s_st.ch - 1u);
	else
		strongest();
	hw_log((Put(put_kv(Put(b, "START WX WATCH " APP_VERSION " CH "), "", WX[s_ch] / 100u), s_st.stay ? " STAY" : " IDLE"), b));
}

static void leave(void)
{
	if (!s_b)
		return;
	if (s_state != HOME)
		go_home(EVERY);
	if (s_quit || !APP_Background(behind)) {
		store();
		s_b->magic = 0;
	}
	s_b = s_quit ? 0 : s_b;
}

USER_APP_RX("WX WATCH", enter, key, tick, leave,
            "NOAA MONITOR\n"
            "RUNS IN BACKGROUND\n"
            "MENU  SETUP\n"
            "1-7   NOAA CHANNEL\n"
            "8     STRONGEST CH\n"
            "9     TEST ALARM\n"
            "*     COUNTIES\n"
            "0     CLEAR (TWICE)\n"
            "EXIT  STOP / BACK\n"
            "TEST LOG: TESTLOG.PY\n"
            "BASED ON OPEN UV-5R\nMINI");
#endif
