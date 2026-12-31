/* TONE OUT: learns the pager tones of a fire and EMS dispatch channel, and says when a department you picked is paged. Receive only.
 * For SWITCHBOARD 16 and later (Open-UV5R-Mini with background slots). No wire and no soldering.
 *
 * It listens to the channel the radio is on, through that channel's own squelch and tone, or it watches one of its own: then it goes
 * there every 0.4 s for a few milliseconds with the speaker off, and stays while there are tones. SETUP, WATCH: go to the dispatch
 * channel, press MENU, then use the radio on any other. EXIT leaves it running in the listening slot.
 *
 * A page is taken to be two steady tones, one after the other (two-tone sequential, such as 1 s and 3 s), or one of 4 s and more
 * (a group call). Each new pair is kept with its pitches to a tenth of a hertz, its lengths and the time. Give it a name, and turn its
 * alert on: from then on the name comes up with six beeps, about half a second into the second tone, and the dispatcher is heard. Any
 * key ends that when the page came from the watched channel.
 *
 * Known departments can be loaded instead: radio_lists.py on the PC reads and sends the list. Published tones are the nominal ones;
 * a page matches within 0.6 % (2 Hz at least).
 *
 * What it hears and decides goes into the system's test log: TEST LOG shows it, testlog.py on the PC saves it.
 *
 *   UP DOWN  choose      MENU  open it (1 name, 2 alert, 3 try the alert, 9 twice delete)      V/M  the log, all that are known, setup
 *   0  set the clock     *  the last tones, as measured      EXIT  back, leave
 *
 * Built with, and in part taken from, Open UV-5R Mini: https://github.com/MegaTheLEGEND/Open-UV5R-Mini */

#ifndef TONE_HOST_TEST
#include "app/userapp.h"
#include "app/monitor.h"
#include "driver/bk4819.h"

#define APP_VERSION "0.4"
#define APP_SYSTEM  "1.0.29b"

void *malloc(size_t n);
void  free(void *p);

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

/* =================================================================== measuring and learning (no radio parts: tested on a PC) */
#define RING     2048u                   /* 8 kHz samples: 256 ms */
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
#define A_MS     300u                    /* the shortest first tone, and second one */
#define B_MS     500u
#define LONG_MS  4000u                   /* one tone alone, this long, is a page too */
#define KNOWN_MS 450u                    /* of the second tone: enough to know a page heard before */
#define STEADY   98u                     /* of 100: made-up pages reach 99 at 3 dB over the noise, a voice's vowels mostly 97 */
#define LATE_MS  96u                     /* the shortest first tone when it sounded already as the watch came there */
#define SAME_MS  60000u                  /* the same page again within this is still that one */
#define SETS     72u
#define LOGS     64u
#define RAWS     96u
#define NAME     14u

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
typedef struct {                         /* what is stored */
	uint32_t magic;
	uint8_t  nset, nlog, session, spare; /* the log's newest is the last */
	Log_t    log[LOGS];
	Set_t    set[SETS];
	uint32_t watch;                      /* new in 0.4: the channel watched, 10 Hz; 0: the one the radio is on */
	uint8_t  narrow, calls, more[2];     /* its bandwidth; watched during calls too */
} Kept_t;
typedef struct { uint32_t at; uint16_t f, ms; } Raw_t;   /* at: ms since power-on of its end; ms / 10 */
typedef struct { uint32_t end; uint16_t f; uint32_t ms; } Tone_t;   /* end: a look's number */

/* All of it is in the listening slot's memory: an app in the background has only 256 bytes of its own, and they are exchanged with the
 * open app's. The names below stand for what is there. */
typedef struct {
	uint32_t magic;
	EarSound_t in;
	uint32_t n, hop, nraw, hop_at;
	int      level;
	bool     dirty, run, eaten, was_tone, late, here, brief, muted, playing, gone;
	uint8_t  far, beeps, ncalled, called[4];
	uint32_t first, last, nf;
	int32_t  rough, was_f;
	int64_t  pr, pi, pm;
	unsigned bin;
	uint32_t eat_until, arrive;
	uint16_t eat_f;
	Tone_t   x, y;
	uint32_t clock, try_at, beep_at, called_at, next_at, came_at, busy_at, open_at, told_at;
	int16_t ring[RING];
	int32_t re[N], im[N];
	int32_t pre[N / 2u], pim[N / 2u];    /* the look before */
	Raw_t   raw[RAWS];
	Kept_t  k;
} Big_t;

static Big_t   *s_b;
#define s_w (s_b->in.w)                  /* 8 kHz samples written */
#define s_n         (s_b->n)             /* looked at up to here */
#define s_hop       (s_b->hop)           /* looks so far, the time left out counted */
#define s_nraw      (s_b->nraw)
#define s_dirty     (s_b->dirty)
#define s_level     (s_b->level)         /* the loudest lately, 16ths of a step */
/* the tone at the moment */
#define s_run       (s_b->run)           /* one is there */
#define s_eaten     (s_b->eaten)         /* it belongs to a page already told */
#define s_first     (s_b->first)         /* looks */
#define s_last      (s_b->last)
#define s_nf        (s_b->nf)
#define s_rough     (s_b->rough)         /* the mean of the looks' own readings, tenths of a hertz */
#define s_pr        (s_b->pr)            /* how far the phase turned from look to look, added up; and the lengths alone */
#define s_pi        (s_b->pi)
#define s_pm        (s_b->pm)
#define s_bin       (s_b->bin)
#define s_was_tone  (s_b->was_tone)      /* the look before had one */
#define s_was_f     (s_b->was_f)
#define s_far       (s_b->far)
#define s_eat_until (s_b->eat_until)
#define s_eat_f     (s_b->eat_f)
#define s_x         (s_b->x)             /* waiting for the next: ms 0 none */
#define s_y         (s_b->y)

static void t_log(const char *line);     /* a line for the test log */
static char *put_tone(char *o, unsigned v) { return PutInt(Put(PutInt(o, (int)(v / 10u)), "."), (int)(v % 10u)); }
static void page_heard(unsigned set, bool fresh);   /* the machine's side */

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

/* One tone and nothing else? Its pitch in tenths of a hertz, good to a few hertz, or 0. */
static int32_t one_tone(unsigned *bin)
{
	uint64_t sum = 0, top = 0, near = 0;
	uint32_t m, side;
	unsigned k = 0;
	int up;

	for (unsigned i = LOW; i < N / 2u - 1u; i++) {
		uint64_t p = power(i);
		sum += p;
		if (p > top) {
			top = p;
			k = i;
		}
	}
	m = root64(top);
	{
		int lv = (int)(m / 64u);         /* a tone of height A gives 64 A in its bin */
		s_level = lv > s_level ? lv : s_level - (s_level - lv) / 64;
		if (lv < QUIET || k < PEAK_LO || k > PEAK_HI)
			return 0;
	}
	for (unsigned i = k - 2u; i <= k + 2u; i++)
		near += power(i);
	if (near * 100u < sum * 55u)
		return 0;
	up = power(k + 1u) > power(k - 1u) ? 1 : -1;
	side = root64(power((unsigned)((int)k + up)));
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
	if (ms < (s_b->late ? LATE_MS : A_MS))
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
	if (ms < (s_b->late ? LATE_MS : RAW_MS))
		return;
	if (ms >= 2u * RAW_MS || steady() >= STEADY) {
		char b[60];
		Put(PutInt(Put(PutInt(Put(put_tone(Put(b, "TONE "), f), " HZ "), (int)ms), " MS STEADY "), (int)steady()),
		    steady() < STEADY ? " NOT USED" : s_eaten ? " OF THAT PAGE" : s_b->late ? " JOINED LATE" : "");
		t_log(b);
	}
	if (steady() < STEADY)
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
	s_b->late = s_b->here && s_hop - s_b->arrive < 5u;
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
		mean += re[i] = s_b->ring[(s_n - N + i) % RING];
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
				int64_t r = re[s_bin], i = im[s_bin], pr = s_b->pre[s_bin], pi = s_b->pim[s_bin];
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
			if (s_hop - s_last > HOLE)
				ended();
		}
	} else if (f)
		begun(f, bin);
	s_was_tone = f != 0;
	s_was_f = f;
	memcpy(s_b->pre, re, sizeof s_b->pre);
	memcpy(s_b->pim, im, sizeof s_b->pim);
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
	uint32_t n = (now - s_b->hop_at) / HOP_MS;

	s_b->hop_at += n * HOP_MS;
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

#ifdef TONE_HOST_TEST
/* =================================================================== from the converter to 8 kHz: the system's now (src/app/ear.c) */
#define REST     414                     /* where the input rests on an NRFB radio, of 1023 */

static int16_t  s_fir[64];
static uint8_t  s_fir_at, s_third, s_equal;
static int16_t  s_prev;
static int32_t  s_rest;                  /* times 2048 */

/* 63 taps, flat to 3.5 kHz, 38 dB down at 4.5 kHz and 60 at 5; half of them, the last is the middle */
static const int16_t FIR[32] = {
	7, -7, -25, -22, 16, 57, 48, -28, -106, -90, 42, 179, 156, -60, -285, -257,
	78, 436, 410, -96, -660, -653, 112, 1025, 1085, -125, -1766, -2108, 134, 4543, 8947, 10794
};

/* Readings, 24,000 a second: (reading - 512) * 16. Four or more equal ones in a row are the system's filling where Bluetooth held the
 * sampler up (SAME 0.4): the rest level goes in for them. */
static void feed(const int16_t *x, uint32_t n, bool good)
{
	int16_t level = (int16_t)(s_rest / 2048);

	for (uint32_t i = 0; i < n; i++) {
		int16_t v = x[i];

		s_equal = v == s_prev && good ? (uint8_t)(s_equal < 200u ? s_equal + 1u : s_equal) : 0;
		s_prev = v;
		if (good)
			s_rest += ((int32_t)v * 2048 - s_rest) / 4096;
		if (s_equal == 3u)
			s_fir[(s_fir_at - 1u) & 63u] = s_fir[(s_fir_at - 2u) & 63u] = level;
		s_fir[s_fir_at] = !good || s_equal >= 3u ? level : v;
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

static void core_start(void)             /* s_b is there, all 0 but for what was stored */
{
	s_rest = (REST - 512) * 16 * 2048;
	s_prev = (REST - 512) * 16;
	for (unsigned i = 0; i < 64u; i++)
		s_fir[i] = (REST - 512) * 16;
	for (unsigned i = 0; i < RING; i++)
		s_b->ring[i] = (REST - 512) * 16;
}

#else
static const Ear_t  *s_ear;
static const Tlog_t *s_log;
static const char   *s_why;
static bool          s_open;             /* on the screen */
#define s_on (s_ear->state() & EAR_TAP)
static void t_log(const char *line) { s_log->put(line); }

/* ------------------------------------------------------------------ time */
static uint32_t now_ms(void) { return gAppsUptimeMs; }
#define s_clock (s_b->clock)             /* the second of the day at power-on, + 1; 0 not set */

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
#define KEY 0x31544F54u                  /* "TOT1" */
_Static_assert(sizeof(Kept_t) <= 4076u, "what the system keeps for an app");
#define s_try_at (s_b->try_at)

static void store(void)
{
	s_b->k.magic = KEY;
	if (!s_ear->save(KEY, &s_b->k, sizeof s_b->k))
		return;                          /* not now */
	s_try_at = gAppsUptimeMs + 5500u;    /* one save in 5 s */
	s_dirty = false;
}

static void load(void)
{
	Kept_t *k = &s_b->k;

	if (s_ear->load(KEY, k, sizeof *k) < offsetof(Kept_t, watch) || k->magic != KEY || k->nset > SETS || k->nlog > LOGS)
		memset(k, 0, sizeof *k);
	for (unsigned i = 0; i < k->nlog; i++)
		if (k->log[i].set >= k->nset)
			k->nlog = 0;
	for (unsigned i = 0; i < k->nset; i++)
		k->set[i].name[NAME] = 0;
	k->session++;
}

/* ------------------------------------------------------------------ the alert */
enum { P_LOG, P_ALL, P_OPT, P_ITEM, P_NAME, P_TIME, P_RAW, P_TEST, P_ALERT };
static uint8_t  s_page, s_back, s_row, s_item, s_digits, s_opt;
static bool     s_blink, s_quit, s_quiet;
static uint16_t s_typed, s_scroll;
static uint8_t  s_sel, s_top;            /* chosen, and the first shown */
static uint32_t s_ask, s_next;
static uint32_t s_shown[10];
#define s_beeps     (s_b->beeps)
#define s_beep_at   (s_b->beep_at)
#define s_called    (s_b->called)        /* the ones alerted and not seen yet, newest first */
#define s_ncalled   (s_b->ncalled)
#define s_called_at (s_b->called_at)
#define s_muted     (s_b->muted)         /* the beeps */
static TextEntry_t s_text;
static char     s_name[NAME + 1];

static void frame(void);

static void alarm(void)                  /* the receiver's sound off, and six beeps: 0.8 s */
{
	s_muted = true;
	s_beeps = 6;
	s_beep_at = s_b->told_at = gAppsUptimeMs;
	s_b->told_at -= 60000u;
	APP_Notify();
}

static char *put_who(char *o, const Set_t *s);

static void say_it(void)                 /* on the main screen, when this one isn't open */
{
	char b[32];

	put_who(b, &s_b->k.set[s_called[0]]);
	b[21] = 0;
	s_ear->say(b, COLOR_TX);
	s_b->told_at = gAppsUptimeMs;
}

static bool sq_open(void) { return BK4819_ReadRegister(0x0C) & 2u; }

static void go_back(uint32_t next)       /* from the watched channel */
{
	s_ear->back();
	s_b->here = s_b->playing = false;
	s_b->next_at = gAppsUptimeMs + next;
}

static void alarm_tick(void)
{
	bool away = s_ear->state() & EAR_AWAY;

	if (!s_muted || (int32_t)(gAppsUptimeMs - s_beep_at) < 0)
		return;
	if (s_beeps && (away || !s_b->here)) {
		(void)s_ear->beep(s_beeps & 1u ? 1000 : 1500, 110);
		s_beeps--;
		s_beep_at = gAppsUptimeMs + (s_beeps ? 130u : 160u);
		return;
	}
	s_muted = false;
	s_beeps = 0;
	if (away) {                          /* the dispatcher, from the watched channel */
		s_b->playing = s_ear->play();
		s_b->busy_at = s_b->came_at = gAppsUptimeMs;
	} else
		s_ear->back();                   /* heard again */
	idle(gAppsUptimeMs);
	if (s_run && s_eaten)                /* the tone that set it off may still sound */
		s_run = false;
	s_eat_until = s_hop + 25u;
	resume();
}

/* The receiver: where the sound comes from. */
static void hear(void)
{
	const Kept_t *k = &s_b->k;
	uint32_t now = gAppsUptimeMs, st = s_ear->state(), in;
	int r;

	if (s_b->here && !(st & EAR_AWAY)) { /* a key, PTT or something else that goes first */
		t_log("INTERRUPTED");
		s_b->here = s_b->playing = s_muted = false;
		s_b->next_at = now + 1000u;
	}
	if (s_muted)
		return;
	if (s_b->here) {
		if (sq_open())
			s_b->busy_at = now;
		in = now - s_b->busy_at;         /* since the signal ended */
		if (s_b->playing) {
			if (in > 1500u || now - s_b->came_at > 90000u) {
				t_log("PLAY ENDED");
				go_back(400);
			}
		} else if (in > 200u) {
			t_log("SIGNAL ENDED");
			s_b->brief = false;
			go_back(400);
		} else if (s_run || s_x.ms || s_y.ms)
			s_b->came_at = now;
		else if (now - s_b->came_at > (s_b->brief ? 300u : 1200u)) {   /* only talk: from now on a short look every second */
			if (!s_b->brief)
				t_log("NO TONES");
			s_b->brief = true;
			go_back(1000);
		}
		if (s_b->here)
			return;
	}
	if (k->watch && k->watch != APP_Vfo()->freq) {
		if ((int32_t)(now - s_b->next_at) < 0)
			return;
		r = s_ear->look(k->watch, (uint8_t)(EAR_PEEK | (k->calls ? EAR_CALLS : 0) | (k->narrow ? EAR_NARROW : 0)), &s_b->in);
		if (r == EAR_THERE) {
			idle(now);
			resume();
			s_b->here = true;
			s_b->arrive = s_hop;
			s_b->came_at = s_b->busy_at = now;
			if (!s_b->brief)
				t_log("SIGNAL ON WATCH CH");
			return;
		}
		if (r == EAR_NOTHING)
			s_b->brief = false;
		s_b->next_at = now + (r == EAR_BUSY ? 70u : 400u);   /* not in step with dual watch, which looks around every 0.5 s */
		return;
	}
	r = s_ear->look(0, 0, &s_b->in);     /* the radio's own channel */
	if (r == EAR_THERE && !(st & EAR_TAP)) {
		idle(now);
		resume();
		s_b->open_at = now;
	}
	s_why = r == EAR_BUSY ? s_ear->why() : 0;
}

static void log_page(const Set_t *s, const char *how)
{
	char b[80], *o = put_tone(Put(b, "PAGE "), s->a);

	if (s->b)
		o = put_tone(Put(o, " "), s->b);
	o = Put(Put(o, " "), how);
	Put(Put(o, s->alert ? " ALERT " : " "), s->name);
	t_log(b);
}

static void page_heard(unsigned set, bool fresh)
{
	Kept_t *k = &s_b->k;
	Set_t *s = &k->set[set];
	uint32_t up = gAppsUptimeMs / 1000u;

	for (unsigned i = k->nlog; i && !fresh; i--) {   /* the page is often sent twice */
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
	if (s_open && s_page == P_LOG && s_sel)        /* the choice stays on its line */
		s_sel++;
	if (!s->alert)
		return;
	for (unsigned i = 3; i; i--)
		s_called[i] = s_called[i - 1u];
	s_called[0] = (uint8_t)set;
	s_ncalled = s_ncalled < 4u ? (uint8_t)(s_ncalled + 1u) : 4u;
	s_called_at = up;
	alarm();
	if (s_open && s_page != P_NAME && s_page != P_TIME) {   /* typing goes on; it is shown after */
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

static uint16_t state(char *o)
{
	if (s_why) {
		Put(o, s_why);
		return COLOR_WARN;
	}
	if (s_run && (s_last - s_first) * HOP_MS >= RAW_MS) {
		Put(put_10(Put(o, "TONE "), pitch()), " HZ");
		return COLOR_ACCENT;
	}
	if (s_b->here) {
		Put(o, s_b->playing ? "PLAYING  EXIT: STOP" : "RECEIVING");
		return COLOR_RX;
	}
	if (RADIO_State() == RADIO_RX_OPEN && s_b->k.watch && s_b->k.watch != APP_Vfo()->freq) {
		Put(o, s_b->k.calls ? "CALL IN PROGRESS" : "PAUSED: CALL");
		return COLOR_WARN;
	}
	if (RADIO_State() == RADIO_RX_OPEN) {
		Put(o, s_quiet ? "NO AUDIO DETECTED" : "RECEIVING");
		return s_quiet ? COLOR_WARN : COLOR_RX;
	}
	Put(o, "MONITORING");
	return COLOR_DIM;
}

static void row_list(unsigned r, char *b, uint16_t *color)
{
	const Kept_t *k = &s_b->k;
	unsigned i = s_top + r - 2u, n = items();
	char *o = b;

	if (r == 0) {
		const char *nm = APP_ChannelMode() ? APP_ChannelName() : "";
		char f[16];
		bool own = !s_b->k.watch || s_b->k.watch == APP_Vfo()->freq;
		APPS_FormatMhz(f, own ? APP_Vfo()->freq : s_b->k.watch);
		put_n(Put(Put(Put(o, s_b->k.watch ? "WATCH " : ""), f), " "), own ? nm : "", s_b->k.watch ? 7 : 13);
		*color = COLOR_INFO;
	} else if (r == 1)
		*color = state(b);
	else if (r == 9) {
		if (s_page == P_ALL)
			Put(o, "MENU OPEN V/M SETUP");
		else
			Put(o, s_clock ? "MENU OPEN  V/M LIST" : "0 CLOCK  MENU OPEN");
		*color = COLOR_DIM;
	} else if (!n) {
		if (r == 4u)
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

enum { O_WATCH, O_CALLS, O_CLOCK, O_TONES, O_START, O_TEST, O_CLOSE, O_ALL };

static void row_opt(unsigned r, char *b, uint16_t *color)
{
	const Kept_t *k = &s_b->k;
	char *o = Put(b, r == s_opt ? ">" : " "), f[16];

	*color = r == s_opt ? COLOR_TEXT : COLOR_INFO;
	switch (r) {
	case O_WATCH:
		if (k->watch) {
			APPS_FormatMhz(f, k->watch);
			Put(Put(o, "WATCH  "), f);
		} else
			Put(o, "WATCH  CURRENT CH");
		break;
	case O_CALLS: Put(o, k->calls ? "DURING CALLS  ON" : "DURING CALLS  OFF"); break;
	case O_CLOCK: Put(o, "SET CLOCK"); break;
	case O_TONES: Put(o, "MEASURED TONES"); break;
	case O_START: Put(o, APP_AtBoot(-1) & 1 ? "AUTO START    ON" : "AUTO START    OFF"); break;
	case O_TEST:  Put(o, "TEST LOG"); break;
	case O_CLOSE: Put(o, "CLOSE APP"); break;
	case 8:
		b[0] = 0;
		if (s_opt == O_WATCH) {
			APPS_FormatMhz(f, APP_Vfo()->freq);
			Put(Put(b, "MENU: "), k->watch ? "CURRENT CH" : f);
		}
		*color = COLOR_DIM;
		break;
	case 9: Put(b, "MENU SELECT  V/M LOG"); *color = COLOR_DIM; break;
	default: b[0] = 0; break;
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

	Clear("TONE OUT", RIGHTS[s_page]);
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
		if (s_sel > s_top + 6u)
			s_top = (uint8_t)(s_sel - 6u);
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
	num(num(num(o, s_clock != 0), s_on != 0), (uint32_t)s_level);
	send(b);
	return true;
}
#endif

/* ------------------------------------------------------------------ the app */
#define MAGIC 0x34544F54u                /* the slot's memory is ours, as this version lays it out */

static void run(void)                    /* open or in the background */
{
	alarm_tick();
	hear();
	if (s_on && !s_muted) {
		listen();
		s_b->hop_at = gAppsUptimeMs;
	} else
		idle(gAppsUptimeMs);
	if (!s_on)
		s_level = 0;
	if (s_dirty && !s_run && !s_x.ms && !s_muted && !s_b->here && (int32_t)(gAppsUptimeMs - s_try_at) >= 0)
		store();
}

static void behind(bool on)              /* the background's tick; false: it has to end or to wait */
{
	s_open = false;
	if (!on) {
		s_b->here = s_b->playing = s_muted = false;   /* the receiver is back already */
		s_run = false;
		s_x.ms = s_y.ms = 0;
		if (s_dirty)
			store();
		return;
	}
	run();
	if (s_ncalled && (s_muted || s_b->playing || gAppsUptimeMs / 1000u - s_called_at < 20u) && gAppsUptimeMs - s_b->told_at > 6000u)
		say_it();
}

static AppsResult_t tick(bool full)
{
	static uint32_t blink_at;
	const LightFeature_t *light;

	if (!s_b) {
		if (full) {
			Clear("TONE OUT", "");
			Print(3, s_why ? s_why : "", COLOR_WARN);
		}
		return APPS_STAY;
	}
	s_open = true;
	if (full)
		frame();
	run();
	s_quiet = s_on && !s_b->here && gAppsUptimeMs - s_b->open_at > 3000u && s_level < 24;
	if (s_ncalled && !s_muted && gAppsUptimeMs - blink_at >= 500u) {   /* until a key is pressed */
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

static AppsResult_t choose(void)         /* MENU on an option */
{
	Kept_t *k = &s_b->k;

	switch (s_opt) {
	case O_WATCH:
		if (s_b->here)
			go_back(400);
		k->watch = k->watch ? 0 : APP_Vfo()->freq;
		k->narrow = APP_Vfo()->narrow;
		s_dirty = true;
		break;
	case O_CALLS:
		k->calls = !k->calls;
		s_dirty = true;
		break;
	case O_CLOCK:
		s_typed = s_digits = 0;
		go(P_TIME);
		break;
	case O_TONES: go(P_RAW); break;
	case O_START: (void)APP_AtBoot(!(APP_AtBoot(-1) & 1)); break;
	case O_TEST:  s_scroll = 0; go(P_TEST); break;
	default:      s_quit = true; return APPS_EXIT;
	}
	return APPS_STAY;
}

static AppsResult_t key(KEY_Code_t k)
{
	int d = KEY_Digit(k);

	if (!s_b)
		return k == KEY_ACT_EXIT ? APPS_EXIT : APPS_STAY;
	s_next = gAppsUptimeMs;
	if (s_b->playing) {                  /* the dispatcher on the watched channel */
		t_log("STOPPED BY KEY");
		go_back(400);
	}
	switch (s_page) {
	case P_OPT:
		if (k == KEY_ACT_UP)
			s_opt = (uint8_t)((s_opt + O_ALL - 1u) % O_ALL);
		else if (k == KEY_ACT_DOWN)
			s_opt = (uint8_t)((s_opt + 1u) % O_ALL);
		else if (k == KEY_ACT_MENU)
			return choose();
		else if (k == KEY_ACT_EXIT || k == KEY_ACT_VM)
			go(P_LOG);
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
			s_typed = (uint16_t)(s_typed * 10u + (unsigned)d);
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
		} else if (d == 3 && !s_muted) {
			s_called[0] = s_item;
			s_ncalled = 1;
			s_called_at = gAppsUptimeMs / 1000u;
			alarm();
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
	const Slots_t *slots = (const Slots_t *)SYS_Feature(54555u, 1);
	void *mem = 0;
	uint32_t len = 0;
	int n;

	s_ear = (const Ear_t *)SYS_Feature(54557u, 1);
	s_log = (const Tlog_t *)SYS_Feature(54558u, 1);
	s_b = 0;
	s_in = 0;
	s_quit = false;
	s_page = s_opt = s_sel = s_top = 0;
	s_next = s_ask = gAppsUptimeMs;
	if (!slots || !s_ear || !s_log) {
		s_why = "NEEDS SWITCHBOARD 16";
		return;
	}
	n = slots->take(1u, 2u, &mem, &len);  /* the listening slot, a flame */
	if (n != 1 || len < sizeof(Big_t)) {
		s_why = n ? "NOT ENOUGH MEMORY" : 0;
		return;                          /* 0: the system asks whether to replace what is there */
	}
	s_why = 0;
	s_b = (Big_t *)mem;
	if (s_b->magic != MAGIC) {           /* else back from the background: as it was */
		memset(s_b, 0, sizeof(Big_t));
		s_b->magic = MAGIC;
		s_b->in.ring = s_b->ring;
		s_b->in.len = RING;
		s_beep_at = s_try_at = s_b->hop_at = s_b->next_at = gAppsUptimeMs;
		load();
		t_log("START TONE OUT " APP_VERSION);
	}
	if (s_ncalled)
		s_page = P_ALERT;
#if MON_ENABLE
	if (!(APP_AtBoot(-1) & 2))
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
	s_page = P_LOG;
	s_open = false;
	free(s_in);
	s_in = 0;
	if (s_b->here)
		go_back(400);
	s_muted = false;
	if (s_quit || !APP_Background(behind)) {
		s_ear->back();
		if (s_dirty)
			store();
		s_b->magic = 0;
		if (s_quit)
			s_b = 0;
	}
}

USER_APP_RX("TONE OUT", enter, key, tick, leave,
            "RUNS IN BACKGROUND\n"
            "UP/DN  SELECT\n"
            "MENU  OPEN\n"
            "V/M  PAGE LOG / LIST\n / SETUP\n"
            "0  SET CLOCK\n"
            "*  MEASURED TONES:\n   HZ, LENGTH, AGE\n"
            "EXIT  BACK\n"
            "* IN LIST: ALERT ON\nENTRY PAGE:\n"
            "1  EDIT NAME\n"
            "2  ALERT ON/OFF\n"
            "3  TEST ALERT\n"
            "9  DELETE (TWICE)");
#endif
